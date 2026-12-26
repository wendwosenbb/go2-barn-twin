# Mid-360 emitter-state streamer (VM, inside Isaac Sim 6.1): plays a Mid-360 scan pattern of ANY
# length through an RTX lidar, although Isaac Sim 6.1 only ever plays emitter state s001.
#
# Why this exists (Lesson 3, "C1 on the VM", Dec 26): on 6.1 a SOLID_STATE OmniLidar replays s001
# forever, and ROTARY restarts its state index every scan, so no profile loops longer than 0.1 s.
# The real Mid-360 is non-repetitive: its coverage builds up over seconds. The renderer DOES pick
# up runtime changes to s001's arrays, so this class keeps every frame of the pattern in memory
# and copies the next frame into s001 once per 0.1 s frame. Measured on the VM (c1_stream1):
# 98.9% of points, frames s001..s040 in order, 0 points from the wrong frame.
# Isaac Sim 6.3 cycles states natively (NVIDIA's Mid-360 tutorial): there, author all states and
# skip this class.
#
# This file moves to the separate Mid-360 repo once validated (c2 with 4 lasers).
#
# Use (inside a SimulationApp script, after the asset is referenced and the variant selected):
#   streamer = EmitterStateStreamer(stage, ["/World/Mid360/laser_0", ... "/World/Mid360/laser_3"],
#                                   load_pattern(NPZ))
#   app_utils.play()
#   streamer.start()                       # aligns to the sensor's clock
#   while ...:
#       streamer.before_update()           # writes the next frame when its time comes
#       simulation_app.update()
#   streamer.stop()
#
# Marks: [VERIFIED] measured in the 6.1 container (mid360_probe.py runs, Dec 26); [UNVERIFIED]
# not yet run: the first VM run of the test at the bottom checks each one.
#
# Rules (each one measured; breaking one loses points or plays the wrong frame without an error):
#  1. Only s001 is ever played on 6.1 [VERIFIED c1..c1_tickrate]. The prim needs s001 with
#     exactly numberOfEmitters entries per array; other states on the prim are ignored.
#  2. Write ONE TICK BEFORE the sensor's frame boundary, timed on the SENSOR clock [VERIFIED
#     c1_stream / c1_stream0 / c1_stream1]. Ticks the renderer processes before the write are
#     LOST (not filled with the old frame): writing on the boundary lost 1 of 6 ticks (82%),
#     writing 1 tick early gave full frames (98.9%) with no mixing.
#  3. The sensor clock starts at play(), not when your loop starts: 11 warm-up updates put our
#     sim-time-since-t0 frame grid 1-2 ticks off the sensor's (c1_stream lost 1-2 ticks/frame).
#  4. Frame index from a float time: int(t / 0.1 + 1e-6). Without the epsilon, 18 * (1/60)
#     = 0.29999... rounds down and the write lands a tick late.
#  5. RTX azimuth increases toward -Y [VERIFIED c1, ranges fit to 6 mm only mirrored; NVIDIA 6.3
#     tutorial says the same]: the streamer writes -azimuth (Livox / bag convention is +Y).
#  6. Optics: the prim must carry the Example's settings (focusDistM 0.05, peakPowerW 0.06,
#     pulseTimeNs 6, rangeCount 1, rangeResolutionM 0.004) or only ~2% of beams return
#     [VERIFIED ctl_example / c1_example_optics]. The builder authors them; start() checks them.
#  7. Convert numpy -> Vt ONCE per frame and keep the Vt arrays: Set() then only hands over a
#     ready buffer (4 arrays x 5,000 values per laser per frame).
#  8. All lasers write the SAME frame index in the same update: that's what keeps 4 prims in step
#     [VERIFIED s4: 4 prims on the same frame in every 0.1 s, 0 points from the wrong frame].
#  9. Several lidar prims need more open files than the default 1,024 (each render product
#     shares GPU buffers through file descriptors): start Isaac Sim with ulimit -n 65536, or
#     4 prims crash with "dup failed" / "device lost" [VERIFIED s4, Dec 26].

import numpy as np
from pxr import Usd, Vt

FRAME_S = 0.1                       # one Mid-360 frame (scanRateBaseHz 10)
FIELDS = ("azimuthDeg", "elevationDeg", "fireTimeNs", "channelId")
STATE = "omni:sensor:Core:emitterState:s001:"     # the only state 6.1 plays (rule 1)
OPTICS = dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6, rangeCount=1, rangeResolutionM=0.004)



# --- 1. Load and check a pattern ---------------------------------------------------------------
def load_pattern(npz_path, frames=None):
    """The npz written by bag_to_pattern.py -> dict of the four (lasers, n_frames, per_frame)
    arrays, optionally the first `frames` frames only. Raises ValueError on a bad pattern.

    bag_to_pattern.py cuts 40 frames today (built for the 40-state budget). Streaming has no
    budget: cut every frame of the bag (~290 for 30 s) and the loop becomes 29 s."""
    data = np.load(npz_path)
    missing = [f for f in FIELDS if f not in data.files]
    if missing:
        raise ValueError(f"{npz_path}: missing {missing}")
    pattern = {f: data[f][:, :frames] if frames else data[f] for f in FIELDS}
    shapes = {f: a.shape for f, a in pattern.items()}
    if len(set(shapes.values())) != 1 or pattern["azimuthDeg"].ndim != 3:
        raise ValueError(f"arrays must share one (lasers, frames, emitters) shape, got {shapes}")
    t = pattern["fireTimeNs"].astype(np.int64)
    if t.min() < 0 or t.max() >= FRAME_S * 1e9:
        raise ValueError(f"fireTimeNs spans {t.min()}..{t.max()} ns, must lie in 0..{FRAME_S * 1e9:.0f}")
    if np.any(np.diff(t, axis=2) < 0):
        raise ValueError("fireTimeNs decreases within a frame: firings out of order")
    ch = pattern["channelId"]
    if not np.array_equal(ch, np.broadcast_to(np.arange(1, ch.shape[2] + 1), ch.shape)):
        raise ValueError("channelId must run 1..N in every frame")
    return pattern


def interleave(x):
    """(lasers, frames, per_frame) -> (frames, lasers * per_frame) in firing order: firing j of
    lasers 0, 1, 2, 3, then firing j + 1 (same as build_mid360_asset.interleave)."""
    n_frames = x.shape[1]
    return x.transpose(1, 2, 0).reshape(n_frames, -1)


# --- 2. The streamer ---------------------------------------------------------------------------
class EmitterStateStreamer:
    """Plays every frame of `pattern` through s001 of the given OmniLidar prims (rules 1-8).

    clock="timeline": the sensor clock is the timeline's current time (needs no bookkeeping)
          [VERIFIED s1_timeline: identical capture to "updates"].
    clock="updates":  the caller passes the number of updates since play() to start(), then
          calls before_update() before EVERY update [VERIFIED: c1_stream1, s1_updates]."""

    def __init__(self, stage, prim_paths, pattern, lead_ticks=1, single_prim=False, clock="timeline"):
        if clock not in ("timeline", "updates"):
            raise ValueError(f"clock must be 'timeline' or 'updates', got {clock!r}")
        self.lead_ticks, self.clock = lead_ticks, clock
        # a. Per prim, its own (frames, emitters) arrays: laser k, or all lasers interleaved
        if single_prim:
            if len(prim_paths) != 1:
                raise ValueError("single_prim=True takes exactly one prim path")
            per_prim = [{f: interleave(pattern[f]) for f in FIELDS}]
            per_prim[0]["channelId"] = np.broadcast_to(
                np.arange(1, per_prim[0]["channelId"].shape[1] + 1), per_prim[0]["channelId"].shape)
        else:
            if len(prim_paths) != pattern["azimuthDeg"].shape[0]:
                raise ValueError(f"{len(prim_paths)} prims for {pattern['azimuthDeg'].shape[0]} lasers")
            per_prim = [{f: pattern[f][k] for f in FIELDS} for k in range(len(prim_paths))]
        self.n_frames, self.n_emit = per_prim[0]["azimuthDeg"].shape

        self.prims, self._attrs, self._frames = [], [], []
        for path, arrays in zip(prim_paths, per_prim):
            prim = stage.GetPrimAtPath(path)
            if not prim:
                raise ValueError(f"no prim at {path}")
            # b. The four s001 attributes, looked up once
            attrs = {f: prim.GetAttribute(STATE + f) for f in FIELDS}
            missing = [f for f, a in attrs.items() if not a]
            if missing:
                raise ValueError(f"{path}: no s001 {missing}: is it an OmniLidar with emitter state s001?")
            # d. The prim must expect exactly this many emitters per state (rule 1)
            n_prim = prim.GetAttribute("omni:sensor:Core:numberOfEmitters").Get()
            if n_prim != self.n_emit:
                raise ValueError(f"{path}: numberOfEmitters {n_prim}, pattern has {self.n_emit} per frame")
            # c. Vt arrays once per frame (rule 7), azimuth NEGATED for RTX (rule 5)
            frames = []
            for i in range(self.n_frames):
                frames.append({
                    "azimuthDeg": Vt.FloatArray.FromNumpy(np.ascontiguousarray(-arrays["azimuthDeg"][i], np.float32)),
                    "elevationDeg": Vt.FloatArray.FromNumpy(np.ascontiguousarray(arrays["elevationDeg"][i], np.float32)),
                    "fireTimeNs": Vt.UIntArray.FromNumpy(np.ascontiguousarray(arrays["fireTimeNs"][i], np.uint32)),
                    "channelId": Vt.UIntArray.FromNumpy(np.ascontiguousarray(arrays["channelId"][i], np.uint32)),
                })
            self.prims.append(prim)
            self._attrs.append(attrs)
            self._frames.append(frames)

        self.log = []                     # e. (sensor time the write is for, pattern frame)
        self._f0 = self._last = None
        self._n = self._step = self._t_prev = None
        # Pattern frame 0 into s001 NOW, before play(): the sensor starts on a frame boundary
        # with frame 0 already in place (the probe lost a tick in its first streamed frame).
        self._write(0)

    # -- internals --
    def _write(self, idx):
        for attrs, frames in zip(self._attrs, self._frames):      # all prims, same frame (rule 8)
            for f in FIELDS:
                attrs[f].Set(frames[idx][f])

    def _now(self):
        if self.clock == "timeline":
            import omni.timeline
            return omni.timeline.get_timeline_interface().get_current_time()
        return self._n * self._step

    # -- API --
    def start(self, updates_since_play=None, step=None):
        """Call after play() and the warm-up updates. clock="updates" needs both arguments
        (updates since play, and the measured sim step in s); "timeline" measures the step."""
        # a. Optics (rule 6): warn, don't raise: a user may tune them on purpose
        for prim in self.prims:
            off = {}
            for name, want in OPTICS.items():
                got = prim.GetAttribute(f"omni:sensor:Core:{name}").Get()
                if got is None or abs(float(got) - want) > 1e-6:
                    off[name] = got
            if off:
                print(f"WARNING {prim.GetPath()}: optics {off} differ from the Example's {OPTICS}: "
                      "with the fallback optics only ~2% of beams return")
        # b-c. The sensor clock and the sim step
        if self.clock == "updates":
            if updates_since_play is None or step is None:
                raise ValueError('clock="updates" needs start(updates_since_play, step)')
            self._n, self._step = updates_since_play, step
        else:
            self._step = step or 1.0 / 60.0           # refined from the timeline in before_update
            self._t_prev = self._now()
        # d. Pattern frame 0 (written in __init__) owns the frame the NEXT write could still
        #    reach in time: if the coming boundary is already inside the lead window, frame 0
        #    plays through it, so the first streamed frame starts complete. (Starting from the
        #    frame now playing wrote the first frame a tick late: 4,123 points in every probe run.)
        t_reach = self._now() + (1 + self.lead_ticks) * self._step
        self._f0 = self._last = int(t_reach / FRAME_S + 1e-6)             # rule 4

    def before_update(self):
        """Call right before every simulation_app.update()."""
        if self._f0 is None:
            raise RuntimeError("call start() after play() first")
        now = self._now()
        if self.clock == "timeline" and now > self._t_prev:
            self._step, self._t_prev = now - self._t_prev, now            # measured step
        # a. the time this update lands on, plus the lead (rule 2)
        t_next = now + (1 + self.lead_ticks) * self._step
        f = int(t_next / FRAME_S + 1e-6)                                  # rule 4
        if f != self._last:
            idx = (f - self._f0) % self.n_frames
            self._write(idx)
            self._last = f
            self.log.append((t_next, idx))
        if self.clock == "updates":
            self._n += 1                       # this call precedes exactly one update

    def stop(self):
        """Put pattern frame 0 back, so a saved stage is left as built."""
        self._write(0)

# --- 3. Test on the VM (one more mid360_probe.py experiment, e.g. c2_streamer) ----------------
# Same room, same capture and save as the probe; streaming done by THIS class, not the probe's
# inline code. Runs:
#   a. 1 laser, timeline clock   -> must equal c1_stream1: ~4,946 pts/frame, s001..s040 in order
#   b. 4 lasers                  -> 4 x ~4,946 per frame, all 4 lasers on the SAME frame (rule 8)
#   c. single prim, 20,000       -> ~19,800 per frame, frames in order
#   d. housing active            -> identical to (b) (c1_stream_h0/_h1 showed no effect)
#   e. long pattern (290 frames) -> frames 1..290 in order, then wrap: the 29 s loop
# Part D (check_mid360.py on the laptop) matches every frame to its pattern frame exactly as
# the C1 analysis did: zero points from the wrong frame, yield >= 98%.
