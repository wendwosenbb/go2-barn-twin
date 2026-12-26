# Mid-360 probe (VM, GPU): play Mid360.usdc in Isaac Sim 6.1 and record what the RTX renderer
# actually fires, one experiment per run. The laptop then checks the captures against the
# pattern we put in (check_mid360.py, Part D).
#
# Strategy: the renderer is a black box, so test it like a sensor on a bench. Put the twin in a
# CLOSED room of known size, so every beam returns (no missing points to explain away) and the
# range of every return is predictable with a few lines of math. With azimuthErrorStd = 0 every
# returned direction should be one of our emitter directions EXACTLY, so each captured frame
# can be matched to the state it came from: that is how C1 proves "s001, s002, s003, ... in
# order" without trusting any timestamp.
#
# How the asset holds the 4 lasers (build_mid360_asset.py, variant set "build"):
#   lasers4_states40 (default)  4 OmniLidar prims, ONE PER LASER: laser_0 .. laser_3. Each plays
#                               only its own laser's firings: 40 states x 5,000. Together = the Mid-360.
#   single_states16 (fallback)  1 OmniLidar prim, laser_all, holding ALL 4 lasers interleaved in
#                               firing order: 16 states x 20,000. Alone = the Mid-360.
#
# Experiments (one per run, --exp NAME; a crash or a bad renderer state in one can't spoil another).
# One question each, smallest setup first:
#   c1            lasers4_states40 with laser_1..3 DEACTIVATED: only laser_0 fires, i.e. a quarter
#                 of the Mid-360 on purpose. Question: does ONE prim play its states s001, s002, ...
#                 s040 in order and wrap at 4 s? One prim isolates the state playback from the
#                 4-prim questions below.                          4.5 s -> 5,000 pts/frame
#   c1_nohousing  c1 with the housing INACTIVE: c1 returned ~96 of 5,000 points per frame (Dec
#                 26). Question: is the housing blocking the rays (rangeOffsetM not honoured)?
#                 One change against c1.                           4.5 s -> 5,000 pts/frame
#   ctl_example   CONTROL: NVIDIA's shipped Example_Solid_State (50,000 emitters, 1 state) in
#                 the same room. Question: is the low yield the room's or our profile's?   1.0 s
#   c1_example_optics  CONTROL: c1_nohousing + the Example's power/optics settings (focusDistM,
#                 peakPowerW, pulseTimeNs, rangeCount, rangeResolutionM). Question: do the
#                 fallback optics cause it?                         4.5 s -> 5,000 pts/frame
#   c1_tickrate   c1_example_optics + omni:sensor:tickRate = 10 (= scanRateBaseHz). Question: do
#                 the states advance s001, s002, ... ?               4.5 s -> 5,000 pts/frame
#   c1_rotary     c1_tickrate + scanType ROTARY. Question: does 6.1 cycle states in ROTARY mode
#                 only, and do the directions stay unrotated?       4.5 s -> 5,000 pts/frame
#   c1_scan1      c1_example_optics + scanRateBaseHz 1. Question: do states cycle within a scan
#                 (s001..s010 per 1 s scan)?  c1_rotary gave 0 chunks.   3.5 s
#   c1_rotary400  ROTARY, patternFiringRateHz 400, scanRateBaseHz 10: 40 state firings per scan.
#                 Question: does each rotation step s001..s040 (rotated 9 deg per firing)?  1.5 s
#   c1_rotary400_report  c1_rotary400 + reportRateBaseHz 400 (as the OS1). Run if it gives no data.
#   c1_rotary400_t  c1_rotary400_report + fireTimeNs / 40 (a state fits one 2.5 ms firing).
#   c1_stream     WORKAROUND candidate: rewrite s001 every 0.1 s with s001..s040 from Python.
#                 Question: are runtime attribute changes picked up (states 1, 2, 3, ...)?  4.5 s
#   c1_rot200_dt  c1_rot200_t with the app at 200 Hz (one firing per step). Question: do the
#                 skipped s007 / s017 come back with an aligned dt?   1.5 s
#   c1_stream0/1  c1_stream timed on the sensor clock, 0 or 1 tick ahead. Question: full frames
#                 (~4,950 pts) with no mixing between consecutive states?   4.5 s
#   c1_stream_h0/h1  housing A/B on the working stream: off / on. Question: does rangeOffsetM keep
#                 the rays clear of the housing (same ~4,950 pts/frame)?   4.5 s
#   s1_updates / s1_timeline  the streamer class, 1 laser, sensor clock from counted updates /
#                 from the timeline: both must equal c1_stream1 (~4,946 pts/frame, frames in order)
#   s4 / s4_housing  4 laser prims streamed in step, housing off / on   4.5 s -> 4 x ~4,946
#   s_single      single_states16 prim, 20,000 per frame streamed       4.5 s -> ~19,800
#   c2            lasers4_states40, all 4 laser prims active: the full Mid-360. Question: do the 4
#                 prims run in step (same state in the same 0.1 s)?  4.5 s -> 20,000 pts/frame
#   c2_nohousing  c2 with the housing INACTIVE. Question: does rangeOffsetM stop the rays hitting
#                 the housing? Yes if the counts equal c2's.       4.5 s -> 20,000 pts/frame
#   c2_single     single_states16: the full Mid-360 in ONE prim (laser_all, all 4 lasers). Question:
#                 does the fallback work, and wrap at 1.6 s?       2.0 s -> 20,000 pts/frame
#   c3            Mid360_c3_overbudget.usdc: like c2_single but all 40 frames in one prim (12.2 MiB,
#                 2.4x the ~5 MiB budget). Question: what does failure look like? (deliberate)  1.0 s
#
# Prerequisites (laptop, before starting the VM):
#   1. build_mid360_asset.py --overbudget writes third_party/livox_scan_mode/Mid360_c3_overbudget.usdc:
#      ONE prim, all 4 lasers interleaved, 40 states x 20,000 emitters (12.2 MiB); validate()
#      must FAIL it on the budget line and nothing else. (Small change to the builder: make
#      interleave() take the number of frames, and put steps 3-4 under if __name__ == "__main__".)
#   2. Copy to the VM (scp denies writes into the container's folders: copy to /tmp, then
#      sudo install -o 1234 -g 1234 -m 644 into /data/isaac-sim/work/mid360/):
#      mid360_probe.py, Mid360.usdc, Mid360_housing.usdc, Mid360_c3_overbudget.usdc
#      (Mid360.usdc references "./Mid360_housing.usdc": the two must sit in the same folder).
#
# Run (VM, headless, one experiment per command):
#   docker exec isaac-sim /isaac-sim/python.sh /isaac-sim/work/mid360/mid360_probe.py --exp c1
# Out: /isaac-sim/work/mid360/captures/<exp>.npz  -> copy all back to data/mid360/captures/ (git-ignored)
#
# Marks: [VERIFIED] ran in the 6.1 container (rtx_lidar_probe.py, Nov 24); [UNVERIFIED] from
# docs or forum posts: the script prints what 6.1 actually has, so the first run is also discovery.
#
# Rules carried over from rtx_lidar_probe.py (each one cost a run or saved wrong data silently):
#  1. Selecting a variant set or variant that doesn't exist fails SILENTLY: check the names first.
#  2. One app frame is simulation_app.update(); app_utils has play() and stop().
#  3. Guard every collection loop with a frame limit, not only with sim time or sensor timestamps.
#  4. The lidar renders at 10 Hz, the app at 60 Hz: on frames without new data the annotator
#     hands back the SAME buffer again. Skip repeats (compare the first timestamp), per annotator.
#  5. Check units, don't assume them: angles <= 2*pi are radians; the timestamp scale is read off
#     by comparing their span with the sim time that passed.
#  6. Inside try/finally, close() (fastShutdown) ends the process before Python prints ANY
#     exception: a TypeError after the capture vanished without a line (Dec 26). The bottom
#     prints the traceback of every exception, SystemExit as a one-line STOP.
#  7. purpose = "guide" does NOT hide geometry from the RTX lidar: deactivate a prim to hide it.
#  8. The beams start at each OmniLidar prim (0.047 m above the asset's base), not at the mount:
#     save every OmniLidar's world position, not the mount pose.
# New for this probe:
#  9. A chunk is NOT a frame: get_data() returns whatever the renderer finished since the last
#     update. Save raw chunks with their timestamps; Part D cuts frames from the timestamps.
# 10. On the laptop GetAppliedSchemas() hid our schemas (no NVIDIA plugin). On the VM the plugin
#     IS loaded: GetAppliedSchemas() must list all 40 (or 16) EmitterStateAPI instances. Fewer =
#     the renderer can't see those states either: stop before capturing.

# 11. Path strings in USD are ABSOLUTE: "/World/LeftWall", never "World/LeftWall" (a relative
#     path is rejected by Define). In os.path.join a part starting with "/" throws away
#     everything before it: join(dir, "/captures/x.npz") == "/captures/x.npz".
# 12. A Cube's size is centred on its origin: a 0.1 m slab at z = 0 has its top face at
#     +0.05, not 0. Place each slab at (inner face +- half the thickness).
# 13. np.savez(file, **arrays): no array may be called "file" (savez's own first parameter):
#     TypeError "got multiple values for argument 'file'". The asset name is asset_file.
# 14. objectId / materialId stay EMPTY unless omni:sensor:Core:auxOutputType >= "EXTRA"
#     (6.1 log: auxType 1 insufficient, requires 2). The probe sets it on its own stage.
# 15. get_data() can return a 0-d scalar instead of an array (seen at scanRateBaseHz 1):
#     test with np.size(), never len(), or the loop dies with "len() of unsized object".
# 16. 4 lidar prims crash Isaac Sim with the container's default 1,024 open files: every render
#     product shares GPU buffers with CUDA through file descriptors ("dup failed ... file
#     descriptor: 2449", then "device lost" and a crash that never exits). Raise the soft limit
#     per run: docker exec isaac-sim bash -c 'ulimit -n 65536 && /isaac-sim/python.sh ...'.
#     A crashed run keeps the GPU: pkill -9 -f mid360_probe.py before the next one.

import sys

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})                          # [VERIFIED]

try:
    # --- 0. Imports, arguments, constants ------------------------------------------------------
    import argparse
    import os

    import numpy as np

    import carb                                                              # [VERIFIED] ships with Kit
    import isaacsim.core.experimental.utils.app as app_utils                 # [VERIFIED]
    import isaacsim.core.experimental.utils.stage as stage_utils             # [VERIFIED]
    import omni.replicator.core as rep                                       # [VERIFIED]
    from isaacsim.core.simulation_manager import SimulationManager           # [VERIFIED, U2 L4]
    from isaacsim.sensors.experimental.rtx import Lidar                     # [VERIFIED, U2 L2]
    from pxr import Gf, Sdf, Usd, UsdGeom, Vt

    LASERS4 = ["laser_0", "laser_1", "laser_2", "laser_3"]
    # One entry per line of the "Experiments" list at the top. states / emitters = what the
    # prims MUST report on the VM (section 2e); c3's file has no variant set (variant=None).
    EXPERIMENTS = {
        "c1":           dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=True, seconds=4.5, states=40, emitters=5000),
        "c1_nohousing": dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=4.5, states=40, emitters=5000),
        "c2":           dict(file="Mid360.usdc", variant="lasers4_states40", lasers=LASERS4,
                             housing=True, seconds=4.5, states=40, emitters=5000),
        "c2_nohousing": dict(file="Mid360.usdc", variant="lasers4_states40", lasers=LASERS4,
                             housing=False, seconds=4.5, states=40, emitters=5000),
        "c2_single":    dict(file="Mid360.usdc", variant="single_states16", lasers=["laser_all"],
                             housing=True, seconds=2.0, states=16, emitters=20000),
        "c3":           dict(file="Mid360_c3_overbudget.usdc", variant=None, lasers=["laser_all"],
                             housing=True, seconds=1.0, states=40, emitters=20000),
        # Controls for c1's 2% yield (Dec 26), each ONE change against a run we have:
        # ctl_example: NVIDIA's shipped solid-state profile in the same room (room vs profile).
        "ctl_example":  dict(file="/Isaac/Sensors/NVIDIA/Example_Solid_State.usda", from_assets=True,
                             variant=None, lasers=None, housing=False, seconds=1.0, states=1,
                             emitters=50000, optical_z=None),
        # c1_example_optics: c1_nohousing + the power/optics settings the Example authors and our
        # profile leaves at fallback (inspect_emitter_states.txt, Example_Solid_State section).
        "c1_example_optics": dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=4.5, states=40, emitters=5000,
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004)),
        # c1_tickrate: c1_example_optics + omni:sensor:tickRate = scanRateBaseHz (NVIDIA's 6.3
        # Mid-360 tutorial: "must equal scanRateBaseHz"; c1 replayed s001 in all 46 frames).
        "c1_tickrate":  dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=4.5, states=40, emitters=5000,
                             overrides={"focusDistM": 0.05, "peakPowerW": 0.06, "pulseTimeNs": 6,
                                        "rangeCount": 1, "rangeResolutionM": 0.004,
                                        "omni:sensor:tickRate": 10}),
        # c1_rotary: c1_tickrate + scanType ROTARY. c1_tickrate still replayed s001 only; NVIDIA's
        # 6.3 tutorial says pre-6.3 builds cycle states in ROTARY (index wraps at 255). With
        # scanRateBaseHz == patternFiringRateHz ROTARY turns 360 deg per pattern = no net rotation.
        "c1_rotary":    dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=4.5, states=40, emitters=5000,
                             overrides={"focusDistM": 0.05, "peakPowerW": 0.06, "pulseTimeNs": 6,
                                        "rangeCount": 1, "rangeResolutionM": 0.004,
                                        "omni:sensor:tickRate": 10, "scanType": "ROTARY"}),
        # c1_scan1: c1_example_optics + scanRateBaseHz 1. c1_rotary returned 0 chunks. Hypothesis:
        # states cycle WITHIN a scan (patternFiringRateHz = state firings per second, like the
        # OS1's 10240) and restart at s001 every scan: 10 firings / 10 scans = always s001.
        # With 1 scan/s a scan holds 10 firings -> s001..s010, then s001 again.
        "c1_scan1":     dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=3.5, states=40, emitters=5000,
                             overrides={"focusDistM": 0.05, "peakPowerW": 0.06, "pulseTimeNs": 6,
                                        "rangeCount": 1, "rangeResolutionM": 0.004,
                                        "scanRateBaseHz": 1, "omni:sensor:tickRate": 1}),
        # c1_rotary400: ROTARY with patternFiringRateHz 400 = 40 state firings per 0.1 s scan, so
        # each rotation may step s001..s040 (c1_rotary at 10 Hz gave 0 chunks; c1_scan1 at 1 Hz
        # gave 1 point per call). Expect each state rotated by 360 * 10 / 400 = 9 deg per firing.
        "c1_rotary400": dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=1.5, states=40, emitters=5000,
                             overrides={"focusDistM": 0.05, "peakPowerW": 0.06, "pulseTimeNs": 6,
                                        "rangeCount": 1, "rangeResolutionM": 0.004,
                                        "scanType": "ROTARY", "patternFiringRateHz": 400,
                                        "scanRateBaseHz": 10, "omni:sensor:tickRate": 10}),
        # c1_rotary400_report: + reportRateBaseHz 400 (the OS1 sets reportRateBaseHz equal to
        # patternFiringRateHz, 10240). Run if c1_rotary400 returns no data.
        "c1_rotary400_report": dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=1.5, states=40, emitters=5000,
                             overrides={"focusDistM": 0.05, "peakPowerW": 0.06, "pulseTimeNs": 6,
                                        "rangeCount": 1, "rangeResolutionM": 0.004,
                                        "scanType": "ROTARY", "patternFiringRateHz": 400,
                                        "scanRateBaseHz": 10, "omni:sensor:tickRate": 10,
                                        "reportRateBaseHz": 400}),
        # c1_rotary400_t: c1_rotary400_report with every state's fireTimeNs divided by 40, so a
        # state fits one firing period (1 / 400 Hz = 2.5 ms; the OS1's is 1 / 10240 Hz = 98 us).
        # Both ROTARY 400 runs gave 0 chunks with fire times spanning 0..100 ms.
        "c1_rotary400_t": dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=1.5, states=40, emitters=5000, fire_time_div=40,
                             overrides={"focusDistM": 0.05, "peakPowerW": 0.06, "pulseTimeNs": 6,
                                        "rangeCount": 1, "rangeResolutionM": 0.004,
                                        "scanType": "ROTARY", "patternFiringRateHz": 400,
                                        "scanRateBaseHz": 10, "omni:sensor:tickRate": 10,
                                        "reportRateBaseHz": 400}),
        # c1_rot1hz: the FAITHFUL timing. ROTARY cycles states (c1_rotary400_t: s001..s040 in
        # order, -9 deg per firing). 1 scan/s with 10 firings/s = each state its real 100 ms with
        # the ORIGINAL fireTimeNs, 36 deg rotation per firing. Question: does the state index
        # carry on across scans (s011.. in the 2nd second) or restart at s001?
        "c1_rot1hz":    dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=4.5, states=40, emitters=5000,
                             overrides={"focusDistM": 0.05, "peakPowerW": 0.06, "pulseTimeNs": 6,
                                        "rangeCount": 1, "rangeResolutionM": 0.004,
                                        "scanType": "ROTARY", "patternFiringRateHz": 10,
                                        "scanRateBaseHz": 1, "omni:sensor:tickRate": 1,
                                        "reportRateBaseHz": 10}),
        # c1_rot200_t: c1_rotary400_t at 200 firings/s = 20 per scan, fire times / 20 (0..5 ms).
        # Question: does the state index CARRY ON across scans (s021.. in scan 2) or restart?
        "c1_rot200_t":  dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=1.5, states=40, emitters=5000, fire_time_div=20,
                             overrides={"focusDistM": 0.05, "peakPowerW": 0.06, "pulseTimeNs": 6,
                                        "rangeCount": 1, "rangeResolutionM": 0.004,
                                        "scanType": "ROTARY", "patternFiringRateHz": 200,
                                        "scanRateBaseHz": 10, "omni:sensor:tickRate": 10,
                                        "reportRateBaseHz": 200}),
        # c1_rot10_t6: c1_rotary (10 firings/s, 10 scans/s: 0 chunks) with fire times / 6 (0..16.7
        # ms = one 60 Hz app tick). Question: must a state's fire times fit one sim tick?
        # c1_stream: the 6.1 WORKAROUND candidate. 6.1 plays only s001, so the probe rewrites s001's
        # 4 arrays every 0.1 s with the next state's (s001..s040, read from the prim itself).
        # Question: does the renderer pick up attribute changes at runtime? Then the loop length
        # is unlimited and the 5 MiB budget no longer applies (one state on the prim at a time).
        "c1_stream":    dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=4.5, states=40, emitters=5000, stream=True,
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004)),
        # c1_rot200_dt: c1_rot200_t with the app stepping at 200 Hz (dt = 1/200 s = one firing per
        # step). c1_rot200_t at 60 Hz (3.33 firings per step) skipped s007 and s017 every scan.
        # Question: does an aligned dt bring them back (the forum's "dt alignment" caveat)?
        "c1_rot200_dt": dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=1.5, states=40, emitters=5000, fire_time_div=20,
                             app_hz=200,
                             overrides={"focusDistM": 0.05, "peakPowerW": 0.06, "pulseTimeNs": 6,
                                        "rangeCount": 1, "rangeResolutionM": 0.004,
                                        "scanType": "ROTARY", "patternFiringRateHz": 200,
                                        "scanRateBaseHz": 10, "omni:sensor:tickRate": 10,
                                        "reportRateBaseHz": 200}),
        # c1_stream0 / c1_stream1: c1_stream timed on the SENSOR clock (updates since play(), not
        # sim time since t0): c1_stream lost the first 1-2 ticks of every frame because it wrote
        # after the sensor had entered the frame. lead = ticks written ahead of the boundary.
        "c1_stream0":   dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=4.5, states=40, emitters=5000, stream=True,
                             stream_lead=0,
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004)),
        "c1_stream1":   dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=4.5, states=40, emitters=5000, stream=True,
                             stream_lead=1,
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004)),
        # c1_stream_h0 / _h1: the housing A/B on the WORKING setup (c1 vs c1_nohousing ran at a 2%
        # yield, so they compared nothing). One change: housing off / on (rangeOffsetM 0.05).
        "c1_stream_h0": dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=4.5, states=40, emitters=5000, stream=True,
                             stream_lead=1,
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004)),
        "c1_stream_h1": dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=True, seconds=4.5, states=40, emitters=5000, stream=True,
                             stream_lead=1,
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004)),
        # c1_stream_h1_off0: NEGATIVE control: housing on, rangeOffsetM 0. If points drop, the
        # housing is in the lidar's scene and rangeOffsetM is what keeps the rays clear.
        "c1_stream_h1_off0": dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=True, seconds=2.0, states=40, emitters=5000, stream=True,
                             stream_lead=1,
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004, rangeOffsetM=0.0)),
        # c1_stream_h1_near0: housing on, rangeOffsetM 0, nearRangeM 0.01. h1_off0 still returned
        # every point: is it nearRangeM (rays start at 0.1 m, past the 21.7 mm housing) or is the
        # housing invisible to the lidar? Short returns / lost points here = nearRangeM.
        "c1_stream_h1_near0": dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=True, seconds=2.0, states=40, emitters=5000, stream=True,
                             stream_lead=1,
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004, rangeOffsetM=0.0,
                                            nearRangeM=0.01)),
        # c1_stream_shell: c1_stream_h0 (housing off) + a 6 cm closed cube around the optical centre
        # that is NOT part of the asset. h1_off0 / h1_near0 showed the housing never blocks.
        # Points lost here = the renderer excludes the sensor's OWN asset; none lost = rays from
        # inside a closed mesh (back faces) are ignored.
        "c1_stream_shell": dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=2.0, states=40, emitters=5000, stream=True,
                             stream_lead=1, shell=0.06,
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004, rangeOffsetM=0.0,
                                            nearRangeM=0.01)),
        # s_*: the EmitterStateStreamer class (mid360_streamer.py) doing the streaming, with the
        # pattern from mid360_pattern_own.npz (copy both next to this script). The section 3 test.
        "s1_updates":   dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=4.5, states=40, emitters=5000,
                             streamer=dict(clock="updates", lasers=[0]),
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004)),
        "s1_timeline":  dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=4.5, states=40, emitters=5000,
                             streamer=dict(clock="timeline", lasers=[0]),
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004)),
        "s4":           dict(file="Mid360.usdc", variant="lasers4_states40", lasers=LASERS4,
                             housing=False, seconds=4.5, states=40, emitters=5000,
                             streamer=dict(clock="updates", lasers=[0, 1, 2, 3]),
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004)),
        "s4_housing":   dict(file="Mid360.usdc", variant="lasers4_states40", lasers=LASERS4,
                             housing=True, seconds=4.5, states=40, emitters=5000,
                             streamer=dict(clock="updates", lasers=[0, 1, 2, 3]),
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004)),
        "s_single":     dict(file="Mid360.usdc", variant="single_states16", lasers=["laser_all"],
                             housing=False, seconds=4.5, states=16, emitters=20000,
                             streamer=dict(clock="updates", single=True),
                             overrides=dict(focusDistM=0.05, peakPowerW=0.06, pulseTimeNs=6,
                                            rangeCount=1, rangeResolutionM=0.004)),
        "c1_rot10_t6":  dict(file="Mid360.usdc", variant="lasers4_states40", lasers=["laser_0"],
                             housing=False, seconds=1.5, states=40, emitters=5000, fire_time_div=6,
                             overrides={"focusDistM": 0.05, "peakPowerW": 0.06, "pulseTimeNs": 6,
                                        "rangeCount": 1, "rangeResolutionM": 0.004,
                                        "scanType": "ROTARY", "patternFiringRateHz": 10,
                                        "scanRateBaseHz": 10, "omni:sensor:tickRate": 10,
                                        "reportRateBaseHz": 10}),
    }

    # SimulationApp may leave its own arguments in sys.argv: parse_known_args ignores them.
    parser = argparse.ArgumentParser()
    parser.add_argument("--exp", required=True, choices=sorted(EXPERIMENTS))   # typo -> stops HERE
    parser.add_argument("--force", action="store_true",
                        help="capture even if section 2e's schema check fails (to SEE the failure)")
    args, _ = parser.parse_known_args()
    exp = EXPERIMENTS[args.exp]

    HERE = os.path.dirname(os.path.abspath(__file__))     # the FOLDER (/isaac-sim/work/mid360)
    if exp.get("from_assets"):           # a shipped NVIDIA asset (Lesson 2's asset root)
        from isaacsim.storage.native import get_assets_root_path            # [VERIFIED, U2 L2]
        ASSET = get_assets_root_path() + exp["file"]
    else:
        ASSET = os.path.join(HERE, exp["file"])
    OUT = os.path.join(HERE, "captures", f"{args.exp}.npz")   # no leading "/" (rule 11)
    MOUNT = (1.0, 0.5, 1.0)     # asset base, m. OFF-CENTRE so the four walls are at different
    #   distances: a wrong azimuth zero or a mirrored axis then shows up as wrong ranges in Part D.
    ROOM = (6.0, 4.0, 3.0)      # inner size x, y, z in m; floor at z = 0, centred on (0, 0).
    #   Every beam returns, at 1.50 .. 5.10 m (1st-99th percentile 1.52 .. 4.62; computed for this
    #   room and mount): beyond nearRangeM 0.1, far below farRangeM 40.
    OPTICAL_CENTER_Z = 0.047    # beams start this far above the asset base (build_mid360_asset.py)
    WALL = 0.1                  # slab thickness, m
    APP_HZ = exp.get("app_hz", 60)    # app step rate; c1_rot200_dt aligns it with the firings
    FRAME_S = 0.1               # one lidar frame (scanRateBaseHz 10)
    MAX_FRAMES = int(APP_HZ * (exp["seconds"] + 5))       # rule 3
    WARMUP = 10
    STATE_TOKEN = "OmniSensorGenericLidarCoreEmitterStateAPI:"
    if not exp.get("from_assets") and not os.path.isfile(ASSET):
        raise SystemExit(f"{ASSET} not found: copy it next to this script (header, prerequisites)")
    print(f"experiment {args.exp}: {exp}")

    # --- 1. Stage and the room ------------------------------------------------------------------
    stage = stage_utils.create_new_stage()                                   # [UNVERIFIED name]
    if stage is None:                       # some versions return nothing: fetch the current one
        stage = stage_utils.get_current_stage()                              # [UNVERIFIED name]
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    # Six slabs, each placed OUTSIDE the inner box (rule 12): inner faces at x = +-3, y = +-2,
    # z = 0 and 3. The four walls run 2*WALL longer than the room so the corners overlap and no
    # ray can slip through a seam. No materials and no lights: the lidar needs neither.
    hx, hy, h = ROOM[0] / 2, ROOM[1] / 2, ROOM[2]
    slabs = {   # name: (centre, size)
        "Floor":     ((0, 0, -WALL / 2),        (ROOM[0] + 2 * WALL, ROOM[1] + 2 * WALL, WALL)),
        "Ceiling":   ((0, 0, h + WALL / 2),     (ROOM[0] + 2 * WALL, ROOM[1] + 2 * WALL, WALL)),
        "WallPosY":  ((0, hy + WALL / 2, h / 2), (ROOM[0] + 2 * WALL, WALL, h)),
        "WallNegY":  ((0, -hy - WALL / 2, h / 2), (ROOM[0] + 2 * WALL, WALL, h)),
        "WallPosX":  ((hx + WALL / 2, 0, h / 2), (WALL, ROOM[1] + 2 * WALL, h)),
        "WallNegX":  ((-hx - WALL / 2, 0, h / 2), (WALL, ROOM[1] + 2 * WALL, h)),
    }
    for name, (centre, size) in slabs.items():
        cube = UsdGeom.Cube.Define(stage, f"/World/Room/{name}")             # absolute path (rule 11)
        cube.CreateSizeAttr(1.0)                                             # unit cube, centred
        xf = UsdGeom.XformCommonAPI(cube)
        xf.SetTranslate(Gf.Vec3d(*centre))
        xf.SetScale(Gf.Vec3f(*size))
    print(f"room: inner box x +-{hx}, y +-{hy}, z 0..{h} m, {len(slabs)} slabs")
    if exp.get("shell"):                  # a closed cube around the optical centre, outside the asset
        shell = UsdGeom.Cube.Define(stage, "/World/Shell")
        shell.CreateSizeAttr(float(exp["shell"]))
        UsdGeom.XformCommonAPI(shell).SetTranslate(Gf.Vec3d(MOUNT[0], MOUNT[1], MOUNT[2] + OPTICAL_CENTER_Z))
        print(f"shell: {exp['shell']} m cube around the optical centre (not part of the asset)")

    # --- 2. The sensor ----------------------------------------------------------------------------
    # a. A mount Xform carries the pose; the asset is referenced onto an UNTYPED child (Lesson 2).
    mount = UsdGeom.Xform.Define(stage, "/World/Mount")
    UsdGeom.XformCommonAPI(mount).SetTranslate(Gf.Vec3d(*MOUNT))
    asset = stage.DefinePrim("/World/Mount/Mid360")
    asset.GetReferences().AddReference(ASSET)

    # b. Variant (rule 1: check the names, a wrong one fails silently)
    vsets = asset.GetVariantSets()
    print("variant sets on the asset:", vsets.GetNames())
    if exp["variant"] is not None:
        if not vsets.HasVariantSet("build"):
            raise SystemExit(f"{exp['file']} has no variant set 'build': wrong file?")
        vset = vsets.GetVariantSet("build")
        print("variants in 'build':", vset.GetVariantNames())
        if exp["variant"] not in vset.GetVariantNames():
            raise SystemExit(f"variant {exp['variant']} not offered: pick one from the list above")
        vset.SetVariantSelection(exp["variant"])

    # c. Keep only this experiment's lasers. Compare NAMES (p.GetName()), not prims with a list
    #    of strings. Re-list afterwards: what's active is what renders.
    found = [p for p in Usd.PrimRange(asset) if p.GetTypeName() == "OmniLidar"]
    print("OmniLidar prims in the asset:", [p.GetName() for p in found])
    if exp["lasers"] is None:            # a shipped asset: keep every OmniLidar it has
        exp["lasers"] = [p.GetName() for p in found]
    missing = set(exp["lasers"]) - {p.GetName() for p in found}
    if missing:
        raise SystemExit(f"prims {sorted(missing)} not in the asset: names in EXPERIMENTS must "
                         "match the builder's")
    for p in found:
        p.SetActive(p.GetName() in exp["lasers"])
    kept = [p for p in Usd.PrimRange(asset) if p.GetTypeName() == "OmniLidar" and p.IsActive()]
    kept.sort(key=lambda p: exp["lasers"].index(p.GetName()))   # laser index k = order in EXPERIMENTS
    print("active lasers:", [p.GetName() for p in kept])

    # d. Housing (rangeOffsetM keeps the rays clear of it: c2 vs c2_nohousing tests exactly that)
    housing = asset.GetChild("housing")
    if housing:
        housing.SetActive(exp["housing"])
    print(f"housing: {'ACTIVE' if housing and housing.IsActive() else 'inactive or absent'}")

    # d2. Per-experiment overrides, on THIS stage only (the asset stays as built). Set through
    #     the existing schema attribute so the type is NVIDIA's, not guessed.
    for p in kept:
        for name, value in exp.get("overrides", {}).items():
            full = name if ":" in name else f"omni:sensor:Core:{name}"   # short = Core setting
            attr = p.GetAttribute(full)
            if not attr:                  # no schema here (laptop dry run): author it, typed by value
                vtype = {float: Sdf.ValueTypeNames.Float, int: Sdf.ValueTypeNames.UInt,
                         str: Sdf.ValueTypeNames.Token}[type(value)]
                attr = p.CreateAttribute(full, vtype, custom=False)
                print(f"  override {p.GetName()}: {full} absent (no schema?): authored as {vtype}")
            attr.Set(value)
            print(f"  override {p.GetName()}: {name} = {attr.Get()} ({attr.GetTypeName()})")
        div = exp.get("fire_time_div")
        if div:                           # compress every state's fire times (this stage only)
            n_set = 0
            for a in p.GetAttributes():
                if a.GetName().startswith("omni:sensor:Core:emitterState:") and a.GetName().endswith(":fireTimeNs"):
                    t_ns = np.asarray(a.Get(), dtype=np.uint32) // np.uint32(div)
                    a.Set(Vt.UIntArray.FromNumpy(np.ascontiguousarray(t_ns)))
                    n_set += 1
            print(f"  override {p.GetName()}: fireTimeNs / {div} in {n_set} states "
                  f"(now 0..{t_ns.max() / 1e6:.3f} ms)")

    # e. Read the profile back ON THE VM, where NVIDIA's schema plugin is loaded (rule 10)
    sensor_pos, problems = [], []
    for p in kept:
        n_states = sum(s.startswith(STATE_TOKEN) for s in p.GetAppliedSchemas())
        core = lambda f: p.GetAttribute(f"omni:sensor:Core:{f}").Get()
        # parent's world x the laser's OWN local ops: ComputeLocalToWorldTransform skips the ops
        # of a prim whose type it doesn't know (OmniLidar without the plugin), so build it here.
        parent = UsdGeom.Xformable(p.GetParent()).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        local = UsdGeom.Xformable(p).GetLocalTransformation(Usd.TimeCode.Default())
        pos = np.array((local * parent).ExtractTranslation())    # Gf: row vectors, child * parent
        sensor_pos.append(pos)
        print(f"  {p.GetName()}: states {n_states}, numberOfEmitters {core('numberOfEmitters')}, "
              f"scanType {core('scanType')}, rangeOffsetM {core('rangeOffsetM')}, "
              f"nearRangeM {core('nearRangeM')}, world position {np.round(pos, 4).tolist()}")
        print(f"    optics: rotationDirection {core('rotationDirection')}, focusDistM {core('focusDistM')}, "
              f"peakPowerW {core('peakPowerW')}, avgPowerW {core('avgPowerW')}, pulseTimeNs "
              f"{core('pulseTimeNs')}, rangeCount {core('rangeCount')}, rangeResolutionM "
              f"{core('rangeResolutionM')}, patternFiringRateHz {core('patternFiringRateHz')}, "
              f"tickRate {(lambda a: a.Get() if a else 'absent')(p.GetAttribute('omni:sensor:tickRate'))}")
        if n_states != exp["states"]:
            problems.append(f"{p.GetName()}: {n_states} emitter-state schemas, want {exp['states']}")
        if core("numberOfEmitters") != exp["emitters"]:
            problems.append(f"{p.GetName()}: numberOfEmitters {core('numberOfEmitters')}")
        oz = exp.get("optical_z", OPTICAL_CENTER_Z)   # None: a shipped asset, its own offset
        want = np.array(MOUNT) + (0, 0, oz if oz is not None else 0)
        if oz is not None and not np.allclose(pos, want, atol=1e-4):         # rule 8
            problems.append(f"{p.GetName()}: at {pos.tolist()}, want {want.tolist()}")
    for msg in problems:
        print("  PROBLEM:", msg)
    if problems and not args.force:
        raise SystemExit("profile check failed (see PROBLEM lines); --force captures anyway")

    # f. Lidar objects, kept alive for the whole run (as in Lesson 2)
    lidars = [Lidar(str(p.GetPath())) for p in kept]

    # --- 3. One render product + one annotator PER PRIM ------------------------------------------
    ANNOTATOR = "IsaacCreateRTXLidarScanBuffer"                              # [VERIFIED Nov 24]
    names = rep.AnnotatorRegistry.get_registered_annotators()
    if ANNOTATOR not in names:
        raise SystemExit(f"{ANNOTATOR} not registered: lidar annotators are "
                         f"{[n for n in names if 'Lidar' in n]}")
    BASE_OUTPUTS = dict(outputAzimuth=True, outputElevation=True, outputDistance=True,
                        outputIntensity=True, outputTimestamp=True, transformPoints=False)
    EXTRA_OUTPUTS = dict(outputEmitterId=True, outputObjectId=True)          # [UNVERIFIED names]
    annotators, outputs_used = [], None
    for p in kept:
        path = str(p.GetPath())
        aux = p.GetAttribute("omni:sensor:Core:auxOutputType")               # rule 14
        if not aux:               # not a schema attribute here: author it (token, like scanType)
            aux = p.CreateAttribute("omni:sensor:Core:auxOutputType", Sdf.ValueTypeNames.Token,
                                    custom=False)
        aux.Set("EXTRA")          # on THIS stage only: the asset stays as built
        print(f"  {p.GetName()}: auxOutputType {aux.Get() if aux else 'attribute absent'} "
              f"({aux.GetTypeName() if aux else '-'})")
        p.CreateAttribute("_replicator:rendervar:GenericModelOutput:channels",
                          Sdf.ValueTypeNames.StringArray, custom=True).Set(["BASIC"])
        rp = rep.create.render_product(path, resolution=(1, 1))             # size ignored
        ann = rep.AnnotatorRegistry.get_annotator(ANNOTATOR)
        try:
            ann.initialize(**BASE_OUTPUTS, **EXTRA_OUTPUTS)
            used = "base+extra"
        except Exception as e:                                               # unknown option names
            print(f"  {p.GetName()}: extra outputs refused ({e}); using the Lesson 2 set")
            ann = rep.AnnotatorRegistry.get_annotator(ANNOTATOR)
            ann.initialize(**BASE_OUTPUTS)
            used = "base"
        ann.attach([rp.path])
        annotators.append((p.GetName(), ann))
        outputs_used = used if outputs_used in (None, used) else "mixed"
    ids = [id(a) for _, a in annotators]
    print(f"annotators: {len(annotators)}, distinct objects: {len(set(ids))} (must be equal), "
          f"outputs {outputs_used}")
    if len(set(ids)) != len(ids):
        raise SystemExit("get_annotator returned the SAME object for several prims: they would "
                         "share one buffer. Find the per-instance call in rep.AnnotatorRegistry")

    # 3c. The streamer class (s_* experiments): created BEFORE play(), so pattern frame 0 is in
    #     s001 when the sensor starts (mid360_streamer.py rule 2 and start() note).
    streamer = None
    if exp.get("streamer"):
        sys.path.insert(0, HERE)
        from mid360_streamer import EmitterStateStreamer, load_pattern
        pat = load_pattern(os.path.join(HERE, "mid360_pattern_own.npz"))
        cfg = exp["streamer"]
        if not cfg.get("single"):         # laser k of the pattern -> the k-th kept prim
            pat = {f: a[cfg["lasers"]] for f, a in pat.items()}
        streamer = EmitterStateStreamer(stage, [str(p.GetPath()) for p in kept], pat,
                                        single_prim=bool(cfg.get("single")), clock=cfg["clock"])
        print(f"streamer: {streamer.n_frames} frames x {streamer.n_emit} emitters into s001 of "
              f"{[p.GetName() for p in kept]}, clock {cfg['clock']}")

    # --- 4. Play, warm up, look at ONE result ----------------------------------------------------
    if APP_HZ != 60:                      # fixed sim step = 1 / target frame rate  [UNVERIFIED in 6.1]
        import omni.timeline
        tl = omni.timeline.get_timeline_interface()
        tl.set_target_framerate(APP_HZ)
        tl.set_time_codes_per_second(APP_HZ)
        carb.settings.get_settings().set("/app/runLoops/main/rateLimitFrequency", int(APP_HZ))
        print(f"app rate requested: {APP_HZ} Hz (timeline target framerate + time codes)")
    app_utils.play()                                                         # [VERIFIED]
    n_play = 0                            # updates since play(): the sensor's own clock
    for _ in range(WARMUP):
        simulation_app.update()                                              # rule 2
        n_play += 1
    _t = SimulationManager.get_simulation_time()
    simulation_app.update()
    n_play += 1
    STEP = SimulationManager.get_simulation_time() - _t                     # measured, s
    print(f"measured sim step: {(SimulationManager.get_simulation_time() - _t) * 1000:.3f} ms "
          f"(requested {1000 / APP_HZ:.3f} ms)")                              # did the rate take?
    for name, ann in annotators:
        first = ann.get_data() or {}
        print(f"\nfirst get_data() of {name}:")                              # discovery record
        for k, v in first.items():
            print(f"  {k}: {type(v).__name__} shape {getattr(v, 'shape', None)} "
                  f"dtype {getattr(v, 'dtype', None)}")

    if streamer:
        streamer.start(updates_since_play=n_play, step=STEP)

    # --- 5. Capture --------------------------------------------------------------------------------
    KEYS = ("azimuth", "elevation", "distance", "intensity", "timestamp", "emitterId", "objectId")
    cols = {k: [] for k in KEYS + ("laser", "chunk", "sim_t")}
    prev_first_ts = [None] * len(annotators)
    odd_logged = [False] * len(annotators)
    n_chunks = [0] * len(annotators)
    # Streaming (c1_stream): keep all states' arrays in memory, rewrite s001 once per frame.
    FIELDS4 = ("azimuthDeg", "elevationDeg", "fireTimeNs", "channelId")
    stream_log = []                                   # (sim time, state written) per rewrite
    if exp.get("stream"):
        sp = kept[0]
        pre = "omni:sensor:Core:emitterState:"
        bank = [{f: sp.GetAttribute(f"{pre}s{k:03d}:{f}").Get() for f in FIELDS4}
                for k in range(1, exp["states"] + 1)]
        s001 = {f: sp.GetAttribute(f"{pre}s001:{f}") for f in FIELDS4}
        print(f"stream: {len(bank)} states in memory, rewriting s001 of {sp.GetName()} every {FRAME_S} s")
    last_j = None
    f0 = 0                                # sensor frame now playing s001's original state
    if "stream_lead" in exp:              # start from it, so the first write is the NEXT frame
        f0 = last_j = int(n_play * STEP / FRAME_S + 1e-6)
    t0 = SimulationManager.get_simulation_time()
    frames = chunk_no = 0
    while SimulationManager.get_simulation_time() - t0 < exp["seconds"]:
        frames += 1
        if frames > MAX_FRAMES:                                              # rule 3
            print(f"loop guard: stopped after {MAX_FRAMES} app frames")
            break
        if streamer:
            streamer.before_update()
        if exp.get("stream"):
            if "stream_lead" in exp:   # sensor clock: frame the NEXT update lands in, + lead ticks
                t_next = (n_play + 1 + exp["stream_lead"]) * STEP
                j = int(t_next / FRAME_S + 1e-6)       # +1e-6: 0.1/0.016667 must not round down
            else:                      # c1_stream: sim time since t0 (lost 1-2 ticks per frame)
                j = int((SimulationManager.get_simulation_time() - t0) / FRAME_S)
            if j != last_j:                           # a new 0.1 s frame: write the next state
                last_j = j
                idx = (j - f0) % len(bank)            # frame f0 played state 1 (index 0)
                for f in FIELDS4:
                    s001[f].Set(bank[idx][f])
                stream_log.append((SimulationManager.get_simulation_time() - t0, idx + 1))
        simulation_app.update()
        n_play += 1
        now = SimulationManager.get_simulation_time() - t0
        for k, (name, ann) in enumerate(annotators):
            data = ann.get_data()
            # np.size, not len(): at a scan boundary 6.1 can hand back a 0-d scalar (rule 15)
            if not data or np.size(data.get("distance")) <= 1 or np.size(data.get("timestamp")) <= 1:
                if data and np.ndim(data.get("distance")) == 0 and not odd_logged[k]:
                    odd_logged[k] = True                       # discovery: what IS it?
                    print(f"  {name}: get_data() returned a scalar distance "
                          f"{data.get('distance')!r}, timestamp {data.get('timestamp')!r}: skipped")
                continue                                       # nothing new this app frame
            ts = np.atleast_1d(np.asarray(data["timestamp"]))
            if prev_first_ts[k] is not None and ts[0] == prev_first_ts[k]:
                continue                                       # same buffer again (rule 4)
            prev_first_ts[k] = ts[0]
            n = len(ts)
            for key in KEYS:                                   # keys this annotator delivers
                if key in data:
                    cols[key].append(np.asarray(data[key]))
            cols["laser"].append(np.full(n, k, np.uint8))
            cols["chunk"].append(np.full(n, chunk_no, np.uint32))
            cols["sim_t"].append(np.full(n, now, np.float64))
            chunk_no += 1
            n_chunks[k] += 1
    sim_span = SimulationManager.get_simulation_time() - t0
    app_utils.stop()
    print(f"\ncaptured {chunk_no} chunks in {frames} app frames, {sim_span:.3f} s of sim time")
    for (name, _), c in zip(annotators, n_chunks):
        print(f"  {name}: {c} chunks{'   <- NO DATA (a finding, not a crash)' if c == 0 else ''}")

    # --- 6. Save (once, after the loop) ---------------------------------------------------------
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    meta = dict(exp=args.exp, asset_file=exp["file"], variant=str(exp["variant"]),
                lasers=np.array([p.GetName() for p in kept]), housing=exp["housing"],
                sensor_pos=np.array(sensor_pos), room=np.array(ROOM), mount=np.array(MOUNT),
                outputs_used=str(outputs_used), app_hz=APP_HZ, sim_span=sim_span,
                n_chunks=np.array(n_chunks), problems=np.array(problems, dtype=str),
                stream_log=np.array(streamer.log if streamer else stream_log).reshape(-1, 2))
    if chunk_no == 0:
        np.savez_compressed(OUT, **meta)
        raise SystemExit(f"no data at all: saved the metadata only to {OUT}")
    # A key some chunks lack can't be concatenated with the rest: keep only complete keys.
    arrays = {k: np.concatenate(v) for k, v in cols.items() if v and len(v) == chunk_no}
    dropped = [k for k, v in cols.items() if v and len(v) != chunk_no]
    if dropped:
        print(f"keys missing from some chunks, not saved: {dropped}")
    az, el = arrays["azimuth"].astype(np.float64), arrays["elevation"].astype(np.float64)
    if np.nanmax(np.abs(az)) <= 2 * np.pi + 1e-3:                            # rule 5: units
        az, el = np.degrees(az), np.degrees(el)
        print("angles came in RADIANS -> converted to degrees")
    arrays["azimuth"], arrays["elevation"] = az % 360.0, el
    ts = arrays["timestamp"].astype(np.float64)
    ts_span = ts.max() - ts.min()
    if ts_span > 0:
        scale = min((1e-9, "ns"), (1e-6, "us"), (1.0, "s"),
                    key=lambda s: abs(np.log(ts_span * s[0] / sim_span)))
    else:
        scale = (0.0, "none: all equal, per-point time OFF")
    arrays["time_s"] = (ts - ts.min()) * scale[0]                            # 0 at the first point
    meta["timestamp_unit"] = scale[1]
    dist = arrays["distance"].astype(np.float64)
    arrays["returned"] = np.isfinite(dist) & (dist > 0)                      # keep no-returns, flagged
    np.savez_compressed(OUT, **arrays, **meta)
    print(f"saved {OUT}: {len(dist)} points, timestamps in {scale[1]}")

    # --- 7. Quick verdict before copying back (the real checks: Part D on the laptop) ------------
    ok = arrays["returned"]
    t = arrays["time_s"]
    frame = np.floor(t / FRAME_S).astype(int)
    for k, name in enumerate(p.GetName() for p in kept):
        m = arrays["laser"] == k
        if not m.any():
            print(f"\n{name}: no points"); continue
        per_frame = np.bincount(frame[m])
        full = per_frame[1:-1] if len(per_frame) > 2 else per_frame          # first/last are partial
        # The annotator COMPACTS (drops no-returns and rejected hits) before we see the data, so
        # "returned" is ~100% by construction: the real yield is points / numberOfEmitters.
        print(f"\n{name}: {m.sum()} points, returned {ok[m].mean():.1%} of what was delivered")
        print(f"  points per {FRAME_S} s: median {np.median(full):.0f}, min {full.min()}, "
              f"max {full.max()} = {np.median(full) / exp['emitters']:.1%} of {exp['emitters']} "
              "emitters (closed room: expect 100%)")
        if "emitterId" in arrays and len(arrays["emitterId"]) == len(m):
            print(f"  distinct emitterIds: {np.unique(arrays['emitterId'][m]).size} of {exp['emitters']}")
        if (ok & m).any():
            print(f"  elevation {el[ok & m].min():.1f} .. {el[ok & m].max():.1f} deg "
                  "(expect about -7.9 .. 54.2)")
            print(f"  range 1st-99th percentile {np.percentile(dist[ok & m], [1, 99]).round(2)} m "
                  "(expect ~1.52 .. ~4.62)")
    if "objectId" in arrays and len(arrays["objectId"]) == len(ok):   # empty if aux too low
        ids, counts = np.unique(arrays["objectId"][ok], return_counts=True)
        print(f"\nobjects hit: {len(ids)} (6 slabs, +1 if the housing is hit): "
              f"{dict(zip(ids.tolist(), counts.tolist()))}")

    # The Kit log: c3's failure may show only there.
    log_file = carb.settings.get_settings().get("/log/file")                 # [UNVERIFIED key]
    print(f"\nKit log: {log_file}")
    if log_file and os.path.isfile(log_file):
        with open(log_file, errors="replace") as f:
            hits = [l.rstrip() for l in f if any(w in l.lower() for w in ("lidar", "emitter", "budget"))]
        print(f"  {len(hits)} lines mention lidar/emitter/budget; the last 20:")
        for l in hits[-20:]:
            print("   ", l[:200])
    print(f"\nnext: copy {OUT} to data/mid360/captures/ on the laptop; check_mid360.py (Part D)")

    # --- Part D, for orientation (check_mid360.py, laptop) ---------------------------------------
    # 1. Frames: cut by time_s into 0.1 s bins; points per frame and per laser.
    # 2. State order (C1): match each frame's (az, el) set to the 40 states of the npz pattern
    #    (nearest direction; with zero noise the distance should be ~0); the sequence must be
    #    1, 2, 3, ... 40, 1, 2 ...  C2: the 4 lasers in the same frame play the same state.
    # 3. Ranges: intersect each emitted direction from sensor_pos with the room box; the
    #    captured distance must agree to rangeAccuracyM. This also checks azimuth zero = +X.
    # 4. Housing A/B: c2 and c2_nohousing have identical point counts and directions.
    # 5. Coverage growth over 1 s and the 4 s repeat (Part A's 21% -> 83%).

except SystemExit as e:                  # rule 6: show WHY before close() ends the process
    print(f"\nSTOP: {e}", flush=True)
    raise
except BaseException:                    # rule 6: any other error, printed BEFORE close()
    import traceback
    traceback.print_exc()
    sys.stdout.flush(); sys.stderr.flush()
    raise
finally:
    simulation_app.close()
