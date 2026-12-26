# Mid-360 pattern from our OWN recording (laptop): a livox_ros_driver2 bag -> the emitter-state
# npz that build_mid360_asset.py reads. Replaces the third-party CSV: our data, publishable, with
# REAL per-point time (offset_time) and laser number (line) instead of assumed ones.
#
# Run (venv + ROS 2 Galactic + ws_livox sourced: rosbag2_py and the livox_ros_driver2 message
# type import into the venv's Python 3.8, which has numpy and matplotlib):
#   source /opt/ros/galactic/setup.bash && source ~/ws_livox/install/setup.bash
#   source .venv/bin/activate
#   python isaac_sim/sensor_simulation/mid360/bag_to_pattern.py \
#       data/mid360/livox_mid360_custommsg_30s_0.mcap [--skip 5] [--frames 40]
# Out: data/mid360/mid360_pattern_own.npz  (same keys and layout as mid360_twin.py's npz)
#      figures/pattern_own.png, figures/pattern_own_vs_csv_csv.png (the latter git-ignored)
#
# First bag (Dec 7, recorded on the Go2): data/mid360/livox_mid360_custommsg_30s_0.mcap, 119.8 MiB,
#   31.3 s, 314 CustomMsg on /livox/lidar (10.0 Hz); no /livox/imu in it (record it for Lesson 5).
#
# Recording:
#   - Driver: msg_MID360_launch.py with xfer_format = 1 (CustomMsg: offset_time, line, tag,
#     reflectivity), publish_freq 10.0, extrinsic all 0 in MID360_config.json (points stay in
#     the SENSOR frame; a non-zero extrinsic would rotate every direction), pattern_mode 0.
#   - Sensor still, in a small CLOSED room: every direction of the FOV, ceiling included, must
#     hit something between 0.1 and 40 m.
#   - ros2 bag record /livox/lidar /livox/imu   for ~30 s, after the prisms have spun up.
#
# Rules this script follows:
#   - A recording holds RETURNS, not firings: a beam with no echo gives x = y = z = 0, so its
#     direction is lost (13.5% in an ordinary room; a box close enough to catch every beam is
#     worse: at 0.2 m the Mid-360 loses 62%). The twin needs EVERY firing's direction.
#   - Gaps are filled from the laser's own track: a local cubic in firing index, fitted to the
#     returned firings on both sides (azimuth unwrapped, elevation), one laser at a time. Each
#     laser moves ~1.27 deg per firing (the CSV: 1.24), so a straight line between the gap's
#     ends is not enough beyond a few firings; a cubic follows the bands' curvature.
#   - A filled direction is trusted only if a HOLDOUT test says so: in runs where every beam
#     returned, gaps of known length are cut out on purpose and predicted with the SAME
#     function; a gap length is fillable when its 95th-percentile angular error is below the
#     sensor's own angular accuracy (0.15 deg, datasheet). Longer gaps stay "unreliable".
#   - Azimuth must be unwrapped along the track before fitting (np.unwrap): it crosses 360.
#   - ARRIVAL order inside a message is the true firing order: 96-point packets join end to start
#     with the same ~1.2 deg step as inside a packet, and line == index % 4 holds for every point.
#     Do NOT sort by offset_time: the per-packet timestamps jitter by about +-250 us (packets
#     stamped as starting inside the previous packet), and sorting interleaves packets (median
#     step 12 deg instead of 1.2).
#   - Times: inside a packet points are 4,947 ns apart (driver/device value); across the frame
#     the average is 1e9 / 200,000 = 5,000 ns. Use a straight-line fit of offset_time against the
#     point index per message: it keeps the true average rate and removes the packet jitter.
#   - Frames are RE-CUT as 20,000 consecutive firings (0.1 s at 200,000/s), not taken from the
#     messages: the driver cuts messages by host time (19,200..20,736 points each), while the
#     firing stream is continuous across message boundaries (same-laser step 1.22 deg across a
#     boundary, 1.18 inside; every message starts on line 0). Trimming every state to the
#     shortest message dropped 3% of the firings (194,000 points/s instead of 200,000).
#   - Directions in the sensor frame: azimuth = atan2(y, x) % 360 (load_csv's 0..360
#     convention), elevation = atan2(z, hypot(x, y)), degrees.
#
# Strategy: measure everything mid360_twin.py ASSUMED from the CSV (points per frame, 4 lasers
# firing together, 5 us / 20 us spacing, laser = row % 4) and print measured vs assumed; then
# compare the two patterns (coverage, elevation range, rosette). Agreement validates both.

import argparse
import os
import sys
import time

import numpy as np
import matplotlib
matplotlib.use("Agg")                                     # files only, no window
import matplotlib.pyplot as plt                           # noqa: E402

import rosbag2_py                                         # noqa: E402  (ROS 2 sourced)
from rclpy.serialization import deserialize_message       # noqa: E402
from rosidl_runtime_py.utilities import get_message       # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(HERE, "..", "lidar_theory"))
from scan_patterns import coverage, load_csv              # noqa: E402

OUT = os.path.join(REPO, "data", "mid360", "mid360_pattern_own.npz")
CSV = os.path.join(REPO, "third_party", "livox_scan_mode", "mid360.csv")
FIG_DIR = os.path.join(HERE, "figures")
LASERS = 4
EXPECTED_PER_FRAME = 20_000                               # 200,000 points/s at 10 Hz (datasheet)
EL_MIN, EL_MAX = -7.3, 52.3                               # coverage grid, as in mid360_twin.py
MSG_TYPE = "livox_ros_driver2/msg/CustomMsg"
ACCURACY_DEG = 0.15                                       # Mid-360 angular accuracy (datasheet): fill threshold
FIT_W_MIN = 6                                             # returned firings used on EACH side of a gap (at least)
HOLDOUT_LENGTHS = (1, 2, 3, 5, 8, 12, 20, 30, 50)         # gap lengths tested, firings
HOLDOUT_SAMPLES = 2000                                    # holdout gaps per length


# --- 1. Read the bag ---------------------------------------------------------------------------
def read_raw(bag, topic):
    """Every CustomMsg on topic -> (timebase, point_num, points (n, 7)) per message. Parsing the
    messages point by point takes ~140 s, so the result is cached next to the bag (data/,
    git-ignored) and reused while the bag file is unchanged."""
    cache = bag + ".parsed.npz"
    if os.path.exists(cache) and os.path.getmtime(cache) > os.path.getmtime(bag):
        z = np.load(cache)
        parts = np.split(z["points"], np.cumsum(z["counts"])[:-1])
        print(f"read {len(parts)} messages from the cache {os.path.relpath(cache, REPO)}")
        return list(zip(z["timebase"].tolist(), z["point_num"].tolist(), parts))
    storage = "mcap" if bag.endswith(".mcap") else "sqlite3"
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if types.get(topic) != MSG_TYPE:
        raise SystemExit(f"{topic} is {types.get(topic)!r}, need {MSG_TYPE} "
                         f"(PointCloud2 means the driver ran with xfer_format 0). Topics: {types}")
    Msg = get_message(MSG_TYPE)
    raw = []
    t0 = time.time()
    while reader.has_next():
        name, data, _ = reader.read_next()
        if name != topic:
            continue
        m = deserialize_message(data, Msg)
        # One pass over the points: offset_time (ns, < 2^32, exact in float64), x, y, z (m),
        # reflectivity, tag, line.
        a = np.array([(p.offset_time, p.x, p.y, p.z, p.reflectivity, p.tag, p.line)
                      for p in m.points], dtype=np.float64).reshape(-1, 7)
        raw.append((int(m.timebase), int(m.point_num), a))
    print(f"read {len(raw)} messages from {bag} in {time.time() - t0:.0f} s")
    np.savez(cache, timebase=np.array([r[0] for r in raw], np.int64),
             point_num=np.array([r[1] for r in raw]), counts=np.array([len(r[2]) for r in raw]),
             points=np.concatenate([r[2] for r in raw]))
    return raw


def read_frames(bag, topic):
    """Messages -> list of dicts with numpy arrays (one dict = one frame)."""
    frames = []
    for timebase, point_num, a in read_raw(bag, topic):
        # Keep ARRIVAL order (= firing order, see the rules above); count the backward time steps
        # and replace the jittery stamps by a straight-line fit against the point index.
        backsteps = int(np.sum(np.diff(a[:, 0]) < 0))
        idx = np.arange(len(a))
        slope, icpt = np.polyfit(idx, a[:, 0], 1)
        t_fit = np.round(icpt + slope * idx).astype(np.int64)
        frames.append({"timebase": timebase, "point_num": point_num, "backsteps": backsteps,
                       "t_fit": t_fit, "slope": slope, "jitter": a[:, 0] - t_fit,
                       "offset": a[:, 0].astype(np.int64), "xyz": a[:, 1:4],
                       "refl": a[:, 4].astype(np.uint8), "tag": a[:, 5].astype(np.uint8),
                       "line": a[:, 6].astype(np.uint8)})
    return frames


def summary(x):
    x = np.asarray(x)
    return f"min {x.min():g}  median {np.median(x):g}  max {x.max():g}"


# --- 2. Per-frame checks: measured vs assumed ----------------------------------------------------
def check_frames(frames):
    tb = np.array([f["timebase"] for f in frames], dtype=np.int64)
    period_ms = np.diff(tb) / 1e6
    n = np.array([len(f["offset"]) for f in frames])
    pn = np.array([f["point_num"] for f in frames])
    zero = np.array([np.mean(np.all(f["xyz"] == 0, axis=1)) for f in frames])
    span_ms = np.array([(f["offset"].max() - f["offset"].min()) / 1e6 for f in frames])
    total_s = (tb[-1] - tb[0]) / 1e9

    print("\n2. Frames: measured vs assumed (CSV-based mid360_twin.py)")
    print(f"   messages {len(frames)} over {total_s:.2f} s; period between timebases (ms): {summary(period_ms)}  (assumed 100)")
    print(f"   points per message: {summary(n)}  (point_num field: {summary(pn)}; assumed 20,000)")
    print(f"   points per second: {n.sum() / (total_s + period_ms.mean() / 1e3):,.0f}  (datasheet 200,000)")
    print(f"   no-return points (x = y = z = 0): {summary(100 * zero)} %")
    back = np.array([f["backsteps"] for f in frames])
    print(f"   offset_time span per message (ms): {summary(span_ms)}")
    slope = np.array([f["slope"] for f in frames])
    jit = np.concatenate([np.abs(f["jitter"]) for f in frames]) / 1e3
    print(f"   backward time steps per message (arrival order): {summary(back)}")
    print(f"   fitted time per point (ns): {summary(np.round(slope, 1))}; |stamp - fit| (us): median "
          f"{np.median(jit):.0f}, 99% {np.percentile(jit, 99):.0f}, max {jit.max():.0f}")

    # Lines
    allline = np.concatenate([f["line"] for f in frames])
    vals, cnt = np.unique(allline, return_counts=True)
    print("   points per line: " + ", ".join(f"line {v}: {c / cnt.sum():.1%}" for v, c in zip(vals, cnt))
          + "  (assumed 25% each)")
    idx_mod = np.mean(np.concatenate([f["line"] == (np.arange(len(f["line"])) % LASERS) for f in frames]))
    print(f"   line == point index % 4 for {idx_mod:.2%} of points  (mid360_twin.py assumed 100%)")

    # Groups (Part A Q4): consecutive points in groups of 4 with identical offset_time?
    steps = np.concatenate([np.diff(f["offset"]) for f in frames])
    v, c = np.unique(steps, return_counts=True)
    order = np.argsort(-c)[:8]
    print("   offset_time step between consecutive points (ns): "
          + ", ".join(f"{v[k]:d} ({c[k] / c.sum():.1%})" for k in order))
    f = frames[len(frames) // 2]
    g = len(f["offset"]) // LASERS * LASERS
    grp_t = f["offset"][:g].reshape(-1, LASERS)
    grp_l = f["line"][:g].reshape(-1, LASERS)
    same_t = np.mean(np.all(grp_t == grp_t[:, :1], axis=1))
    all_lines = np.mean(np.all(np.sort(grp_l, axis=1) == np.arange(LASERS), axis=1))
    gap = np.diff(grp_t[:, 0])
    print(f"   groups of 4 (middle message): same offset_time in {same_t:.1%}, one point per line in "
          f"{all_lines:.1%}; step between groups (ns): {summary(gap)}  (assumed 0 within, 20,000 between)")

    tags, tc = np.unique(np.concatenate([fr["tag"] for fr in frames]), return_counts=True)
    print("   tag values: " + ", ".join(f"{t:#04x} ({k / tc.sum():.1%})" for t, k in zip(tags, tc)))
    print("   first 8 points of the middle message (offset ns, line, x, y, z):")
    for k in range(8):
        print(f"     {f['offset'][k]:9d}  {f['line'][k]}  {f['xyz'][k, 0]:7.3f} {f['xyz'][k, 1]:7.3f} {f['xyz'][k, 2]:7.3f}")
    return tb


# --- 3. Directions: returned firings measured, missing ones filled from the laser's track -------
def unit(az_deg, el_deg):
    a, e = np.radians(az_deg), np.radians(el_deg)
    return np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], axis=-1)


def angle_deg(u, v):
    return np.degrees(np.arccos(np.clip(np.sum(u * v, axis=-1), -1.0, 1.0)))


def fit_width(gap_len):
    """Returned firings used on each side: more for longer gaps (the curve must span the gap)."""
    return max(FIT_W_MIN, (gap_len + 1) // 2)


def predict_gaps(P_fit, A_fit, E_fit, P_gap):
    """Local cubic in firing index, one per row: (g, m) fitting firings -> (az, el) at (g, L) gap
    positions. THE one function used both to fill real gaps and in the holdout test. Batched:
    all gaps of one length are solved together (normal equations, positions centred and
    scaled per row so the 4x4 systems stay well conditioned)."""
    c = P_fit.mean(axis=1, keepdims=True)
    s_ = np.maximum(np.abs(P_fit - c).max(axis=1, keepdims=True), 1.0)
    X = (P_fit - c) / s_
    V = np.stack([X ** 3, X ** 2, X, np.ones_like(X)], axis=-1)                  # (g, m, 4)
    VtV = np.einsum("gmi,gmj->gij", V, V)
    G = (P_gap - c) / s_
    Vg = np.stack([G ** 3, G ** 2, G, np.ones_like(G)], axis=-1)                 # (g, L, 4)
    out = []
    for Y in (A_fit, E_fit):
        coef = np.linalg.solve(VtV, np.einsum("gmi,gm->gi", V, Y)[..., None])[..., 0]
        out.append(np.einsum("gli,gi->gl", Vg, coef))
    return out[0], out[1]


def holdout(tracks, rng):
    """Cut gaps of known length out of fully-returned runs, predict them, measure the error.
    tracks: per laser (pos, az_unwrapped, el) of RETURNED firings. Returns {L: errors (deg)}."""
    errors = {}
    for L in HOLDOUT_LENGTHS:
        w = fit_width(L)
        need = L + 2 * w
        cand = []                                          # (laser, first index of the window)
        for k, (pos, _, _) in enumerate(tracks):
            breaks = np.flatnonzero(np.diff(pos) != 1) + 1         # runs of consecutive returns
            for a_, b_ in zip(np.concatenate([[0], breaks]), np.concatenate([breaks, [len(pos)]])):
                if b_ - a_ >= need:
                    cand.extend((k, s_) for s_ in range(a_, b_ - need + 1, max(1, need // 2)))
        if not cand:
            continue
        pick = rng.choice(len(cand), size=min(HOLDOUT_SAMPLES, len(cand)), replace=False)
        err = []
        fit_off = np.r_[0:w, w + L:need]
        gap_off = np.arange(w, w + L)
        for k in range(LASERS):
            starts = np.array([cand[c_][1] for c_ in pick if cand[c_][0] == k], dtype=np.int64)
            if not len(starts):
                continue
            pos, az_u, el = tracks[k]
            F, Gi = starts[:, None] + fit_off, starts[:, None] + gap_off
            pa, pe = predict_gaps(pos[F].astype(float), az_u[F], el[F], pos[Gi].astype(float))
            err.append(angle_deg(unit(pa, pe), unit(az_u[Gi], el[Gi])).ravel())
        errors[L] = np.concatenate(err)
    return errors


def directions(frames, tb):
    """Per point: azimuth, elevation (deg), absolute time (ns), line, returned, reliable."""
    t = np.concatenate([tb[k] - tb[0] + f["t_fit"] for k, f in enumerate(frames)])
    xyz = np.concatenate([f["xyz"] for f in frames])
    line = np.concatenate([f["line"] for f in frames])
    r = np.linalg.norm(xyz, axis=1)
    ok = r > 0
    az = np.full(len(r), np.nan)
    el = np.full(len(r), np.nan)
    az[ok] = np.degrees(np.arctan2(xyz[ok, 1], xyz[ok, 0]))
    el[ok] = np.degrees(np.arcsin(xyz[ok, 2] / r[ok]))

    # Per laser, in firing order: positions and directions of the RETURNED firings.
    sels, tracks = [], []
    for k in range(LASERS):
        sel = np.flatnonzero(line == k)
        pos = np.flatnonzero(ok[sel])                      # firing index along this laser's track
        az_u = np.degrees(np.unwrap(np.radians(az[sel][pos])))
        sels.append(sel)
        tracks.append((pos, az_u, el[sel][pos]))

    # Holdout: how well does predict_gap recover gaps of each length?
    print("\n3. Directions")
    errors = holdout(tracks, np.random.default_rng(0))
    print(f"   holdout test (gaps cut out of fully-returned runs, predicted by the same cubic):")
    for L, e in errors.items():
        good = np.percentile(e, 95) < ACCURACY_DEG
        print(f"     gap {L:3d} firings (~{1.27 * L:5.1f} deg of track): error median {np.median(e):.4f}, "
              f"95% {np.percentile(e, 95):.4f}, max {e.max():.4f} deg  ({len(e):,} samples) "
              f"{'OK' if good else 'too large'}")
    # Fillable = the longest tested length such that it AND every shorter one pass.
    passed = [L for L in errors if all(np.percentile(errors[m], 95) < ACCURACY_DEG for m in errors if m <= L)]
    max_fill = max(passed) if passed else 0
    print(f"   -> gaps up to {max_fill} firings are filled (95% error < {ACCURACY_DEG} deg); "
          "longer ones are filled best-effort and flagged unreliable")

    # Fill every gap; mark the ones longer than max_fill (or at a track end) unreliable.
    reliable = ok.copy()
    hist = {}
    for k in range(LASERS):
        sel = sels[k]
        pos, az_u, el_k = tracks[k]
        n = len(sel)
        missing = np.setdiff1d(np.arange(n), pos)
        if not len(missing):
            continue
        is_gap = np.zeros(n, bool)
        is_gap[missing] = True
        edges = np.flatnonzero(np.diff(np.concatenate([[0], is_gap.astype(int), [0]])))
        ga, gb = edges[::2], edges[1::2]                   # gap = firings ga .. gb - 1 of this laser
        out_a = np.empty(n)
        out_e = np.empty(n)
        out_a[pos], out_e[pos] = az_u, el_k
        lens = gb - ga
        for L in np.unique(lens):                          # all gaps of one length in one solve
            idx = np.flatnonzero(lens == L)
            hist[int(L)] = hist.get(int(L), 0) + len(idx)
            w = fit_width(int(L))
            lo = np.searchsorted(pos, ga[idx])             # first returned firing after each gap
            full = (lo - w >= 0) & (lo + w <= len(pos))    # w returned firings on both sides
            gap_pos = ga[idx][:, None] + np.arange(L)
            if full.any():
                F = lo[full][:, None] + np.r_[-w:0, 0:w]
                pa, pe = predict_gaps(pos[F].astype(float), az_u[F], el_k[F], gap_pos[full].astype(float))
                out_a[gap_pos[full]], out_e[gap_pos[full]] = pa, pe
                if L <= max_fill:
                    reliable[sel[gap_pos[full].ravel()]] = True
            if (~full).any():                              # track ends: nearest returned firing, unreliable
                near = np.clip(lo[~full], 0, len(pos) - 1)
                out_a[gap_pos[~full]] = az_u[near][:, None]
                out_e[gap_pos[~full]] = el_k[near][:, None]
        az[sel] = out_a
        el[sel] = out_e
    az = az % 360.0

    lengths = np.array(sorted(hist))
    counts = np.array([hist[L] for L in lengths])
    firings = lengths * counts
    print(f"   {np.sum(~ok):,} of {len(ok):,} firings had no return ({np.mean(~ok):.2%}); "
          f"{np.mean(~reliable):.2%} of all firings stay unreliable (gaps > {max_fill} firings)")
    for lo_, hi_ in ((1, 3), (4, 12), (13, 50), (51, 10**9)):
        m = (lengths >= lo_) & (lengths <= hi_)
        print(f"     gaps of {lo_}..{hi_ if hi_ < 10**9 else 'more'} firings: {counts[m].sum():,} gaps, "
              f"{firings[m].sum() / len(ok):.2%} of all firings")
    print(f"   elevation of reliable firings {el[reliable].min():.2f}..{el[reliable].max():.2f} deg "
          "(datasheet -7..52; CSV -7.2..52.2)")
    # A tilted sensor frame (non-zero extrinsic in the driver config) shows as an FOV edge that
    # rises and falls once per turn of azimuth; compare with the CSV's 180-degree-periodic edge.
    bins = (az // 30).astype(int)
    lo = [np.percentile(el[ok & (bins == b)], 0.1) for b in range(12)]
    hi = [np.percentile(el[ok & (bins == b)], 99.9) for b in range(12)]
    print("   FOV edges per 30 deg of azimuth (0.1 / 99.9 percentile of returns, deg):")
    print("     bottom " + " ".join(f"{v:6.1f}" for v in lo))
    print("     top    " + " ".join(f"{v:6.1f}" for v in hi))
    # Where the no-returns point: open space, glass, the robot's own body, or everywhere.
    eb = np.clip(((el + 10) // 10).astype(int), 0, 6)
    print("   no-return fraction per elevation band: " + ", ".join(
        f"{-10 + 10 * b}..{10 * b} deg {np.mean(~ok[eb == b]):.0%}" for b in range(7) if np.any(eb == b)))
    print("   no-return fraction per 30 deg of azimuth: " + " ".join(f"{np.mean(~ok[bins == b]):.0%}" for b in range(12)))
    r_ok = r[ok]
    print(f"   range of returns: 1% {np.percentile(r_ok, 1):.2f} m, median {np.median(r_ok):.2f} m, 99% {np.percentile(r_ok, 99):.2f} m")
    return az, el, t, line, ok, reliable, max_fill


# --- 4. Select frames, lay out the emitter states ------------------------------------------------
def emitter_states(frames, tb, az, el, line, reliable, skip_s, n_frames):
    """States = consecutive blocks of EXPECTED_PER_FRAME firings from the continuous stream."""
    starts = np.cumsum([0] + [len(f["offset"]) for f in frames])
    total = starts[-1]
    # Mean time per firing from the whole bag: first timebase to last, over the firings between.
    dt_ns = (tb[-1] - tb[0]) / starts[-2]
    first = int(starts[np.searchsorted((tb - tb[0]) / 1e9, skip_s)])
    first += (-first) % LASERS                             # start on line 0
    n_blocks = (total - first) // EXPECTED_PER_FRAME
    if n_blocks < n_frames:
        raise SystemExit(f"only {n_blocks} blocks of {EXPECTED_PER_FRAME} firings after --skip {skip_s}; need {n_frames}")
    # The N consecutive blocks with the fewest unreliable firings.
    blk = first + np.arange(n_blocks) * EXPECTED_PER_FRAME
    bad = np.array([np.mean(~reliable[b:b + EXPECTED_PER_FRAME]) for b in blk])
    window = np.convolve(bad, np.ones(n_frames) / n_frames, mode="valid")
    best = int(np.argmin(window))
    use = blk[best:best + n_frames]
    unreliable = float(window[best])
    per_state = EXPECTED_PER_FRAME // LASERS
    A = np.zeros((LASERS, n_frames, per_state), np.float32)
    E = np.zeros_like(A)
    T = np.zeros((LASERS, n_frames, per_state), np.uint32)
    for j, b in enumerate(use):
        s_ = slice(b, b + EXPECTED_PER_FRAME)
        idx = np.arange(EXPECTED_PER_FRAME)
        for k in range(LASERS):
            m = line[s_] == k
            if m.sum() != per_state:
                raise SystemExit(f"block at firing {b}: line {k} has {m.sum()} firings, expected {per_state}")
            A[k, j], E[k, j] = az[s_][m], el[s_][m]
            T[k, j] = np.round(idx[m] * dt_ns)
    C = np.broadcast_to(np.arange(1, per_state + 1, dtype=np.uint32), A.shape).copy()
    t0 = (use[0] - first) / EXPECTED_PER_FRAME * 0.1 + skip_s
    print(f"\n4. Emitter states: {n_frames} blocks of {EXPECTED_PER_FRAME:,} consecutive firings "
          f"(~{t0:.1f}..{t0 + n_frames * 0.1:.1f} s; the window with the fewest unreliable firings: {unreliable:.2%})")
    print(f"   {per_state} emitters per laser per state, none dropped; mean time per firing {dt_ns:.1f} ns "
          f"-> fireTimeNs {T.min()}..{T.max()} ns (lines 0..3 one after the other)")
    print(f"   size per laser prim at 16 B/emitter: {n_frames * per_state * 16 / 2**20:.2f} MiB")
    return A, E, T, C, list(map(int, use)), 0, unreliable


# --- 5. Compare with the CSV pattern ------------------------------------------------------------
def compare(az, el, t, reliable, have_csv):
    secs = (0.1, 1.0, 4.0, 10.0, 30.0)
    t_s = (t - t.min()) / 1e9
    rows = [("own bag", az[reliable], el[reliable], t_s[reliable])]   # unreliable firings left out
    if have_csv:
        ca, ce, ct = load_csv(CSV, 1e9)
        rows.append(("CSV", ca, ce, ct))
    print("\n5. Coverage of the FOV (own bag: measured and reliably filled firings), own bag vs CSV")
    print("   " + "source".ljust(9) + "".join(f"{c:>5} deg @ {s:>4} s" for c in (0.5, 0.2) for s in secs))
    curves = {}
    for name, a, e, ts in rows:
        vals = []
        for cell in (0.5, 0.2):
            for s in secs:
                k = ts < s
                vals.append(coverage(a[k], e[k], EL_MIN, EL_MAX, cell) if ts.max() >= s * 0.99 else np.nan)
        print("   " + name.ljust(9) + "".join(f"{v:>16.1%}" if np.isfinite(v) else f"{'-':>16}" for v in vals))
        grid = np.geomspace(0.05, min(30.0, ts.max()), 25)
        curves[name] = (grid, [coverage(a[ts < g], e[ts < g], EL_MIN, EL_MAX, 0.5) for g in grid])
    return rows, curves


def figure(rows, curves, out):
    fig, ax = plt.subplots(1, len(rows) + 1, figsize=(5 * (len(rows) + 1), 4))
    for i, (name, a, e, ts) in enumerate(rows):
        k = ts < 0.1
        ax[i].scatter(a[k], e[k], s=0.2, c=ts[k], cmap="viridis")
        ax[i].set(title=f"{name}: first 0.1 s ({k.sum():,} firings)", xlabel="azimuth (deg)",
                  ylabel="elevation (deg)", xlim=(0, 360), ylim=(-10, 55))
    for name, (g, cov) in curves.items():
        ax[-1].semilogx(g, cov, label=name)
    ax[-1].set(title="coverage of 0.5 deg cells", xlabel="time (s)", ylabel="fraction hit", ylim=(0, 1))
    ax[-1].grid(True, which="both", alpha=0.3)
    ax[-1].legend()
    fig.tight_layout()
    os.makedirs(os.path.dirname(out), exist_ok=True)
    fig.savefig(out, dpi=120)
    print(f"   figure {os.path.relpath(out, REPO)}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag", help="an .mcap file or a sqlite3 bag folder")
    ap.add_argument("--topic", default="/livox/lidar")
    ap.add_argument("--skip", type=float, default=5.0, help="seconds after the first message")
    ap.add_argument("--frames", type=int, default=40, help="states per laser prim (<= 65 fit the budget)")
    args = ap.parse_args()

    frames = read_frames(args.bag, args.topic)
    tb = check_frames(frames)
    az, el, t, line, ok, reliable, max_fill = directions(frames, tb)
    A, E, T, C, use, dropped, unreliable = emitter_states(frames, tb, az, el, line, reliable,
                                                          args.skip, args.frames)

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    np.savez(OUT, azimuthDeg=A, elevationDeg=E, fireTimeNs=T, channelId=C,
             source=os.path.basename(args.bag), skip_s=args.skip, frames=np.array(use),
             no_return_fraction=np.mean(~ok), unreliable_fraction=unreliable, max_fill=max_fill,
             accuracy_deg=ACCURACY_DEG, dropped=dropped)
    print(f"   wrote {os.path.relpath(OUT, REPO)} {A.shape}")

    have_csv = os.path.exists(CSV)
    rows, curves = compare(az, el, t, reliable, have_csv)
    figure(rows[:1], {k: v for k, v in curves.items() if k == "own bag"},
           os.path.join(FIG_DIR, "pattern_own.png"))
    if have_csv:                                       # derived from third-party data: "_csv" = ignored
        figure(rows, curves, os.path.join(FIG_DIR, "pattern_own_vs_csv_csv.png"))


if __name__ == "__main__":
    main()
