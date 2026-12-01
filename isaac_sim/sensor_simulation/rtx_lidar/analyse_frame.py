# RTX lidar bench (laptop): check one captured RTX lidar frame against expectations
# written BEFORE capturing.
#
# Input: the .npz written by rtx_lidar_probe.py on the VM, with one entry per returned point:
#   azimuth (deg), elevation (deg), range (m), time (s since the frame's first point)
# and the stand pose the capture used: sensor_pos (x, y, z) and sensor_yaw (deg).
#
# Checks:
# Capture at least 3 revolutions (0.3 s at 10 Hz) so check 3 can see coverage stop growing.
#
#   1. elevations: the channels show up as N separate spikes, N = channel count of the profile
#   2. points per frame = channels x columns (minus beams with no return)
#   3. coverage vs integration time: flat after one revolution (repetitive pattern, see lidar_theory/scan_patterns.py)
#   4. per-point time spans about one revolution and increases with azimuth
#   5. ranges against the surveyed barn: beams hitting the long walls should match the ray-cast
#      true range z* from lidar_theory's toy (same geometry) -> range-error histogram -> sigma
#
# Run (laptop, repo venv):
#   cd isaac_sim/sensor_simulation/rtx_lidar && python analyse_frame.py os1_frame.npz
#   python analyse_frame.py --selftest      (makes a fake OS1-like frame first: checks the checks)
import argparse
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "lidar_theory"))
import lidar_raycast_toy as toy                    # noqa: E402  surveyed-barn ray caster
from scan_patterns import coverage                 # noqa: E402


def channels_from_elevations(el, tol=0.05):
    """Group elevations into channels: sorted unique values more than tol deg apart."""
    u = np.unique(np.round(el, 3))
    groups = [[u[0]]]
    for v in u[1:]:
        if v - groups[-1][-1] > tol:
            groups.append([v])
        else:
            groups[-1].append(v)
    return np.array([np.mean(g) for g in groups])


def check(npz_path, expected_channels=None, rev_s=0.1):
    d = np.load(npz_path)
    az, el, rng_m, t = d["azimuth"] % 360.0, d["elevation"], d["range"], d["time"]
    pos = d["sensor_pos"] if "sensor_pos" in d else np.array([3.0, 0.31, 0.40])
    yaw = float(d["sensor_yaw"]) if "sensor_yaw" in d else 0.0
    print(f"{npz_path}: {len(az)} points; stand at {np.round(pos, 3).tolist()}, yaw {yaw} deg")
    ok = True

    # 1. channels
    ch = channels_from_elevations(el)
    print(f"\n1. channels found: {len(ch)}  elevation {ch.min():.2f} .. {ch.max():.2f} deg; "
          f"spacing {np.median(np.diff(ch)):.3f} deg (median)")
    if expected_channels is not None and len(ch) != expected_channels:
        print(f"   MISMATCH: profile says {expected_channels}")
        ok = False

    # revolutions in the capture (needed by checks 2-4): how far the head turned
    order = np.argsort(t)
    az_unw = np.degrees(np.unwrap(np.radians(az[order])))
    turned = az_unw[-1] - az_unw[0]
    n_rev = max(abs(turned) / 360.0, 1e-9)
    span = t.max() - t.min()

    # 2. points per revolution. Columns are counted PER CHANNEL (points of one channel per
    #    revolution), not as distinct azimuths: the OS1's channels sit at staggered azimuth
    #    offsets (+-1.4, +-4.2 deg) and the profile adds azimuth noise (0.01 deg), so distinct
    #    azimuths are many times the column count (9115 on Nov 24 for 1024 columns).
    ch_of = np.abs(el[:, None] - ch[None, :]).argmin(axis=1)
    per_ch = np.bincount(ch_of, minlength=len(ch)) / n_rev
    cols = int(round(np.percentile(per_ch, 99)))     # the channels that hit something every column
    per_rev = len(az) / n_rev
    print(f"2. columns (points per channel per revolution, 99th percentile over channels): {cols}; "
          f"channels x columns = {len(ch) * cols} per revolution; returned {per_rev:.0f} per revolution "
          f"({per_rev / (len(ch) * cols):.1%}; the rest: no return)")

    # 3. coverage vs integration time: needs SEVERAL revolutions in the capture to show
    #    "flat after one revolution" (capture 3 revolutions = 0.3 s)
    print(f"3. coverage of 0.5 deg cells (own FOV {ch.min():.1f}..{ch.max():.1f}):")
    cov = []
    for k_rev in (0.25, 0.5, 1, 2, 3):
        if k_rev * rev_s > span * 1.02:
            break
        k = t <= t.min() + k_rev * rev_s
        cov.append(coverage(az[k], el[k], ch.min(), ch.max() + 0.5, 0.5))
        print(f"   {k_rev:4} revolution(s): {cov[-1]:.1%}")
    # "Flat" allows a small rise: the profile's angle noise (0.01 deg) moves a few points across
    # 0.5 deg cell edges each revolution, so even a repetitive pattern gains ~1 percentage point
    # over the next revolutions. The Mid-360 (scan_patterns.py) gains tens of points over the same time.
    if len(cov) >= 4:
        flat = cov[-1] - cov[2] < 0.02
        print(f"   after the first revolution: {'flat (repetitive, as expected)' if flat else 'STILL GROWING: not a repetitive pattern?'}")
        ok = ok and flat
    else:
        print("   only one revolution captured: can't test 'flat' (capture 0.3 s)")

    # 4. time
    print(f"4. time span {span * 1000:.1f} ms, azimuth turned {turned:+.0f} deg = {n_rev:.2f} revolutions "
          f"({'increasing' if turned > 0 else 'decreasing'}) -> {span / n_rev * 1000:.1f} ms per "
          f"revolution (expected ~{rev_s * 1000:.0f})")
    if not (0.8 * rev_s < span / n_rev < 1.2 * rev_s):
        print("   UNEXPECTED time span")
        ok = False

    # 5. ranges vs the surveyed geometry (no birds: the bench scene has none)
    a, e = np.radians(az + yaw), np.radians(el)
    d_world = np.column_stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    z_star = toy.cast(np.tile(pos, (len(az), 1)), d_world, birds=np.empty((0, 3)))
    hit_pt = pos + d_world * z_star[:, None]
    on_wall = np.isfinite(z_star) & ((np.abs(hit_pt[:, 1] - toy.Y_MIN) < 0.01) |
                                     (np.abs(hit_pt[:, 1] - toy.Y_MAX) < 0.01)) & (hit_pt[:, 2] > 0.3) \
        & (hit_pt[:, 2] < 2.0) & (hit_pt[:, 0] > 0) & (hit_pt[:, 0] < 40)
    err = rng_m[on_wall] - z_star[on_wall]
    inl = np.abs(err) < 0.5                         # equipment in front of a wall = not a wall hit
    print(f"5. long-wall beams (0.3-2 m high, x 0-40 m): {on_wall.sum()}; within 0.5 m of z*: "
          f"{inl.mean():.1%}; error mean {err[inl].mean() * 100:+.1f} cm, std (sigma) "
          f"{err[inl].std() * 100:.1f} cm")
    print("   note: the toy barn has no feeders, drinkers or heaters; returns from those (or from the"
          " scan layer's spheres) show up as large negative errors")

    fig, ax = plt.subplots(1, 3, figsize=(16, 4.5))
    ax[0].hist(el, bins=400)
    ax[0].set(title=f"1. elevations: {len(ch)} channels", xlabel="elevation (deg)")
    ax[1].scatter(az, el, s=0.2, c=t, cmap="viridis")
    ax[1].set(title="3/4. pattern (colour = time)", xlabel="azimuth (deg)", ylabel="elevation (deg)")
    ax[2].hist(err[np.abs(err) < 1.0] * 100, bins=100)
    ax[2].set(title="5. long-wall range error (cm)", xlabel="measured - ray-cast z* (cm)", yscale="log")
    fig.tight_layout()
    out = os.path.splitext(npz_path)[0] + "_checks.png"
    fig.savefig(out, dpi=100)
    print(f"\nwrote {out}; {'all checks passed' if ok else 'SOME CHECKS FAILED'}")
    return ok


def selftest(path):
    """A fake OS1-like frame made with the toy barn: 128 ch, +-22.5 deg, 1024 columns, 10 Hz,
    sigma 2 cm, 3 revolutions. If the checks don't report exactly that, the checks are wrong (known-answer test)."""
    ch, cols, rev, n_rev = 128, 1024, 0.1, 3
    el = np.repeat(np.linspace(-22.5, 22.5, ch)[None, :], cols * n_rev, axis=0).ravel()
    az = np.repeat(np.arange(cols * n_rev) * 360.0 / cols, ch) % 360.0
    t = np.repeat(np.arange(cols * n_rev) * rev / cols, ch)
    pos = np.array([3.0, 0.31, 0.40])
    a, e = np.radians(az), np.radians(el)
    d_world = np.column_stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    z = toy.cast(np.tile(pos, (len(az), 1)), d_world, birds=np.empty((0, 3)))
    keep = np.isfinite(z) & (z < 90)
    z = z + np.random.default_rng(0).normal(0, 0.02, len(z))
    np.savez(path, azimuth=az[keep], elevation=el[keep], range=z[keep], time=t[keep],
             sensor_pos=pos, sensor_yaw=0.0)
    print(f"self-test frame written: {path} (128 ch, 1024 cols, 10 Hz, 3 revolutions, sigma 2 cm)\n")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("npz", nargs="?")
    ap.add_argument("--channels", type=int, help="channel count from the profile (check 1)")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        p = os.path.join(HERE, "selftest_frame.npz")
        selftest(p)
        ok = check(p, expected_channels=128)
        sys.exit(0 if ok else 1)
    if not args.npz:
        ap.error("give an .npz file, or --selftest")
    sys.exit(0 if check(args.npz, args.channels) else 1)
