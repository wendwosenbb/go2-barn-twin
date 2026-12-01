# Lidar theory (laptop, no GPU): motion distortion case study.
#
# Runs lidar_raycast_toy.py's simulator for several robot motions (forward speed v, turn rate w)
# with EVERYTHING ELSE IDENTICAL: same barn, same 150 birds, same scan pattern, same random
# sensor noise. So any difference between the cases comes from the motion alone (a controlled
# experiment: change one thing at a time).
#
# For each case it compares the two ways of assembling one 0.1 s frame:
#   naive     every point placed as if measured from the robot's pose at the END of the frame
#   deskewed  every point placed with the pose at ITS OWN firing time (exact: the true pose)
# and checks the measured error against the simple model we derived by hand:
#   error(point) ~ v*dt + w*dt*r        dt = time from the point's firing to the frame end
#                                       r  = the point's range
#   mean error  ~ v*0.05 + w*0.05*mean(r)   (dt is spread evenly over 0..0.1 s, mean 0.05 s)
# The model ADDS the two parts; the real displacement is a vector sum (translation and the
# rotation's sideways shift point in different directions), so the model is an upper estimate.
#
# Run (laptop, repo venv):  cd isaac_sim/sensor_simulation/lidar_theory && python motion_case_study.py
# Output: figures/motion_cases/<case>.png (one per case), summary.png, and a table on the console.
# With the measured Mid-360 pattern present (third_party/), file names end in _csv (git-ignored:
# figures derived from the third-party pattern stay local).

import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import lidar_raycast_toy as toy       # the simulator; its pose() reads toy.V and toy.W
from beam_model import Z_MAX, sample
from scan_patterns import load_csv, mid360_proxy_pattern

# Figures go next to the scripts, whichever directory you run from (a bare "figures/" path
# lands in the current directory: running from the repo root made a stray figures/ there).
FIG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")

CASES = [   # name, v (m/s), w (rad/s), what it stands for
    ("S_static", 0.0, 0.0, "standing still (reference)"),
    ("D_straight", 1.0, 0.0, "driving straight, brisk Go2 trot"),
    ("R_turn_in_place", 0.0, 0.5, "turning on the spot"),
    ("B_drive_and_turn", 1.0, 0.5, "driving and turning (the toy's default)"),
    ("E_fast_turn", 1.0, 1.0, "driving and turning twice as fast"),
]
RANGE_BINS = [0, 2, 5, 10, 20, 40]
OUT = os.path.join(FIG_DIR, "motion_cases")


def run_case(v, w, d_local, t, z_noise_rng_seed, birds):
    """One frame for motion (v, w). Returns ranges, dt, naive error, published mask."""
    toy.V, toy.W = v, w
    o, yaw = toy.pose(t)                                  # true pose at each firing time
    z_true = toy.cast(o, toy.rotz(d_local, yaw), birds)   # step 2: ray casting
    hit = np.isfinite(z_true) & (z_true <= Z_MAX)
    rng = np.random.default_rng(z_noise_rng_seed)         # SAME sensor-noise draws every case
    z = np.full(len(t), Z_MAX)
    z[hit] = sample(z_true[hit], toy.MODEL, hit.sum(), rng)   # step 3: sensor model
    valid = (z >= toy.R_MIN) & (z < Z_MAX)
    p_local = d_local[valid] * z[valid, None]
    tv = t[valid]
    o_end, yaw_end = toy.pose(np.array([toy.SCAN_S]))
    naive = toy.rotz(p_local, np.full(len(tv), yaw_end[0])) + o_end
    o_i, yaw_i = toy.pose(tv)
    desk = toy.rotz(p_local, yaw_i) + o_i
    err = np.linalg.norm(naive - desk, axis=1)
    return dict(r=np.linalg.norm(p_local, axis=1), dt=toy.SCAN_S - tv, err=err,
                naive=naive, desk=desk, tv=tv)


def main():
    os.makedirs(OUT, exist_ok=True)
    if os.path.exists(toy.CSV):
        az, el, t = load_csv(toy.CSV, toy.SCAN_S)
        tag, pattern = "_csv", "measured Mid-360 pattern"
    else:
        az, el, t = mid360_proxy_pattern(toy.SCAN_S)
        tag, pattern = "", "PROXY pattern (shape is not the real Mid-360's)"
    a, e = np.radians(az), np.radians(el)
    d_local = np.column_stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    rng = np.random.default_rng(1)                        # same birds as the toy
    birds = np.column_stack([rng.uniform(0, 20, 400), rng.uniform(toy.Y_MIN + 0.3, toy.Y_MAX - 0.3, 400),
                             np.full(400, toy.BIRD_R)])
    birds = birds[np.hypot(birds[:, 0] - toy.START[0], birds[:, 1] - toy.START[1]) > 1.0][:150]

    print(f"pattern: {pattern}; {len(t)} beams in {toy.SCAN_S} s; birds {len(birds)}")
    print(f"{'case':18s} {'v':>4s} {'w':>4s} | {'mean':>6s} {'model':>6s} {'95%':>6s} {'max':>6s} "
          f"| mean by range (m):" + "".join(f" {lo}-{hi}" .rjust(7) for lo, hi in zip(RANGE_BINS, RANGE_BINS[1:])))
    rows = []
    for name, v, w, what in CASES:
        res = run_case(v, w, d_local, t, 7, birds)
        r, err = res["r"], res["err"]
        model = 0.05 * (v + w * r.mean())                 # hand-derived mean (upper estimate)
        by_bin = [err[(r >= lo) & (r < hi)].mean() if ((r >= lo) & (r < hi)).any() else np.nan
                  for lo, hi in zip(RANGE_BINS, RANGE_BINS[1:])]
        rows.append((name, v, w, what, err.mean(), model, np.percentile(err, 95), err.max(), by_bin))
        print(f"{name:18s} {v:4.1f} {w:4.1f} | {err.mean()*100:5.1f}c {model*100:5.1f}c "
              f"{np.percentile(err, 95)*100:5.1f}c {err.max()*100:5.0f}c |"
              + "".join(f"{b*100:6.1f}c" for b in by_bin))

        # per-case figure: top view (naive vs deskewed) + error vs range with the model lines
        sl = (res["desk"][:, 2] > 0.2) & (res["desk"][:, 2] < 1.5)
        fig, ax = plt.subplots(1, 2, figsize=(15, 6))
        ax[0].scatter(res["desk"][sl, 0], res["desk"][sl, 1], s=1, c="tab:blue", label="deskewed (pose at firing time)")
        ax[0].scatter(res["naive"][sl, 0], res["naive"][sl, 1], s=1, c="tab:red", alpha=0.5, label="naive (pose at frame end)")
        toy.V, toy.W = v, w
        tr, _ = toy.pose(np.linspace(0, toy.SCAN_S, 20))
        ax[0].plot(tr[:, 0], tr[:, 1], "k-", lw=3, label="robot path in the 0.1 s frame")
        for yy in (toy.Y_MIN, toy.Y_MAX):
            ax[0].axhline(yy, c="gray", lw=0.6)
        ax[0].axvline(toy.X_MIN, c="gray", lw=0.6)
        ax[0].set(xlim=(-2, 25), ylim=(-9, 6), aspect="equal", xlabel="x (m)", ylabel="y (m)",
                  title=f"{name}: v = {v} m/s, w = {w} rad/s  (slice z 0.2-1.5 m)")
        ax[0].legend(loc="upper right", markerscale=6, fontsize=8)
        sc = ax[1].scatter(r, err * 100, s=0.5, c=res["dt"], cmap="viridis_r", vmin=0, vmax=0.1)
        rr = np.linspace(0, 40, 50)
        ax[1].plot(rr, (v * 0.1 + w * 0.1 * rr) * 100, "r--", lw=1.5, label="model, dt = 0.1 s (earliest point)")
        ax[1].plot(rr, (v * 0.05 + w * 0.05 * rr) * 100, "k--", lw=1.5, label="model, dt = 0.05 s (average point)")
        ax[1].set(xlabel="range r (m)", ylabel="naive error (cm)", xlim=(0, 40),
                  ylim=(0, max(15, (v * 0.1 + w * 0.1 * 40) * 100 * 1.05)),
                  title=f"mean {err.mean()*100:.1f} cm (model {model*100:.1f}), 95% {np.percentile(err, 95)*100:.1f} cm")
        ax[1].legend(loc="upper left", fontsize=8)
        fig.colorbar(sc, ax=ax[1], label="dt: time from firing to frame end (s)")
        fig.tight_layout()
        fig.savefig(f"{OUT}/{name}{tag}.png", dpi=100)
        plt.close(fig)

    # summary: mean error per range bin, one line per case
    fig, ax = plt.subplots(figsize=(9, 5))
    centers = [f"{lo}-{hi}" for lo, hi in zip(RANGE_BINS, RANGE_BINS[1:])]
    for name, v, w, what, *_rest, by_bin in rows:
        ax.plot(centers, np.array(by_bin) * 100, "o-", label=f"{name} (v {v}, w {w})")
    ax.set(xlabel="range bin (m)", ylabel="mean naive error (cm)",
           title="motion distortion vs range: turning makes it grow with distance")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(f"{OUT}/summary{tag}.png", dpi=100)
    print(f"wrote {OUT}/*{tag}.png")


if __name__ == "__main__":
    main()
