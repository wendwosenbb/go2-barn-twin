# RTX lidar bench (laptop): fit the beam model (lidar_theory/beam_model.py) to the RTX lidar capture.
#
# What this is: the Probabilistic Robotics 6.3 learning algorithm (Table 6.2, beam_model.learn),
# run on DATA instead of on a synthetic log. beam_model.py runs it on readings we generated ourselves
# with known parameters (to test the METHOD). Here the parameters are unknown: the readings come
# from Isaac Sim's OS1 profile, and the fit tells us what sensor model the simulator implements.
# The planned real-log calibration runs exactly this code on a REAL barn log; the difference between the two fits is
# where the twin is wrong.
#
# The pairs the algorithm needs, for every beam:
#   z    measured range       = the capture's "range" (what the simulated OS1 reported)
#   z*   expected range       = the MAP's answer: lidar_raycast_toy.cast() on the surveyed barn
#                               shell, for the same beam (same origin, same direction)
# The map is only the surveyed shell (walls, floor, ceiling, bollards). Anything else the beam
# hits (feeders, drinkers, the scan layer's points) is "unexpected" for the map, so the model
# has to explain it with p_short. That's the point: p_short measures how much of the scene
# the map doesn't know about.
#
# Check 5 in analyse_frame.py already gave "bias +0.0 cm, sigma 0.7 cm": that was NOT this fit.
# It was a hand rule: keep long-wall beams with |z - z*| < 0.5 m, then mean and std. EM does
# the same thing properly: instead of a hard 0.5 m cut it gives every beam a SOFT weight for
# each cause (responsibilities), and it uses every surface, not only the long walls.
#
# Run (laptop, repo venv):
#   cd isaac_sim/sensor_simulation/rtx_lidar
#   python fit_beam_model.py os1_frame.npz os1_frame_with_scan.npz
#
# Write down your predictions BEFORE running, then compare:
#   clean capture:      w_hit ? w_short ? w_max ? w_rand ? sigma ? lambda ?
#   with the scan layer: which weight moves, and by how much?
#   sigma per range bin: constant (as the beam model assumes) or growing?

import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "lidar_theory"))
import lidar_raycast_toy as toy                    # noqa: E402  the map (ray caster)
from beam_model import Z_MAX, learn                # noqa: E402  Table 6.2 (EM)

N_FIT = 100_000          # beams used for the fit (random subset: EM on all 640k is slow)
RANGE_BINS = [0, 5, 10, 20, 40]


def pairs(npz_path):
    """Return (z, z_star, elevation) for every beam of one capture."""
    d = np.load(npz_path)
    #  1: read azimuth, elevation, range and sensor_pos from d.
    #         (sensor_pos is the BEAM ORIGIN, 36 mm above the stand: pitfall 10 in the probe)
    az = d["azimuth"]
    el = d["elevation"]
    range_m = d["range"]                 # z: what the simulated OS1 measured
    sensor_pos = d["sensor_pos"]
    #
    #  2: turn (azimuth, elevation) in degrees into unit direction vectors (N, 3).
    #         ELEVATION is measured from the horizontal: z = sin(el), and the horizontal part
    #         is cos(el). (sin/cos swap places for ZENITH, measured from the vertical, as in
    #         mid360.csv.) Quick test: el = 0 must give a vector with z = 0.
    a, e = np.radians(az), np.radians(el)
    unit_direc = np.column_stack([np.cos(e) * np.cos(a),
                                  np.cos(e) * np.sin(a),
                                  np.sin(e)])
    #  3: z_star = toy.cast(origins, directions, birds=np.empty((0, 3)))
    #         origins = the sensor position repeated N times (np.tile).
    #         No birds: the map is the shell only.
    N = len(unit_direc)
    origins = np.tile(sensor_pos, (N, 1))
    z_star = toy.cast(origins, unit_direc, birds=np.empty((0, 3)))   # the MAP's answer
    #  4: return z, z_star, elevation
    #         Name each array for what it is: z = measured, z_star = map. Swapping them still
    #         runs and returns numbers, all wrong.
    return range_m, z_star, el


def fit(z, z_star, rng, label):
    """Run Table 6.2 on a random subset of usable beams; print and return the result."""
    #  5: keep beams the model can describe: z_star finite and < Z_MAX.
    #         (no-returns: the probe already dropped them, so p_max should come out ~0.
    #          Why? See ../README.md.)
    #         z_star = inf (the map has nothing in that direction) would turn every sum in EM
    #         into nan.
    usable = np.flatnonzero(np.isfinite(z_star) & (z_star < Z_MAX))
    #
    #  6: pick N_FIT of them at random (rng.choice(..., replace=False)).
    #         Sample from the USABLE indices, not from range(len(z)), or the filter does nothing.
    n = min(N_FIT, len(usable))
    idx = rng.choice(usable, size=n, replace=False)
    z_subset = z[idx]
    z_star_subset = z_star[idx]
    #  7: est = learn(z_subset, z_star_subset) and print every parameter.
    #         Compare sigma with check 5's 0.7 cm and w_hit with its "100% within 0.5 m".
    est = learn(z_subset, z_star_subset)
    print(f"--- {label}: learned from {n} of {len(usable)} usable beams")
    for key in est:
        print(f"  {key:10s} {est[key]:8.4f}")
    return est


def sigma_by_range(z, z_star, rng):
    """The beam model has ONE sigma. Fit each range bin separately to see if that holds."""
    #  8: for each bin [lo, hi) of z_star in RANGE_BINS, run fit() on the beams in it
    #         (fewer than N_FIT is fine) and collect sigma.
    #         Bin by z_star (where the map says the surface is), not by the measurement z:
    #         binning by z would sort short readings into the near bins.
    #         The whole condition goes INSIDE np.flatnonzero(...): it returns indices, and
    #         combining indices with a boolean mask (&) is an error or nonsense.
    rows = []
    for low, high in zip(RANGE_BINS[:-1], RANGE_BINS[1:]):
        in_bin = np.flatnonzero((z_star >= low) & (z_star < high))
        if len(in_bin) == 0:
            continue
        est = fit(z[in_bin], z_star[in_bin], rng, f"z* {low}-{high} m")
        rows.append((low, high, len(in_bin), est))
    #  9: print a small table: bin, n, sigma (cm), w_hit, w_short.
    #         Compare with the hand numbers from the analysis (0.45 cm at 0-5 m ... 1.8 cm at
    #         20-40 m). If sigma grows with range, the simple beam model is the wrong SHAPE
    #         for this sensor: sigma(r) = a + b * r is the usual fix (sensor_realism/).
    print(f"\n  {'bin (m)':>9s} {'n':>8s} {'sigma (cm)':>11s} {'w_hit':>7s} {'w_short':>8s}")
    for low, high, n, est in rows:
        print(f"  {f'{low}-{high}':>9s} {n:8d} {est['sigma'] * 100:11.2f} "
              f"{est['w_hit']:7.3f} {est['w_short']:8.3f}")


def main(paths):
    rng = np.random.default_rng(0)       # fixed seed: same subset every run (reproducible)
    for path in paths:
        z, z_star, _ = pairs(path)
        print(f"\n=== {os.path.basename(path)}: {len(z)} beams ===")
        fit(z, z_star, rng, "all ranges")
        sigma_by_range(z, z_star, rng)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit("usage: python fit_beam_model.py capture.npz [capture2.npz ...]")
    main(sys.argv[1:])
