# Sensor simulation: lidar twins that can be trusted

A robot's software only sees the world through its sensors, so a digital twin is only as good
as its simulated sensors. This part builds and **validates** them for the barn: first the
theory, as small laptop scripts with known answers; then Isaac Sim's RTX lidar, measured like a
real sensor on a test bench; then a twin of the **Livox Mid-360**, the Go2's lidar, which
Isaac Sim doesn't ship.

Every lidar simulator, Isaac Sim's included, does three things, and a twin is only as good as
the weakest of them:

1. **Scan pattern:** the beam directions and their firing times. This decides what the sensor
   *can* see, before any physics.
2. **Ray casting:** the true range z\* to the first surface along each beam. Isaac Sim's RTX
   lidar does it on the GPU's ray-tracing cores against the full USD scene.
3. **Sensor model:** turns z\* into what the real sensor reports: noise, no-returns, spurious
   returns, range limits, per-point timestamps.

Most sim-to-real lidar gaps are in step 3 and in the scene (materials, dust, birds), not in
step 2.

| Folder | What it does | Runs on | Status |
|---|---|---|---|
| [`lidar_theory/`](lidar_theory/) | scan patterns, the beam model and its calibration, ray casting, motion distortion | laptop | done |
| [`rtx_lidar/`](rtx_lidar/) | an Ouster OS1 (shipped with Isaac Sim) on a bench in the barn: capture raw returns, check them, fit the beam model | VM capture, laptop analysis | done |
| [`mid360/`](mid360/) | a Mid-360 twin from a measured non-repetitive pattern, through RTX lidar emitter states | laptop + VM | laptop part done, VM part in progress |
| [`sensor_realism/`](sensor_realism/) | noise, reflectivity and motion during the scan; the same fit on sim data | VM capture, laptop analysis | planned |
| [`camera_depth_imu/`](camera_depth_imu/) | IMU noise model and Allan deviation; camera and depth noise | laptop + VM | planned |
| [`sensor_proof/`](sensor_proof/) | Mid-360 and Unitree L2 twins on the robot; SLAM accepts the sim topics unchanged | VM | planned |

## How to run

Laptop (repo venv, `numpy` and `matplotlib`); every script finds its files from its own
location, so it runs from any directory:

```bash
source .venv/bin/activate
python isaac_sim/sensor_simulation/lidar_theory/scan_patterns.py
python isaac_sim/sensor_simulation/lidar_theory/beam_model.py
python isaac_sim/sensor_simulation/lidar_theory/lidar_raycast_toy.py
python isaac_sim/sensor_simulation/lidar_theory/motion_case_study.py
python isaac_sim/sensor_simulation/rtx_lidar/analyse_frame.py --selftest     # checks the checks
```

VM (Isaac Sim 6.1 container, see [`infra/`](../../infra/README.md)), then back on the laptop:

```bash
scp isaac_sim/sensor_simulation/rtx_lidar/rtx_lidar_probe.py ubuntu@isaac-sim-ws:/data/isaac-sim/work/
ssh ubuntu@isaac-sim-ws 'docker exec isaac-sim /isaac-sim/python.sh /isaac-sim/work/rtx_lidar_probe.py'
scp ubuntu@isaac-sim-ws:/data/isaac-sim/work/rtx_lidar/os1_frame.npz isaac_sim/sensor_simulation/rtx_lidar/
cd isaac_sim/sensor_simulation/rtx_lidar
python analyse_frame.py os1_frame.npz --channels 128
python fit_beam_model.py os1_frame.npz
```

**The measured Mid-360 pattern is not in this repo.** It is `mid360.csv` from the community
ROS 2 port of Livox's Gazebo plugin. Put it at `third_party/livox_scan_mode/mid360.csv`
(git-ignored) and the scripts use it; without it they fall back to a **proxy** pattern with the
right point rate and field of view but not the real shape. Anything computed from the CSV
(figures with a `_csv` suffix, the emitter-state arrays) stays git-ignored too, so the figures
below come from the proxy, and the numbers quoted for "the measured pattern" were computed
locally from the CSV.

---

## lidar_theory: the three steps, on the laptop

### Scan patterns: repetitive vs non-repetitive

![Scan patterns: a 16-line spinning lidar draws the same 16 lines every turn; a non-repetitive pattern keeps filling its field of view](lidar_theory/figures/scan_patterns.png)

*[`scan_patterns.py`](lidar_theory/scan_patterns.py): top left, a 16-line spinning lidar (VLP-16
class) draws the same 16 lines every revolution. Top right and bottom left, a non-repetitive
pattern (the Mid-360 **proxy**) after 0.1 s and 1 s. Bottom right, the share of 0.5° cells hit
at least once against integration time.*

| Integration time | 16-line spinning lidar | Mid-360 proxy | Mid-360, measured pattern |
|---|---|---|---|
| 0.1 s (one frame) | 26.7% | 10.3% | 21.0% |
| 0.5 s | 26.7% | 45.3% | 66.0% |
| 1 s | 26.7% | 76.2% | 82.9% |
| 2 s | 26.7% | 93.0% | 94.3% |

The spinning lidar stops after its first revolution: every later turn lands on the same 16
lines, so a thin horizontal object between two lines stays invisible forever. The Mid-360 has
only 4 lasers, but its beams **move** relative to the spin. In the measured pattern the head
spins about 182 times per second while each laser nods slowly up and down, and the two motions
share no whole-number ratio, so every turn lands between the previous ones and the field of
view fills like a spirograph.

That cuts both ways:

- **Standing or moving slowly** (mapping, inspection, finding a dead bird on the litter): given
  a second, the Mid-360 sees nearly everything, including thin objects that fixed lines miss.
- **Moving fast**, where each frame must stand alone: a single frame is sparse and irregular.
  That's why Mid-360 SLAM (FAST-LIO) accumulates frames, which needs **per-point time and the
  IMU** to undo the robot's motion.
- **Coverage is not density.** The Mid-360 fires fewer points per second (200,000 vs 288,000
  for the 16-line class); it *spreads* them.

### The beam model, and a known-answer test of its calibration

![Beam model: the mixture density for z* = 5 m, the hit peak, and the error histogram of 20,000 simulated beams](lidar_theory/figures/beam_model.png)

*[`beam_model.py`](lidar_theory/beam_model.py): left, the mixture density for a beam whose true
range is 5 m (log scale): short readings decaying from 0, the hit peak at 5 m, the max-range
spike at 40 m, a uniform floor. Middle, the hit peak. Right, measured minus true range for a
synthetic log of 20,000 beams.*

The beam model (*Probabilistic Robotics*, §6.3) explains every reading as one of four causes:

| Term | Shape | Physical cause | In the barn |
|---|---|---|---|
| p_hit | Gaussian around z\*, σ | the expected surface, plus measurement noise | walls, floor, equipment |
| p_short | exponential, z < z\* only | an unexpected object in between | birds, feathers, dust, people |
| p_max | spike at z_max | no return | black plastic, wet surfaces, open fans, out of range |
| p_rand | uniform | unexplained returns | crosstalk, sunlight, dust |

Its weights and σ, λ are learned from data with an EM algorithm (Table 6.2 of the book):
maximum likelihood, which asks "which barn would most likely have produced this log?", not
"make z close to z\*". Before trusting it on real logs, the script tests it on a log made from
**known** parameters:

| Parameter | True | Learned |
|---|---|---|
| w_hit | 0.800 | 0.803 |
| w_short | 0.100 | 0.098 |
| w_max | 0.060 | 0.058 |
| w_rand | 0.040 | 0.041 |
| σ | 0.050 m | 0.050 m |
| λ | 0.50 /m | **0.62 /m** |

Everything comes back except λ, 24% high, and it stays biased when the data change (a dirtier
barn with w_short 0.30 gives λ 0.59): the bias belongs to the **method**. Table 6.2's λ update
is the estimate for an untruncated exponential, while p_short is cut off at z\*, so short
readings are on average shorter than the formula assumes. σ is recovered at 2, 5 and 15 cm,
because the Gaussian sits far from any cut-off and its update is exact.

The takeaway: a published estimator always returns plausible numbers. Only a known-answer test
says whether they're right. Comparing a sim fit with a real fit stays fair (both carry the
same bias); absolute claims about λ need a truncation-aware update.

### Ray casting and motion distortion

![Motion distortion: walls placed with the end-of-frame pose smear and bend; deskewed points stay on the walls](lidar_theory/figures/lidar_raycast_toy.png)

*[`lidar_raycast_toy.py`](lidar_theory/lidar_raycast_toy.py): a lidar simulator in about 200 lines of Python, in the
surveyed barn shell with 150 birds, driving at 1 m/s and turning at 0.5 rad/s during one 0.1 s
frame (proxy pattern). Left, from above: blue points placed with the pose at each point's own
firing time (deskewed), red with the end-of-frame pose (naive). Right, the naive error grows
with range and with how early the point was fired.*

[`motion_case_study.py`](lidar_theory/motion_case_study.py) runs the toy for five motions (same
barn, birds, beams and noise draws; only v and ω change), with the measured pattern:

| Motion | v (m/s) | ω (rad/s) | Mean error | Hand model | 95% | 0–2 m | 10–20 m | 20–40 m |
|---|---|---|---|---|---|---|---|---|
| standing still | 0 | 0 | 0 cm | 0 cm | 0 cm | 0 | 0 | 0 |
| driving straight | 1.0 | 0 | 5.0 cm | 5.0 cm | 9.5 cm | 4.9 | 5.0 | 4.9 |
| turning on the spot | 0 | 0.5 | 14.3 cm | 15.6 cm | 33 cm | 2.2 | 32 | 65 |
| driving and turning | 1.0 | 0.5 | 14.9 cm | 20.6 cm | 37 cm | 5.2 | 33 | 66 |
| twice the turn rate | 1.0 | 1.0 | 28.8 cm | 36.2 cm | 69 cm | 6.4 | 65 | 131 |

The hand model, error ≈ v·dt + ω·dt·r, predicted the straight run exactly (written before
running). It is exact for pure translation or pure rotation and an upper estimate when both
act, because the two displacements are roughly perpendicular and add as vectors.

1. **Rotation dominates** beyond about 2 m, linearly in ω and in range; translation only sets a
   floor. Turning on the spot, which a Go2 does at every aisle end, distorts almost as much as
   driving while turning.
2. **Deskewing needs two things:** each point's firing time (the Livox driver's per-point
   `offset_time`) and the robot's pose at that time, best measured by a gyro. That's why the
   Mid-360 has a built-in IMU and FAST-LIO fuses it.
3. **For the twin:** if the simulated lidar freezes the scene for the whole frame (Isaac Sim
   warns "MotionBVH for lidar model not enabled"), this distortion is **missing** and SLAM looks
   better in sim than on the robot. Test SLAM in sim with turns, not just straight drives.

---

## rtx_lidar: Isaac Sim's lidar on a test bench

[`rtx_lidar_probe.py`](rtx_lidar/rtx_lidar_probe.py) puts an Ouster OS1 (128 channels, 10 Hz,
1024 columns, the profile Isaac Sim ships) on a fixed stand in the barn, prints its profile like
a datasheet, and captures five revolutions of raw returns: azimuth, elevation, range and time
per point. [`analyse_frame.py`](rtx_lidar/analyse_frame.py) checks them on the laptop against
expectations written **before** the capture.

![OS1 bench checks: 128 elevation spikes, the scan pattern coloured by time, and the long-wall range error histogram](rtx_lidar/figures/os1_bench_checks.png)

*Left, 128 channels as 128 elevation spikes. Middle, the pattern coloured by time (the head
sweeps from 360° down to 0°). Right, range error on the barn's long walls against the ray-cast
true range, log scale.*

| Check | Expected | Measured |
|---|---|---|
| 1. channels | 128 | 128, −21.5° to +20.9° |
| 2. columns | 10,240 Hz ÷ 10 Hz = 1024 | 1029 per channel per revolution; 97.4% of beams return |
| 3. coverage | flat after one revolution | 97.3% → 98.0% → 98.2% |
| 4. timing | 100 ms per revolution | 100.5 ms, azimuth decreasing (clockwise) |
| 5. long walls | profile says `rangeAccuracyM` 0.03 m | bias +0.0 cm, σ 0.7 cm, 100% within 0.5 m |

Getting there took three capture runs and four analysis rounds, each run the same way: when
measurement and expectation disagree, find the wrong **assumption**, prove it with a separate
measurement, fix the cause, run again. The clearest case: floor returns came back 16 cm long
while walls were perfect. A constant height error shows on the floor as Δh / sin(elevation),
large for shallow beams and near zero for horizontal wall beams, which matched. The data put
the floor 0.437 m below the sensor, not 0.40 m, and the asset confirmed it: the OS1's optical
centre sits 36 mm above its base. **Rule: save the lidar prim's world position (the beam
origin), not the stand's.**

### Fitting the beam model to the simulator

[`fit_beam_model.py`](rtx_lidar/fit_beam_model.py) runs the same EM fit as `beam_model.py` on
the capture, with z\* from the toy ray caster on the surveyed barn shell. Clean capture,
100,000 beams:

| w_hit | w_short | w_max | w_rand | σ | λ |
|---|---|---|---|---|---|
| 0.921 | 0.062 | 0.000 | 0.016 | 0.63 cm | 0.51 /m |

Fitted per range bin, σ is **not** constant, as the simple beam model assumes:

| z\* bin | Beams | σ | w_hit | w_short |
|---|---|---|---|---|
| 0–5 m | 389,895 | 0.33 cm | 0.907 | 0.084 |
| 5–10 m | 196,621 | 0.79 cm | 0.960 | 0.035 |
| 10–20 m | 44,021 | 1.43 cm | 0.957 | 0.043 |
| 20–40 m | 6,663 | 2.57 cm | 0.908 | 0.005 |

σ grows about linearly with range, σ(r) ≈ 0.08 cm + 0.099 cm/m · r (line through the bins' mean
z\*), and it also grows with grazing angle (0.6 cm head-on, 1.9 cm beyond 70°). The profile's
`rangeAccuracyM` of 3 cm behaves like an outer bound, not a σ. w_max is 0 because the capture
drops no-returns, and w_short ≈ 6% is the feeders and drinkers, which the shell-only map
doesn't know about.

The same fit **with the barn's scan layer active** (the lidar point cloud overlaid on the twin
for visual checks) gives w_hit 0.37, w_short 0.63, σ 23 cm: the overlay's points are real
geometry to the RTX lidar, and they hijack most beams. **Rule: deactivate visual-only layers
before capturing sensor data.**

Two mistakes the review caught would have run without any error and produced wrong numbers,
which is why they are rules in the script: using the **zenith** formula for an **elevation**
angle (a horizontal beam would point straight up; test: elevation 0° must give z = 0), and
swapping measured z and map z\* (name every array for what it is).

---

## mid360: a sensor Isaac Sim doesn't ship

Isaac Sim's RTX lidar plays any pattern given as **emitter states**: each state is a full list
of beams (azimuth, elevation, fire time, channel), and the sensor plays state 1 in the first
frame, state 2 in the second, and so on, then starts again at state 1.

- A rotary repetitive lidar (the OS1) needs one state: one column of 128 firings, repeated
  around the turn.
- A repetitive solid-state lidar needs one state: one whole frame.
- A **non-repetitive** lidar needs many states, one per recorded frame. The measured Mid-360
  pattern has 4 s = 40 frames of 20,000 points.

**The loop.** A finite list must restart, so the twin repeats every N × 0.1 s while the real
sensor never does. The loop length is the twin's one unavoidable difference from the real
sensor, so it measures fidelity: coverage keeps growing until the loop restarts, then stops.

| Loop | 0.5° cells | 0.2° cells |
|---|---|---|
| 1.6 s (16 states) | 92.0% | 44.6% |
| 3.2 s (32 states) | 95.7% | 69.1% |
| 4.0 s (all 40 frames) | 95.9% | 76.2% |

**The budget.** NVIDIA staff put the limit at about 5 MiB per lidar prim ≈ states × emitters ×
16 bytes; over it, the sensor is silently torn down and rebuilt every frame (to be verified in
6.1). One prim with all 20,000 emitters per frame fits only 16 states, a 1.6 s loop.
[`mid360_twin.py`](mid360/mid360_twin.py) therefore splits the pattern by **laser**: the CSV
fires 4 lasers together (rows in groups of 4), so 4 prims × 5,000 emitters × 40 states = 3.05
MiB each, and all 40 measured frames play.

The split is by budget, not by field of view: the 4 lasers form a short line of beams about 3°
apart that sweeps the whole field of view, and each laser's samples form a smooth track. One
prim with 16 states remains a valid fallback (92% vs 96% coverage at 0.5°); the VM runs decide
between them, and the asset will carry both as variants.

What the laptop part checks before any GPU time: points per frame (20,000), elevation −7.21° to
52.16° (datasheet −7° to 52°), coverage, fire times within each frame, and the budget per prim.
The VM part (in progress) reads how shipped profiles store emitter states in 6.1, builds the
four-prim asset, captures frames and checks them against the same numbers, then publishes one
merged `PointCloud2` with per-point time, as `livox_ros_driver2` does.

---

## Planned

- [`sensor_realism/`](sensor_realism/): capture the same frame with noise off and on, fit the
  beam model to both, and compare with the datasheet and later with a real barn log; turn on
  motion during the scan and check it against the case study above.
- [`camera_depth_imu/`](camera_depth_imu/): the IMU noise model (white noise and bias random
  walk) and Allan deviation, the IMU feeding deskewing; camera intrinsics and depth noise.
- [`sensor_proof/`](sensor_proof/): the Mid-360 and Unitree L2 twins on the robot in the barn,
  validated against their datasheets, with SLAM building a map from the sim bag unchanged.
