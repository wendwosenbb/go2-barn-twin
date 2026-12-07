# Simulation foundations: from a two-wheel robot to a ROS 2 run through the barn

The building blocks every later part of the twin relies on, in **Isaac Sim 6.1**, each built
**twice**: by hand in the GUI (saved as `*_gui.usda`) and as a Python script that writes the
same scene (`X.py` writes `X_py.usda`). Diffing the two files shows exactly which USD schemas a
GUI click authors, so nothing in the pipeline depends on clicks nobody can repeat.

The parts build on each other, and end in the **aisle demo**: a robot driving 30 m down a barn
aisle under ROS 2 control, judged pass/fail against criteria written before the run (the run
shown in the [main README](../../README.md#in-isaac-sim-a-robot-drives-the-aisle-over-ros-2)).

| Folder | What it does | Where it runs |
|---|---|---|
| [`simple_robot/`](simple_robot/) | stage setup, rigid bodies, colliders, revolute joints with drives | Script Editor |
| [`omnigraph_sensors/`](omnigraph_sensors/) | a differential-drive controller in OmniGraph; camera and 2D RTX lidar | Script Editor |
| [`urdf_import/`](urdf_import/) | Carter and the Unitree Go2 from URDF; mass, drives and colliders checked against NVIDIA's assets | Script Editor |
| [`headless/`](headless/) | standalone scripts: start the app, step physics, measure, write a report | `python.sh`, no GUI |
| [`ros2_bridge/`](ros2_bridge/) | `/cmd_vel`, `/clock`, `/odom`, `/tf`, camera and lidar topics, all in sim time | Script Editor + ROS 2 container |
| [`aisle_demo/`](aisle_demo/) | simulator, controller and recorder as three processes; one command, PASS/FAIL | VM, one shell command |

## How to run

Everything runs on the cloud GPU workstation (see [`infra/`](../../infra/README.md)). Isaac Sim
runs in the `isaac-sim` container with `/data/isaac-sim/work` mounted at `/isaac-sim/work`, so a
file copied there from the laptop is visible inside the container.

```bash
scp isaac_sim/sim_foundations/headless/hello_headless.py ubuntu@isaac-sim-ws:/data/isaac-sim/work/

# Script Editor scripts: open the streamed app, Window > Script Editor, File > Open
#   /isaac-sim/work/<script>.py, Run (Ctrl+Enter) with the timeline stopped.
# Standalone scripts:
ssh ubuntu@isaac-sim-ws 'docker exec isaac-sim /isaac-sim/python.sh /isaac-sim/work/hello_headless.py'
```

Scripts write their scenes and reports to `/isaac-sim/work/`. The committed `*_py.usda`,
`*.txt` reports and bag summaries are the outputs of the runs described below.

## simple_robot: what a GUI click writes

<p>
<img src="images/simple_robot_gui.png" width="49%" alt="Two-wheel simple robot: a box chassis between two cylinder wheels">
<img src="images/simple_robot_four_wheel_gui.png" width="49%" alt="Four-wheel simple robot">
</p>

*Left: the two-wheel robot ([`simple_robot_gui.usda`](simple_robot/simple_robot_gui.usda)).
Right: the four-wheel version, specified in [`simple_robot_spec.md`](simple_robot/simple_robot_spec.md)
before it was scripted ([`simple_robot_four_wheel.py`](simple_robot/simple_robot_four_wheel.py)).
Rendered on the laptop with `usdrecord` (Storm), so Isaac's MDL materials show as plain colours.*

[`simple_robot.py`](simple_robot/simple_robot.py) repeats Isaac Sim's "Stage setup" and
"Assemble a simple robot" tutorials with **pxr only**: `UsdPhysics.RigidBodyAPI`,
`CollisionAPI`, `MassAPI`, revolute joints and `DriveAPI`. The physics menus author exactly
these schemas, which is the point: a robot is USD data, and a script that writes the same data
is reviewable and repeatable.

- Wheels collide as **cylinders**: a thin box collider made them rock on landing.
- The Script Editor scripts refuse to run unless the timeline is stopped: replacing or editing
  a live stage gives results that depend on when you clicked, and once crashed Kit.

## omnigraph_sensors: control and sensing as a graph

<img src="images/robot_with_graph_sensors_gui.png" width="70%" alt="Four-wheel robot with a front sensor mount next to two obstacle cubes">

*The robot with its front sensor mount and two obstacles for the lidar to see
([`robot_with_graph_sensors_gui.usda`](omnigraph_sensors/robot_with_graph_sensors_gui.usda)). The
camera and lidar have no geometry of their own; the lidar is NVIDIA's `Example_Rotary_2D`
asset, referenced from Isaac's content server.*

- [`robot_with_graph.py`](omnigraph_sensors/robot_with_graph.py): an action graph with a
  tick, a `DifferentialController` and an `ArticulationController` drives the wheels, built in
  one `og.Controller.edit()` call; the same graph as the hand-built one.
- [`robot_with_graph_sensors.py`](omnigraph_sensors/robot_with_graph_sensors.py): adds a camera
  and an RTX 2D lidar on a mount **parented by role** (the sensor moves with the chassis because
  it is under the chassis, not because a joint holds it).
- [`show_sensors.py`](omnigraph_sensors/show_sensors.py): finds every lidar that is actually in
  the scene before showing it, rather than trusting a path.

## urdf_import: the Go2, checked against NVIDIA's

<img src="images/carter_scene.png" width="49%" alt="Carter imported from URDF: two drive wheels, chassis, lidar on top">
<img src="images/go2_scene.png" width="49%" alt="Unitree Go2 imported from URDF, standing">

[`carter_import.py`](urdf_import/carter_import.py) and [`go2_import.py`](urdf_import/go2_import.py)
run the 6.1 URDF importer; [`compare_go2.py`](urdf_import/compare_go2.py) then reads joints,
gains, mass and foot colliders of four Go2 models side by side
([report](urdf_import/compare_go2.txt)):

| Go2 model | Total mass | Fixed joints | Hip stiffness (per rad) | Foot collider |
|---|---|---|---|---|
| this import | 15.02 kg | 14 | 57.3 | sphere r 0.022 m |
| NVIDIA `Robots` | 15.02 kg | 4 | 4,561.8 | sphere r 0.022 m |
| NVIDIA `IsaacLab` | 15.02 kg | 6 | 0 (the policy drives torques) | sphere r 0.022 m |

What the comparison caught:

- **Unitree's URDF weighs 16.09 kg**, not the published ~15 kg: it has 12 fixed `*_rotor`
  links (0.089 kg each) for the motor rotors. NVIDIA's assets leave them out. The import works
  from a copy of the URDF without them (Unitree's file stays untouched), which gives 15.02 kg,
  the same as NVIDIA's. The rotors' spinning inertia belongs in joint **armature** later.
- **Gains are a choice, not a property of the robot.** This import sets soft drives on purpose
  (stiffness 57.3, damping 1.15 per rad, through the importer's overrides); NVIDIA's
  position-controlled asset is ~80× stiffer at the hip, and the Isaac Lab asset has none
  because its policy sets the torques. USD stores angular gains **per degree**, so the script
  prints them back and expects 1.0 and 0.02: seeing 57.3 there means the conversion was missed.
- The 6.1 importer ignores the URDF's `dont_collapse` and **merges the feet** when
  `merge_fixed_joints=True`; feet must stay separate bodies for contact sensing and foot
  frames, so the import keeps fixed joints.
- Physics runs at **200 Hz** (5 ms), as Isaac Lab runs the Go2: at the default 60 Hz, PhysX's
  implicit drive integration adds artificial damping that hides real behaviour.

## headless: scripts that measure, not just run

[`hello_headless.py`](headless/hello_headless.py) starts the app itself, drops a cube from
1.5 m, steps physics itself and compares the measured height with free fall every 10 steps
([report](headless/hello_report.txt)). Its header is also a map of the 6.1 Python APIs
(`SimulationApp`, `isaacsim.core.experimental.*`, `simulation_manager`, `rendering_manager`).

The measured cube runs **slightly ahead of** the formula, by an amount that grows linearly:
−0.9 mm at 35 ms, −7.5 mm at 0.3 s. That is the signature of PhysX's semi-implicit Euler
integrator, whose position error is g·dt·t/2 (at t = 0.3 s, dt = 5 ms: 7.4 mm). A known-answer
test that disagrees in a way you can derive is a pass; one that agrees perfectly would be
suspicious.

<img src="images/go2_barn_scene.png" width="85%" alt="The Go2 standing at the mapping start in the barn twin, feeder lines and drinker lines running down the aisle">

[`go2_barn.py`](headless/go2_barn.py) opens the barn (`barn_sim.usda`, physics at 200 Hz),
places the Go2 at the mapping start in its standing pose and steps 5 s
([report](headless/go2_barn_report.txt)). The base settles at **0.307 m** in 0.2 s and stays
there; the worst joint error is a steady **5.9°** on the front-left calf: the sag of a stiff
spring holding a load, which is what a position drive with these gains should do. The header
lists the pitfalls that cost a run each, for example:

- `open_stage()` returns `(ok, stage)`: check `ok` and fail fast.
- Find the physics scene **by type** (`prim.IsA(UsdPhysics.Scene)`), never by comparing path
  strings.
- An `Articulation` exists only in the physics engine, so it's created **after** play.
- A loop that steps but measures nothing proves nothing: log, write a report, save the scene.

## ros2_bridge: everything on sim time

[`ros_graphs.py`](ros2_bridge/ros_graphs.py) opens the sensor robot, replaces the drive graph's
fixed speed with a `/cmd_vel` subscriber, and adds `/clock`, `/odom`, `/tf`, `/tf_static`,
`/image_raw`, `/camera_info` and `/scan` publishers, all stamped with simulation time. Then it
**checks the wiring**: every key input must have exactly one incoming connection.

<img src="images/robot_ros_gui.png" width="70%" alt="The ROS 2 robot next to an obstacle">

*The ROS 2 scene built by hand ([`robot_ros_gui.usda`](ros2_bridge/robot_ros_gui.usda)); the
script version is [`robot_ros_py.usda`](ros2_bridge/robot_ros_py.usda).*

ROS 2 (Jazzy) runs in its own container on the VM, with host networking and UDP transport. A test drive on `/cmd_vel` recorded an 8.6 s bag with every topic ([summary](ros2_bridge/drive_bag_info.txt)).
Pitfalls worth knowing, all from real failures:

- Two wires into one input: OmniGraph silently picks one, maybe the wrong one. Hence the
  wiring check.
- `staticPublisher = True` changes only the QoS, not the topic. Without
  `topicName = "tf_static"` the static transforms land on `/tf`.
- Short node names in `og.Controller.edit()` resolve only for nodes created in the **same**
  call; existing nodes need full paths.
- A scene is exported to a new file, never `Save()`d, so the source scene stays intact.

## aisle_demo: one command, pass or fail

Three processes that talk only over ROS 2, as on a real robot:

1. **Simulator** [`proof_sim.py`](aisle_demo/proof_sim.py): headless; opens the barn, adds
   Carter with a Go2-like sensor mount, builds the ROS 2 graphs, advances the app frame by
   frame and checks the run against its criteria.
2. **Controller** [`aisle_driver.py`](aisle_demo/aisle_driver.py): an `rclpy` node on sim time
   that steers along the aisle line on `/cmd_vel`, with a watchdog: no fresh odometry, stop.
3. **Recorder:** `ros2 bag record` of every topic.

[`run_proof.sh`](aisle_demo/run_proof.sh) starts all three, stops them cleanly and exits 0 only
if the simulator says PASS **and** the bag holds every topic. A short run (`GOAL=5`) must
report FAIL, which proves the FAIL path works.

| Criterion (written before the run) | Limit | Measured |
|---|---|---|
| reached goal x | ≥ 30.0 m | 30.50 m |
| lateral error from the aisle line | ≤ 0.30 m | 0.013 m |
| roll / pitch | ≤ 15° | 0.4° |
| height change | ≤ 0.05 m | 0.002 m |
| stopped on its own | yes | yes |

Result **PASS** ([report](aisle_demo/results/proof_report_20261118_202405_chase.txt),
[bag](aisle_demo/results/bag_info.txt)): 74 s of sim time in 304 s of wall time (real-time factor 0.24). Repeated runs stop at the same sim time to the frame.
[`make_proof_video.py`](aisle_demo/make_proof_video.py) and
[`bag_to_video.py`](aisle_demo/bag_to_video.py) turn the bags into the videos in
[`media/`](aisle_demo/media/).

### Experiment: what sets the frame step?

[`timecode_experiment.py`](aisle_demo/timecode_experiment.py) asked whether a stage's
`timeCodesPerSecond` (or `framesPerSecond`) sets how much sim time passes per app frame, and
with it how often graphs tick and sensors sample. It changes one setting per run and measures
([results](aisle_demo/results/timecode_experiment.txt)):

| Case | Changed | Sim time per frame | Physics steps per frame |
|---|---|---|---|
| base | nothing | 1/60 s | 3.33 |
| tcps1 | stage `timeCodesPerSecond = 1` | 1/60 s | 3.33 |
| fps1 | stage `framesPerSecond = 1` | 1/60 s | 3.33 |
| tl_fps1 | timeline target frame rate 1 | 1/60 s | 3.33 |
| rm_dt1 | `RenderingManager.set_dt(1.0)` | **0.03 s** | 6.00 |

The prediction (one frame per simulated second) was wrong: the stage settings only relabel the
timeline. The frame step belongs to the **rendering manager**, and even there, asking for 1 s
gave 0.03 s: the app caps how many physics steps it runs per frame. So sensor and graph rates
are set on the sensors and graphs themselves, never through the stage's time codes.
