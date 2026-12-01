# Isaac Sim 6.1 work on the barn twin

The barn stage built in [`barn_usd/`](../barn_usd/) is simulated here, on a cloud GPU
workstation ([`infra/`](../infra/README.md)).

| Folder | What it covers |
|---|---|
| [`sim_foundations/`](sim_foundations/README.md) | robots in USD, OmniGraph control and sensors, URDF import of Carter and the Go2, headless scripts, the ROS 2 bridge, and the aisle demo: a robot driven 30 m down the barn over ROS 2, judged pass/fail |
| [`sensor_simulation/`](sensor_simulation/README.md) | lidar theory with known-answer tests, Isaac Sim's RTX lidar measured on a bench, and a twin of the Livox Mid-360, which Isaac Sim doesn't ship |

Each part is built twice where it can be: in the GUI (`*_gui.usda`) and as a Python script that
writes the same scene (`X.py` writes `X_py.usda`), so every scene can be rebuilt and reviewed
as text.
