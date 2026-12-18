# Sentinel AMR — Autonomous Warehouse Robot (ROS 2 Humble)

[![CI](https://github.com/soulaimayahyaoui/sentinel-amr/actions/workflows/ci.yml/badge.svg)](https://github.com/soulaimayahyaoui/sentinel-amr/actions)
![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-blue)
![Gazebo](https://img.shields.io/badge/Gazebo-Classic%2011-orange)
![License: MIT](https://img.shields.io/badge/License-MIT-green)

A complete autonomous mobile robot stack, from sensor simulation to mission
KPIs. Sentinel **explores an unknown warehouse on its own, builds a map,
then patrols it**, while a safety layer guards every velocity command.

> Fully simulated — no hardware required.

![Map of the warehouse built autonomously by Sentinel](docs/explored_map.png)

*Map built by the robot itself through frontier exploration + SLAM Toolbox.*

---

## Features

| Layer | What it does | Tech |
|---|---|---|
| **Robot model** | Differential-drive AMR with 360° lidar, RGB camera and IMU | URDF / xacro, Gazebo plugins |
| **Simulation** | 280 m² warehouse with racks, pallets and a partition wall | Gazebo Classic 11 |
| **State estimation** | Fuses wheel odometry + IMU | `robot_localization` EKF |
| **Mapping** | Online SLAM with loop closure | SLAM Toolbox |
| **Localization** | Particle filter on a saved map | AMCL |
| **Navigation** | Global A* planning + Regulated Pure Pursuit control, recoveries | Nav2 (Smac 2D, RPP, BT Navigator) |
| **Exploration** | Frontier-based autonomous exploration, auto map save, return home | custom node (NumPy) |
| **Mission** | Patrol state machine: loop, dwell, retries, skip, pause/resume | custom node + custom msg/srv |
| **Safety** | Velocity governor between Nav2 and the wheels: slow/stop zones, fail-safe on stale data | custom node |
| **Analytics** | Per-leg CSV + JSON summary (success rate, distance, speed, safety events) | custom node |
| **Engineering** | Unit + integration tests, Docker image, GitHub Actions CI | pytest, colcon, Docker |

## Architecture

```mermaid
flowchart LR
    subgraph Gazebo["Gazebo simulation"]
        R[Sentinel robot<br/>lidar · camera · IMU]
    end

    R -- /odom --> EKF[EKF<br/>robot_localization]
    R -- /imu/data --> EKF
    EKF -- odom→base_footprint TF --> NAV

    R -- /scan --> LOC{Mapping or<br/>localization}
    LOC -->|explore| SLAM[SLAM Toolbox]
    LOC -->|patrol| AMCL[map_server + AMCL]
    SLAM -- /map --> NAV
    AMCL -- map→odom TF --> NAV

    NAV[Nav2<br/>planner · controller · BT] -- /cmd_vel --> SAFE[safety_governor]
    R -- /scan --> SAFE
    SAFE -- /cmd_vel_safe --> R

    FE[frontier_explorer] -- NavigateToPose --> NAV
    PM[patrol_manager] -- NavigateToPose --> NAV
    PM -- /patrol/status --> MR[mission_recorder]
    MR --> CSV[(CSV + JSON reports)]
    OP((Operator)) -- /patrol/command --> PM
```

**Design choices**

- **Decision logic is pure Python** (`*_logic.py`, no ROS imports). The ROS
  nodes are thin adapters. Result: the state machine, safety rules and frontier
  detection are unit-tested in milliseconds, without starting a simulator.
- **The safety governor owns the wheels.** The diff-drive plugin only listens to
  `/cmd_vel_safe`, so *nothing* — Nav2, teleop, a buggy node — can bypass it.
  It blocks translation (not rotation) in the stop zone, so the planner can
  still turn away and recover instead of deadlocking.
- **One source of truth for the world.** `tools/warehouse_layout.yaml` generates
  both the Gazebo world and the reference map; CI fails if they drift apart.
- **Non-blocking action clients** with goal sequence numbers, so late callbacks
  from cancelled goals can never corrupt the mission state.

## Quick start

### Option A — native (Ubuntu 22.04)

One command installs ROS 2 Humble, builds and tests everything:

```bash
bash scripts/setup.sh                # then, in a new terminal:
bash scripts/run.sh explore          # or: patrol | model | sim
```

Or step by step:

```bash
# ROS 2 Humble + dependencies
sudo apt install ros-humble-desktop ros-humble-gazebo-ros-pkgs ros-humble-navigation2 \
  ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-robot-localization \
  ros-humble-xacro ros-humble-joint-state-publisher-gui python3-colcon-common-extensions

# Build
mkdir -p ~/sentinel_ws && cd ~/sentinel_ws
git clone https://github.com/soulaimayahyaoui/sentinel-amr.git
cp -r sentinel-amr/src .            # or work directly inside the repo
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
source /usr/share/gazebo/setup.sh
```

### Option B — Docker

```bash
docker build -t sentinel-amr -f docker/Dockerfile .
./docker/run.sh
```

## Usage

**1. Explore and map the warehouse**

```bash
ros2 launch sentinel_bringup bringup.launch.py mode:=explore
```

The robot picks frontiers by itself, maps the whole building, saves the map to
`~/sentinel_maps/warehouse_explored.{pgm,yaml}` and drives back home.

**2. Patrol**

```bash
# on the reference map
ros2 launch sentinel_bringup bringup.launch.py mode:=patrol
# or on the map you just built
ros2 launch sentinel_bringup bringup.launch.py mode:=patrol \
  map:=$HOME/sentinel_maps/warehouse_explored.yaml
```

**3. Supervise and control the mission**

```bash
ros2 topic echo /patrol/status
ros2 service call /patrol/command sentinel_interfaces/srv/PatrolCommand "{command: 1}"  # pause
ros2 service call /patrol/command sentinel_interfaces/srv/PatrolCommand "{command: 2}"  # resume
ros2 service call /patrol/command sentinel_interfaces/srv/PatrolCommand "{command: 3}"  # stop
ros2 service call /patrol/command sentinel_interfaces/srv/PatrolCommand "{command: 0}"  # start
ros2 topic echo /safety/front_distance
```

**Test the safety layer:** while the robot patrols, drop a box in front of it
in Gazebo (*Insert → Box*). It slows down, stops before the obstacle, then Nav2
replans around it.

**Headless run** (e.g. on a server): add `gui:=false rviz:=false`.

**Inspect the robot model only:** `ros2 launch sentinel_description display.launch.py`

## Results

After a patrol, reports are in `~/.ros/sentinel_reports/`:

```
mission_<date>.csv          # one row per waypoint attempt
mission_<date>_summary.json # success rate, distance, duration, avg speed, safety stops
```

Measured on a laptop running Ubuntu 22.04 (Gazebo real-time factor 1.0):

| Metric | Result |
|---|---|
| Autonomous exploration | Full 20 × 14 m warehouse mapped in ~6 min, no human input |
| Patrol | 3 loops × 6 waypoints (18 navigation goals) |
| Goal success rate | **94.4 %** (17 / 18) |
| Distance travelled | **221.4 m** |
| Mission duration | 13 min 15 s |
| Average speed | 0.28 m/s |
| Safety stops | 0 |

<!-- Add your images: docs/explored_map.png (map built by the robot) and docs/demo.gif -->

## Tests

```bash
colcon test --packages-select sentinel_autonomy && colcon test-result --verbose
# or, without ROS:
cd src/sentinel_autonomy && python3 -m pytest -v
```

35 tests cover the patrol state machine (loops, retries, skips, pause/resume,
invalid transitions), safety zones and sector geometry, frontier detection and
selection, and check that every patrol waypoint has enough clearance on the map.

## Repository layout

```
src/
├── sentinel_interfaces/   MissionStatus.msg, PatrolCommand.srv
├── sentinel_description/  URDF/xacro, sensors, Gazebo plugins
├── sentinel_gazebo/       warehouse world, spawn launch
├── sentinel_navigation/   EKF, SLAM Toolbox, Nav2 params, maps, RViz
├── sentinel_autonomy/     patrol, exploration, safety, KPIs (+ tests)
└── sentinel_bringup/      one-command launch
tools/                     world + map generator
docker/                    reproducible environment
```

## Roadmap

- [ ] Dynamic obstacles (Gazebo actors walking in the aisles)
- [ ] ArUco marker detection with the camera to identify shelves
- [ ] Web dashboard (rosbridge) for live mission monitoring
- [ ] Multi-robot patrol with task allocation
- [ ] Port the safety governor to C++ and benchmark latency

## License

MIT
