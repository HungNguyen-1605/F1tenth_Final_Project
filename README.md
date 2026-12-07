# F1Tenth Final Project – Reactive Controller Competition (Zandvoort)

A reactive **Disparity Extender / Follow-the-Gap** controller for the F1Tenth simulator (ROS 2 Humble), with a built-in lap timer, a terminal dashboard, and an **extended simulator bridge that supports up to 4 cars** (ego + 3 robots).

This README explains how to reproduce the two competition challenges and the rosbag recording:

1. **Static Obstacle Challenge** – 5 static obstacles on the track, 10 consecutive laps without collision.
2. **Dynamic Obstacle Challenge (Robot Overtaking)** – 3 additional robots spaced 5 m apart, the ego car starts behind all of them, overtakes, and completes 10 consecutive laps without collision.
3. **Record rosbag files** – saved in a dedicated folder.

> **Base simulator:** [widegonz/F1Tenth-Repository](https://github.com/widegonz/F1Tenth-Repository) (ROS 2 Humble + F1Tenth Gym).
> The base simulator supports **only 2 cars** (ego + 1 opponent). This repository ships the files that were modified/added to support **4 cars**, plus the controller, maps and launch files. Copy them over the base simulator as described in [Installation](#2-installation). **Do not skip the copy step**, otherwise only 2 cars will appear.

## Highlights

- **Algorithm:** Disparity Extender (a Follow-the-Gap variant) with curvature-based speed planning and front-obstacle emergency braking.
- **4-car simulator bridge:** `gym_bridge.py` handles `num_agent = 1..4`, each car with its own namespace, scan, drive and odometry topics.
- **Lap timer:** counts laps from odometry, prints lap time / peak speed / lowest speed, and stops the car after the target number of laps.
- **Multi-car race:** 4 controller instances (ego + 3 robots) with a shared live leaderboard in the terminal.
- **Collision / lap logging:** the bridge prints `COLLISION: <car>` and `<car>: lap_count = N`, so "10 laps without collision" can be verified from the log.
- **Safety watchdog:** the car stops if no LiDAR scan arrives for 0.5 s.

## Quick Start

```bash
source ~/F1Tenth-Repository/install/setup.bash

# Terminal 1: simulator
ros2 launch f1tenth_gym_ros gym_bridge_launch.py

# Terminal 2 - Challenge 1 (num_agent: 1, map: Zandvoort_map_obtacles)
ros2 run lidar_test autonomous_drive

# Terminal 2 - Challenge 2 (num_agent: 4, map: Zandvoort_map)
ros2 launch ~/F1Tenth-Repository/src/lidar_test/lidar_test/race4.launch.py
```

Details for each step are below.

---

## Table of Contents

1. [Project Structure](#1-project-structure)
2. [Installation](#2-installation)
3. [The 4-Car Bridge](#3-the-4-car-bridge)
4. [Configuration: `sim.yaml`](#4-configuration-simyaml)
5. [Challenge 1 – Static Obstacles](#5-challenge-1--static-obstacles)
6. [Challenge 2 – Dynamic Obstacles (Overtaking)](#6-challenge-2--dynamic-obstacles-overtaking)
7. [Recording Rosbag Files](#7-recording-rosbag-files)
8. [Controller Tuning](#8-controller-tuning)
9. [Troubleshooting](#9-troubleshooting)
10. [Results](#results)

---

## 1. Project Structure

Files contained in this repository (they are copied **on top of** the base simulator):

```
F1tenth_Final_Project/
├── README.md
├── LICENSE
├── .gitignore
└── src/
    ├── f1tenth_gym_ros/
    │   ├── config/sim.yaml                  # number of agents, map, start poses
    │   ├── f1tenth_gym_ros/
    │   │   └── gym_bridge.py                # MODIFIED: supports 1..4 cars
    │   ├── launch/
    │   │   ├── gym_bridge_launch.py         # MODIFIED: robot_state_publisher for each car
    │   │   ├── gym_bridge.rviz              # MODIFIED: RobotModel/LaserScan for each car
    │   │   ├── ego_racecar.xacro
    │   │   ├── opp_racecar.xacro
    │   │   ├── opp2_racecar.xacro           # NEW: model of robot 2
    │   │   └── opp3_racecar.xacro           # NEW: model of robot 3
    │   └── maps/
    │       ├── Zandvoort_map*               # empty track
    │       └── Zandvoort_map_obtacles*      # track with 5 static obstacles
    └── lidar_test/
        ├── setup.py
        └── lidar_test/
            ├── autonomous_controller.py     # controller + lap timer
            └── race4.launch.py              # 4-car race launch file
```

Folder created locally while running ([Section 7](#7-recording-rosbag-files)): `rosbags/`.

Executables registered in `setup.py`:

| Command | Description |
|---|---|
| `ros2 run lidar_test lidar_test` | Basic LiDAR test node |
| `ros2 run lidar_test autonomous_drive` | Disparity Extender controller + lap timer |

<!-- TODO(video): project overview - open the F1Tenth-Repository folder and introduce the important files -->

---

## 2. Installation

Tested on Ubuntu 22.04 with ROS 2 Humble.

**This repository only holds the project files, so first install the base simulator, then copy the project files over it.**

```bash
# 1. Install the base simulator (follow its tutorial for the F1Tenth Gym dependencies)
#    https://github.com/widegonz/F1Tenth-Repository
cd ~
git clone https://github.com/widegonz/F1Tenth-Repository.git F1Tenth-Repository

# 2. Clone this project and copy its files into the workspace
#    (this OVERWRITES gym_bridge.py, gym_bridge_launch.py, gym_bridge.rviz and sim.yaml
#     of the base simulator with the 4-car versions)
git clone https://github.com/HungNguyen-1605/F1tenth_Final_Project.git
cp -r F1tenth_Final_Project/src/* ~/F1Tenth-Repository/src/

# 3. Install dependencies
sudo apt update
sudo apt install -y ros-humble-ackermann-msgs python3-numpy
pip3 install transforms3d

# 4. Build
cd ~/F1Tenth-Repository
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

Fix the map path for your machine (the `map_path` in `sim.yaml` is absolute):

```bash
cd ~/F1Tenth-Repository
sed -i "s|map_path:.*|map_path: '$(pwd)/src/f1tenth_gym_ros/maps/Zandvoort_map_obtacles'|" src/f1tenth_gym_ros/config/sim.yaml
colcon build && source install/setup.bash
```

Check that the 4-car bridge is really installed:

```bash
grep -n "MAX_AGENTS" ~/F1Tenth-Repository/src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py
# expected: MAX_AGENTS = 4
```

https://github.com/user-attachments/assets/a5f517cf-e7e7-4738-a80b-836deb78ea51

---

## 3. The 4-Car Bridge

The original F1Tenth bridge creates the ego car and at most one opponent. `gym_bridge.py` in this repository keeps the ego and `opp_racecar` topics **unchanged** (so older nodes still work) and adds two more cars.

| Car | Agent index | Namespace | Scan topic | Drive topic | Odom topic | Start params |
|---|---|---|---|---|---|---|
| Ego | 0 | `ego_racecar` | `/scan` | `/drive` | `/ego_racecar/odom` | `sx, sy, stheta` |
| Robot 1 | 1 | `opp_racecar` | `/opp_scan` | `/opp_drive` | `/opp_racecar/odom` | `sx1, sy1, stheta1` |
| Robot 2 | 2 | `opp2_racecar` | `/opp2_scan` | `/opp2_drive` | `/opp2_racecar/odom` | `sx2, sy2, stheta2` |
| Robot 3 | 3 | `opp3_racecar` | `/opp3_scan` | `/opp3_drive` | `/opp3_racecar/odom` | `sx3, sy3, stheta3` |

Behaviour to know about:

- `num_agent` must be between **1 and 4**, otherwise the bridge raises `num_agents should be between 1 and 4`.
- On start-up the bridge logs `GymBridge started with N agent(s): [...]`. If you only see 2 agents with `num_agent: 4`, you are running the **base** bridge (see [Troubleshooting](#9-troubleshooting)).
- When `num_agent` > 1 the bridge **waits for a drive command from every car** before stepping the simulation. Until then it prints `Sim chua chay: dang cho lenh drive tu [...]` ("simulation not running: waiting for drive commands from ...") every 5 s.
- Every car gets its own TF tree: `map → <namespace>/base_link → <namespace>/laser`, plus the wheel/hinge frames.
- The bridge logs `COLLISION: <namespace>` when a car hits something and `<namespace>: lap_count = N` each time a lap is completed.
- RViz tools: **2D Pose Estimate** (`/initialpose`) resets the ego car, **2D Goal Pose** (`/goal_pose`) resets robot 1.

---

## 4. Configuration: `sim.yaml`

All simulator settings are in:

```
~/F1Tenth-Repository/src/f1tenth_gym_ros/config/sim.yaml
```

```bash
nano ~/F1Tenth-Repository/src/f1tenth_gym_ros/config/sim.yaml
```

After **every** change to `sim.yaml`, rebuild and re-source so the new config is installed:
> ```bash
> cd ~/F1Tenth-Repository
> colcon build
> source install/setup.bash
> ```

### 4.1 Change the map

The map is selected by the `map_path` parameter:

```yaml
map_path: '/home/<your_user>/F1Tenth-Repository/src/f1tenth_gym_ros/maps/Zandvoort_map'
```

or with **one command from** `~/F1Tenth-Repository`:

```bash
# Empty track
sed -i "s|map_path:.*|map_path: '$(pwd)/src/f1tenth_gym_ros/maps/Zandvoort_map'|" src/f1tenth_gym_ros/config/sim.yaml

# Track with 5 static obstacles (Challenge 1)
sed -i "s|map_path:.*|map_path: '$(pwd)/src/f1tenth_gym_ros/maps/Zandvoort_map_obtacles'|" src/f1tenth_gym_ros/config/sim.yaml
```

> `map_path` must **not** include the file extension (`.yaml` / `.png`).
> To use another track, place its map files in `maps/` and replace the map name in the command above.

<!-- TODO(video): open sim.yaml, change the map with sed, check the map_path line -->

### 4.2 Change the number of agents

```yaml
num_agent: 1      # Challenge 1: ego car only
num_agent: 4      # Challenge 2: ego car + 3 additional robots
```

Quick command:

```bash
cd ~/F1Tenth-Repository
sed -i "s|num_agent:.*|num_agent: 1|" src/f1tenth_gym_ros/config/sim.yaml
```
https://github.com/user-attachments/assets/06f0ddcf-cb7a-4721-b1ae-e43065b97e0a

### 4.3 Namespaces and topics of the extra cars

Robots 2 and 3 have defaults inside `gym_bridge.py`, so they work even if they are not listed in `sim.yaml`. They can be overridden in `sim.yaml` with these parameters:

| Parameter | Default |
|---|---|
| `opp2_namespace` / `opp3_namespace` | `opp2_racecar` / `opp3_racecar` |
| `opp2_odom_topic` / `opp3_odom_topic` | `odom` (published as `<namespace>/odom`) |
| `opp2_scan_topic` / `opp3_scan_topic` | `opp2_scan` / `opp3_scan` |
| `opp2_drive_topic` / `opp3_drive_topic` | `opp2_drive` / `opp3_drive` |

### 4.4 Starting positions (Challenge 2)

The ego car starts at the **rear** of the formation, and each robot is placed **5 m** apart along the centre line of the track. There are two ways to set this.

Put the poses in `sim.yaml`. With the ego at `(0, 0)` and heading `θ = 1.19 rad`, an exact 5 m spacing along the heading is:

```yaml
num_agent: 4        # ego + 3 additional robots

# Ego car (rear of the formation)
sx: 0.0
sy: 0.0
stheta: 1.20

# Robot 1: 5 m ahead of ego
sx1: 1.86
sy1: 4.64
stheta1: 1.19

# Robot 2: 5 m ahead of robot 1 (10 m from ego)
sx2: 3.72
sy2: 9.28
stheta2: 1.19

# Robot 3: 5 m ahead of robot 2 (15 m from ego)
sx3: 5.57
sy3: 13.93
stheta3: 1.19
```

Rule for any other start: `x_k = x_0 + 5·k·cos θ`, `y_k = y_0 + 5·k·sin θ` for robot `k = 1, 2, 3`.
Use the **Publish Point** tool in RViz to read coordinates on the map, and check in RViz that no car starts inside a wall.


<!-- TODO(video): place the 4 cars 5 m apart with the ego car at the very back -->

---

## 5. Challenge 1 – Static Obstacles

**Goal:** complete 10 consecutive laps on the track with 5 obstacles, without any collision.

### Step 1 – Launch the simulator (Terminal 1)

```bash
cd ~/F1Tenth-Repository
colcon build --packages-select f1tenth_gym_ros
source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```
RViz opens and shows the track with the obstacles and the car.

<!-- TODO(video): start the simulator with the 5-obstacle map, RViz shows it correctly -->

### Step 2 – Run the controller (Terminal 2)

```bash
cd ~/F1Tenth-Repository
colcon build --packages-select lidar_test
source install/setup.bash
ros2 run lidar_test autonomous_drive
```
<img width="1920" height="1080" alt="CHA1_fin_10laps" src="https://github.com/user-attachments/assets/3f40bda2-6339-4a3a-9a9f-609e98be71cd" />

The terminal prints the lap timer:

```
==================================================================
 F1TENTH LAP TIMER | target: 10 laps | odom: /ego_racecar/odom
==================================================================
 Lap  1 | Time  xx.xxx s | Peak x.xx m/s | Lowest x.xx m/s
 ...
```

When 10 laps are completed, the car stops automatically and prints a summary table (best lap, average lap time).

To check for collisions, watch Terminal 1: any collision is logged as `COLLISION: ego_racecar`. No such line during the 10 laps means a clean run.

For example with only 1 laps (Instruction changing number of laps includes in this video):

https://github.com/user-attachments/assets/40b258ae-5102-49ca-acb2-54881eded37f

---

## 6. Challenge 2 – Dynamic Obstacles (Overtaking)

**Goal:** the ego car starts behind 3 robots (5 m apart), overtakes them treating them as moving obstacles, and completes 10 consecutive laps without collision. Both the ego car and the robots use the controller developed in the first part of the project.

### Step 1 – Set up the simulator

Select the map and set 4 agents (the start poses are in `sim.yaml`, see [Section 4.4](#44-starting-positions-challenge-2)):

```bash
cd ~/F1Tenth-Repository
sed -i "s|map_path:.*|map_path: '$(pwd)/src/f1tenth_gym_ros/maps/Zandvoort_map_obtacles'|" src/f1tenth_gym_ros/config/sim.yaml
sed -i "s|num_agent:.*|num_agent: 4|" src/f1tenth_gym_ros/config/sim.yaml
colcon build
source install/setup.bash
```

### Step 2 – Launch the simulator (Terminal 1)

```bash
cd ~/F1Tenth-Repository
source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

RViz should show **4 cars** (ego + 3 robots). The bridge prints a `Sim chua chay: dang cho lenh drive tu [...]` warning (waiting for drive commands). This is expected until Step 3 is launched.

### Step 3 – Launch the race (Terminal 2)

Instead of `ros2 run`, use the 4-car launch file:

```bash
source ~/F1Tenth-Repository/install/setup.bash
ros2 launch ~/F1Tenth-Repository/src/lidar_test/lidar_test/race4.launch.py
```
<img width="1920" height="1080" alt="image" src="https://github.com/user-attachments/assets/7df00021-92f7-4ddd-ac8a-ca82b2f52b6e" />

`race4.launch.py` starts **4 instances of the same controller** (`autonomous_controller.py`, algorithm unchanged), one per car. Each instance gets its own node name, remapped `/scan` and `/drive` topics, and its own odometry topic through ROS parameters:

| Car | Node | Max speed | Safety margin |
|---|---|---|---|
| Ego | `ego_controller` | 9.0 m/s | 0.29 (default) |
| Robot 1 | `opp1_controller` | 5.0 m/s | 0.12 |
| Robot 2 | `opp2_controller` | 5.5 m/s | 0.12 |
| Robot 3 | `opp3_controller` | 6.0 m/s | 0.12 |

Design notes:
- If you want to set the velocity for each cars, go to `/home/cotac05/F1Tenth-Repository/src/lidar_test/race4.launch.py` then you can see:
```
EGO_MAX_SPEED = 9.0
OPP1_MAX_SPEED = 5.0
OPP2_MAX_SPEED = 5.5
OPP3_MAX_SPEED = 6.0
```
you can change it according to your will. `Caution: some collisions might happen when the velocities were changed, because the cars can overtake in narrow gap and make other hit the track.`
- The robots are intentionally **slower** than the ego car, so the ego car can really overtake them. The cars in front are slightly faster than the ones behind, so the robots do not catch up with each other in tight corners.
- The robots use a smaller `safety_margin`, so they do not swerve aggressively into the wall when the ego car passes close beside them.
- All 4 cars publish their lap results to `/race/events`, and only the ego instance draws the shared race dashboard (position, lap, last/best time, speed, status). The robot instances print nothing.
- `race4.launch.py` looks for `autonomous_controller.py` **in the same folder**. If the file is somewhere else, set the path first:
  ```bash
  export CONTROLLER_PATH=/path/to/autonomous_controller.py
  ```
HOW TO FIX WHEN THERE IS ONLY 1 CAR:

https://github.com/user-attachments/assets/e4c2a1d4-554b-4fe9-8f56-6760f06edd2c

<!-- TODO(video): run race4.launch.py, 4 cars start, the ego car overtakes the 3 robots, leaderboard in the terminal -->

### Result

The race finishes when all cars complete 10 laps. The dashboard shows the final ranking and lap log. In Terminal 1, a clean run has no `COLLISION: ...` line for the ego car.

https://github.com/user-attachments/assets/a3a8c2d4-1684-44d5-96e0-3af953873e7f

**When the race is finished:**

<img width="1920" height="1080" alt="Screenshot from 2026-12-06 21-14-28" src="https://github.com/user-attachments/assets/35da5f6f-ba57-4589-be7a-b8419d14c544" />

---

## 7. Recording Rosbag Files

Create a new folder and save all recordings inside it:

```bash
mkdir -p ~/F1Tenth-Repository/rosbags
cd ~/F1Tenth-Repository/rosbags
```

Start recording **before** launching the controller (use a third terminal):

```bash
source ~/F1Tenth-Repository/install/setup.bash
cd ~/F1Tenth-Repository/rosbags

# Challenge 1
ros2 bag record -o challenge1_static /scan /drive /ego_racecar/odom

# Challenge 2
ros2 bag record -o challenge2_dynamic /scan /drive /ego_racecar/odom \
  /opp_drive /opp2_drive /opp3_drive \
  /opp_racecar/odom /opp2_racecar/odom /opp3_racecar/odom /race/events
```

Stop recording with `Ctrl + C` after the 10 laps are finished. Check the result:

```bash
ros2 bag info challenge1_static
ros2 bag info challenge2_dynamic
```

To record every topic, use `ros2 bag record -a -o <name>` instead.

Expected content of the folder:

```
rosbags/
├── challenge1_static/
│   ├── challenge1_static_0.db3
│   └── metadata.yaml
└── challenge2_dynamic/
    ├── challenge2_dynamic_0.db3
    └── metadata.yaml
```

<!-- TODO(video): create the rosbags folder, record while the cars run, check with ros2 bag info -->

---

## 8. Controller Tuning

Parameters can be changed live without restarting (the node name is `disparity_controller` for Challenge 1; in the race the nodes are `ego_controller`, `opp1_controller`, `opp2_controller`, `opp3_controller`):

```bash
ros2 param set /disparity_controller max_speed 5.0
ros2 param set /disparity_controller target_laps 10
```

Main parameters:

| Parameter | Meaning |
|---|---|
| `max_speed` | Upper speed limit (m/s) |
| `car_width`, `safety_margin` | Safety bubble around disparities (larger = safer, narrower gaps) |
| `disparity_threshold` | Range jump (m) treated as an obstacle edge |
| `lat_accel` | Cornering speed limit |
| `decel`, `front_decel`, `stop_dist` | Braking behaviour in front of obstacles |
| `target_laps` | Number of laps before the car stops (default 10) |
| `odom_topic` | Odometry topic for the lap timer (default `/ego_racecar/odom`) |

For overtaking, increasing `safety_margin` reduces collisions with robots, while decreasing it allows passing through narrower gaps.

---

## 9. Troubleshooting

| Problem | Cause / Fix |
|---|---|
| Only **2 cars** appear in RViz with `num_agent: 4` | The base simulator files are still being used. Re-run the `cp -r .../src/* ~/F1Tenth-Repository/src/` step from [Installation](#2-installation), then `colcon build` and `source install/setup.bash`. Check the log line `GymBridge started with 4 agent(s)`. |
| A car is simulated but has no model in RViz | Its `RobotModel` display points to the wrong *Description Topic*. Each car needs its own: `/ego_robot_description`, `/opp_robot_description`, `/opp2_robot_description`, `/opp3_robot_description`. Make sure `gym_bridge.rviz` and `gym_bridge_launch.py` from this repository were copied. |
| RViz shows `Frame [map] does not exist` and the RobotModel displays are red | The simulation has not started stepping yet: the bridge is waiting for drive commands from every car. Launch the controllers (`race4.launch.py`), or set `num_agent: 1` for Challenge 1. |
| Car does not move and the bridge repeats `Sim chua chay: dang cho lenh drive tu [...]` | `num_agent` is greater than 1 but the listed cars receive no commands. Set `num_agent: 1`, or launch `race4.launch.py` so every car gets drive commands. |
| `ValueError: num_agents should be between 1 and 4` | `num_agent` in `sim.yaml` is 0 or greater than 4. |
| `auto_place=True nhung waypoint_file dang rong` | `auto_place: true` but `waypoint_file` is empty. Set the path to the raceline CSV or set `auto_place: false`. |
| Warning `Ego cach raceline X m` | The ego start `sx, sy` is far from the raceline; move it closer so the robots are placed on the track. |
| `ModuleNotFoundError: transforms3d` / `gym` | Install the dependencies: `pip3 install transforms3d` and the F1Tenth Gym from the base repository tutorial. |
| `No executable found` | Use `autonomous_drive` (name in `setup.py`), not `autonomous_controller`. Rebuild with `colcon build` after editing `setup.py`. |
| Map did not change | Run `colcon build` and `source install/setup.bash` again after editing `sim.yaml`. |
| `ros2 topic hz /scan` prints nothing | The simulator is not running (frozen or not launched). |
| `RCLError: publisher's context is invalid` after `Ctrl + C` | Harmless: the node tries to publish a final stop command while shutting down. |
| Car stops immediately | No `/scan` for more than `scan_timeout` (0.5 s) makes the safety watchdog publish speed 0. |

---

## Result for both Challenges:
##**Challenge 1:** [1 car avoids 5 obstacles assigned track](https://youtu.be/RiXTXVYDlP4)

<img width="1920" height="1080" alt="CHA1_fin_10laps" src="https://github.com/user-attachments/assets/296981f0-aed1-446c-b32f-ffb4649e6963" />








##**Challenge 2:** [4 cars overtake in  obstacles assigned track](https://youtu.be/tOIjRLXh9Oo)

[**Close shot of Ego car overtakes other cars**](https://youtu.be/09xPK0CjIT8)

<img width="1920" height="1080" alt="Screenshot from 2026-12-06 21-14-28" src="https://github.com/user-attachments/assets/a196aa59-ff00-452c-9e3a-00d553ec2843" />


**Rosbag files (2 GB, zipped):** [Download from Google Drive](https://drive.google.com/file/d/1aTBmMM1brMlv6gthJRrX16oHWPhCGHSy/view?usp=sharing)

## Acknowledgements

- [F1Tenth](https://f1tenth.org/) and [widegonz/F1Tenth-Repository](https://github.com/widegonz/F1Tenth-Repository) for the simulator. `gym_bridge.py` is derived from the original bridge by Hongrui Zheng (MIT License) and extended to 4 cars.
- The Disparity Extender idea comes from the F1Tenth community and is adapted here with curvature-based speed planning.

## Author

Hung Nguyen – Autonomous Vehicles course, Final Project.

## License

MIT License (see `LICENSE`).
