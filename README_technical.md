# CIKA - Autonomous Mobile Manipulation Robot (AMMR) for Waste Collection and Sorting

Cika is a skid-steer mobile robot with a 6-DOF arm (five joints and a gripper)
and an OAK-D Lite camera.
It explores a building on its own, detects plastic and paper waste on the floor,
drives up to it, picks it up and sorts it into one of two bins on its back.
It runs on ROS 2 Humble: Nav2 and slam_toolbox for navigation, MoveIt 2 for
the arm, and Ignition Gazebo Fortress for simulation.

### Contents

1. [Overview](#1-overview)
2. [Quick start (simulation)](#2-quick-start-simulation)
3. [Running in simulation](#3-running-in-simulation)
4. [Running on the physical robot](#4-running-on-the-physical-robot)
5. [How it works](#5-how-it-works)
6. [Known limitations](#6-known-limitations)
7. [Tools](#7-tools)

## 1. Overview

### Project structure

```
cika_ws/src/
├── cika_description/        # URDF, meshes, ros2_control config, warehouse world
├── cika_bringup/            # Top-level launch files, sim-only helper nodes
├── cika_navigation/         # Nav2, slam_toolbox, AMCL
├── cika_manipulator/        # MoveIt 2 config, task_server (pick / drop / rest)
├── cika_perception/         # Waste detection (YOLOv8 on the OAK-D Lite)
├── cika_task_manager/       # Mission state machine and exploration
├── cika_hardware/           # ros2_control hardware interface for the base
└── cika_hardware_arm/       # ros2_control hardware interface for the arm
```

### Build

```bash
cd cika_ws
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

## 2. Quick start (simulation)

The whole mission (explore, detect, drive up, pick, sort into a bin) runs with
one launch:

```bash
ros2 launch cika_bringup cika_full_sim.launch.py mode:=slam mission:=true gui:=true
```

Gazebo and RViz open, and after about 25 s the robot starts working. The
warehouse has three cans (plastic, bin 1), two cartons (paper, bin 2) and one
non-recyclable item, which is never picked. Follow progress with:

```bash
ros2 topic echo /cika/task_state        # IDLE, EXPLORING, NAVIGATING, ... FINISHED
```

The task manager logs every decision: target found, approach direction, pick
position, "Done: plastic is in its bin (1 of 3)", or why it gave up on a target.
Once it has looked at the whole warehouse, it drives back to where it started
and logs a summary:

```
FINISHED after 20.3 min | bin 1 (plastic): 3, bin 2 (paper): 2 | targets given up on: 0
```

A full run takes about 20 minutes of sim time.

## 3. Running in simulation

Launch arguments of `cika_full_sim.launch.py`:

| Argument | Default | Meaning |
|---|---|---|
| `mode` | `slam` | `slam` (build a map) or `navigation` (AMCL on a saved map) |
| `gui` | `false` | show the Gazebo window |
| `map` | `~/cika_maps/cika_map.yaml` | map for `mode:=navigation` |
| `rviz` | `true` | start RViz |
| `mission` | `false` | add the arm, the sim detector and the task manager |

### Build a map

Mapping uses slam_toolbox. Maps are kept outside the repo, in `~/cika_maps/`.

```bash
ros2 launch cika_bringup cika_full_sim.launch.py mode:=slam gui:=true
```

Drive the robot around the warehouse with **2D Goal Pose** in RViz (Nav2 runs
in SLAM mode too) or with teleop. Once the map covers the area, save it from a
second terminal while the sim is still running:

```bash
mkdir -p ~/cika_maps
ros2 run nav2_map_server map_saver_cli -f ~/cika_maps/cika_map \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0
```

`save_map_timeout:=10.0` is needed; the default 2 s timeout often fails before
the first map message arrives.

> **Note:** saving again overwrites `~/cika_maps/cika_map.*`. Copy the old files
> first, or save under a different name, if you want to keep a good map.

### Navigate on a saved map

```bash
ros2 launch cika_bringup cika_full_sim.launch.py mode:=navigation gui:=true
# or with a different map:
ros2 launch cika_bringup cika_full_sim.launch.py mode:=navigation map:=~/cika_maps/other_map.yaml
```

AMCL starts at pose (0, 0, 0), which is where the robot spawns. If the robot
starts elsewhere, set its pose with **2D Pose Estimate** in RViz before sending
goals. If the map file is missing, the launch prints a hint and Nav2 will not
localize.

### Waste collection mission

```bash
ros2 launch cika_bringup cika_full_sim.launch.py mode:=slam mission:=true gui:=true
# without RViz:
ros2 launch cika_bringup cika_full_sim.launch.py mode:=slam mission:=true rviz:=false
```

`mission:=true` adds, on top of the SLAM/navigation stack:

| Node | Starts after | What it does |
|---|---|---|
| `move_group` + `task_server` (`cika_manipulator`) | 15 s | MoveIt 2 and the arm action server |
| `sim_waste_detector` (`cika_bringup`) | 15 s | stand-in for the YOLO detector, see [Sim-only helpers](#sim-only-helpers-cika_bringup) |
| `task_manager_node` (`cika_task_manager`) | 25 s | the mission state machine, see [Task manager](#task-manager) |

The robot starts exploring as soon as Nav2 and the arm are up. It finishes
when both bins are full or it has looked at the whole map once, then returns to
its start. With `finish_when_done: false` in `task_manager.yaml` it patrols
instead, revisiting the floor until stopped.

### Running parts separately

```bash
# YOLOv8 detector on the simulated OAK-D Lite (instead of sim_waste_detector)
ros2 launch cika_perception perception.launch.py backend:=sim use_sim_time:=true

# Task manager on its own
ros2 launch cika_task_manager cika_task_manager.launch.py use_sim_time:=true
```

## 4. Running on the physical robot

### Base, navigation and perception

``` bash
# Teleop only (default)
ros2 launch cika_bringup cika_real.launch.py

# Compute launch
ros2 launch cika_bringup cika_compute.launch.py 

# SLAM — build a map
ros2 launch cika_navigation cika_nav.launch.py mode:=slam use_sim_time:=false

# Save the map (from another terminal, while SLAM is running)
ros2 run nav2_map_server map_saver_cli -f ~/cika_maps/cika_map \
  --ros-args -p save_map_timeout:=10.0

# Navigation — autonomous with saved map (default ~/cika_maps/cika_map.yaml)
ros2 launch cika_navigation cika_nav.launch.py mode:=navigation use_sim_time:=false map:=~/cika_maps/cika_map.yaml

# Perception: YOLOv8 inference on the physical OAK-D Lite
ros2 launch cika_perception perception.launch.py backend:=hardware use_sim_time:=false

# Task manager
ros2 launch cika_task_manager cika_task_manager.launch.py use_sim_time:=false
```

## 5. How it works

### Navigation stack

Mapping uses slam_toolbox; navigation uses Nav2 with AMCL on a saved 2D map
(`.pgm` + `.yaml`).

- **Velocity:** Nav2 controller → `/cmd_vel_nav` → velocity_smoother →
  `/skid_steer_controller/cmd_vel_unstamped`. The behavior server (spin, back
  up) publishes straight to the same topic.
- **Odometry:** the EKF (`ekf_sim.yaml`) fuses wheel velocity with yaw rate from
  the IMU, because the wheels slip on in-place turns. Nav2 reads
  `/odometry/filtered`.
- **Obstacles:** the costmaps use the filtered lidar (`/scan`) and the OAK-D
  point cloud (`/oak/stereo/points`). The camera sees low objects that the lidar
  misses, but only from about 1 m ahead of the robot.
- **Footprint:** `[[0.30, 0.34], [0.30, -0.34], [-0.33, -0.34], [-0.33, 0.34]]`
  around `base_footprint`, which sits between the wheels. The lidar self-filter
  polygon (`laser_filter.yaml`) covers the same body.

### Perception

Perception runs in a single Python node, `inference_node` (DepthAI v3):

- **Detection:** a fine-tuned YOLOv8 model (`taco_v2.blob`, two classes: plastic and paper) runs on the OAK-D Lite's on-board VPU. The node decodes the raw output on the host with a 0.5 confidence threshold and 0.5 IoU non-maximum suppression.
- **3D position:** stereo depth is aligned to the RGB camera. For each detection, the node takes the median of the valid depth values (0.1 to 8 m) inside the bounding box and back-projects the box centre using the camera intrinsics read from the device calibration. Positions are expressed in `oak_rgb_camera_optical_frame`.
- **Topics:** detections are published on `/cika/perception/waste_detections` (`WasteDetectionArray`), the annotated image on `/cika/perception/image_raw/compressed`, and raw RGB, depth and camera info under `/oak/`.
- **Control:** inference is off at startup. Toggle it with a service call:

```bash
ros2 service call /cika/perception/set_inference_active std_srvs/srv/SetBool "{data: true}"
```

> **Note:** on the Raspberry Pi the camera streams at 10 fps and the node polls at 10 Hz.

A debug image with bounding boxes and labels is published on `/cika/perception/debug_image` whenever a subscriber is present.

> **Note:** `backend:=sim` and `backend:=hardware` load different parameter configs
> (`perception_sim.yaml` / `perception_hardware.yaml`) — inference rate is 5 Hz in
> sim and 2 Hz on hardware to stay within RPi 4B CPU limits.

### Task manager

`task_manager_node` (`cika_task_manager`) runs the mission. It needs Nav2
(`navigate_to_pose`, `spin`, `drive_on_heading`, `backup`), the arm's
`task_server` action, the `map` frame and the detections on
`/cika/perception/waste_detections`. It waits until all of them are up.
Parameters are in `cika_task_manager/config/task_manager.yaml`.

```
IDLE ⇄ EXPLORING
  └─detection─▶ NAVIGATING ─▶ ALIGNING ─▶ REFINING ─▶ APPROACHING ─▶ PICKING ─▶ IDLE
(both bins full, or the whole map looked at) ─▶ RETURNING ─▶ FINISHED
```

- **IDLE**: takes the nearest confident plastic or paper detection. Its position
  is transformed from the camera into the `odom` frame and stored. From then on
  the robot works from that stored point, because the level camera loses sight of
  a floor object about 0.95 m away, before the robot is close enough to pick it.
  The target is kept in `odom`, not `map`, because SLAM corrections move map
  points by up to 0.5 m.
- **EXPLORING**: with no target for 3 s, drives to the spot chosen by the
  explorer and turns a full circle there to look around (see
  [Exploration](#exploration)). A detection on the way stops the robot. It looks
  again standing still, then takes the target, or explores on if the object
  isn't confirmed.
- **NAVIGATING**: Nav2 drives to a standoff point 1.3 m short of the object,
  facing it. The approach direction is the one nearest to straight from the
  robot along which the robot's footprint stays clear of the global costmap all
  the way in to the pick point. Waste next to a wall or a rack is approached
  from its open side.
- **ALIGNING**: Nav2 stops within 25 cm and 29°, so the robot turns to face the
  object and corrects to 1.3 m with Nav2's spin, drive and back-up behaviours.
- **REFINING**: stands still and takes the median of the detections over 1.5 s.
  If the object isn't seen, the target is dropped rather than picked blind.
- **APPROACHING**: turns and drives straight until the object is 0.50 m ahead
  of `base_footprint` and 4 cm left of centre (the turntable's range starts at
  straight ahead, so an object right of centre would cost it a full turn).
- **PICKING**: transforms the stored point into `base_link` and runs the arm:
  task 3 (pick at x, y, z), then task 1 or 2 (drop into bin 1 for plastic, bin 2
  for paper), then task 4 (rest). Afterwards both costmaps are cleared: the
  depth camera marked the object from afar, and up close it is below the
  camera's view, so the mark would never clear on its own.

- **RETURNING / FINISHED**: the robot drives back to where it started, parks,
  and logs how many items went into each bin and how many targets it gave up on.

Each bin holds `bin_capacity` items (3 by default). Once a bin is full, waste of
that type is left where it is. A target that fails (Nav2, approach, or pick) is
ignored around where it was last seen for 120 s. Labels other than plastic and
paper are never picked.

### Exploration

`explorer.py` (`cika_task_manager`) chooses where to look next. The map is
divided into 1 m cells, and the explorer remembers when the camera last looked
at each one (within 0.9–3.5 m and the 69° field of view, not hidden behind an
obstacle). A cell is worth visiting if it is free floor the camera hasn't looked
at yet, or unmapped space next to free floor that it has never looked at. When
patrolling (`finish_when_done: false`), free floor is worth visiting again 300 s
after it was last looked at. The next spot is the one from which the most such
cells are in view, minus one cell per metre of travel. A spot with fewer than
4 m² of such floor in view isn't worth the trip; when no spot is left, the whole
map has been looked at. It must be at least 0.8 m from obstacles and reachable
through gaps wider than the robot, so it is never inside the rack aisles. Spots
Nav2 fails to reach are skipped for 120 s, along with anything within 1.5 m of
them. Set `explore: false` to turn exploration off.

### Arm (task_server)

`task_server` (`cika_manipulator`) is the `RobotarmTask` action server: task 3
picks at an (x, y, z) in `base_link`, tasks 1 and 2 drop into bin 1 or 2, and
task 4 returns to rest. It plans with MoveIt 2.

- The turntable joint's range is 0 to 2π, with straight ahead at 0. The pick
  solver wraps negative yaw seeds into that range, or objects right of centre
  are unreachable.
- Arm moves are retried up to 3 times when planning fails, so a random planning
  failure doesn't leave the arm out of its rest pose.

### Sim-only helpers (`cika_bringup`)

- **`sim_waste_detector`**: publishes `WasteDetectionArray` on
  `/cika/perception/waste_detections` in `oak_rgb_camera_optical_frame`, the same
  topic and frame as the real `inference_node`. Positions come from Gazebo
  (`/sim/dynamic_poses`). An object is reported only if the camera could see it:
  its centre is inside the 640×480 image, it is 0.3–4.5 m away, and it is on the
  floor. Noise is 1 cm per metre of range, and confidence drops with distance.
  Use it to test the mission without the YOLO model.
- **`sim_grasp_attacher`**: Gazebo friction can't hold an object in these jaws,
  so the object is fixed to the gripper with a DetachableJoint. It is attached
  only when the object's centre is between the jaws and the jaws pushed it or
  stalled on it. It is released when the jaws open again.

## 6. Known limitations

### Simulation

- The gaps between the shelving units (0.5–0.9 m) are narrower than the robot
  (0.68 m), so Nav2 routes around the shelves, never between them.
- An in-place spin moves the robot's centre by about 0.17 m that odometry does
  not report. SLAM and AMCL correct for it.
- Localization error is 4–22 cm in testing, largest in the south-east of the
  warehouse.
- The waste objects in `warehouse_world.sdf` are light dynamic bodies, so the
  robot can push them aside if it touches them. Objects lower than the lidar and
  closer than about 1 m are invisible to the costmaps, so Nav2 can drive over one
  it hasn't seen.
- The arm is open loop and has no grasp check, so a missed pick still reports
  "Done" and counts towards the bin. In testing about 1 pick in 10 missed; the
  object stays on the floor and is picked again only if the robot comes across
  it again before the mission ends.
- Exploring takes 50–80 s per spot, including the full turn.
- Bins are never emptied: a full bin just stops that type of waste being picked.
- The mission has been tested with `mode:=slam` only.

### Physical robot

- The task manager and exploration have not been validated on the hardware yet.
  Check the detection timestamps (the inference node should stamp with the
  image time), `pick_lateral_offset`, and the gripper's open position
  (`gripper_open_position`, 1.3 rad in the sim).

## 7. Tools

### Foxglove Studio

Foxglove Studio is installed system-wide via apt and launched standalone — no ROS2 launch file is needed.

```bash
# Launch Foxglove Studio
foxglove-studio
```

Once open, connect to your running ROS2 stack via the **Foxglove WebSocket** bridge:

```bash
# Start the bridge (run this alongside your other nodes)
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

Then in Foxglove Studio, select **Open Connection → Foxglove WebSocket** and enter:
ws://<_ip_address_>:8765
