# Cika: An Autonomous Mobile Manipulator for Waste Collection and Sorting

![cika](/static/cika.jpeg)

▶ [Watch the full end-to-end demo on YouTube](https://youtu.be/yHWuX5piMto): mapping, saving the map, then the autonomous mission (simulation)

## The problem

Waste gets mixed at the point of disposal, plastic and paper end up in the same bin, which kills recycling before it starts. Fixing that manually means more staff hours and more exposure to unsorted waste. Stationary smart bins don't help because they can't go collect litter that never made it into a bin, and most mobile waste robots on record either navigate or sort, not both, and almost none run on renewable power.

Cika is a 4WD skid-steer mobile robot with a 6-DOF arm that finds waste, classifies it as paper or plastic, picks it up, and sorts it.

## System overview

2 subsystems, one control loop:

- **Mobile base**: skid-steer drivetrain, RPLIDAR C1 for 360° scanning, OAK-D Lite for RGB-D and onboard neural inference
- **Manipulator**:  6-DOF serial arm (MG966R servos + a NEMA-17 stepper for base yaw), driven by a PCA9685 PWM controller

Control is split hierarchically: a Raspberry Pi runs ROS2 (Nav2, SLAM Toolbox, MoveIt2, perception), and talks over serial UART to two ESP32s, one for the drivetrain, one for the arm,  which handle the low-level PWM.

A task manager ties perception, navigation, and manipulation together. With nothing in view, the robot explores on its own, heading for the parts of the floor it hasn't looked at recently. When it spots waste, it drives to a point 1.3 m away and measures the object again while standing still, because one look from a moving robot isn't accurate enough. It then drives straight in until the object is within reach and hands the position to the arm, which picks it up and drops it in the plastic or the paper bin.

![cika](/static/ammr.png)

![cika](/static/cika_mobile_base_and_arm.png)

## Engineering decisions that mattered

**SLAM Toolbox over RTAB-Map.**: I ran RTAB-Map on the robot first, with visual odometry from the OAK-D Lite fused with the wheel encoders and the IMU. It was too heavy for the Raspberry Pi 4B alongside Nav2, MoveIt2 and perception, so I switched to SLAM Toolbox, which maps from the 2D lidar alone and is much lighter. The visual odometry went with it: odometry is now wheel encoders + IMU, and the OAK-D Lite only runs the YOLO inference. That's the version that shipped.

**27+ sim iterations before the first working build.**: The design phase bounced between Gazebo and Fusion360 then model in Fusion, test the kinematics and drive behavior in Gazebo, find what breaks, go back. That loop is why the final chassis and arm geometry actually match what the drivetrain and manipulator can do, instead of looking right in CAD and failing on hardware.

**Porting the OAK-D Lite pipeline from depthai v2 to v3.**: Not a design choice so much as a forced one, v2 had USB power issues and device crashes that weren't going away. Then I changed to v3 port which meant re-debugging the perception pipeline from scratch, including API breakages that weren't documented anywhere I could find.

**Serial UART instead of micro-ROS for the ESP32s.** micro-ROS was the original plan for the drivetrain and arm controllers. It didn't hold up reliably enough on the Pi ↔ ESP32 link, so I moved both to a plain serial bridge instead, simpler, and it's what's running on the final hardware.

**IMU sign convention (REP-103).** A small thing that cost real debugging time: getting the IMU's axis conventions to actually match ROS's REP-103 standard before the EKF fusion would converge properly.

## What the numbers actually say

I'm including the full metrics table rather than just the highlights, because the gaps are more informative than the wins.

| Metric | Expected | Actual | Deviation |
|---|---|---|---|
| Navigation success rate | 100% | 58.3% | 41.7% |
| Wireless power transfer efficiency | 71.4% | 64.3% | 9.9% |
| Localization accuracy | 0.05 m | 0.15 m | +0.10 m |
| Positional repeatability | ±0.05 m | ±0.112 m | +0.062 m |

The object-detection mAP@0.5 is 38.9%. The confusion matrix below shows per-class results: the model misses a large share of objects, paper in particular, so detection quality limits how many items the arm gets to attempt.

The navigation numbers are the honest weak point: 58.3% goal success rate against a mean heading error of 16.7° and localization error of 0.15 m. That traces mainly to skid-steer drivetrain slip and asymmetry feeding odometry drift. The Nav2 + SLAM Toolbox stack worked with the odometry it was given, but the odometry itself wasn't good enough. The root causes are mechanical (wheel bearings, motor bracket tolerances) as much as they are a localisation problem.

![cika](/static/cika_training_curves.png)
![cika](/static/cika_occupancy_grid.png)
![cika](/static/cika_normalized_confusion_matrix.png)

## Simulation

https://github.com/user-attachments/assets/77a6f2be-dda4-4028-a778-5c80f3a1b549

Full end-to-end run on YouTube (mapping → saving the map → autonomous mission, 7 min):

[![Cika end-to-end demo on YouTube](/static/cika_youtube_thumbnail.jpg)](https://youtu.be/yHWuX5piMto)

Since the hardware trials, the full loop runs end to end in Gazebo. The robot explores a warehouse, finds all five waste items, including the ones that start out of view, and sorts each into the right bin. Picks land within about 2 cm of the object's true position. Each bin has a set capacity; once the robot has looked at the whole warehouse (or both bins are full) it drives back to where it started and reports what it collected. A full run takes about 20 minutes of sim time. Getting there meant fixing problems that apply to the real robot too: waste next to a wall or a shelf is now approached from its open side, and the target is tracked in the odometry frame because SLAM corrections were moving it by up to half a metre. This version hasn't been tested on the hardware yet.

## Stack

ROS2 Humble · Nav2 · SLAM Toolbox · MoveIt2 · YOLOv8 · OAK-D Lite (depthai v3) · RPLIDAR C1 · Extended Kalman Filter sensor fusion · Raspberry Pi 4B · ESP32 · ONNX / OpenVINO
