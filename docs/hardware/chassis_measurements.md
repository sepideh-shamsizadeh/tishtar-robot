# TISHTAR — Chassis & Wheel Measurements

**Project:** TISHTAR Autonomous Mobile Robot  
**Related issue:** [#17 — Robot Description & RViz Visualization](https://github.com/sepideh-shamsizadeh/tishtar-robot/issues/17)  
**Measurement date:** 18 November 2026  
**Status:** Initial measurements — some dimensions require verification

## 1. Overview

This document records the physical dimensions of TISHTAR's four-wheel mobile robot chassis.

These measurements will be used to develop the ROS 2 URDF/Xacro robot description, configure coordinate frames, and visualize the robot in RViz.

All measurements were taken manually. Dimensions are recorded in centimetres and converted to metres for ROS 2.

## 2. Chassis Dimensions

| Parameter | Measurement | Metres |
|---|---:|---:|
| Chassis longitudinal length (red line) | 24 cm | 0.240 |
| Chassis upper width (blue line) | 15 cm | 0.150 |
| Chassis middle width (green line) | 14 cm | 0.140 |
| Chassis side length (yellow line) | 23 cm | 0.230 |
| Ground to second chassis layer | 13.5 cm | 0.135 |

**Notes:**
- The chassis has curved front and rear edges and a slightly varying width.
- The initial URDF will use simplified rectangular geometry.
- Plate thickness and the precise positions of the chassis layers still need to be measured.

## 3. Wheel Dimensions

| Parameter | Measurement | Metres |
|---|---:|---:|
| Wheel outer diameter | 7 cm | 0.070 |
| Wheel radius | 3.5 cm | 0.035 |
| Wheelbase (front-to-rear centers) | 17.5 cm | 0.175 |
| Wheel track (left-to-right centers) | 22 cm | 0.220 |
| Wheel axial width | TBD | TBD |

The robot has four wheels with angled rollers (mecanum-style wheels).

For initial RViz visualization, the wheels will be approximated using cylinders. Accurate roller geometry and wheel kinematics can be modeled later if required.

## 4. Proposed ROS Coordinate System

Following ROS REP-103:

- X: Forward
- Y: Left
- Z: Up
- Right-handed coordinate system
- Distances in metres
- Angles in radians

The initial model assumes `base_link` is horizontally centered between the four wheel centers.

The robot's forward direction must be physically confirmed.

## 5. Proposed Wheel Coordinates

Assuming symmetric wheel placement:

- Half wheelbase = 0.175 / 2 = 0.0875 m
- Half track width = 0.220 / 2 = 0.1100 m

| Wheel | X (m) | Y (m) | Z (m) |
|---|---:|---:|---|
| Front left | +0.0875 | +0.1100 | TBD |
| Front right | +0.0875 | -0.1100 | TBD |
| Rear left | -0.0875 | +0.1100 | TBD |
| Rear right | -0.0875 | -0.1100 | TBD |

These positions are provisional until the forward direction, symmetry, and `base_link` vertical origin are confirmed.

## 6. Initial URDF Parameters

```xml
<xacro:property name="chassis_length" value="0.24"/>
<xacro:property name="chassis_width" value="0.14"/>

<xacro:property name="wheel_radius" value="0.035"/>
<xacro:property name="wheelbase" value="0.175"/>
<xacro:property name="wheel_track" value="0.220"/>
```

The chassis width is a simplified value for initial visualization, not the maximum measured width.

## 7. Remaining Measurements

- [ ] Chassis plate thickness
- [ ] Wheel axial width
- [ ] Vertical position of `base_link`
- [ ] Exact height of individual chassis layers
- [ ] Camera pan pivot position
- [ ] Camera tilt pivot position
- [ ] Camera optical center offset
- [ ] TF Mini LiDAR mounting position
- [ ] IMU mounting position and orientation
- [ ] Ultrasonic sensor mounting position
- [ ] Verify front direction and wheel ordering

The future 4D LiDAR will be documented separately once its mounting configuration is finalized.

## 8. Validation

The measurements will be validated against the physical robot and the initial model in RViz.

The first milestone is a simplified chassis-and-four-wheels URDF with correct overall proportions and internally consistent coordinate frames.

Any later physical changes should be reflected in this document and in the Xacro parameters.

## 9. Pan-tilt perception assembly

The Raspberry Pi Camera V2.1 (IMX219) and DFRobot TFmini share a moving bracket on the Waveshare PCA9685 Pan-Tilt HAT. The controller assigns the MG90S pan servo to channel 1 and the tilt servo to channel 0.

| Xacro property | Ruler measurement | Metres | Initial model interpretation |
|---|---|---:|---|
| `d1` | Camera to LiDAR vertical separation | 0.027 | LiDAR above camera |
| `d2` | Camera center to tilt axis | 0.020 | Camera optical center forward of the tilt axis at model zero |
| `d3` | Camera to LiDAR lateral separation | 0.004 | LiDAR to camera right by default, sign unconfirmed |
| `d4` | Camera to LiDAR depth separation | 0.005 | LiDAR farther forward by default, sign unconfirmed |
| `d5` | Chassis center to pan axis | 0.060 | Pan axis forward and laterally centered |
| `d6` | Ground to tilt axis | 0.185 | Tilt axis 0.150 m above axle-height `base_link`, after subtracting 0.035 m wheel radius |

The pan frame origin is placed at tilt-axis height. The axes intersect in the initial model because their separation is unknown. Confirm the direction of `d2`, both pivot locations, the sensor reference points and whether the sensors are parallel on the installed bracket. The servo and camera visuals approximate the nominal hardware envelopes. The bracket reuses the previous tilt visual box as a stand-in. The TFmini drawing puts the 42 mm span across the two apertures and the 15 mm height in their plane. With the aperture pair horizontal, the URDF box is X = 16 mm (depth), Y = 42 mm and Z = 15 mm. Confirm its installed orientation and the range reference point on the physical unit. [TFmini construction drawing](https://dfimg.dfrobot.com/nobody/wiki/7a3a521d6a30397f46c573afa1956393.pdf#page=10) · [MG90S envelope](https://towerpro.com.tw/product/mg90s-3/) · [Camera Module 2 dimensions](https://www.raspberrypi.com/documentation/accessories/camera.html)

### Frames and initial extrinsics

Body frames use +X forward, +Y left and +Z up. The camera optical frame uses +X right, +Y down and +Z forward, with its origin shared with `camera_link`. Positive model pan about local +Z turns the sensors left. Positive model tilt about local +Y points the sensors down. The existing controller passes increasing servo commands directly to the driver in degrees. The direction of physical motion for each installed servo and the command angle at physical zero need bench verification. The controller's 90° home is a command value. URDF limits are the existing visualization limits in radians.

```text
base_footprint
└── base_link
    ├── four wheel links
    └── pan_base_link
        └── pan_link                    (camera_pan_joint, +Z)
            └── tilt_link               (camera_tilt_joint, +Y)
                ├── camera_link
                │   └── camera_optical_frame
                └── lidar_link
```

The homogeneous transform maps points from `lidar_link` into `camera_optical_frame`. Both sensor mounts are fixed to the same tilt link, so this transform is independent of pan and tilt.

```text
T_camera_lidar =
[ 0  -1   0    sx * 0.004 ]
[ 0   0  -1        -0.027 ]
[ 1   0   0    sz * 0.005 ]
[ 0   0   0         1     ]
```

Set `lidar_optical_x_sign` (sx) and `lidar_optical_z_sign` (sz) to +1 or -1 in the Xacro after checking the mounting. Both default to +1.

### Local RViz and TF inspection

Run from the repository root on a Jazzy workstation with RViz and `ros-jazzy-joint-state-publisher-gui` installed. Use a separate ROS domain from the robot while running the demo.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select tishtar_description
source install/setup.bash
export ROS_DOMAIN_ID=17
ros2 launch tishtar_description display.launch.py use_gui:=true use_rviz:=true
```

Move the two camera joint sliders. The bracket, camera and TFmini should rotate together. For a headless zero-pose demo, omit both options. In a second terminal with the same overlay and ROS domain, inspect the tree and transforms.

```bash
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo camera_optical_frame lidar_link
ros2 run tf2_ros tf2_echo base_link lidar_link
```

The first echo should stay constant as either joint moves. The second should follow the sliders.

### Real robot

Use the Pi console or SSH into the Pi. Source Jazzy and the built workspace on both machines. Set the same ROS domain and allow DDS discovery across the robot network. Use a single robot_state_publisher for these frames. If one already runs on the Pi, open RViz directly on the workstation. Otherwise the first command below starts it locally. The second command is for the existing continuous UART node on the Pi, with exclusive access to the TFmini serial port.

```bash
ros2 launch tishtar_description display.launch.py use_demo_joints:=false use_rviz:=true
# Alternatively, when robot_state_publisher is already running on the Pi:
rviz2 -d "$(ros2 pkg prefix --share tishtar_description)/rviz/tishtar.rviz"

# On the Pi, if the TFmini stream is not already running:
ros2 run tishtar_sensors tfmini_node --ros-args -p frame_id:=lidar_link
```

If the TFmini node already runs with its default `tfmini_link` frame, set `frame_id:=lidar_link` in its startup configuration and restart that instance. Check discovery and the message header with `ros2 topic list -t` and `ros2 topic echo /sensors/tfmini/range --once --qos-reliability best_effort`. RViz subscribes to that single-point Range stream with best-effort QoS. Rendering range data in `base_footprint` requires the moving TF chain at the range message timestamp.

The description launch leaves servo control to the existing controller. Demo publishers use `/tishtar_demo/joint_states` and hardware mode subscribes to `/joint_states` with demo publishers disabled. The MG90S assembly has no position feedback. `/camera/pan_tilt/commanded_state` carries servo commands expressed in radians of servo travel. Hardware-mode moving TF needs model-relative states from a future calibrated estimate or measurement source. Leave the raw command topic separate.

The repository's IMX219 Picamera2 path captures images for the bench diagnostic. ROS Image and CameraInfo publishing are pending. When a ROS camera source is available, use `ros2 topic list -t` to select its Image topic in RViz and enable Camera Image. Enable Camera with CameraInfo when the matching calibrated CameraInfo stream is also available. Both messages should use `camera_optical_frame`.

### Future calibration

Keep calibrated results, fit conditions and uncertainty separate from the ruler measurements. Calibrate IMX219 intrinsics and distortion for the selected capture mode, TFmini range bias and uncertainty, camera–LiDAR extrinsics, servo zeros, direction, scale and backlash, the 3D rotation axis geometry, and sensor/joint timestamp synchronization. The initial model supplies nominal geometry for those measurements.
