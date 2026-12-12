# MCT443 Autonomous Lane-Following Robot (ROS 2 Jazzy)

Differential-drive robot that follows a two-lane track with a camera and changes lane to pass
obstacles detected by three ultrasonic sensors (plus the ZED depth image). The **same nodes and
topics** run in Gazebo Harmonic and on the real robot; only the launch `mode` and its YAML differ.

| | Simulation | Real robot |
|---|---|---|
| Computer | Ubuntu 24.04 laptop | Jetson Orin Nano |
| Camera | Gazebo RGB + depth camera (90 x 60 deg) | ZED Mini (left image + depth; its IMU is **not** used) |
| Base | Gazebo DiffDrive | ESP32 (micro-ROS over USB) → L298N → 2 rear 25GA370 encoder motors |
| IMU | Gazebo IMU | BNO085 on the ESP32 (game rotation vector) |
| Sonars | 3 narrow ray cones | 3 x HC-SR04 on the ESP32 |

## Quick start (simulation)

```bash
# once
sudo apt install ros-jazzy-ros-gz ros-jazzy-robot-localization ros-jazzy-xacro ros-jazzy-rqt-graph
cd ~/Documents/mct443_ws
colcon build --symlink-install
source install/setup.bash

# run: Gazebo + full autonomy stack (robot starts driving by itself in sim)
ros2 launch mct443_bringup sim.launch.py            # = bringup.launch.py mode:=sim
ros2 launch mct443_bringup bringup.launch.py mode:=sim rviz:=true
ros2 launch mct443_bringup bringup.launch.py mode:=sim gz_extra_args:="-s --headless-rendering"   # no GUI
```

Controller services (both modes):

```bash
ros2 service call /control/start  std_srvs/srv/Trigger
ros2 service call /control/stop   std_srvs/srv/Trigger
ros2 service call /control/manual std_srvs/srv/Trigger     # then drive with:
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop
```

## Real robot (Jetson Orin Nano)

```bash
# Jetson setup, once: ROS 2 Jazzy, ZED SDK + zed-ros2-wrapper, micro-ROS agent
#   https://github.com/stereolabs/zed-ros2-wrapper
#   https://github.com/micro-ROS/micro_ros_setup  (ros2 run micro_ros_setup create_agent_ws.sh && build_agent.sh)
# ESP32 firmware, once:  cd src/mct443_hardware/firmware/esp32_base && pio run -t upload
ros2 launch mct443_bringup robot.launch.py esp32_port:=/dev/ttyUSB0   # = bringup.launch.py mode:=robot
ros2 service call /control/start std_srvs/srv/Trigger                 # autostart is off on hardware
```

**Switching sim ↔ robot needs no code changes**: `mode:=sim` loads `config/sim.yaml` and the
Gazebo bridge; `mode:=robot` loads `config/robot.yaml`, the ZED wrapper, the micro-ROS agent and the
ESP32 base driver. Both provide the same *driver-layer* topics (`/cmd_vel`, `/wheel/joint_states`,
`/imu/data`, `/sonar/*`, camera), so perception, localization and control are identical.
Use `params_file:=/path/to/my.yaml` to try other parameters without editing the package.

## Workspace layout

```
src/
├── mct443_interfaces    custom msgs: LaneState, ObstacleState, ControllerState
├── mct443_description   URDF/xacro (all dimensions as properties), robot_state_publisher launch
├── mct443_sim           Gazebo world (generated track), ros_gz bridge, sim_sensor_adapter
├── mct443_perception    lane_detector (camera), obstacle_detector (sonars + depth)
├── mct443_localization  wheel_odometry, EKF config (robot_localization), localization_evaluator (sim)
├── mct443_control       lane_controller (pure pursuit + lane-change state machine)
├── mct443_hardware      base_driver (Jetson side) + firmware/esp32_base (PlatformIO, micro-ROS)
└── mct443_bringup       bringup/sim/robot/autonomy launch files, config/sim.yaml, config/robot.yaml, RViz
```

## Node / topic graph

```mermaid
flowchart LR
  subgraph DRV["Driver layer  (sim: gz_bridge + sim_sensor_adapter  |  robot: zed_wrapper + micro-ROS ESP32 + base_driver)"]
    CAM["/camera/image_raw<br/>/camera/camera_info"]
    DEP["/camera/depth/image_raw"]
    SON["/sonar/left|center|right"]
    IMU["/imu/data"]
    WJS["/wheel/joint_states"]
    CMD["/cmd_vel"]
  end
  LD([lane_detector]) --> LANE["/perception/lane"]
  OD([obstacle_detector]) --> OBS["/perception/obstacles"]
  WO([wheel_odometry]) --> ODW["/odom/wheel"]
  EKF([ekf_filter_node]) --> ODF["/odometry/filtered"]
  EKF -. TF odom→base_footprint .-> TF[(TF)]
  RSP([robot_state_publisher]) -. TF base_link→sensors .-> TF
  LC([lane_controller]) --> CMD
  LC --> CST["/control/state"]
  CAM --> LD
  DEP --> OD
  SON --> OD
  WJS --> WO
  WJS --> RSP
  ODW --> EKF
  IMU --> EKF
  LANE --> LC
  OBS --> LC
  ODF --> LC
  TEL["/cmd_vel_teleop"] --> LC
  TF -.-> LD
  TF -.-> OD
```

Real `rqt_graph` captured from the running simulation (`docs/rqt_graph_sim.png`):

![rqt_graph](docs/rqt_graph_sim.png)

On the robot the ESP32 side looks like this:

```mermaid
flowchart LR
  ESP[[ESP32 firmware<br/>PI wheel-speed loop 100 Hz]] -- "/esp32/wheel_ticks · /esp32/imu · /esp32/sonar" --> AG([micro_ros_agent]) --> BD([base_driver])
  BD -- "/esp32/wheel_cmd" --> AG --> ESP
  BD --> WJS["/wheel/joint_states"] & IMU["/imu/data"] & SON["/sonar/*"]
  CMD["/cmd_vel"] --> BD
```

## Interface table

Frames: `base_footprint` (ground, under rear axle) ← `base_link` (rear axle centre) ← sensors;
REP-103 axes (X forward, Y left, Z up); EKF publishes `odom → base_footprint`.

| Topic | Type | Publisher → Subscriber | Units / content | Rate (sim, measured) |
|---|---|---|---|---|
| `/camera/image_raw` | sensor_msgs/Image | driver → lane_detector | rgb8 640x360 (robot: ZED left rectified) | 13.9 Hz |
| `/camera/camera_info` | sensor_msgs/CameraInfo | driver → lane_detector | intrinsics | 13.9 Hz |
| `/camera/depth/image_raw` | sensor_msgs/Image | driver → obstacle_detector | 32FC1, metres | 9.9 Hz |
| `/sonar/{left,center,right}` | sensor_msgs/Range | driver → obstacle_detector | m, `inf` = no echo, FOV 0.26 rad, 0.02–4 m | 19.8 Hz |
| `/imu/data` | sensor_msgs/Imu | driver → ekf | quaternion, rad/s, m/s², frame `imu_link` | 98 Hz |
| `/wheel/joint_states` | sensor_msgs/JointState | driver → wheel_odometry, robot_state_publisher | `left/right_wheel_joint` position rad, velocity rad/s | 49.6 Hz |
| `/cmd_vel` | geometry_msgs/Twist | lane_controller → driver | linear.x m/s, angular.z rad/s | 19.8 Hz |
| `/perception/lane` | mct443_interfaces/LaneState | lane_detector → lane_controller | lane id, centre offset m (+ = left), heading rad, at 0.6 m lookahead | 13.9 Hz |
| `/perception/lane/debug` | sensor_msgs/Image | lane_detector → (RViz / rqt_image_view) | bgr8 overlay | on demand |
| `/perception/obstacles` | mct443_interfaces/ObstacleState | obstacle_detector → lane_controller | distances m ahead/left/right, `blocked_ahead`, `left/right_clear` | 19.8 Hz |
| `/odom/wheel` | nav_msgs/Odometry | wheel_odometry → ekf | twist m/s, rad/s | 49.6 Hz |
| `/odometry/filtered` | nav_msgs/Odometry | ekf → lane_controller | pose m, rad | 49.6 Hz |
| `/control/state` | mct443_interfaces/ControllerState | lane_controller → dashboards | mode, lanes, commands | 9.9 Hz |
| `/cmd_vel_teleop` | geometry_msgs/Twist | teleop → lane_controller | used only in MANUAL | — |
| `/esp32/wheel_cmd` | std_msgs/Float32MultiArray | base_driver → ESP32 | [left, right] rad/s | 20 Hz (robot) |
| `/esp32/wheel_ticks` | std_msgs/Int32MultiArray | ESP32 → base_driver | [left, right] cumulative counts | 50 Hz (robot) |
| `/esp32/imu` | sensor_msgs/Imu | ESP32 → base_driver | BNO085 raw | 100 Hz (robot) |
| `/esp32/sonar` | std_msgs/Float32MultiArray | ESP32 → base_driver | [left, center, right] m, −1 = no echo | 20 Hz (robot) |
| `/sim/ground_truth`, `/localization/error` | Odometry, Float32MultiArray | sim only | true pose; [ekf pos m, ekf yaw rad, wheel pos m, wheel yaw rad] | 50 / 5 Hz |

Services: `/control/start`, `/control/stop`, `/control/manual` (std_srvs/Trigger).

## Verifying the communication

```bash
ros2 node list
ros2 topic list -t
ros2 topic hz /perception/lane          # ~14 Hz
ros2 topic echo /perception/obstacles
ros2 topic echo /control/state
ros2 run rqt_graph rqt_graph
ros2 run rqt_image_view rqt_image_view /perception/lane/debug
ros2 topic echo /localization/error     # sim only
```

Sim test result (2 laps, headless, real-time factor 1.0): the robot followed the right lane, changed
left before `obstacle_1` and `obstacle_3`, ignored `obstacle_2` in the other lane, returned to the
right lane each time (8 lane changes, no collisions). EKF position error stayed ≈ 1 cm against
ground truth; wheel-only odometry drifted to several metres. Note the simulated IMU heading does not
drift; the real BNO085 game rotation vector will, so expect larger errors on the robot.

## Team integration rules

* **Owners** keep their node's topic, message type and units exactly as in the table. Changing an
  interface = change the `.msg` in `mct443_interfaces` + this table in the same pull request.
* Work on a branch (`feature/<subsystem>-<what>`), open a PR into `main`; `main` must always build
  (`colcon build`) and run `sim.launch.py`.
* Tunable numbers go in `config/sim.yaml` / `config/robot.yaml`, never hard-coded.
* Robot dimensions live only in `mct443_description/urdf/robot.urdf.xacro`; nodes read sensor
  poses from TF.

## Things to measure / check on the real robot

* Wheel radius, wheel separation, encoder counts per wheel revolution → `robot.yaml` and the xacro.
* ESP32 pin map in `firmware/esp32_base/include/config.h` is a **placeholder**: match it to the PCB.
  HC-SR04 echo pins are 5 V → divider/level shifter. The firmware is written but not yet flashed/tested.
* ZED wrapper 5.x renamed topics (`.../left/color/rect/image`): set `image_topic` in `robot.yaml`.
* Lane detector white threshold under the real lighting; the track's lane width; whether the real
  centre line is dashed (`center_line_dashed`).

## Track

`mct443_sim/scripts/generate_track.py` writes `worlds/track.sdf`: 6 m straights, 1.5–2.7 m radius
ends, 0.6 m lanes, solid edges and a dashed centre line, three 0.2 m obstacle boxes. Edit the script
and re-run it to match the competition track.
