# MCT443 Autonomous Lane-Following Robot (ROS 2 Jazzy)

Differential-drive robot that follows a black-tape lane with its ZED Mini camera and changes lane around
obstacles seen by three HC-SR04 sonars. **The same nodes and topics run in Gazebo Harmonic and on the real robot**:
`mode:=sim|robot` only picks the driver layer and its YAML file.

| | Simulation | Real robot |
|---|---|---|
| Computer | Ubuntu 24.04 laptop | Jetson Orin Nano |
| Robot model | CAD robot (Inventor meshes) in Gazebo | the same URDF for TF |
| Camera | simulated ZED Mini (ZED wrapper topic names) | ZED Mini via `zed_wrapper` (its IMU is **not** used) |
| Base | Gazebo DiffDrive | ESP32 (micro-ROS over USB) → L298N → 2 rear JGA25-370 encoder motors |
| IMU | Gazebo IMU | BNO085 on the ESP32 |
| Sonars | 3 ray cones + `sonar_range_node` | 3 x HC-SR04 on the ESP32 + `base_driver` |
| Track | 10 m, 40 cm lanes, 48 mm black tape | the course track |

![CAD robot in Gazebo](docs/cad_robot_in_gazebo.png)

## Quick start (simulation)

```bash
# once
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-rqt-image-view \
  ros-jazzy-rqt-graph ros-jazzy-python-qt-binding ros-jazzy-teleop-twist-keyboard python3-opencv python3-numpy
git clone https://github.com/Omnia146/mct443_autonomous_robot.git ~/mct443_ws
cd ~/mct443_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install

# every terminal
source ~/mct443_ws/install/setup.bash
ros2 launch mct443_bringup task1.launch.py     # Task 1: one lane, lane following, stop at the finish
ros2 launch mct443_bringup task2.launch.py     # Task 2: two lanes, boxes at 4 m (right) and 8 m (left), lane changes
```

Options for every launch: `gui:=false` (no dashboard), `camera_view:=true` (rqt_image_view on `/lane/debug/image`),
`headless:=true` (no Gazebo window), `autostart:=false` (wait for **Start**), `params_file:=my.yaml`.
The dashboard has Start / Stop / Manual (W A S D), live camera, bird's-eye and lane views, sonar bars, live tuning
and the localization tab. Without the dashboard:

```bash
ros2 topic pub -1 /mct443/command std_msgs/String "data: start"     # start | stop | reset | manual | change
```

## Real robot (Jetson Orin Nano)

```bash
# once on the Jetson: ROS 2 Jazzy, ZED SDK + zed-ros2-wrapper, micro-ROS agent
#   https://github.com/stereolabs/zed-ros2-wrapper
#   https://github.com/micro-ROS/micro_ros_setup   (create_agent_ws.sh, build_agent.sh)
# once: flash the ESP32   cd src/mct443_hardware/firmware/esp32_base && pio run -t upload
ros2 launch mct443_bringup task2.launch.py mode:=robot esp32_port:=/dev/ttyUSB0 gui:=false autostart:=false
ros2 topic pub -1 /mct443/command std_msgs/String "data: start"
```

### Switching sim ↔ robot without code changes

`bringup.launch.py mode:=sim|robot task:=task1|task2` (the `task1/task2.launch.py` files are shortcuts):

| | `mode:=sim` | `mode:=robot` |
|---|---|---|
| driver layer | Gazebo + `ros_gz_bridge` + `sonar_range_node` | `zed_wrapper` + `micro_ros_agent` + `base_driver` + `wheel_odometry` |
| parameters | `mct443_bringup/config/sim.yaml` | `mct443_bringup/config/robot.yaml` |
| shared nodes | `robot_state_publisher`, `lane_detector`, `obstacle_detector`, `lane_follower`, `mct443_localization`, dashboard | same |

Both driver layers publish the same topics with the same types and units (table below), so nothing above them
knows which one is running. Everything that differs (camera topic names, speeds, wheel size, simulated sensor
noise) is a YAML value.

## Workspace layout

```
src/
├── mct443_description   CAD robot URDF/xacro + STL meshes, robot_state_publisher launch
├── mct443_sim           tracks (generator + worlds), ros_gz bridge config, sonar_range_node, sim.launch.py
├── mct443_perception    lane_detector (camera -> tape lines), obstacle_detector (3 sonars -> nearest obstacle),
│                        lane_vision (bird's-eye + tape detection library)
├── mct443_control       lane_follower (pure pursuit, lane-change state machine, finish detection)
├── mct443_localization  mct443_localization (encoder + IMU EKF), wheel_odometry (real robot /odom)
├── mct443_dashboard     debug_gui (Qt dashboard) + localization tab
├── mct443_hardware      base_driver (Jetson side) + firmware/esp32_base (PlatformIO, micro-ROS)
│                        + firmware/stm32_motor_bench (Nucleo bench: PWM, encoder speed, duty vs speed sweep)
└── mct443_bringup       bringup.launch.py, task1/task2.launch.py, config/sim.yaml, config/robot.yaml
```

## Node graph

```mermaid
flowchart LR
  subgraph DRV["Driver layer: sim = Gazebo + ros_gz_bridge + sonar_range_node | robot = zed_wrapper + ESP32 (micro-ROS) + base_driver + wheel_odometry"]
    CAM["/zed/zed_node/left/image_rect_color<br/>/zed/zed_node/left/camera_info"]
    SON["/sonar/left|center|right/range"]
    IMU["/imu/data"]
    JS["/joint_states"]
    ODOM["/odom + TF odom→base_footprint"]
    CMD["/cmd_vel"]
  end
  RSP([robot_state_publisher]) -. TF base_footprint→sensors .-> LD
  CAM --> LD([lane_detector])
  LD --> LINES["/lane/lines"]
  LD --> DBG["/lane/debug/image, /lane/debug/bev"]
  SON --> OD([obstacle_detector]) --> OBS["/obstacle/ahead"]
  LINES --> LF([lane_follower])
  OBS --> LF
  ODOM --> LF
  LF --> CMD
  LF --> ST["/lane_follower/state, /lane_follower/target"]
  ST --> LD
  JS --> LOC([mct443_localization])
  IMU --> LOC
  LOC --> FIL["/odometry/filtered, /localization/status"]
  GUI([mct443_debug_gui]) -- "/mct443/command, /mct443/manual_cmd" --> LF
  DBG --> GUI
  ST --> GUI
  FIL --> GUI
  JS --> RSP
```

On the robot the ESP32 part of the driver layer is:

```mermaid
flowchart LR
  ESP[[ESP32 firmware: PI wheel-speed loop 100 Hz, BNO085, 3x HC-SR04]] -- "/esp32/wheel_ticks, /esp32/imu, /esp32/sonar" --> AG([micro_ros_agent]) --> BD([base_driver])
  BD -- "/esp32/wheel_cmd" --> AG
  CMD["/cmd_vel"] --> BD
  BD --> JS["/joint_states"] --> WO([wheel_odometry]) --> ODOM["/odom + TF"]
  BD --> IMU["/imu/data"]
  BD --> SON["/sonar/*/range"]
```

`rqt_graph` captured from the running Task 2 simulation (TF, clock and rosout hidden):

![rqt_graph](docs/rqt_graph_sim.png)

## Interface table

Frames: REP-103 (x forward, y left, z up). `base_footprint` = ground under the wheel axle; `odom → base_footprint`
comes from Gazebo DiffDrive (sim) or `wheel_odometry` (robot); `robot_state_publisher` gives every sensor frame.

| Topic | Type | Publisher → Subscribers | Units / content | Nominal rate | Measured (sim) |
|---|---|---|---|---|---|
| `/zed/zed_node/left/image_rect_color` | sensor_msgs/Image | driver → lane_detector, dashboard | 672x376 colour | 30 Hz | 14 Hz |
| `/zed/zed_node/left/camera_info` | sensor_msgs/CameraInfo | driver → lane_detector | intrinsics K | 30 Hz | 14 Hz |
| `/sonar/{left,center,right}/range` | sensor_msgs/Range | driver → obstacle_detector, lane_follower | m; `max_range` (4 m) = no echo | 20 Hz | 15 Hz |
| `/imu/data` | sensor_msgs/Imu | driver → mct443_localization | quaternion, rad/s, m/s², frame `imu_link` | 50 Hz (BNO085: 100) | 36 Hz |
| `/joint_states` | sensor_msgs/JointState | driver → robot_state_publisher, localization, wheel_odometry | `left/right_wheel_joint` rad, rad/s | 50 Hz | 50–500 Hz* |
| `/odom` | nav_msgs/Odometry | driver → lane_follower | pose m/rad, twist m/s, rad/s | 50 Hz | 21 Hz |
| `/cmd_vel` | geometry_msgs/Twist | lane_follower → driver | `linear.x` m/s, `angular.z` rad/s | one per camera frame | 17 Hz |
| `/lane/lines` | std_msgs/Float32MultiArray | lane_detector → lane_follower | one row per tape line `[a, b, x_lo, x_hi, n_px]`, y = a + b·x in `base_footprint` (m); empty = no tape | camera rate | 15 Hz |
| `/lane/debug/image`, `/lane/debug/bev` | sensor_msgs/Image | lane_detector → dashboard, rqt_image_view | bgr8 overlay / bird's-eye | camera rate | 8 Hz |
| `/obstacle/ahead` | sensor_msgs/Range | obstacle_detector → lane_follower | m, nearest of the 3 median-filtered sonars; 4 m = clear | 20 Hz | 15 Hz |
| `/lane_follower/state` | std_msgs/String | lane_follower → dashboard, lane_detector | JSON: state, lane, lateral error, v, w, odom, lane changes… | camera rate | 17 Hz |
| `/lane_follower/target` | geometry_msgs/PointStamped | lane_follower → lane_detector | pure-pursuit aim point in `base_footprint`, m | camera rate | 15 Hz |
| `/odometry/filtered` | nav_msgs/Odometry | mct443_localization → dashboard | EKF pose (encoders + IMU), m / rad | 20 Hz | 14 Hz |
| `/localization/status` | std_msgs/String | mct443_localization → dashboard | JSON: errors vs ground truth, raw sensor data | 20 Hz | — |
| `/mct443/command` | std_msgs/String | dashboard / CLI → lane_follower | `start`, `stop`, `reset`, `manual`, `change` | on demand | — |
| `/mct443/manual_cmd` | geometry_msgs/Twist | dashboard → lane_follower | m/s, rad/s (used in MANUAL only) | on key press | — |
| `/esp32/wheel_cmd` | std_msgs/Float32MultiArray | base_driver → ESP32 | `[left, right]` wheel speed, rad/s | 20 Hz | robot only |
| `/esp32/wheel_ticks` | std_msgs/Int32MultiArray | ESP32 → base_driver | `[left, right]` cumulative encoder counts | 50 Hz | robot only |
| `/esp32/imu` | sensor_msgs/Imu | ESP32 → base_driver | BNO085 game rotation vector, gyro, accel | 100 Hz | robot only |
| `/esp32/sonar` | std_msgs/Float32MultiArray | ESP32 → base_driver | `[left, center, right]` m, −1 = no echo | 20 Hz | robot only |
| `/ground_truth/odom` | nav_msgs/Odometry | Gazebo → mct443_localization | true pose (sim only, never used for driving) | 50 Hz | — |

Measured rates are from `ros2 topic hz` during a Task 2 run on the dev laptop while two other simulations were
running (CPU load ~28 on 20 cores), so Gazebo produced the camera at 14 instead of 30 fps; every node keeps up
with what it receives. \*Gazebo's JointStatePublisher ignores `update_rate` and publishes every physics step.

## Demonstrating the communication

```bash
ros2 node list
ros2 topic list -t
ros2 topic hz /lane/lines
ros2 topic echo /obstacle/ahead
ros2 topic echo /lane_follower/state
ros2 run rqt_graph rqt_graph
ros2 run rqt_image_view rqt_image_view /lane/debug/image
```

Recorded output: [`docs/topic_echo_task2.txt`](docs/topic_echo_task2.txt) (three tape lines in `/lane/lines`
while changing lane, `/obstacle/ahead`, `/cmd_vel`, `/lane_follower/state`).

### Test results (simulation, headless)

* **Task 1**: followed the single lane and stopped at the finish after 9.60 m (odometry), no lane change.
* **Task 2**: obstacle at 1.47 m → lane change to the left at x = 2.0 m, obstacle at 1.49 m → back to the right at
  x = 6.0 m, finish seen 1.66 m ahead and reached after 9.75 m, 2 lane changes, no collision.

![Task 2 lane view](docs/lane_view_task2_montage.png)

## Team integration rules

* Each node owner keeps its topic name, message type and units exactly as in the table. Changing an interface
  means changing the publisher, every subscriber and this table in **one** pull request.
* Work on a branch (`feature/<subsystem>-<what>`) and open a pull request into `main`. `main` must always build
  (`colcon build`) and pass `task1.launch.py` and `task2.launch.py headless:=true`.
* Numbers go in `config/sim.yaml` / `config/robot.yaml`, never in code. Robot dimensions live only in
  `mct443_description/urdf/robot.urdf.xacro`; nodes read sensor poses from TF.
* Track changes: edit `mct443_sim/scripts/generate_track_worlds.py` and regenerate the worlds.

## To check on the real robot

* Wheel radius, wheel separation and encoder counts per wheel revolution → `robot.yaml` and the xacro.
* The ESP32 pin map in `firmware/esp32_base/include/config.h` is a **placeholder**: match it to the PCB. HC-SR04
  echo pins are 5 V and need a divider. The firmware is written but not flashed or tested yet.
* ZED wrapper 5.x renamed the image topics: set `image_topic` / `camera_info_topic` in `robot.yaml`.
* `dark_threshold` for the real tape and lighting (the dashboard has a live slider), and `lane_pitch`.

## Notes for this laptop

Pip packages in `~/.local` (NumPy 2, OpenCV) break `cv_bridge` and Qt: the nodes convert images with NumPy and
the GUI tools are started with `PYTHONNOUSERSITE=1`. To test without disturbing a running simulation use another
ROS domain and Gazebo partition, e.g. `ROS_DOMAIN_ID=58 GZ_PARTITION=test ros2 launch ...`.
