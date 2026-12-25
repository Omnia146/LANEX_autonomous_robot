# LANEX: autonomous lane-following robot

Team 4's project for MCT443, Design of Autonomous Systems. LANEX is a small differential-drive robot that follows a lane of black
tape with its camera and changes lane around obstacles. It runs in a Gazebo simulation and on the real robot, both with ROS 2 Jazzy.

- **Task 1:** follow one 40 cm lane for 10 m and stop at the end.
- **Task 2:** two lanes. Start in the right lane, pass a box in the right lane at 4 m and one in the left lane at 8 m.

| Simulation: what the lane detector sees in Task 2 | Real robot: lane detection |
|---|---|
| ![Task 2 in the simulation](docs/images/lane_view_task2_montage.png) | ![Lane detection on the real robot](docs/images/real_lane_view.png) |

## Folders

```
simulation_ws/              ROS 2 workspace for the laptop (Gazebo)
  src/lanex_sim/            tracks (worlds), robot model (URDF + meshes), Gazebo bridge, simulated motor, IMU and sonar errors
  src/lanex_autonomy/       lane detection, lane following and lane changes, EKF, dashboard, task1/task2 launch files
  test_tools/               scored test runs, node-graph export
robot_ws/                   ROS 2 workspace for the Raspberry Pi
  src/lanex_robot/          ESP32 link, ZED Mini camera, control page, launch files, ESP32 firmware
  src/lanex_autonomy/       the same package, as developed further on the real robot
  src/lanex_sim             link to simulation_ws/src/lanex_sim (robot model)
  setup/                    setting up the Pi and the ESP32
matlab/                     optional part: MATLAB / Simulink models
docs/                       wiring, software on the real robot, pictures, camera calibration result
```

`lanex_autonomy` exists twice because the real robot needed other detection and steering (reflecting granite floor, slower camera).
Build each workspace in its own folder, not in the repository's root.

## Run the simulation

Needs Ubuntu 24.04, [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and Gazebo Harmonic.

```bash
# once
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-tf2-ros \
  ros-jazzy-rqt-image-view ros-jazzy-python-qt-binding ros-jazzy-teleop-twist-keyboard \
  python3-opencv python3-numpy python3-colcon-common-extensions
git clone https://github.com/Omnia146/LANEX_autonomous_robot.git
cd LANEX_autonomous_robot/simulation_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

# in every new terminal, in simulation_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch lanex_autonomy task1.launch.py     # Task 1
ros2 launch lanex_autonomy task2.launch.py     # Task 2
```

Gazebo and the dashboard open, and the robot starts by itself after about 10 s.

| Option | Effect |
|---|---|
| `headless:=true` | no Gazebo window |
| `gui:=false` | no dashboard (and no EKF, which only feeds the dashboard) |
| `autostart:=false` | wait for Start on the dashboard |
| `camera_view:=true` | also open `rqt_image_view` on the lane picture |
| `tilt_deg:=30 offset_y:=-0.05` | start turned and off the lane centre |
| `drive_errors:=false`, `imu_errors:=false` | ideal motors and wheels, ideal IMU |

Other launch files:

```bash
ros2 launch lanex_sim calibration.launch.py            # checkerboard calibration of the simulated camera, result in ~/lanex_calibration
ros2 launch lanex_autonomy sim_autonomy.launch.py      # earlier single-node version with manual driving
ros2 launch lanex_sim sim.launch.py                    # track and robot only
```

Scored run without windows, from Gazebo's true pose: `bash test_tools/run_task.sh task2`.

One scored run of each task (25 December 2026, default errors on, built from a clean copy of this repository):

| | Task 1 | Task 2 |
|---|---|---|
| Finished | yes, at 9.84 m | yes, at 9.78 m |
| Lane changes | 0 | 2 |
| Smallest gap to the outer tape | 3.7 cm | 2.1 cm |
| Smallest gap to a box | no boxes | 20.0 cm |
| EKF heading error, RMS | 1.0° | 0.6° |
| Heading error at the end, encoders only | 25.2° | 25.7° |

## Run the real robot

First-time setup: [robot_ws/setup/README.md](robot_ws/setup/README.md). Wiring: [docs/wiring.md](docs/wiring.md).

```bash
ros2 launch lanex_robot task.launch.py task:=task1     # on the Pi; or task:=task2
```

Open the control page at `http://<pi-address>:8000` (`http://192.168.4.1:8000` on the robot's own Wi-Fi) and press Start.
How its programs work, results and open points: [docs/real_car_software.md](docs/real_car_software.md).

| Part | Used |
|---|---|
| Computer | Raspberry Pi 4, 8 GB |
| Motor and sensor controller | ESP32, connected by UART |
| Camera | ZED Mini, as a plain USB camera (no ZED SDK); the Pi calculates depth from it, and obstacles are found in the depth picture |
| Drive | 2 encoder gear motors, L298N driver, 1501 encoder counts per wheel turn |
| Other sensors | MPU6050 IMU, VL53L0X distance sensor |

## How it works

![ROS 2 nodes and topics](docs/images/lanex_graph_overview.png)

The graph shows the simulation, before `imu_error` was added between the Gazebo IMU and `/imu/data`.
An `rqt_graph` export is in [docs/images/lanex_rqt_graph.png](docs/images/lanex_rqt_graph.png).

| Topic | Type | From → to |
|---|---|---|
| `/zed/zed_node/left/image_rect_color` | sensor_msgs/Image | camera → `lane_detector` |
| `/lane/lines` | std_msgs/Float32MultiArray | `lane_detector` → `lane_follower`, `lanex_localization`; one row per tape line |
| `/sonar/{left,center,right}/range` | sensor_msgs/Range | distance sensors → `lane_follower` (simulation) |
| `/camera/obstacle/range` | sensor_msgs/Range | depth camera → control page and `lane_follower` (real robot) |
| `/joint_states`, `/imu/data` | sensor_msgs | encoders and IMU → odometry, `lanex_localization` |
| `/odom` | nav_msgs/Odometry | wheel odometry → `lane_follower` |
| `/cmd_vel` | geometry_msgs/Twist | `lane_follower` → motors |
| `/lane_follower/state` | std_msgs/String | `lane_follower` → dashboard or control page (JSON) |
| `/lanex/command` | std_msgs/String | dashboard or control page → `lane_follower` (`start`, `stop`, ...) |
| `/odometry/filtered` | nav_msgs/Odometry | `lanex_localization` → dashboard |

1. **Perception:** the picture becomes a view from above, and the tape lines are found in it.
2. **Control:** in the simulation, pure pursuit to the lane centre plus an integral term that removes a constant steering bias.
3. **Obstacles:** in Task 2 the robot changes lane when it sees a box ahead: with the depth camera on the real robot, with the
   sonars in the simulation.
4. **State estimation:** an EKF joins encoders, gyro and the lane direction from the camera. It is shown on the dashboard and does not
   steer the robot.

## MATLAB and Simulink

See [matlab/README.md](matlab/README.md).

## Team 4

Omnia Raafat Sweed, Seif Hosny Ahmed, Hany Rafat Talat, Mark Sameh Makram, Mark Wageh Barhoom, Nouran Mohamed Shaker,
Antoun Adel Shoukry, Mohamed Haitham Mohamed
