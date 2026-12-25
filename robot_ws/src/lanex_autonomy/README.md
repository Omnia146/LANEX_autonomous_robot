# lanex_autonomy

Lane following, manual driving, localization and the dashboard. `ros2 launch lanex_autonomy sim_autonomy.launch.py` starts all of it with Gazebo.

- **Manual driving:** press MANUAL, then W A S D / arrows (space = stop) or the on-screen arrows. The robot stops 0.4 s after the last command.
  Only autonomy_node publishes /cmd_vel; the dashboard sends /lanex/manual_cmd.
- **Reset** puts the robot and the boxes back at the start (simulation) and restarts the filter.
- **Localization** (`localization_node.py`, `localization_ekf.py`): EKF with wheel encoders (/joint_states) + IMU (/imu/data).
  Output: /odometry/filtered, TF map -> odom. State: x, y, heading, speed, gyro bias. /ground_truth/odom only measures the error.
- **Sensor noise** (config/autonomy.yaml) comes from the weeding robot. On the real robot set the six noise / bias / scale values to 0
  and check wheel_radius and wheel_separation.
- **Your own URDF** must keep: the DiffDrive, JointStatePublisher and OdometryPublisher (ground truth) plugins, and the IMU sensor with the
  ENU orientation, as in lanex_sim/urdf/robot.urdf.xacro.

## New chassis and drive-mechanism errors (2026-12-18)

- Robot: `lanex_sim/urdf/robot.urdf.xacro` is now the new 250 x 250 mm chassis (track 220 mm, ZED Mini 202 mm up).
  The Dec 15 robot is kept as `robot_cad_dec15.urdf.xacro`.
- Drive errors are ON by default (`drive_errors:=false` for an ideal robot):
  - `drive_mechanism` node: `/cmd_vel` -> motor model -> `/motor/cmd_vel` -> Gazebo wheels.
    Left motor 3 % slow, right 2 % fast, 0.02 m/s deadband, 0.12 s lag, 0.005 m/s coloured speed noise
    (`lanex_sim/config/drive_errors.yaml`).
  - Left wheel physically 1 % bigger (`lanex_sim/config/wheel_sizes.yaml`, goes into the URDF).
  - `/odom` now comes from `wheel_odometry` (encoder ticks, 374/rev, nominal radius and track), not from the
    perfect Gazebo plugin, so it drifts like the real robot (about 20 deg of heading over 10 m with these values).
- Controller: pure pursuit + an integral curvature term (`ki_lateral`) that learns the steering bias, and it keeps
  following the last seen lane (stored in the odom frame) when the tape goes out of view at the finish.
- Test result: both tasks pass, nearest approach to a tape 2.6 to 3.9 cm, Task 2 boxes passed with 21 cm or more.
