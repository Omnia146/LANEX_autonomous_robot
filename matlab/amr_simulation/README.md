# MCT443s AMR: MATLAB/Simulink simulation (bonus part)

Differential drive robot with a camera, an IMU, wheel encoders and one front ultrasonic sensor.

## How to run
1. Open MATLAB (tested with R2025b) in this folder.
2. In `params.m` set `p.task` (1 = lane following, 2 = obstacle avoidance) and `p.v_ref`. Save.
3. Open `amr_model.slx`, set the stop time to 35 and press Run.
4. Run `step6_check` for plots and scores, then `step8_animate` for the video.

## Signal flow
sensors (camera, sonar, encoders, gyro) -> EKF -> FOLLOW/CHANGE decision -> controller -> motors -> robot model

## Files
| File | Purpose |
|---|---|
| `amr_model.slx` | Simulink model, including the controller and robot equations |
| `params.m` | All robot, track and tuning values |
| `build_map.m` | Tape lines and obstacles |
| `camera_lane2.m` | Synthetic camera image and lane detection |
| `ekf_step.m` | Simulated encoders and gyro, and the EKF |
| `sonar_read.m` | Simulated ultrasonic sensor |
| `decision_step.m` | Lane-change logic and reference path |
| `step*_check.m`, `step8_animate.m` | Plots, scores and animation |

## Results (simulation only)
Task 2 in Simulink, no collision and no outer tape touches:

| Speed (m/s) | Time to 10 m (s) |
|---|---|
| 0.4 | 25.8 |
| 0.5 | 20.9 |
| 0.6 | 18.1 |

The middle tape is touched during the lane changes.

| Accuracy (lane-following run) | Value |
|---|---|
| Camera offset / heading error (RMS) | 0.5 mm / 0.10 deg |
| EKF y / heading error (RMS) | 0.3 mm / 0.44 deg |
| EKF distance error after 26 s at 0.4 m/s | 20.8 cm (encoder drift) |

## Limitations
- Ideal camera: even lighting, no blur, latency or lens distortion.
- Kinematic robot with a motor delay: no wheel slip or body dynamics.
- Single narrow sonar cone; obstacles are flat-faced boxes.
- Obstacle size and tape width are assumed values.
