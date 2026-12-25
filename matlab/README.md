# MATLAB and Simulink models (optional part)

| Folder | What | MATLAB version it was saved in |
|---|---|---|
| `amr_simulation/` | Whole robot: simulated camera, sonar, encoders and gyro, EKF, lane-change decision, controller. Both tasks, plots and animation | R2025b |
| `motor_and_lane_control/` | DC motor and wheel-speed loop with the lane-change controller | R2024b |

## amr_simulation

Set `p.task` in `params.m`, open `amr_model.slx`, set the stop time to 35 and press Run, then run `step6_check` and `step8_animate`.
Details and results: [amr_simulation/README.md](amr_simulation/README.md).

- `model.slx` is the same kind of model with all its code in one file, `matlab_simulation.m`. After a run: `matlab_simulation('check', out)`.
- `load_robot.m` shows the robot from `robot.urdf` (Robotics System Toolbox). `robot.slx` is the robot imported into Simulink (Simscape Multibody).

## motor_and_lane_control

Run `robot_setup.m` first (it sets the workspace variables, `task` = 1 or 2), then simulate `mct443_manual.slx` and call
`analyze_simulink_run(mct_log)` for the clearances and plots. Values marked `[REPLACE]` are estimates, not measurements.
