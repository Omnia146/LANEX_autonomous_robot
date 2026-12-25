# lanex_robot: the LANEX tasks on the real robot

Replaces Gazebo with the real hardware. Setup of the Pi and the ESP32: `robot_ws/setup/README.md`.

| Piece | Runs on | What |
|---|---|---|
| `firmware/lanex_base/` | ESP32 | motors (PI speed control), encoders, MPU6050, ToF or ultrasonic sensor, 300 ms watchdog, text protocol |
| `firmware/esp32_hw_test/` | ESP32 | test sketch for each motor, encoder and sensor |
| `firmware/esp32_uart_update.py` | Pi | sends new firmware to the ESP32 over the UART |
| `scripts/lanex_base_bridge.py` | Pi | serial link: `/cmd_vel`, `/odom`, `/joint_states`, `/imu/data`, `/sonar/center/range`, `/base/wheel_speeds` |
| `scripts/vision_node.py` | Pi | ZED camera (`zed_uvc_node.py`) and the lane detector in one program |
| `scripts/depth_obstacle.py` | Pi | obstacle distance from the ZED depth picture |
| `scripts/web_gui_node.py`, `web/index.html` | Pi | control page |
| `launch/task.launch.py` | Pi | everything for Task 1 or Task 2 |
| `launch/robot.launch.py` | Pi | base and camera only |
| `launch/dashboard.launch.py` | laptop | Qt dashboard and the localization EKF, over the network |
| `config/robot.yaml`, `config/default_settings.json` | Pi | robot values, and the control page's default settings |
| `systemd/` | Pi | start at power-on, and the robot's own Wi-Fi |

## Run

```bash
source /opt/ros/jazzy/setup.bash && source ~/lanex_ws/install/setup.bash
ros2 launch lanex_robot task.launch.py task:=task1          # or task2; waits for Start
```

Then open `http://<pi-address>:8000` and press Start. Stop with STOP on the page or Ctrl+C on the Pi; the motors stop within 0.3 s.
If the `lanex` service is installed it already runs this launch file: stop it first with `sudo systemctl stop lanex`.

## Serial protocol (115200 baud, one line each)

Pi to ESP32: `V <left> <right>` wheel speeds in rad/s (repeat within 300 ms), `P <l> <r>` raw PWM, `K <kff> <kp> <ki> <pwm_min>`,
`Z` zero encoders, `B` gyro bias, `?` info. ESP32 to Pi: `S <ms> <encL> <encR> <ax> <ay> <az> <gx> <gy> <gz> <wL> <wR> <pwmL> <pwmR>`
at 50 Hz, `U <ms> <0|1|2> <cm>` per distance reading, `# text` info. The full list is at the top of `lanex_base.ino`.
