# Setting up the Raspberry Pi

Raspberry Pi 4 (8 GB), Ubuntu 24.04 Server 64-bit, user `lanex`.

1. Copy this folder to the Pi and run `bash install_ros.sh` (ROS 2 Jazzy, OpenCV, pyserial). Log in again afterwards.
2. Copy the packages and build. From a laptop, in the repository's root (`-L` also copies the linked `lanex_sim`):
   ```bash
   rsync -aL robot_ws/src/ lanex@<pi-address>:lanex_ws/src/
   ssh lanex@<pi-address> 'source /opt/ros/jazzy/setup.bash && cd ~/lanex_ws && colcon build --symlink-install'
   ```
3. ZED Mini factory calibration: download `SN<serial>.conf` from `https://calib.stereolabs.com/?SN=<serial>` to `/home/lanex/zed/`.
   The launch files expect `SN10029877.conf`, our camera. For another one pass `calib_file:=/path/SN<serial>.conf`.
4. Copy `lanex_task.conf` to `/home/lanex/lanex_task.conf` (task and speed at power-on).
5. UART to the ESP32 (wires in [docs/wiring.md](../../docs/wiring.md)):
   - `/boot/firmware/cmdline.txt`: remove `console=serial0,115200`
   - `/boot/firmware/config.txt`: keep `enable_uart=1` and add `[all]` and `dtoverlay=disable-bt` on two lines at the end
   - `sudo systemctl mask serial-getty@ttyS0 serial-getty@ttyAMA0`, then reboot
6. Start at power-on:
   ```bash
   sudo cp ~/lanex_ws/src/lanex_robot/systemd/lanex.service /etc/systemd/system/
   sudo systemctl daemon-reload && sudo systemctl enable --now lanex
   ```
7. The robot's own Wi-Fi: `sudo bash ~/lanex_ws/src/lanex_robot/systemd/setup_wifi_ap.sh`. It makes a random password and keeps it only
   on the Pi, in `/etc/lanex/wifi_ap.conf`.

## ESP32

Arduino core "esp32 by Espressif" and the Pololu libraries `VL53L0X` and `VL53L1X`. First upload over USB, with the wheels off the ground:

```bash
arduino-cli compile --upload --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 robot_ws/src/lanex_robot/firmware/lanex_base
```

## Later updates

`update_pi.sh` installs changed packages on the Pi and keeps a backup there. `update_esp32.sh` sends new ESP32 firmware through the Pi.
