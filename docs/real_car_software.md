# How the programs on the real car work

State of 23 December 2026.
Marked: [car] = seen on the real car, [laptop] = tested only on the laptop.

## Hardware
Raspberry Pi 4 (Ubuntu 24.04, ROS 2 Jazzy); ZED Mini, upside down, used as a plain USB camera (no ZED SDK); ESP32; two DC motors with encoders on an L298N; MPU6050 IMU; VL53L0X ToF distance sensor (replaced the ultrasonic). Motor model not recorded; the user gave 250 rpm.
Track: black tape lines, 0.448 m apart, on polished granite.

| Link | Connection |
|---|---|
| Pi pin 8 (TX) | ESP32 VN / GPIO 39 |
| Pi pin 10 (RX) | ESP32 GPIO 14 |
| Pi pin 6 | ESP32 GND |
| IMU | SDA 21, SCL 22 |
| ToF | SDA 23, SCL 4, 3V3 |
| L298N in the code | left IN 27/26, EN 25; right IN 17/16, EN 13 |
| Encoders | left 32/33, right 18/19 |

## Programs on the Pi (start by themselves at power-on, the car then waits for Start)
- `vision_node`: camera (30 pictures/s) and lane detector in one program; ZED depth at 336x188, 15 Hz
- `lane_follower_node`: decides and steers, 50 times per second
- `lanex_base_bridge`: serial link to the ESP32, wheel odometry, gyro loop
- `web_gui_node`: the control page

## Lane detection
The picture is turned into a view from above. A pixel counts as tape when a tape-sized patch is darker than the floor on both sides. Straight lines are then voted for over the whole view, so granite speckle and lamp reflections are mostly ignored. The camera's height and tilt can be measured from two lines 0.448 m apart ("Measure camera"). The page warns when the camera has moved.
Speed: 9-13 pictures/s at first, then 30/s [car]; with camera depth switched on roughly 15-26/s [car].

## Lane keeping
The lane centre is stored relative to the floor. Each picture corrects it, and between pictures the encoders and gyro update the car's place in the lane. The steering is gentle in the middle, up to about 3 times stronger near a line, slows down there, and learns a constant pull of the wheels. A gyro loop makes the car turn as asked.

## Obstacles and lane changing
Sensor: ToF, camera depth, or both. For camera depth, the floor is fitted as a plane in every picture; what stands more than 3.5 cm above it in the car's path is an obstacle. At "Start avoiding at" the car changes to the other lane. Closer than the "Stop limit" it stops.
Drawn-box tests [laptop]: a 20 cm box is found to about 3 m, a 10 cm box to about 2 m.

## Home
Every run's path is remembered. Home drives it back in reverse at 0.30 m/s, corrected by the lane lines and slower in bends. The car has no sensor at the back, so it does not see obstacles behind it.

## End of the run
It stops at the target distance. After 7.5 m the end line (where both lines of the lane end) is only drawn on the picture. After 7.5 m it also stops when it drives farther than the set distance without seeing a line. Before 7.5 m it stops after 1 second without lines.

## ESP32
Closed-loop wheel speed (feed-forward + PI on the encoders), 50 messages/s to the Pi at 115200 baud, ToF about 55 measurements/s [car]. The motors stop when no command comes for 300 ms. The ESP32 can be updated from the Pi over the normal wires.
Calibration, wheels lifted: 1,500 counts per turn left, 1,498 right. Speed within about 3 %.

## Control page
The car's own Wi-Fi network LANEX, http://192.168.4.1:8000. Live views, Start, Home, STOP, manual driving, sliders, last 5 stops with photo and reason, Restart ESP32, recording. Distance by encoders and by IMU; the IMU value is only a comparison and can be metres wrong.

## Default settings
Lane changing, left lane first, speed slider 0.98 m/s (the program limits the faster wheel to 0.70 m/s while it follows a lane), avoiding speed 0.70 m/s, sharpness 25 degrees, steering strength 1.5, camera depth, start avoiding at 155 cm, stop limit 20 cm, target 10 m, no lane changes after 9.5 m, 8 cm without lines.

## Results on the real car (distances from its own wheels, not checked with a tape measure)
| Run | Result |
|---|---|
| Lane keeping, early runs | 8.66 m at 0.64 m/s and 6.62 m at 0.66 m/s |
| Lane changing | 9.92 m, 5 lane changes, about 0.6 m/s on average (faster wheel limited to 0.70 m/s) |
| Target 10 m | reached in several runs (9.98 m) |
| Home | a whole run of about 10 m with lane changes, at most about 8 cm off its path |

## Tested only on the laptop
"No lane changes after a distance" and "Drive without lane lines, at most".

## Problems solved
- Motor commands got lost: the yellow wire (Pi pin 8 to VN) was not connected properly.
- Lines were lost: the camera had tilted by itself. The page now warns and measures again.
- Late reactions: the camera and detector were joined in one program, and the steering went to 50 Hz.
- Avoiding stopped working after updates: the mode went back to lane keeping. The car now remembers it.
- The first Home version left its path in a lane change; the improved one drove the whole way back.

## Still open
- The camera mount moves. - The ToF reads about 4 cm all the time (covered or loose). - Check the distance with a tape measure. - The page loses the camera and ESP32 data after a remote login to the Pi ends; a one-line setting (RemoveIPC=no) would fix it, not applied.
