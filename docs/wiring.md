# ESP32 wiring and hardware test

On the finished robot the Raspberry Pi talks to the ESP32 over UART, and one VL53L0X ToF sensor replaced the three sonars.
The sonar parts of this guide apply only if HC-SR04 sensors are fitted.

The BaseMobile PCB brings every ESP32 pin out to the screw terminals (X1 to X7), so you
wire each signal with a jumper from the ESP32 pin's terminal to the part. The two BOB-12009
level shifters on the PCB are not connected to the ESP32; they only go to their own
terminals, and one of them has a reference pin tied to the 12 V rail. So this guide uses
plain resistor dividers for the 5 V sonar echoes, which always work.

## 1. Pin map

| Part | Signal | ESP32 GPIO | Notes |
|---|---|---|---|
| L298N | ENA (left PWM) | **25** | remove the ENA jumper |
| L298N | IN1 | **27** | |
| L298N | IN2 | **26** | |
| L298N | ENB (right PWM) | **13** | remove the ENB jumper |
| L298N | IN3 | **17** | |
| L298N | IN4 | **16** | |
| Left encoder | A / B | **32 / 33** | encoder VCC = 3.3 V |
| Right encoder | A / B | **18 / 19** | encoder VCC = 3.3 V |
| IMU (I2C) | SDA / SCL | **21 / 22** | IMU VCC = 3.3 V |
| ToF distance sensor (VL53L0X / VL53L1X, replaces the centre sonar) | SDA / SCL | own pins **23 / 4**, or **21 / 22** together with the IMU | VIN = 3.3 V, GND; XSHUT and GPIO1 stay free |
| Sonar left | TRIG / ECHO | **4 / 34** | ECHO through divider |
| Sonar center | TRIG / ECHO | **23 / 35** | ECHO through divider |
| Sonar right | TRIG / ECHO | **5 / 36 (VP)** | ECHO through divider |
| Raspberry Pi | UART RX / TX | **39 (VN) / 14** | from Pi pin 8 (TXD) / to Pi pin 10 (RXD), common GND (pin 6), 115200 baud. USB also works |
| Start button (optional) | to GND | **15** | the BOOT button does the same |

Nothing may be connected to GPIO 2 at power-on (it blocks uploads).
Do not use 6 to 11 (flash), and avoid 0 and 12 (boot pins).

## 2. Power and ground

```
3S pack (11.1-12.6 V) --fuse--switch--+--> L298N "12V" terminal (motor power)
                                      +--> 5.1 V buck converter --> Pi, sensors, (ESP32 5V pin)
ALL GROUNDS TOGETHER: battery -, L298N GND, buck GND, ESP32 GND, Pi GND, sensor GNDs
```

* Without a common ground the L298N inputs and sonar echoes will not work.
* Never connect two 5 V sources together (L298N 5 V, buck converter, USB).
* Measure the buck converter with nothing connected before use: 5.1 V, never above 5.25 V.
* For bench testing, the USB cable from the Pi or laptop is enough to power the ESP32.
* Put a 10 kΩ resistor from ENA to GND and from ENB to GND so the motors stay off while the
  ESP32 boots.

## 3. Motors and encoders (25GA370, 6 wires)

Typical wire colours (check the label on your motor):

| Wire | Goes to |
|---|---|
| Red (M+) | L298N OUT1 (left) / OUT3 (right) |
| White (M-) | L298N OUT2 (left) / OUT4 (right) |
| Blue (encoder VCC) | ESP32 **3.3 V** |
| Black (encoder GND) | GND |
| Yellow (A) | GPIO 32 (left) / 18 (right) |
| Green (B) | GPIO 33 (left) / 19 (right) |

The L298N inputs accept the ESP32's 3.3 V logic directly, so IN1 to IN4, ENA and ENB need
no level shifting. Powering the encoders from 3.3 V keeps their outputs safe for the ESP32.

## 4. IMU

| IMU pin | Goes to |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| AD0 (MPU6050) | GND, gives address 0x68 |

The test finds an MPU6050 (0x68) or a BNO085 (0x4A) by itself. Mount it flat, at the
centre of the rear axle, with its X arrow pointing forward.

## 5. Ultrasonic sensors (HC-SR04)

VCC to 5 V, GND to GND, TRIG straight to the ESP32 pin (3.3 V is enough to trigger).
ECHO is a 5 V signal, so it must go through a divider:

```
HC-SR04 ECHO ---[ 1 kΩ ]---+---> ESP32 GPIO 34 / 35 / 36
                           |
                        [ 2 kΩ ]   (or 2.2 kΩ)
                           |
                          GND
```

5 V × 2/(1+2) = 3.3 V. Without it you can damage the ESP32 pin.

## 6. Running the test

1. Arduino IDE, Boards Manager: install "esp32 by Espressif". Board: **ESP32 Dev Module**.
2. Open `robot_ws/src/lanex_robot/firmware/esp32_hw_test/esp32_hw_test.ino` and upload. No extra libraries needed.
3. Serial Monitor at **115200**. It prints the menu, scans I2C and finds the IMU.
4. Put the robot on a box with the wheels in the air, battery connected.

| Key | Test |
|---|---|
| `t` | automatic test: each motor forward and back for 1 s, checks its encoder counts and direction |
| `w` `x` `a` `d` | forward, back, spin left, spin right (stops by itself after 2 s) |
| `1` `2` `3` `4` | left fwd, left rev, right fwd, right rev |
| `+` `-` | change test PWM in steps of 50 (0 to 1023, starts at 600) |
| space | stop |
| `e` / `z` / `c` | stream encoders / zero them / count ticks for one wheel turn by hand |
| `u` / `o` | stream the 3 sonars / read them once |
| `i` / `s` / `r` | stream IMU / I2C scan / re-detect IMU |

What good results look like:

* `t` prints **OK** for all four lines. **REVERSED** means swap that encoder's A and B wires.
  If the wheel itself turns the wrong way on "forward", swap the motor's two wires on the
  L298N and also swap its encoder A/B.
* `c`: one full wheel turn should give about 1496 ticks. Put your number in
  `TICKS_PER_WHEEL_REV`.
* `u`: a hand 20 cm in front of each sensor reads about 20 cm. -1 means no echo.
* `i`: lying flat and still, acc z is about +9.8 m/s² and gyro is near 0. Turning the robot
  left gives positive gyro z.

## 7. If it won't upload or stays silent on the PCB

What the PCB itself connects to the ESP32 (traced from the BaseMobile layout):

* **5V pin**: the "5V" screw terminal, the 5 V side of both level shifters, and pin 1 of the
  8-pin IMU header E$1.
* **GND**: the GND terminals, the level shifters and E$1 pin 2.
* **GPIO 22 (SCL)** to E$1 pin 3 and **GPIO 21 (SDA)** to E$1 pin 4 (GY-521 MPU6050 order:
  VCC, GND, SCL, SDA, XDA, XCL, AD0, INT).
* Every other pin only goes to its own screw terminal. Nothing on the board touches
  GPIO 0, 2, 12, 15, EN, TX or RX.

So a board that works off the PCB and fails on it is caused by what is plugged into it:

1. **Orientation**: the ESP32's USB socket must face the "USB" mark at the bottom edge of
  the PCB (3V3 pin on the square pad, top left).
2. **Strapping pins**: nothing may be wired to the terminals of GPIO 0, 2, 12 or 15, or to
  TX/RX (GPIO 1/3). The level shifters' 5 V side has 10 kΩ pull-ups to 5 V, so a wire from a
  shifter terminal to one of these pins stops uploads (GPIO 2) or stops boot (GPIO 12).
3. **Shorts or overload on 5 V / I2C**: a wrongly inserted IMU in E$1 can short 5 V or hold
  SDA/SCL low. The L298N's own 5V terminal must not go to the PCB's 5 V.

Quick check: take the IMU out of E$1 and every wire off the terminals, seat the ESP32 on the
PCB, upload. If that works, add back one group at a time (IMU, then sonars, then L298N, then
encoders) and upload after each to find the culprit.

If it uploads but Serial Monitor is empty: the sketch now prints "[alive N s]" every 2 s
until you press a key. If you still see nothing, check the monitor is at 115200 and press the
ESP32's EN button once with the monitor open.
