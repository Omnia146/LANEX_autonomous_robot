#!/usr/bin/env python3
"""Real robot base: ESP32 (firmware/lanex_base) over USB serial <-> the topics the simulation uses.

  /cmd_vel (Twist)                    -> "V <left> <right>" wheel speeds in rad/s, 20 Hz (ESP32 stops after 300 ms without)
  "S ..." 50 Hz                       -> /joint_states  left_wheel_joint / right_wheel_joint angles (for wheel_odometry)
                                         /imu/data      gyro + accel, orientation = integrated gyro yaw (no compass)
                                         /base/wheel_speeds  Float32MultiArray [target L, target R, measured L, measured R,
                                                        pwm L, pwm R] for tuning
  "U <ms> <i> <cm>"                   -> /sonar/{left,center,right}/range  (no echo = max_range, like the sim)
  "BTN" (start button on the robot)   -> /lanex/command: "reset" + "start" when the follower is not driving, else "stop"

So wheel_odometry_node, lane_follower, localization_node and the dashboard run unchanged.
"""
import collections
import glob
import json
import math
import os
import re
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, Range
from std_msgs.msg import Float32MultiArray, String

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None

SONARS = ('left', 'center', 'right')


class YawRate:
    """Makes the robot turn as asked: compares the gyro with the asked turn rate and corrects the wheel speeds.

    Safety: it first checks on real motion that the gyro agrees with the wheel encoders (same sign, similar size). Until
    then, or when they stop agreeing (IMU missing, mounted differently), it changes nothing. The correction is limited."""

    def __init__(self, kp=0.5, ki=2.0, limit=0.5, lag=0.15):
        self.kp, self.ki, self.limit, self.lag = kp, ki, limit, lag
        self.model = self.integral = self.out = 0.0
        self.see = self.sgg = self.seg = self.mw = self.mg = 0.0
        self.stuck = self.wrong = 0.0
        self.last = None
        self.ok = False                 # the gyro agreed with the encoders

    def update(self, asked, gyro, wheels, moving, dt):
        dt = min(0.1, max(0.0, dt))
        if moving or abs(wheels) > 0.05:                   # changes of the turn rate: does the gyro see the same ones?
            f = min(1.0, dt / 2.0)                         # changes against the mean of the last 2 s: uneven wheels and
            self.mw += f * (wheels - self.mw)              # a gyro offset do not matter
            self.mg += f * (gyro - self.mg)
            a, b, f = wheels - self.mw, gyro - self.mg, 1.0 - dt / 6.0
            self.see, self.seg, self.sgg = f * self.see + a * a * dt, f * self.seg + a * b * dt, f * self.sgg + b * b * dt
            if self.see > 0.004:
                ratio, match = self.seg / self.see, self.seg / math.sqrt(self.see * self.sgg + 1e-9)
                self.ok = self.ok or (0.5 < ratio < 1.6 and match > 0.75)
        # exactly the same value all the time = no IMU
        self.stuck, self.last = (self.stuck + dt if gyro == self.last else 0.0), gyro
        if self.stuck > 0.5:
            self.forget()
        if not moving:
            self.model = self.integral = self.out = 0.0
            return 0.0
        self.model += (asked - self.model) * min(1.0, dt / self.lag)     # the turn a healthy robot would show by now
        if not self.ok:
            self.integral = self.out = 0.0
            return 0.0
        err = self.model - gyro
        self.integral = max(-self.limit, min(self.limit, self.integral + self.ki * err * dt))
        self.out = max(-self.limit, min(self.limit, self.kp * err + self.integral))
        # full correction and the robot still does not turn as asked: the gyro is wrong (or a wheel is blocked)
        self.wrong = self.wrong + dt if abs(self.out) > 0.95 * self.limit and abs(err) > 0.15 else 0.0
        if self.wrong > 0.4:
            self.forget()
        return self.out

    def forget(self):
        self.ok = False
        self.integral = self.out = self.wrong = 0.0
        self.see = self.sgg = self.seg = 0.0


class ImuDistance:
    """Forward distance from the accelerometer only, to compare with the encoders (both: forward +, backward -).

    speed = integral of the acceleration, distance = integral of the speed. A tiny acceleration error grows with time
    squared, so whenever the robot stands still the zero is measured again, the speed is set to 0, and the speed error of
    the drive that just ended is taken out of its distance (the method of MCT443_IMU_Calibration, "ZUPT").
    The encoders only show that the wheels move and which way the IMU board points (the forward axis). The length itself
    comes from the IMU alone."""

    def __init__(self, axis=None):
        self.axis = axis or (1.0, 0.0)
        self.known = axis is not None
        self.zero, self.win = None, collections.deque(maxlen=25)     # 0.5 s
        self.v = self.d = self.t = 0.0
        self.still, self.run = True, False
        self.sx = self.sy = 0.0
        self.tried, self.first, self.note = False, None, ''

    def update(self, ax, ay, az, gyro, motors, speed, dt):
        """accel m/s^2, |gyro| rad/s, motors commanded?, encoder speed m/s (axis search only)"""
        if ax == ay == az == 0.0:                          # no IMU
            self.zero = None
            self.win.clear()
            return
        dt = min(0.1, max(0.0, dt))
        n = math.sqrt(ax * ax + ay * ay + az * az)
        self.win.append((ax, ay, n))
        if motors or gyro > 0.06:
            self.win.clear()
        still = False
        if len(self.win) == self.win.maxlen:
            m = [sum(w[i] for w in self.win) / len(self.win) for i in range(3)]
            still = all(math.sqrt(sum((w[i] - m[i]) ** 2 for w in self.win) / len(self.win)) < 0.15 for i in range(3))
        if still:
            if not self.still:
                self.d -= self.v * self.t / 2.0            # the speed error grew evenly during the drive
            self.v = self.t = 0.0
            self.zero, self.run = (m[0], m[1]), False
        # lifting or tilting the robot by hand is not driving: count only once the wheels have moved
        self.run = self.run or motors or abs(speed) > 0.02
        self.still = still
        if still or self.zero is None or not self.run:
            self.sx = self.sy = 0.0
            self.tried = False
            return
        x, y = ax - self.zero[0], ay - self.zero[1]
        a = x * self.axis[0] + y * self.axis[1]
        self.d += self.v * dt + 0.5 * a * dt * dt
        self.v += a * dt
        self.t += dt
        if not self.known:
            self.find_axis(x, y, speed, dt)

    def find_axis(self, x, y, speed, dt):
        """A start pushes the robot forward: 0.6 s after it, the summed acceleration points forward and has the size of
        the speed. Two starts that agree within 30 degrees give the axis (averaging beats the motor vibration)."""
        self.sx += x * dt
        self.sy += y * dt
        if self.tried or self.t < 0.6:
            return
        self.tried = True
        h = math.hypot(self.sx, self.sy)
        if speed < 0.15 or not 0.5 < h / speed < 1.6:
            self.note = 'start at %.2f m/s not usable: IMU %.2f %.2f m/s' % (speed, self.sx, self.sy)
            return
        a = (self.sx / h, self.sy / h)
        self.note = 'start points %.0f deg from the IMU x axis' % math.degrees(math.atan2(a[1], a[0]))
        if self.first and a[0] * self.first[0] + a[1] * self.first[1] > 0.87:
            x, y = a[0] + self.first[0], a[1] + self.first[1]
            self.axis, self.known = (x / math.hypot(x, y), y / math.hypot(x, y)), True
        self.first = a


class BaseBridge(Node):
    def __init__(self):
        super().__init__('lanex_base_bridge')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.port = p('port', '')                      # '' = first USB serial, else the Pi's UART /dev/serial0
        self.baud = p('baud', 115200)
        self.r = p('wheel_radius', 0.0374)
        self.b = p('wheel_separation', 0.22)
        self.tpr = p('ticks_per_rev', 1501.0)
        self.max_w = p('max_wheel_speed', 25.0)        # rad/s, commands are scaled down to stay under it
        self.cmd_timeout = p('cmd_timeout', 0.3)       # s without /cmd_vel -> send zero
        self.joints = (p('left_joint', 'left_wheel_joint'), p('right_joint', 'right_wheel_joint'))
        self.imu_frame = p('imu_frame', 'imu_link')
        self.imu_upside_down = p('imu_upside_down', False)  # board mounted chips down: turn it 180 deg about x
        self.gyro_scale = p('gyro_scale', [1.0, 1.0])       # true / measured turn, for turning left and right
        self.sonar_fov = p('sonar_field_of_view', math.radians(15.0))
        self.sonar_min = p('sonar_min_range', 0.02)
        self.sonar_max = p('sonar_max_range', 4.0)
        self.sonars = [n for n in p('sonars', list(SONARS)) if n in SONARS]   # fitted on the robot
        self.gains = p('speed_gains', [0.0])            # [kff, kp, ki, pwm_min] sent at connect; [0.0] = firmware defaults

        self.pub_js = self.create_publisher(JointState, '/joint_states', 50)
        # the wheel odometry is calculated here: a program of its own for it cost 1/5 of a processor core
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10) if p('publish_odom', False) else None
        self.pose, self.odo_last, self.speed = (0.0, 0.0, 0.0), None, (0.0, 0.0)
        self.pub_imu = self.create_publisher(Imu, '/imu/data', 50)
        self.pub_ws = self.create_publisher(Float32MultiArray, '/base/wheel_speeds', 10)
        self.pub_log = self.create_publisher(String, '/base/log', 10)
        self.pub_sonar = {n: self.create_publisher(Range, f'/sonar/{n}/range', 10) for n in self.sonars}
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.pub_command = self.create_publisher(String, '/lanex/command', 10)
        self.create_subscription(String, '/lane_follower/state', self.on_state, 10)
        self.create_subscription(String, '/base/command', self.on_base_command, 10)
        self.follower_state = ''

        self.target = (0.0, 0.0)
        self.asked = (0.0, 0.0)             # (v, w) from /cmd_vel
        self.yaw_loop = YawRate() if p('yaw_rate_control', True) else None
        self.imu_file = os.path.expanduser('~/lanex_imu_ok')     # exists = the gyro passed its check on this robot
        if self.yaw_loop:
            self.yaw_loop.ok = os.path.exists(self.imu_file)
        self.imu_ok_saved = bool(self.yaw_loop and self.yaw_loop.ok)
        self.axis_file = os.path.expanduser('~/lanex_imu_axis')   # which way the IMU board points, found while driving
        try:
            axis = tuple(float(x) for x in open(self.axis_file).read().split())
            axis = axis if len(axis) == 2 and 0.99 < math.hypot(*axis) < 1.01 else None
        except (OSError, ValueError):
            axis = None
        self.imu_dist = ImuDistance(axis)
        self.enc0 = self.enc_dist = None
        self.esp_ms, self.enc_off, self.enc_last = 0, (0, 0), (0, 0)
        self.axis_saved = axis is not None
        self.gyro = 0.0
        self.t_cmd = 0.0
        self.yaw = 0.0
        self.t_imu = None
        self.ser = None
        self.lock = threading.Lock()
        self.n_lines = 0
        self.create_timer(0.03, self.send_cmd)          # 33 Hz
        self.create_timer(5.0, self.report)
        # The ESP32 can send while it receives nothing (loose wire Pi pin 8 -> VN): ask it something every second
        self.t_ask, self.t_reply, self.info = None, 0.0, ''
        self.tof_ms, self.tof_want, self.tof_tries = 0, 0, 0     # time per ToF measurement: in use, chosen on the page
        self.tof_file = os.path.expanduser('~/lanex_tof_ms')
        try:
            self.tof_want = min(66, max(20, int(open(self.tof_file).read())))
        except (OSError, ValueError):
            pass
        self.create_timer(1.0, self.ask)
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()

    # ---------------- serial ----------------
    def find_port(self):
        if self.port:
            return self.port
        for pat in ('/dev/serial/by-id/*', '/dev/ttyUSB*', '/dev/ttyACM*', '/dev/serial0', '/dev/ttyAMA0'):
            found = sorted(glob.glob(pat))
            if found:
                return found[0]
        return None

    def connect(self):
        port = self.find_port()
        if port is None:
            return False
        try:
            s = serial.Serial(port, self.baud, timeout=0.2)
        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f'cannot open {port}: {e}', throttle_duration_sec=5.0)
            return False
        time.sleep(0.1)
        s.reset_input_buffer()
        with self.lock:
            self.ser = s
        self.get_logger().info(f'ESP32 on {port} at {self.baud} baud')
        if len(self.gains) == 4:
            self.write('K %.3f %.3f %.3f %d' % (*self.gains[:3], int(self.gains[3])))
        self.write('?')
        return True

    def write(self, line):
        with self.lock:
            s = self.ser
        if s is None:
            return
        try:
            s.write((line + '\n').encode())
        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f'serial write failed: {e}')
            self.drop()

    def drop(self):
        with self.lock:
            s, self.ser = self.ser, None
        if s is not None:
            try:
                s.close()
            except Exception:
                pass

    def read_loop(self):
        buf = b''
        while rclpy.ok():
            if self.ser is None and not self.connect():
                time.sleep(1.0)
                continue
            try:
                # read in blocks: pyserial's readline() makes two system calls per byte, half a processor core at 50 Hz
                ser = self.ser
                buf += ser.read(ser.in_waiting or 1)
            except (serial.SerialException, OSError, AttributeError) as e:
                self.get_logger().warn(f'serial lost: {e}')
                self.drop()
                buf = b''
                continue
            *lines, buf = buf.split(b'\n')
            buf = buf[-500:]
            for raw in lines:
                try:
                    self.on_line(raw.decode('ascii', 'replace').strip())
                except (ValueError, IndexError):
                    pass                                   # half line at connect, noise
            time.sleep(0.008)

    # ---------------- ESP32 -> ROS ----------------
    def on_line(self, line):
        if not line:
            return
        self.n_lines += 1
        kind = line[0]
        if kind == 'S':
            f = line.split()
            if len(f) != 14:
                return
            ms, encl, encr = int(f[1]), int(f[2]), int(f[3])
            if ms < self.esp_ms:                 # the ESP32 restarted and counts from 0: go on from the last counts
                self.enc_off = self.enc_last
            encl, encr = encl + self.enc_off[0], encr + self.enc_off[1]
            self.esp_ms, self.enc_last = ms, (encl, encr)
            ax, ay, az, gx, gy, gz, wl, wr = map(float, f[4:12])
            if self.imu_upside_down:
                ay, az, gy, gz = -ay, -az, -gy, -gz
            gz *= self.gyro_scale[0] if gz > 0 else self.gyro_scale[1]
            pwml, pwmr = int(f[12]), int(f[13])
            now = self.get_clock().now()
            stamp = now.to_msg()
            k = 2 * math.pi / self.tpr
            js = JointState()
            js.header.stamp = stamp
            js.name = list(self.joints)
            # +0.5 tick: wheel_odometry floors angle * ticks_per_rev / 2pi back to whole ticks; this keeps it exact
            js.position = [(encl + 0.5) * k, (encr + 0.5) * k]
            js.velocity = [wl, wr]
            if self.pub_odom is None or getattr(self, 'n_s', 0) % 4 == 0:
                self.pub_js.publish(js)
            if self.pub_odom is not None:
                self.odometry(ms, encl, encr, stamp)

            t = now.nanoseconds * 1e-9
            if self.t_imu is not None:
                self.yaw = math.atan2(math.sin(self.yaw + gz * (t - self.t_imu)), math.cos(self.yaw + gz * (t - self.t_imu)))
            dt, self.t_imu = (t - self.t_imu if self.t_imu else 0.0), t
            self.gyro = gz
            if self.yaw_loop:
                v, w = self.asked
                fix = self.yaw_loop.update(w, gz, (wr - wl) * self.r / self.b, (v, w) != (0.0, 0.0), dt)
                self.target = self.wheels(v, w + fix)
            if self.enc0 is not None and abs(encl + encr - self.enc0) < 4 * self.tpr:     # a jump = the ESP32 restarted
                self.enc_dist += (encl + encr - self.enc0) / 2.0 * k * self.r
            self.enc0, self.enc_dist = encl + encr, self.enc_dist or 0.0
            self.imu_dist.update(ax, ay, az, math.sqrt(gx * gx + gy * gy + gz * gz), self.target != (0.0, 0.0),
                                 (wl + wr) / 2.0 * self.r, dt)
            self.n_s = getattr(self, 'n_s', 0) + 1
            if self.n_s % 4:                     # IMU and wheel speeds are only shown on the page: 12 per second is enough
                return
            imu = Imu()
            imu.header.stamp, imu.header.frame_id = stamp, self.imu_frame
            imu.orientation.z, imu.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
            imu.orientation_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.05]
            imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = gx, gy, gz
            imu.angular_velocity_covariance = [1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4]
            imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = ax, ay, az
            imu.linear_acceleration_covariance = [0.04, 0.0, 0.0, 0.0, 0.04, 0.0, 0.0, 0.0, 0.04]
            self.pub_imu.publish(imu)

            ws = Float32MultiArray()
            ws.data = [float(self.target[0]), float(self.target[1]), wl, wr, float(pwml), float(pwmr), self.asked[1], gz,
                       self.yaw_loop.out if self.yaw_loop else 0.0, float(bool(self.yaw_loop and self.yaw_loop.ok)),
                       self.enc_dist, self.imu_dist.d if self.imu_dist.zero else math.nan, float(self.imu_dist.still),
                       float(self.imu_dist.known), float(self.deaf()), *self.pose, *self.speed, float(self.tof_ms)]
            self.pub_ws.publish(ws)
        elif kind == 'U':
            _, _, i, cm = line.split()
            name = SONARS[int(i)]
            if name not in self.pub_sonar:
                return
            d = float(cm) / 100.0
            m = Range()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = f'sonar_{name}_link'
            m.radiation_type = Range.ULTRASOUND
            m.field_of_view = self.sonar_fov
            m.min_range, m.max_range = self.sonar_min, self.sonar_max
            m.range = d if self.sonar_min <= d <= self.sonar_max else self.sonar_max
            self.pub_sonar[name].publish(m)
        elif line == 'BTN':
            if self.follower_state in ('FOLLOW', 'CHANGE'):
                cmds = ['stop']
            else:
                cmds = ['reset', 'start']
            for c in cmds:
                self.pub_command.publish(String(data=c))
                time.sleep(0.05)
            self.get_logger().info(f'start button -> {" + ".join(cmds)}')
        elif kind == '#':
            if line.startswith('# LANEX base'):            # the answer to ask()
                self.t_reply = time.monotonic()
                got = re.search(r'\| tof (\d+) ms', line)
                self.tof_ms = int(got[1]) if got else 0
                if got and self.tof_want and self.tof_ms != self.tof_want and self.tof_tries < 5:
                    if self.target == (0.0, 0.0):              # it restarted: give it the chosen time again
                        self.tof_tries += 1
                        self.write('M%d' % self.tof_want)
                else:
                    self.tof_tries = 0 if got and self.tof_ms == self.tof_want else self.tof_tries
                if line == self.info:
                    return
                self.info = line
            self.get_logger().info(f'ESP32: {line[1:].strip()}')
            self.pub_log.publish(String(data=line[1:].strip()))

    def on_base_command(self, msg):
        # B (measure the gyro bias again) and R (restart the ESP32), and only while the wheels stand
        c = msg.data.strip()
        if c[:1] == 'M' and c[1:].isdigit():
            self.tof_want, self.tof_tries = min(66, max(20, int(c[1:]))), 0       # sent with the next answer of the ESP32
            try:
                with open(self.tof_file, 'w') as f:
                    f.write(str(self.tof_want))
            except OSError:
                pass
        if c in ('B', 'R') and self.target == (0.0, 0.0):
            self.write(c)
            if c == 'B':
                self.yaw = 0.0

    def on_state(self, msg):
        try:
            self.follower_state = json.loads(msg.data).get('state', '')
        except (ValueError, AttributeError):
            self.follower_state = msg.data.strip()

    def odometry(self, ms, encl, encr, stamp):
        last, self.odo_last = self.odo_last, (ms, encl, encr)
        if last is None:
            return
        dt = (ms - last[0]) * 1e-3                       # the ESP32's own clock: no jitter from the serial link
        if not 0.0 < dt < 2.0:                           # it restarted
            dt = 0.02
        k = 2 * math.pi * self.r / self.tpr
        dl, dr = (encl - last[1]) * k, (encr - last[2]) * k
        ds, dth = (dl + dr) / 2, (dr - dl) / self.b
        x, y, th = self.pose
        self.pose = (x + ds * math.cos(th + dth / 2), y + ds * math.sin(th + dth / 2), math.atan2(math.sin(th + dth), math.cos(th + dth)))
        self.speed = (ds / dt, dth / dt)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.pose[:2]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.pose[2] / 2), math.cos(self.pose[2] / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.speed
        self.pub_odom.publish(o)

    # ---------------- ROS -> ESP32 ----------------
    def on_cmd(self, msg):
        self.asked = (msg.linear.x, msg.angular.z)
        self.t_cmd = time.monotonic()
        self.target = self.wheels(self.asked[0], self.asked[1] + (self.yaw_loop.out if self.yaw_loop and self.asked != (0.0, 0.0) else 0.0))
        self.write('V %.3f %.3f' % self.target)          # at once; send_cmd repeats it for the ESP32's watchdog

    def wheels(self, v, w):
        wl = (v - w * self.b / 2) / self.r
        wr = (v + w * self.b / 2) / self.r
        peak = max(abs(wl), abs(wr))
        if peak > self.max_w:                      # keep the turn rate, slow down
            wl, wr = wl * self.max_w / peak, wr * self.max_w / peak
        return wl, wr

    def send_cmd(self):
        if time.monotonic() - self.t_cmd > self.cmd_timeout:
            self.asked = self.target = (0.0, 0.0)
        self.write('V %.3f %.3f' % self.target)

    def ask(self):
        if self.t_ask is None and self.ser is not None:
            self.t_ask = time.monotonic()
        self.write('?')

    def deaf(self):
        now = time.monotonic()
        return self.t_ask is not None and now - self.t_ask > 4.0 and now - self.t_reply > 3.2

    def report(self):
        if self.imu_dist.note:
            self.get_logger().info('IMU direction: ' + self.imu_dist.note)
            self.imu_dist.note = ''
        if self.imu_dist.known and not self.axis_saved:
            self.axis_saved = True
            x, y = self.imu_dist.axis
            self.get_logger().info('IMU forward direction found: %.0f deg from its x axis' % math.degrees(math.atan2(y, x)))
            try:
                with open(self.axis_file, 'w') as f:
                    f.write('%.5f %.5f' % (x, y))
            except OSError:
                pass
        if self.yaw_loop and self.yaw_loop.ok != self.imu_ok_saved:
            self.imu_ok_saved = self.yaw_loop.ok
            self.get_logger().info('IMU check passed: the gyro now corrects the steering' if self.imu_ok_saved else
                                   'IMU does not agree with the wheels: its steering correction is off')
            try:
                if self.imu_ok_saved:
                    open(self.imu_file, 'w').close()
                else:
                    os.remove(self.imu_file)
            except OSError:
                pass
        if self.ser is None:
            self.get_logger().warn('no ESP32 serial port yet (looking for /dev/ttyUSB*, /dev/ttyACM*)')
        elif self.n_lines == 0:
            self.get_logger().warn('ESP32 port open but nothing received: is lanex_base.ino flashed?')
        self.n_lines = 0

    def stop(self):
        self.write('V 0 0')


def main():
    if serial is None:
        raise SystemExit('pyserial missing: sudo apt install python3-serial')
    rclpy.init()
    node = BaseBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.drop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
