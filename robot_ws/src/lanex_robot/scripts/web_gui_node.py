#!/usr/bin/env python3
"""LANEX control page: a web page served by the robot itself, for a phone or a laptop. Python standard library only.

  http://<robot>:8000      robot's own Wi-Fi: http://192.168.4.1:8000     cable: http://10.42.0.47:8000

Modes      lane      lane keeping (Task 1)
           change    lane changing around obstacles (Task 2). Only available while the ultrasonics are switched on and all
                     three have passed the hand check (each one saw something near and then something far).
Safety     * Stop always works, from every open page, whatever the state.
           * manual driving: the page repeats the command 10 times a second. lane_follower stops after 0.4 s without one,
             lanex_base_bridge after 0.3 s and the ESP32 after another 0.3 s.
           * a run started from a page stops when that page is gone for 2.5 s (switchable on the page).
           * lane changing falls back to lane keeping, and a run stops, if an ultrasonic drops out.
           * the ESP32 going quiet during a run sends Stop, so the robot does not drive off when it comes back.
HTTP       GET  /  /api/state?c=<client id>  /view/lane  /view/bev  (camera and depth: zed_uvc, port 8080)
           POST /api/cmd  JSON {"cmd": ..., ...}, header X-LANEX: 1 (so another web site cannot send commands)
"""
import collections
import json
import math
import os
import subprocess
import socket
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Imu, Range
from std_msgs.msg import Float32MultiArray, String

SONARS = ('left', 'center', 'right')
DRIVING = ('FOLLOW', 'CHANGE', 'BLOCKED', 'HOME')
VIEWS = {'lane': '/lane/debug/image/compressed', 'bev': '/lane/debug/bev/compressed'}
DEAF = ('The ESP32 does not get the commands, so the wheels cannot move. Check the yellow wire (Pi pin 8 to VN on the ESP32) '
        'and the ground wire.')
MAX_SPEED = 0.98                  # m/s, limit of every speed control on the page
MAX_TURN = 1.5                    # rad/s, manual


class SonarCheck:
    """Decides whether one ultrasonic can be believed. "No echo" looks the same for a clear road and for a loose wire,
    so a sensor only counts as checked after it saw something near and then something far (a hand in front of it)."""

    def __init__(self):
        self.last = collections.deque(maxlen=15)     # newest readings in metres, inf = no echo
        self.t = 0.0
        self.near = None
        self.checked = False

    def add(self, r):
        self.t = time.monotonic()
        self.last.append(r)
        v = list(self.last)[-3:]
        if len(v) < 3:
            return
        if all(0.08 < x < 1.0 for x in v) and max(v) - min(v) < 0.10:
            if self.near is None or min(v) < self.near:
                self.near = min(v)
        if self.near is not None and all(x > self.near + 0.15 for x in v):
            self.checked = True

    def status(self):
        if time.monotonic() - self.t > 1.0:
            self.near, self.checked = None, False
            self.last.clear()
            return 'offline'
        if len(self.last) == self.last.maxlen and all(x < 0.08 for x in self.last):
            return 'stuck'
        return 'ok' if self.checked else 'unchecked'

    def reading(self):
        return round(self.last[-1], 3) if self.last and math.isfinite(self.last[-1]) else None


class CameraCheck(SonarCheck):
    """Obstacle distance from the ZED's depth. It sees the floor when the path is clear, so no hand check is needed."""

    def status(self):
        return 'offline' if time.monotonic() - self.t > 1.0 else 'ok'


class WebGui(Node):
    def __init__(self):
        super().__init__('web_gui')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.port = p('port', 8000)
        self.stop_distance = p('stop_distance', 0.35)          # values used when the ultrasonics are switched on
        self.obstacle_trigger = p('obstacle_trigger', 1.5)
        self.page_timeout = p('page_timeout', 2.5)
        self.camera_port = p('camera_port', 8080)
        with open(os.path.join(get_package_share_directory('lanex_robot'), 'web', 'index.html'), 'rb') as f:
            self.page = f.read()

        self.lock = threading.RLock()
        self.st, self.t_st = {}, 0.0                            # /lane_follower/state
        self.imu, self.t_imu = {}, 0.0
        self.ws, self.t_ws = [0.0] * 6, 0.0
        self.odom = {}
        self.sonar = {n: SonarCheck() for n in p('sonars', list(SONARS)) if n in SONARS}   # those fitted
        self.trip, self.odom_xy = 0.0, None
        self.tof_ms = 0                                       # time per ToF measurement in use, 0 = unknown
        self.deaf = False                                     # the ESP32 sends data but gets no commands
        self.dist, self.dist0 = None, (0.0, 0.0)               # forward distance: encoders, IMU; values at the last reset
        self.system = {}
        self.events = collections.deque(maxlen=60)
        self.event_id = 0
        self.pages = {}                                       # page id -> time of its last request
        self.run_client, self.stop_if_gone = None, True
        self.frames = {k: None for k in VIEWS}
        self.viewers = {k: 0 for k in VIEWS}
        self.view_subs = {}
        self.frame_cond = threading.Condition()
        self.stop_info = None                                 # why the last run stopped
        self.stops_dir = os.path.expanduser('~/lanex_stops')  # the last 5 stops with the camera picture of each: kept on the Pi
        self.stops, self.stops_lock = self.load_stops(), threading.Lock()      # newest first
        self.stop_why = ''                                    # reason of a stop that this program sent
        self.settings_file = os.path.expanduser('~/lanex_settings.json')     # settings from the page, kept over restarts
        self.settings, self.restored = {}, False

        self.pub_cmd = self.create_publisher(String, '/lanex/command', 10)
        self.pub_manual = self.create_publisher(Twist, '/lanex/manual_cmd', 10)
        self.pub_base = self.create_publisher(String, '/base/command', 10)
        self.create_subscription(String, '/lane_follower/state', self.on_state, 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
        if not p('odom_from_base', False):                      # else it comes with the wheel speeds: less work for the Pi
            self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Float32MultiArray, '/base/wheel_speeds', self.on_ws, 10)
        self.create_subscription(Log, '/rosout', self.on_log, 50)
        for n in self.sonar:
            self.create_subscription(Range, f'/sonar/{n}/range', lambda m, n=n: self.on_sonar(n, m), 10)
        self.sonar['camera'] = CameraCheck()
        self.create_subscription(Range, '/camera/obstacle/range', lambda m: self.on_sonar('camera', m), 10)
        self.follower = AsyncParameterClient(self, 'lane_follower')
        self.detector = AsyncParameterClient(self, 'lane_detector')
        self.create_timer(0.1, self.guard)
        self.camera = None                                        # /lane/camera: height and tilt in use
        self.pub_camera = self.create_publisher(String, '/lane/camera/set', 5)
        self.create_subscription(String, '/lane/camera', self.on_camera, 5)
        threading.Thread(target=self.system_loop, daemon=True).start()
        threading.Thread(target=self.restore_settings, daemon=True).start()
        self.start_http()

    # ---------------- ROS inputs ----------------
    def on_state(self, m):
        try:
            st = json.loads(m.data)
        except ValueError:
            return
        was, now = self.st.get('state'), st.get('state')
        self.st, self.t_st = st, time.monotonic()
        if was in DRIVING and now != was and (now not in DRIVING or now == 'BLOCKED'):
            self.stopped(st.get('why') if now in ('DONE', 'BLOCKED') else '')
        elif now in DRIVING and now != 'BLOCKED' and was != now:
            self.stop_info, self.stop_why = None, '' if was not in DRIVING else self.stop_why

    N_STOPS = 5

    def load_stops(self):
        try:
            with open(os.path.join(self.stops_dir, 'stops.json')) as f:
                return [{'id': int(s['id']), 'why': str(s['why']), 'dist': float(s['dist']), 'photo': bool(s['photo']),
                         'mode': str(s.get('mode', '')), 'speed': s.get('speed')} for s in json.load(f)][:self.N_STOPS]
        except (OSError, ValueError, KeyError, TypeError):
            return []

    def save_stop(self, info, jpg):
        with self.stops_lock:
            try:
                os.makedirs(self.stops_dir, exist_ok=True)
                if jpg:
                    with open(os.path.join(self.stops_dir, f'{info["id"]}.jpg'), 'wb') as f:
                        f.write(jpg)
                    info['photo'] = True
                keep = {f'{s["id"]}.jpg' for s in self.stops}
                for n in os.listdir(self.stops_dir):               # only our own pictures: <number>.jpg
                    if n.endswith('.jpg') and n[:-4].isdigit() and n not in keep:
                        os.remove(os.path.join(self.stops_dir, n))
                with open(os.path.join(self.stops_dir, 'stops.new'), 'w') as f:
                    json.dump(self.stops, f)
                os.replace(os.path.join(self.stops_dir, 'stops.new'), os.path.join(self.stops_dir, 'stops.json'))
            except OSError as e:
                self.get_logger().warn(f'cannot save the stop: {e}')

    def stop_picture(self, name):
        if not any(name == f'{s["id"]}.jpg' and s['photo'] for s in self.stops):
            return None
        try:
            with open(os.path.join(self.stops_dir, name), 'rb') as f:
                return f.read()
        except OSError:
            return None

    def stopped(self, why):
        why = why or self.stop_why or 'A stop command came, but not from this page: the robot button or another program.'
        self.stop_why = ''
        info = {'id': int(time.time() * 1000), 'why': why, 'dist': round(self.trip, 2), 'photo': False,
                'mode': 'Lane changing' if self.st.get('lane_change') else 'Lane keeping', 'speed': self.st.get('speed')}
        self.stop_info = info
        with self.stops_lock:
            self.stops = [info] + self.stops[:self.N_STOPS - 1]
        self.event(f'Stopped after {self.trip:.2f} m. {why}', 'warn')

        def photo():
            jpg = None
            try:
                with urllib.request.urlopen(f'http://127.0.0.1:{self.camera_port}/stream', timeout=2) as r:
                    buf = b''
                    while len(buf) < 400000:
                        buf += r.read(4096)
                        a = buf.find(b'\xff\xd8\xff')
                        b = buf.find(b'\xff\xd9', a + 3) if a >= 0 else -1
                        if b > 0:
                            jpg = buf[a:b + 2]
                            break
            except (OSError, ValueError):
                pass
            self.save_stop(info, jpg)
        threading.Thread(target=photo, daemon=True).start()

    # ---------------- settings kept over a restart ----------------
    KEEP = {'speed': (0.05, 0.98), 'change_speed': (0.10, 0.70), 'change_angle': (10.0, 28.0),
            'avoid_at': (0.1, 3.0), 'stop_at': (0.05, 0.60), 'steer_strength': (0.5, 2.5), 'lookahead': (0.4, 1.2),
            'ki_lateral': (0.0, 3.0), 'target_distance': (0.0, 30.0), 'no_change_after': (0.0, 30.0), 'blind_max': (0.05, 3.0), 'dark_threshold': (20, 160)}

    def keep(self, **values):
        self.settings.update(values)
        try:
            with open(self.settings_file + '.new', 'w') as f:
                json.dump(self.settings, f)
            os.replace(self.settings_file + '.new', self.settings_file)
        except OSError as e:
            self.get_logger().warn(f'cannot save the settings: {e}')

    def restore_settings(self):
        try:
            s = {}
            # the defaults the user chose, then what was changed on the page since
            for path in (os.path.join(get_package_share_directory('lanex_robot'), 'config', 'default_settings.json'), self.settings_file):
                try:
                    with open(path) as f:
                        s.update(json.load(f))
                except (OSError, ValueError, TypeError) as e:
                    self.get_logger().warn(f'settings file not used: {e}')
            ok = {k: min(hi, max(lo, float(s[k]))) for k, (lo, hi) in self.KEEP.items() if k in s}
            if s.get('start_lane') in ('left', 'right'):
                ok['start_lane'] = s['start_lane']
            if s.get('obstacle_sensor') in ('tof', 'camera', 'both'):
                ok['obstacle_sensor'] = s['obstacle_sensor']
            if s.get('mode') in ('lane', 'change'):
                ok['mode'] = s['mode']
            for k in ('sonar', 'stop_if_gone'):
                if k in s:
                    ok[k] = bool(s[k])
        except (OSError, ValueError, TypeError, AttributeError):
            self.restored = True
            return
        self.settings = ok
        v = dict(ok)
        self.stop_if_gone = v.pop('stop_if_gone', True)
        dark, mode = v.pop('dark_threshold', None), v.pop('mode', 'lane')
        self.obstacle_trigger = v.pop('avoid_at', self.obstacle_trigger)
        self.stop_distance = v.pop('stop_at', self.stop_distance)
        if 'sonar' in v:
            on = v.pop('sonar')
            v['stop_distance'], v['obstacle_trigger'] = (self.stop_distance, self.obstacle_trigger) if on else (0.0, 0.0)
        err, end = 'no answer', time.monotonic() + 40
        while err and rclpy.ok() and time.monotonic() < end:
            time.sleep(0.5)
            if not self.fresh(self.t_st):
                continue
            err = self.set_follower(wait=True, **v) if v else None
            if not err and dark is not None:
                err = self.wait_params(self.set_params(self.detector, {'dark_threshold': int(dark)}))
        if not err and 'start_lane' in v:
            self.command('reset')
        if not err and mode == 'change':                # the sensor has to send its first readings before
            end = time.monotonic() + 12
            while self.change_problem() and rclpy.ok() and time.monotonic() < end:
                time.sleep(0.2)
            why = self.change_problem() or self.set_follower(wait=True, lane_change_enabled=True)
            if not why:
                self.wait_state(lambda s: s.get('lane_change'))
            self.event(f'The mode is Lane keeping now, not Lane changing. {why}' if why else 'Mode: lane changing.', 'warn' if why else 'info')
        self.event('Your settings could not be loaded. Check them before you start.' if err else 'Your saved settings are loaded.',
                   'warn' if err else 'info')
        self.restored = True

    def on_imu(self, m):
        a, g, q = m.linear_acceleration, m.angular_velocity, m.orientation
        self.imu = {'acc': [round(a.x, 2), round(a.y, 2), round(a.z, 2)],
                    'gyro': [round(math.degrees(x), 1) for x in (g.x, g.y, g.z)],
                    'roll': round(math.degrees(math.atan2(a.y, a.z)), 1),
                    'pitch': round(math.degrees(math.atan2(-a.x, math.hypot(a.y, a.z))), 1),
                    'yaw': round(math.degrees(2 * math.atan2(q.z, q.w)), 1)}
        self.t_imu = time.monotonic()

    def on_odom(self, m):
        pos, q = m.pose.pose.position, m.pose.pose.orientation
        self.moved(pos.x, pos.y, 2 * math.atan2(q.z, q.w), m.twist.twist.linear.x, m.twist.twist.angular.z)

    def moved(self, x, y, yaw, v, w):
        if self.odom_xy is not None:
            self.trip += math.hypot(x - self.odom_xy[0], y - self.odom_xy[1])
        self.odom_xy = (x, y)
        self.odom = {'x': round(x, 3), 'y': round(y, 3), 'yaw': round(math.degrees(yaw), 1), 'v': round(v, 3), 'w': round(w, 3)}

    def on_ws(self, m):
        d = m.data
        self.ws, self.t_ws = [round(x, 2) for x in d[:10]], time.monotonic()
        self.dist = tuple(d[10:14]) if len(d) >= 14 else None
        self.tof_ms = int(d[20]) if len(d) >= 21 else 0
        if len(d) >= 20:
            self.moved(*d[15:20])
        deaf = len(d) >= 15 and d[14] > 0.5
        if deaf != self.deaf:
            self.deaf = deaf
            self.event(DEAF if deaf else 'The ESP32 gets commands again.', 'warn' if deaf else 'info')

    def reset_trip(self):
        self.trip = 0.0
        if self.dist:
            self.dist0 = tuple(0.0 if math.isnan(x) else x for x in self.dist[:2])

    def distances(self):
        if not self.dist:
            return None
        enc, imu, still, known = self.dist
        return {'enc': round(enc - self.dist0[0], 3), 'imu': None if math.isnan(imu) else round(imu - self.dist0[1], 3),
                'still': bool(still), 'axis': bool(known)}

    def on_sonar(self, name, m):
        with self.lock:
            self.sonar[name].add(m.range if m.range < m.max_range - 1e-3 else math.inf)

    def on_log(self, m):
        if m.name in ('lane_follower', 'lanex_base_bridge') and not m.msg.startswith('ESP32: LANEX base'):
            self.event(m.msg, 'warn' if m.level >= 30 else 'info')

    def on_frame(self, key, m):
        with self.frame_cond:
            self.frames[key] = m
            self.frame_cond.notify_all()

    def event(self, text, level='info'):
        with self.lock:
            self.event_id += 1
            self.events.append({'id': self.event_id, 't': time.time(), 'level': level, 'text': text})

    # ---------------- state ----------------
    def fresh(self, t, limit=1.0):
        return time.monotonic() - t < limit

    def driving(self):
        return self.st.get('state') in DRIVING

    def sonar_on(self):
        return self.st.get('stop_distance', 0.0) > 0.0 or self.st.get('obstacle_trigger', 0.0) > 0.0

    def change_problem(self):
        """Why lane changing is not allowed now, or None."""
        if not self.sonar_on():
            return 'Switch the distance sensor on first.'
        use = self.st.get('obstacle_sensor', 'tof')
        if use != 'camera' and 'center' not in self.sonar:
            return 'No centre distance sensor is fitted.'
        words = {'offline': 'sends no data', 'stuck': 'is stuck below 8 cm', 'unchecked': 'has not passed the hand check'}
        with self.lock:
            bad = [f'{"ToF" if n == "center" else "camera depth" if n == "camera" else n} {words[s]}'
                   for n, s in ((n, c.status()) for n, c in self.sonar.items() if use == 'both' or (n == 'camera') == (use == 'camera')) if s != 'ok']
        return 'Distance sensor not ready: ' + ', '.join(bad) + '.' if bad else None

    def start_problem(self):
        if not self.restored:
            return 'Your saved settings are still loading.'
        if not self.fresh(self.t_ws):
            return 'No data from the ESP32.'
        if self.deaf:
            return DEAF
        if not self.fresh(self.t_st):
            return 'No camera frames are reaching the lane follower.'
        if not self.st.get('lines'):
            return 'The camera sees no lane lines.'
        if self.st.get('lane_change'):
            return self.change_problem()
        return None

    def snapshot(self):
        with self.lock:
            sonar = {n: {'status': c.status(), 'range': c.reading()} for n, c in self.sonar.items()}
            events = list(self.events)[-30:]
        imu_ok, base_ok, follower_ok = self.fresh(self.t_imu), self.fresh(self.t_ws), self.fresh(self.t_st)
        return {'follower': self.st if follower_ok else None, 'driving': follower_ok and self.driving(),
                'mode': 'change' if self.st.get('lane_change') else 'lane',
                'obstacle_sensor': self.st.get('obstacle_sensor', 'tof'), 'sonar_on': self.sonar_on(), 'sonar': sonar, 'change_problem': self.change_problem(),
                'start_problem': self.start_problem(), 'deaf': DEAF if self.deaf and base_ok else None,
                'imu': self.imu if imu_ok else None, 'odom': self.odom if base_ok else None,
                'wheels': self.ws if base_ok else None, 'trip': round(self.trip, 3),
                'dist': self.distances() if base_ok else None,
                'tof_ms': self.tof_ms or None, 'avoid': {'start': self.obstacle_trigger, 'stop': self.stop_distance},
                'stop': self.stop_info, 'stops': self.stops, 'stop_if_gone': self.stop_if_gone, 'system': self.system, 'events': events,
                'camera': self.camera, 'max_speed': MAX_SPEED, 'camera_port': self.camera_port}

    def guard(self):
        """10 Hz: safety rules, and debug-image subscriptions only while somebody looks at them."""
        now = time.monotonic()
        if self.fresh(self.t_st):
            if self.st.get('lane_change'):
                why = self.change_problem()
                if why:
                    if self.driving() and self.st.get('state') != 'HOME':
                        self.stop_why = why
                        self.command('stop')
                    self.set_follower(lane_change_enabled=False)
                    self.event(f'Back to lane keeping. {why}', 'warn')
                    self.st['lane_change'] = False
            if self.driving():
                if not self.fresh(self.t_ws):
                    self.stop_why = 'No data from the ESP32. Check its power and its wires to the Pi.'
                    self.command('stop')
                elif self.deaf:
                    self.stop_why = DEAF
                    self.command('stop')
                elif (self.stop_if_gone and self.run_client
                      and now - self.pages.get(self.run_client, 0.0) > self.page_timeout):
                    self.stop_why = ('The page lost its Wi-Fi connection to the robot, or the phone screen went off. '
                                     'You can switch this off with "Stop if this page disconnects".')
                    self.command('stop')
                    self.run_client = None
        elif self.t_st and self.driving():
            self.stop_why = 'No pictures from the camera. Check its cable.'
            self.command('stop')
            self.stopped('')
            self.st['state'] = 'STOPPED'
        for k, topic in VIEWS.items():
            if self.viewers[k] and k not in self.view_subs:
                self.view_subs[k] = self.create_subscription(CompressedImage, topic, lambda m, k=k: self.on_frame(k, m), 1)
            elif not self.viewers[k] and k in self.view_subs:
                self.destroy_subscription(self.view_subs.pop(k))
                self.frames[k] = None

    def system_loop(self):
        def read(path):
            try:
                with open(path) as f:
                    return f.read().strip()
            except OSError:
                return None
        while rclpy.ok():
            s = {'load': round(os.getloadavg()[0], 1), 'cores': os.cpu_count()}
            t = read('/sys/class/thermal/thermal_zone0/temp')
            s['temp'] = round(int(t) / 1000, 1) if t else None
            up = read('/proc/uptime')
            s['uptime'] = int(float(up.split()[0])) if up else None
            try:
                v = int(subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True, text=True,
                                       timeout=3).stdout.strip().split('=')[1], 16)
                s['power'] = 'low now' if v & 1 else 'was low' if v & 0x10000 else 'ok'
            except (OSError, IndexError, ValueError, subprocess.SubprocessError):
                s['power'] = None
            self.system = s
            time.sleep(4.0)

    # ---------------- commands ----------------
    def command(self, c):
        self.pub_cmd.publish(String(data=c))

    def set_params(self, client, values):
        if not client.services_are_ready():
            return 'The robot software is still starting.'
        fut = client.set_parameters([Parameter(k, value=v) for k, v in values.items()])
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        return fut, done

    def set_follower(self, wait=False, **values):
        r = self.set_params(self.follower, values)
        return self.wait_params(r) if wait else None

    def wait_params(self, r):
        if isinstance(r, str):
            return r
        fut, done = r
        if not done.wait(3.0) or not all(x.successful for x in fut.result().results):
            return 'The robot did not accept the setting.'
        return None

    def wait_state(self, test, timeout=1.5):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.fresh(self.t_st) and test(self.st):
                return True
            time.sleep(0.03)
        return False

    def run_command(self, d, client):
        """One command from a page. Returns an error text or None."""
        cmd = d.get('cmd')
        num = lambda k, lo, hi: min(hi, max(lo, float(d[k])))
        if cmd == 'stop':
            self.run_client = None
            self.stop_why = 'STOP was pressed on the page.'
            for _ in range(3):
                self.command('stop')
                time.sleep(0.02)
            return None
        if cmd == 'start':
            why = self.start_problem()
            if why:
                return why
            if self.driving():
                return 'The robot is already driving.'
            self.command('reset')
            time.sleep(0.05)
            self.reset_trip()
            self.pages[client] = time.monotonic()
            self.run_client = client
            self.command('start')
            return None if self.wait_state(lambda s: s.get('state') in DRIVING) else 'The robot did not start.'
        if cmd == 'home':
            if self.driving() or self.st.get('state') == 'MANUAL':
                return 'Stop the robot first.'
            if not self.fresh(self.t_ws):
                return 'No data from the ESP32.'
            if self.deaf:
                return DEAF
            if not self.fresh(self.t_st):
                return 'No pictures from the camera.'
            if self.st.get('home', 0.0) < 0.1:
                return 'There is no run to drive back.'
            self.pages[client] = time.monotonic()
            self.run_client = client
            self.command('home')
            ok = self.wait_state(lambda s: s.get('state') == 'HOME')
            return None if ok else 'The car does not stand on the path of its last run, so it cannot drive back.'
        if cmd == 'manual':
            if not d.get('on'):
                self.command('stop')
                self.command('reset')
                return None
            if self.driving():
                return 'Stop the run first.'
            if not self.fresh(self.t_ws):
                return 'No data from the ESP32.'
            if self.deaf:
                return DEAF
            self.command('manual')
            return None if self.wait_state(lambda s: s.get('state') == 'MANUAL') else 'Manual driving did not start.'
        if cmd == 'drive':
            if self.st.get('state') != 'MANUAL':
                return 'Not in manual driving.'
            t = Twist()
            t.linear.x, t.angular.z = num('v', -MAX_SPEED, MAX_SPEED), num('w', -MAX_TURN, MAX_TURN)
            self.pub_manual.publish(t)
            return None
        if cmd == 'trip_reset':
            self.reset_trip()
            return None
        if cmd == 'stop_if_gone':
            self.stop_if_gone = bool(d.get('on'))
            self.keep(stop_if_gone=self.stop_if_gone)
            return None
        if cmd == 'change_now':
            if self.st.get('state') != 'FOLLOW' or not self.st.get('lane_change'):
                return 'Only while driving in lane-changing mode.'
            self.command('change')
            return None
        if cmd == 'speed':
            v = num('value', 0.05, MAX_SPEED)
            err = self.set_follower(wait=True, speed=v)
            if not err:
                self.keep(speed=v)
            return err
        # the settings below only change while the robot stands
        if self.driving() or self.st.get('state') == 'MANUAL':
            return 'Stop the robot first.'
        if cmd == 'sonar':
            on = bool(d.get('on'))
            v = {'stop_distance': self.stop_distance if on else 0.0, 'obstacle_trigger': self.obstacle_trigger if on else 0.0}
            if not on:
                v['lane_change_enabled'] = False
            err = self.set_follower(wait=True, **v)
            if not err:
                self.keep(sonar=on)
                self.wait_state(lambda s: self.sonar_on() == on)
                self.event('Distance sensor switched ' + ('on.' if on else 'off. The robot will not stop for obstacles.'))
            return err
        if cmd == 'obstacle_sensor':
            use = d.get('use')
            if use not in ('tof', 'camera', 'both'):
                return 'Unknown sensor.'
            err = self.set_follower(wait=True, obstacle_sensor=use)
            if not err:
                self.keep(obstacle_sensor=use)
                self.wait_state(lambda s: s.get('obstacle_sensor') == use)
                self.event('Obstacles are now measured with ' + {'tof': 'the ToF sensor.', 'camera': "the camera's depth.",
                                                                 'both': 'the ToF sensor and the camera, the nearer one counts.'}[use])
                self.wait_state(lambda s: not (self.st.get('lane_change') and self.change_problem()))      # first readings
            return err
        if cmd == 'mode':
            change = d.get('mode') == 'change'
            if change and self.change_problem():
                return self.change_problem()
            err = self.set_follower(wait=True, lane_change_enabled=change)
            if not err:
                self.keep(mode='change' if change else 'lane')
                self.wait_state(lambda s: bool(s.get('lane_change')) == change)
                self.event('Mode: ' + ('lane changing.' if change else 'lane keeping.'))
            return err
        if cmd == 'no_change':
            v = num('value', 1.0, 30.0) if d.get('on') else 0.0
            err = self.set_follower(wait=True, no_change_after=float(v))
            if not err:
                self.keep(no_change_after=float(v))
                self.wait_state(lambda s: s.get('no_change_after') == v)
                self.event(f'No lane changes after {v:.1f} m.' if v else 'Lane changes are allowed on the whole way.')
            return err
        if cmd == 'target':
            v = num('value', 5.0, 30.0) if d.get('on') else 0.0
            err = self.set_follower(wait=True, target_distance=float(v))
            if not err:
                self.keep(target_distance=float(v))
                self.wait_state(lambda s: s.get('target_distance') == v)
                self.event(f'Target distance: the robot stops after {v:.1f} m.' if v else 'Target distance switched off.')
            return err
        if cmd == 'start_lane' and d.get('lane') in ('left', 'right'):
            err = self.set_follower(wait=True, start_lane=d['lane'])
            if not err:
                self.keep(start_lane=d['lane'])
                self.command('reset')
            return err
        if cmd == 'camera_measure':
            self.pub_camera.publish(String(data='{"measure": true}'))
            return None
        if cmd == 'camera_set':
            self.pub_camera.publish(String(data=json.dumps({'height': num('height', 0.08, 0.7), 'tilt': num('tilt', -8, 45)})))
            return None
        if cmd == 'tune':
            limits = {'change_speed': (0.10, 0.70), 'change_angle': (10.0, 28.0), 'avoid_at': (0.1, 3.0), 'stop_at': (0.05, 0.60), 'blind_max': (0.05, 3.0),
                      'lookahead': (0.4, 1.2), 'steer_strength': (0.5, 2.5), 'ki_lateral': (0.0, 3.0), 'dark_threshold': (20, 160)}
            k = d.get('name')
            if k not in limits:
                return 'Unknown setting.'
            v = num('value', *limits[k])
            if k in ('avoid_at', 'stop_at'):
                name = {'avoid_at': 'obstacle_trigger', 'stop_at': 'stop_distance'}[k]
                err = self.set_follower(wait=True, **{name: v}) if self.sonar_on() else None      # off = both stay 0
                if not err:
                    setattr(self, name, v)
            elif k == 'dark_threshold':
                err = self.wait_params(self.set_params(self.detector, {k: int(v)}))
            else:
                err = self.set_follower(wait=True, **{k: v})
            if not err:
                self.keep(**{k: v})
            return err
        if cmd == 'tof_ms':
            if self.driving() or self.st.get('state') == 'MANUAL':
                return 'Stop the robot and switch manual driving off first.'
            if not self.tof_ms:
                return 'The ESP32 needs its new program for this.'
            self.pub_base.publish(String(data='M%d' % num('value', 20, 66)))
            return None
        if cmd == 'esp_restart':
            if self.driving() or self.st.get('state') == 'MANUAL':
                return 'Stop the robot and switch manual driving off first.'
            self.pub_base.publish(String(data='R'))
            self.event('ESP32 restart: keep the robot still for 5 seconds.')
            return None
        if cmd == 'gyro':
            self.pub_base.publish(String(data='B'))
            self.event('Gyro calibration: keep the robot still for 2 seconds.')
            return None
        return 'Unknown command.'

    def on_camera(self, m):
        try:
            c = json.loads(m.data)
        except ValueError:
            return
        if self.camera and c.get('n') != self.camera.get('n') and c.get('msg'):
            self.event(c['msg'] + (f' Height {c["height"] * 100:.1f} cm, tilt {c["tilt"]:.1f} degrees down.'
                                   if c.get('height') and 'not' not in c['msg'] else ''))
        self.camera = c

    # ---------------- web server ----------------
    def start_http(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'
            disable_nagle_algorithm = True
            timeout = 20

            def log_message(self, *a):
                pass

            def reply(self, code, body, kind='application/json'):
                self.send_response(code)
                self.send_header('Content-Type', kind)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Frame-Options', 'DENY')
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                u = urlparse(self.path)
                if u.path == '/':
                    self.reply(200, node.page, 'text/html; charset=utf-8')
                elif u.path == '/api/state':
                    c = parse_qs(u.query).get('c', [''])[0][:40]
                    if c:
                        if len(node.pages) > 200:
                            node.pages.clear()
                        node.pages[c] = time.monotonic()
                    self.reply(200, json.dumps(node.snapshot()).encode())
                elif u.path.startswith('/stops/'):
                    jpg = node.stop_picture(u.path[7:])
                    self.reply(200 if jpg else 404, jpg or b'{}', 'image/jpeg' if jpg else 'application/json')
                elif u.path.startswith('/view/') and u.path[6:] in VIEWS:
                    self.stream(u.path[6:])
                else:
                    self.reply(404, b'{}')

            def do_POST(self):
                try:
                    n = int(self.headers.get('Content-Length', 0))
                    if self.path != '/api/cmd' or self.headers.get('X-LANEX') != '1' or not 0 < n < 2000:
                        self.close_connection = True
                        return self.reply(403, b'{"error": "refused"}')
                    d = json.loads(self.rfile.read(n))
                    err = node.run_command(d, str(d.get('c', ''))[:40])
                except (ValueError, KeyError, TypeError, AttributeError):
                    err = 'Bad request.'
                self.reply(200, json.dumps({'error': err}).encode())

            def stream(self, key):
                self.close_connection = True
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                # a small send buffer: on slow Wi-Fi pictures are skipped instead of arriving late
                self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
                node.viewers[key] += 1
                sent, last = None, 0.0
                try:
                    while rclpy.ok():
                        with node.frame_cond:
                            node.frame_cond.wait(1.0)
                            m = node.frames[key]
                        if m is None or m is sent or time.monotonic() - last < 0.025:
                            continue
                        sent, last = m, time.monotonic()
                        jpg = bytes(m.data)
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(jpg)
                                         + jpg + b'\r\n')
                except OSError:
                    pass
                finally:
                    node.viewers[key] -= 1

        srv = ThreadingHTTPServer(('0.0.0.0', self.port), Handler)
        srv.daemon_threads = True
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.get_logger().info(f'control page on port {self.port}')


def main():
    cv2.setNumThreads(1)
    rclpy.init()
    node = WebGui()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
