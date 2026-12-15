#!/usr/bin/env python3
"""MCT443 debug dashboard: live ZED streams + what the autonomy node sees and decides.

Main view (pick with the buttons above it, or click a tile on the right):
  Overlay   ZED left image with detected tape lines, steering target and state (/mct443/debug/image)
  Left      live ZED left stream   (/zed/zed_node/left/image_rect_color)
  Right     live ZED right stream  (/zed/zed_node/right/image_rect_color)
  Depth     live ZED depth, colour-coded 0 - depth_max m (/zed/zed_node/depth/depth_registered)
  Bird-eye  top-down floor view: red = tape pixels, coloured = fitted lines (/mct443/debug/bev)
Localization tab: true pose, EKF (encoders + IMU) and encoders alone on the track map, errors, raw data (localization_tab.py).
Driving: press MANUAL, then W A S D / arrow keys (space = stop) or the on-screen arrows. Works in both tabs.
Reset puts the robot and the boxes back (simulation) and restarts the filter.
Dashboard: state badge, run timer, sonar bars, speed / turn bars, lane info, Start / Stop / Change / Reset,
live tuning sliders, event log, snapshot (saves the main view to ~/mct443_snapshots).
"""
import json
import os
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.srv import SetParameters
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from python_qt_binding.QtCore import QEvent, Qt, QTimer, Signal
from python_qt_binding.QtGui import QImage, QPixmap
from python_qt_binding.QtWidgets import (QAbstractSpinBox, QApplication, QFrame, QGridLayout, QHBoxLayout, QLabel, QListWidget,
                                         QProgressBar, QPushButton, QSlider, QVBoxLayout, QWidget, QButtonGroup, QTabWidget)

from localization_tab import LocalizationTab, load_track

AUTONOMY_NODE = '/mct443_autonomy'
LOCALIZATION_NODE = '/mct443_localization'
ROBOT = 'mct443_robot'      # model name in Gazebo
DEPTH_MAX = 3.0
STATE_COLOURS = {'IDLE': '#7a8599', 'FOLLOW': '#2ecc71', 'CHANGE': '#f5a623', 'DONE': '#3d9df5',
                 'STOPPED': '#ff5c5c', 'BLOCKED': '#ff9f43', 'MANUAL': '#b48cf2', 'OFFLINE': '#555c6b'}
STREAMS = {  # key: (title, topic, sensor qos)
    'overlay': ('Overlay', '/mct443/debug/image', False),
    'left': ('Left', '/zed/zed_node/left/image_rect_color', True),
    'right': ('Right', '/zed/zed_node/right/image_rect_color', True),
    'depth': ('Depth', '/zed/zed_node/depth/depth_registered', True),
    'bev': ('Bird-eye', '/mct443/debug/bev', False),
}

QSS = """
QWidget { background:#0f131a; color:#d8dee9; font-family:'Ubuntu','DejaVu Sans'; font-size:13px; }
QFrame#card { background:#171d27; border:1px solid #252d3b; border-radius:10px; }
QLabel#cardTitle { color:#7f8ba3; font-size:11px; font-weight:bold; letter-spacing:1px; background:transparent; }
QLabel#big { font-size:22px; font-weight:bold; background:transparent; }
QLabel#value { font-size:15px; font-weight:bold; color:#e8edf5; background:transparent; }
QLabel#muted { color:#7f8ba3; background:transparent; }
QLabel#video { background:#05070a; border-radius:8px; color:#55607a; }
QLabel#tile { background:#05070a; border:2px solid #252d3b; border-radius:8px; color:#55607a; }
QLabel#tile:hover { border-color:#3dd6f5; }
QPushButton { background:#222a38; border:1px solid #2f3a4d; border-radius:7px; padding:7px 12px; font-weight:bold; }
QPushButton:hover { border-color:#3dd6f5; }
QPushButton:checked { background:#3dd6f5; color:#0f131a; border-color:#3dd6f5; }
QPushButton#start { background:#1f8f4e; border-color:#2ecc71; }
QPushButton#stop { background:#a83232; border-color:#ff5c5c; }
QPushButton#change { background:#a8701a; border-color:#f5a623; }
QProgressBar { background:#0b0f15; border:1px solid #252d3b; border-radius:5px; height:14px; text-align:center;
               color:#e8edf5; font-size:11px; }
QProgressBar::chunk { border-radius:4px; background:#3dd6f5; }
QSlider::groove:horizontal { height:6px; background:#252d3b; border-radius:3px; }
QSlider::handle:horizontal { background:#3dd6f5; width:14px; margin:-5px 0; border-radius:7px; }
QSlider::sub-page:horizontal { background:#2a7f93; border-radius:3px; }
QPushButton#pad { font-size:18px; padding:4px; min-height:30px; }
QPushButton#pad:pressed, QPushButton#pad[held="true"] { background:#b48cf2; color:#0f131a; }
QPushButton#manual:checked { background:#b48cf2; border-color:#b48cf2; }
QTabWidget::pane { border:0; }
QTabBar::tab { background:#171d27; border:1px solid #252d3b; border-radius:7px; padding:8px 20px; margin:0 6px 8px 0;
               font-weight:bold; color:#7f8ba3; }
QTabBar::tab:selected { color:#e8edf5; border-color:#3dd6f5; }
QDoubleSpinBox { background:#0b0f15; border:1px solid #2f3a4d; border-radius:5px; padding:2px 6px; }
QListWidget { background:#0b0f15; border:1px solid #252d3b; border-radius:6px; font-family:monospace; font-size:11px; }
"""


def msg_to_rgb(msg):
    """sensor_msgs/Image -> RGB uint8 array (depth is colour-coded)."""
    enc = msg.encoding
    if enc == '32FC1':
        d = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
        valid = np.isfinite(d) & (d > 0)
        n = np.zeros(d.shape, np.uint8)
        n[valid] = (255 * (1 - np.clip(d[valid] / DEPTH_MAX, 0, 1))).astype(np.uint8)
        c = cv2.applyColorMap(n, cv2.COLORMAP_TURBO)
        c[~valid] = 0
        return cv2.cvtColor(c, cv2.COLOR_BGR2RGB)
    ch = 4 if enc in ('rgba8', 'bgra8') else 3
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch)[:, :, :3]
    if enc.startswith('bgr'):
        a = a[:, :, ::-1]
    return np.ascontiguousarray(a)


def to_pixmap(rgb):
    h, w = rgb.shape[:2]
    return QPixmap.fromImage(QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888).copy())


class GuiNode(Node):
    def __init__(self):
        super().__init__('mct443_debug_gui')
        self.frames = {}       # key -> latest msg
        self.rates = {k: [] for k in STREAMS}
        self.state = {}
        self.state_t = 0.0
        # topics / nodes are parameters so the dashboard also drives the task1/task2 nodes (lane_detector + lane_follower)
        P = lambda n, d: self.declare_parameter(n, d).value
        STREAMS['overlay'] = ('Overlay', P('overlay_topic', STREAMS['overlay'][1]), False)
        STREAMS['bev'] = ('Bird-eye', P('bev_topic', STREAMS['bev'][1]), False)
        state_topic = P('state_topic', '/mct443/state')
        autonomy_node = P('autonomy_node', AUTONOMY_NODE)
        detector_node = P('detector_node', autonomy_node)   # node that owns dark_threshold
        self.change_at_init = P('change_at_init', 1.0)
        for key, (_, topic, sensor) in STREAMS.items():
            self.create_subscription(Image, topic, lambda m, k=key: self.on_frame(k, m),
                                     qos_profile_sensor_data if sensor else 2)
        self.create_subscription(String, state_topic, self.on_state, 10)
        self.pub_cmd = self.create_publisher(String, '/mct443/command', 10)
        self.param_cli = self.create_client(SetParameters, f'{autonomy_node}/set_parameters')
        self.det_cli = self.create_client(SetParameters, f'{detector_node}/set_parameters')
        self.track = load_track(self.declare_parameter('track_file', '').value)
        self.loc = None             # newest /localization/status
        self.create_subscription(String, '/localization/status', self.on_loc, 10)
        self.pub_manual = self.create_publisher(Twist, '/mct443/manual_cmd', 10)
        self.loc_cli = self.create_client(SetParameters, f'{LOCALIZATION_NODE}/set_parameters')
        self.loc_reset = self.create_client(Trigger, '/localization/reset')
        self.pose_cli = None
        try:                        # simulation only: move things in Gazebo
            from ros_gz_interfaces.srv import SetEntityPose
            self.pose_cli = self.create_client(SetEntityPose, f'/world/{self.track.get("world", "none")}/set_pose')
        except ImportError:
            pass

    def on_loc(self, msg):
        try:
            self.loc = json.loads(msg.data)
        except ValueError:
            pass

    def drive(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub_manual.publish(t)

    def restart_filter(self):
        if self.loc_reset.service_is_ready():
            self.loc_reset.call_async(Trigger.Request())

    def back_to_start(self):
        """Robot and boxes back to their start poses (Gazebo), then the filter restarts. False on a real robot."""
        if self.pose_cli is None or not self.pose_cli.service_is_ready():
            return False

        def move(name, x, y, z):
            req = self.pose_cli.srv_type.Request()
            req.entity.name, req.entity.type = name, req.entity.MODEL
            req.pose.position.x, req.pose.position.y, req.pose.position.z = float(x), float(y), float(z)
            req.pose.orientation.w = 1.0
            return self.pose_cli.call_async(req)
        for b in self.track['boxes']:
            move(b['name'], b['x'], b['y'], b['z'])
        x, y, _ = self.track['start']
        move(ROBOT, x, y, 0.01).add_done_callback(lambda _: self.restart_filter())
        return True

    def on_frame(self, key, msg):
        self.frames[key] = msg
        t = time.monotonic()
        r = self.rates[key]
        r.append(t)
        while r and t - r[0] > 2.0:
            r.pop(0)

    def fps(self, key):
        r = self.rates[key]
        return (len(r) - 1) / (r[-1] - r[0]) if len(r) > 2 and time.monotonic() - r[-1] < 1.0 else 0.0

    def on_state(self, msg):
        try:
            self.state = json.loads(msg.data)
            self.state_t = time.monotonic()
        except ValueError:
            pass

    def command(self, c):
        self.pub_cmd.publish(String(data=c))

    def set_param(self, name, value, cli=None):
        cli = cli or (self.det_cli if name == 'dark_threshold' else self.param_cli)
        if cli.service_is_ready():
            req = SetParameters.Request()
            req.parameters = [Parameter(name, value=value).to_parameter_msg()]
            cli.call_async(req)


class ClickLabel(QLabel):
    clicked = Signal()

    def mousePressEvent(self, e):
        self.clicked.emit()


def card(title):
    f = QFrame()
    f.setObjectName('card')
    lay = QVBoxLayout(f)
    lay.setContentsMargins(12, 10, 12, 12)
    lay.setSpacing(6)
    if title:
        t = QLabel(title.upper())
        t.setObjectName('cardTitle')
        lay.addWidget(t)
    return f, lay


class Dashboard(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.main_key = 'overlay'
        self.last_state = None
        self.run_t0 = None
        self.loc_seen = None
        self.setWindowTitle('MCT443 ZED debug')
        self.setStyleSheet(QSS)

        root = QVBoxLayout(self)
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(10)

        # ---------- top bar ----------
        top = QHBoxLayout()
        title = QLabel('MCT443 <span style="color:#3dd6f5">Autonomy</span> · ZED Mini')
        title.setObjectName('big')
        top.addWidget(title)
        top.addStretch(1)
        self.badge = QLabel('OFFLINE')
        self.badge.setAlignment(Qt.AlignCenter)
        self.badge.setMinimumWidth(130)
        top.addWidget(self.badge)
        self.kpis = {}
        for k, name in (('lane', 'LANE'), ('dist', 'DISTANCE'), ('changes', 'LANE CHANGES'), ('timer', 'RUN TIME')):
            box = QVBoxLayout()
            n = QLabel(name)
            n.setObjectName('cardTitle')
            v = QLabel('—')
            v.setObjectName('value')
            box.addWidget(n)
            box.addWidget(v)
            w = QWidget()
            w.setLayout(box)
            w.setMinimumWidth(110)
            top.addWidget(w)
            self.kpis[k] = v
        root.addLayout(top)

        body = QHBoxLayout()
        body.setSpacing(10)
        root.addLayout(body, 1)

        # ---------- main video ----------
        vcard, vlay = card('')
        sel = QHBoxLayout()
        self.sel_group = QButtonGroup(self)
        self.sel_btns = {}
        for key, (name, _, _) in STREAMS.items():
            b = QPushButton(name)
            b.setCheckable(True)
            b.clicked.connect(lambda _=False, k=key: self.set_main(k))
            self.sel_group.addButton(b)
            sel.addWidget(b)
            self.sel_btns[key] = b
        sel.addStretch(1)
        self.snap_btn = QPushButton('⬤  Snapshot')
        self.snap_btn.clicked.connect(self.snapshot)
        sel.addWidget(self.snap_btn)
        vlay.addLayout(sel)
        self.video = QLabel('waiting for camera …')
        self.video.setObjectName('video')
        self.video.setAlignment(Qt.AlignCenter)
        self.video.setMinimumSize(640, 360)
        vlay.addWidget(self.video, 1)
        self.video_info = QLabel('')
        self.video_info.setObjectName('muted')
        vlay.addWidget(self.video_info)
        self.tabs = QTabWidget()
        vision = QWidget()
        vision_lay = QHBoxLayout(vision)
        vision_lay.setContentsMargins(0, 0, 0, 0)
        vision_lay.setSpacing(10)
        vision_lay.addWidget(vcard, 5)

        # ---------- live tiles ----------
        tcard, tlay = card('Live streams')
        self.tiles = {}
        for key in ('left', 'right', 'depth', 'bev', 'overlay'):
            t = ClickLabel(STREAMS[key][0])
            t.setObjectName('tile')
            t.setAlignment(Qt.AlignCenter)
            t.setFixedSize(220, 124)
            t.setCursor(Qt.PointingHandCursor)
            t.clicked.connect(lambda k=key: self.set_main(k))
            cap = QLabel(STREAMS[key][0])
            cap.setObjectName('muted')
            tlay.addWidget(cap)
            tlay.addWidget(t)
            self.tiles[key] = (t, cap)
        tlay.addStretch(1)
        vision_lay.addWidget(tcard, 0)
        self.loc_tab = LocalizationTab(node.track, card, lambda n, v: node.set_param(n, v, node.loc_cli), self.restart_filter)
        self.tabs.addTab(vision, 'Camera')
        self.tabs.addTab(self.loc_tab, 'Localization')
        body.addWidget(self.tabs, 1)

        # ---------- right panel ----------
        side = QVBoxLayout()
        side.setSpacing(10)

        scard, slay = card('Sonars (HC-SR04)')
        self.sonar_bars = {}
        for n in ('left', 'center', 'right'):
            row = QHBoxLayout()
            lbl = QLabel(n.capitalize())
            lbl.setFixedWidth(52)
            lbl.setObjectName('muted')
            bar = QProgressBar()
            bar.setRange(0, 400)
            row.addWidget(lbl)
            row.addWidget(bar)
            slay.addLayout(row)
            self.sonar_bars[n] = bar
        side.addWidget(scard)

        mcard, mlay = card('Motion & lane')
        g = QGridLayout()
        self.v_bar = QProgressBar()
        self.v_bar.setRange(0, 60)
        self.w_bar = QProgressBar()
        self.w_bar.setRange(-150, 150)
        g.addWidget(self._muted('Speed'), 0, 0)
        g.addWidget(self.v_bar, 0, 1)
        g.addWidget(self._muted('Turn'), 1, 0)
        g.addWidget(self.w_bar, 1, 1)
        self.lane_info = QLabel('')
        self.lane_info.setTextFormat(Qt.RichText)
        self.lane_info.setStyleSheet('background:transparent')
        g.addWidget(self.lane_info, 2, 0, 1, 2)
        mlay.addLayout(g)
        side.addWidget(mcard)

        ccard, clay = card('Control')
        btns = QHBoxLayout()
        for text, cmd, oid in (('▶ Start', 'start', 'start'), ('■ Stop', 'stop', 'stop'),
                               ('⇄ Change', 'change', 'change'), ('↺ Reset', 'reset', 'reset')):
            b = QPushButton(text)
            b.setObjectName(oid)
            b.clicked.connect(lambda _=False, c=cmd: self.send(c))
            btns.addWidget(b)
        clay.addLayout(btns)
        sg = QGridLayout()
        specs = [('dark_threshold', 'Tape threshold', 10, 200, 70, 1, int),
                 ('speed', 'Speed m/s', 5, 60, 25, 100, float),
                 ('lookahead', 'Lookahead m', 30, 150, 70, 100, float),
                 ('obstacle_trigger', 'Change at m', 30, 200, int(round(self.node.change_at_init * 100)), 100, float)]
        for r, (name, label, lo, hi, val, div, typ) in enumerate(specs):
            s = QSlider(Qt.Horizontal)
            s.setRange(lo, hi)
            s.setValue(val)
            vl = QLabel(f'{val / div:g}' if div > 1 else str(val))
            vl.setFixedWidth(38)
            s.valueChanged.connect(lambda v, n=name, d=div, t=typ, l=vl: self.on_slider(n, v, d, t, l))
            sg.addWidget(self._muted(label), r, 0)
            sg.addWidget(s, r, 1)
            sg.addWidget(vl, r, 2)
        clay.addLayout(sg)
        side.addWidget(ccard)

        # ---------- manual driving ----------
        dcard, dlay = card('Drive')
        self.keys, self.pads, self.was_driving = set(), {}, False
        mode = QHBoxLayout()
        self.mode_btns = {}
        for text, m in (('AUTO', False), ('MANUAL', True)):
            b = QPushButton(text)
            b.setCheckable(True)
            b.setChecked(not m)
            b.setObjectName('manual' if m else 'auto')
            b.clicked.connect(lambda _=False, on=m: self.set_manual(on))
            mode.addWidget(b)
            self.mode_btns[m] = b
        dlay.addLayout(mode)
        pad = QGridLayout()
        for text, k, r, c in (('▲', 'up', 0, 1), ('◀', 'left', 1, 0), ('■', 'stop', 1, 1), ('▶', 'right', 1, 2),
                              ('▼', 'down', 2, 1)):
            b = QPushButton(text)
            b.setObjectName('pad')
            b.setFocusPolicy(Qt.NoFocus)
            b.pressed.connect(lambda key=k: self.key(key, True))
            b.released.connect(lambda key=k: self.key(key, False))
            pad.addWidget(b, r, c)
            self.pads[k] = b
        dlay.addLayout(pad)
        mg = QGridLayout()
        self.man = {}
        for r, (name, label, lo, hi, val) in enumerate((('v', 'Speed m/s', 5, 60, 25), ('w', 'Turn rad/s', 20, 250, 100))):
            sl = QSlider(Qt.Horizontal)
            sl.setRange(lo, hi)
            sl.setValue(val)
            vl = QLabel(f'{val / 100:g}')
            vl.setFixedWidth(38)
            sl.valueChanged.connect(lambda x, l=vl: l.setText(f'{x / 100:g}'))
            mg.addWidget(self._muted(label), r, 0)
            mg.addWidget(sl, r, 1)
            mg.addWidget(vl, r, 2)
            self.man[name] = sl
        dlay.addLayout(mg)
        dlay.addWidget(self._muted('Keys: W A S D or arrows, space = stop'))
        side.addWidget(dcard)
        self.drive_timer = QTimer(self)
        self.drive_timer.timeout.connect(self.drive_tick)
        self.drive_timer.start(50)
        QApplication.instance().installEventFilter(self)

        lcard, llay = card('Event log')
        self.log = QListWidget()
        llay.addWidget(self.log)
        side.addWidget(lcard, 1)

        side_w = QWidget()
        side_w.setLayout(side)
        side_w.setFixedWidth(380)
        body.addWidget(side_w)

        self.set_main('overlay')
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(25)

    # ---------- helpers ----------
    @staticmethod
    def _muted(text):
        l = QLabel(text)
        l.setObjectName('muted')
        return l

    def add_log(self, text):
        self.log.insertItem(0, f'{time.strftime("%H:%M:%S")}  {text}')
        while self.log.count() > 200:
            self.log.takeItem(self.log.count() - 1)

    def send(self, c):
        self.node.command(c)
        self.add_log(f'command: {c}')
        if c == 'start':
            self.run_t0 = self.run_t_end = time.monotonic()
        elif c == 'reset':
            self.run_t0 = None
            self.kpis['timer'].setText('—')
            # let the robot brake first, then put it back
            QTimer.singleShot(700, lambda: self.add_log('robot and boxes back at the start' if self.node.back_to_start()
                                                        else 'no simulator: robot not moved'))

    # ---------- manual driving ----------
    KEYMAP = {Qt.Key_W: 'up', Qt.Key_Up: 'up', Qt.Key_S: 'down', Qt.Key_Down: 'down', Qt.Key_A: 'left', Qt.Key_Left: 'left',
              Qt.Key_D: 'right', Qt.Key_Right: 'right', Qt.Key_Space: 'stop'}
    ARROWS = (Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right)

    @property
    def manual(self):
        return self.node.state.get('state') == 'MANUAL'

    def set_manual(self, on):
        self.keys.clear()
        if on:
            self.send('manual')
        elif self.manual:
            self.send('stop')

    def restart_filter(self):
        self.node.restart_filter()
        self.add_log('localization restarted at the start pose')

    def key(self, k, down):
        if down and k == 'stop':
            self.keys.clear()
        elif down:
            self.keys.add(k)
        else:
            self.keys.discard(k)
        for n, b in self.pads.items():
            held = n in self.keys
            if b.property('held') != held:
                b.setProperty('held', held)
                b.style().unpolish(b)
                b.style().polish(b)

    def eventFilter(self, obj, e):
        t = e.type()
        if t == QEvent.ApplicationDeactivate:       # window lost the keyboard: a release would never arrive
            for k in list(self.keys):
                self.key(k, False)
        elif t in (QEvent.KeyPress, QEvent.KeyRelease) and e.key() in self.KEYMAP:
            typing = isinstance(QApplication.focusWidget(), QAbstractSpinBox) and e.key() in self.ARROWS
            if t == QEvent.KeyRelease or (self.manual and not typing):
                if not e.isAutoRepeat():
                    self.key(self.KEYMAP[e.key()], t == QEvent.KeyPress)
                if self.manual and not typing:
                    return True
        return super().eventFilter(obj, e)

    def drive_tick(self):
        if not self.manual:
            self.was_driving = False
            return
        k = self.keys
        v = (('up' in k) - ('down' in k)) * self.man['v'].value() / 100
        w = (('left' in k) - ('right' in k)) * self.man['w'].value() / 100
        if v or w or self.was_driving:              # one zero after the last key, then silence
            self.node.drive(v, w)
        self.was_driving = bool(v or w)

    def set_main(self, key):
        self.main_key = key
        self.sel_btns[key].setChecked(True)
        self.main_rgb = None

    def on_slider(self, name, v, div, typ, lbl):
        value = typ(v / div) if div > 1 else typ(v)
        lbl.setText(f'{value:g}')
        self.node.set_param(name, value)

    def snapshot(self):
        if getattr(self, 'main_rgb', None) is None:
            return
        d = os.path.expanduser('~/mct443_snapshots')
        os.makedirs(d, exist_ok=True)
        p = os.path.join(d, f'{time.strftime("%Y%m%d_%H%M%S")}_{self.main_key}.png')
        cv2.imwrite(p, cv2.cvtColor(self.main_rgb, cv2.COLOR_RGB2BGR))
        self.add_log(f'snapshot saved {p}')

    @staticmethod
    def sonar_style(m):
        col = '#ff5c5c' if m < 0.6 else '#f5a623' if m < 1.2 else '#2ecc71'
        return f'QProgressBar::chunk {{ background:{col}; border-radius:4px; }}'

    # ---------- update loop ----------
    def tick(self):
        node = self.node
        frames = node.frames
        for key, msg in list(frames.items()):
            rgb = msg_to_rgb(msg)
            if key == self.main_key:
                self.main_rgb = rgb
                self.video.setPixmap(to_pixmap(rgb).scaled(self.video.width(), self.video.height(),
                                                           Qt.KeepAspectRatio, Qt.SmoothTransformation))
                extra = f'  ·  depth colour scale 0 – {DEPTH_MAX:g} m (red = near)' if key == 'depth' else ''
                self.video_info.setText(f'{STREAMS[key][1]}  ·  {msg.width}×{msg.height}  ·  '
                                        f'{node.fps(key):.0f} fps{extra}')
            if key in self.tiles:
                t, cap = self.tiles[key]
                small = cv2.resize(rgb, (216, int(216 * rgb.shape[0] / rgb.shape[1])), interpolation=cv2.INTER_AREA)
                t.setPixmap(to_pixmap(small))
                cap.setText(f'{STREAMS[key][0]}  ·  {node.fps(key):.0f} fps')
            if frames.get(key) is msg:
                del frames[key]

        if node.loc is not None and self.loc_seen is not node.loc:
            self.loc_seen = node.loc
            self.loc_tab.set_status(node.loc)

        st = node.state
        online = st and time.monotonic() - node.state_t < 1.5
        s = st.get('state', 'OFFLINE') if online else 'OFFLINE'
        col = STATE_COLOURS.get(s, '#7a8599')
        self.badge.setText(s)
        self.badge.setStyleSheet(f'background:{col};color:#0f131a;border-radius:14px;padding:6px 14px;'
                                 f'font-size:16px;font-weight:bold')
        if not online:
            return
        for m, b in self.mode_btns.items():
            b.setChecked(m == (s == 'MANUAL'))
        if s != self.last_state:
            if self.last_state is not None:
                self.add_log(f'state {self.last_state} → {s}  (lane {st.get("lane")}, {st.get("dist", 0):.2f} m)')
            if s in ('FOLLOW', 'CHANGE') and self.run_t0 is None:
                self.run_t0 = time.monotonic()
            self.last_state = s
        if s in ('FOLLOW', 'CHANGE') and self.run_t0:
            self.run_t_end = time.monotonic()
        self.kpis['lane'].setText(str(st.get('lane', '—')).upper())
        self.kpis['dist'].setText(f'{st.get("dist", 0):.2f} m')
        self.kpis['changes'].setText(str(st.get('changes', 0)))
        if self.run_t0:
            t = getattr(self, 'run_t_end', time.monotonic()) - self.run_t0
            self.kpis['timer'].setText(f'{int(t // 60):02d}:{t % 60:04.1f}')

        for n, bar in self.sonar_bars.items():
            m = st.get('sonar', {}).get(n)
            if m is None:
                bar.setValue(400)
                bar.setFormat('clear  > 4 m')
                bar.setStyleSheet(self.sonar_style(9))
            else:
                bar.setValue(int(m * 100))
                bar.setFormat(f'{m:.2f} m')
                bar.setStyleSheet(self.sonar_style(m))
        v, w = st.get('v', 0), st.get('w', 0)
        self.v_bar.setValue(int(v * 100))
        self.v_bar.setFormat(f'{v:.2f} m/s')
        self.w_bar.setValue(int(w * 100))
        self.w_bar.setFormat(f'{w:+.2f} rad/s')
        lines = st.get('line_y', [])
        self.lane_info.setText(
            f'<span style="color:#7f8ba3">Lines seen</span> <b>{st.get("lines")}</b> '
            f'<span style="color:#7f8ba3">at</span> {", ".join(f"{y:+.2f}" for y in lines)} m<br>'
            f'<span style="color:#7f8ba3">Lane centre</span> <b>{st.get("target_y", 0):+.3f} m</b> '
            f'<span style="color:#7f8ba3">at {st.get("lookahead", 0):.2f} m ahead</span><br>'
            f'<span style="color:#7f8ba3">Heading error</span> <b>{st.get("heading_deg", 0):+.1f}°</b>'
            f'  <span style="color:#7f8ba3">· vision</span> {st.get("fps", 0):.0f} fps')


def main():
    rclpy.init()
    app = QApplication(sys.argv)
    node = GuiNode()
    w = Dashboard(node)
    w.resize(1600, 960)
    w.show()
    # ROS callbacks run in their own thread, so every frame of every stream arrives (the Qt timer only draws)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    code = app.exec_()
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
