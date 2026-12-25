#!/usr/bin/env python3
"""Localization tab of the dashboard: track map with the true pose, the EKF and the encoders alone; errors; raw IMU and
encoder data; switches and noise levels of the sensors. Data: /localization/status (JSON)."""
import json
import math
from collections import deque

from python_qt_binding.QtCore import QPointF, QRectF, Qt
from python_qt_binding.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from python_qt_binding.QtWidgets import (QCheckBox, QDoubleSpinBox, QFrame, QGridLayout, QHBoxLayout, QLabel, QPushButton,
                                         QVBoxLayout, QWidget)

SURFACE, GRID, INK, INK2, MUTED = '#171d27', '#252d3b', '#e8edf5', '#b4bdcc', '#7f8ba3'
TRUTH, EKF, ENC = '#e8edf5', '#3987e5', '#d95926'
LEFT, RIGHT, GYRO = '#199e70', '#c98500', '#9085e9'
WINDOW = 30.0       # s shown in the plots
NO_MAP = {'length': 20.0, 'tape_width': 0.048, 'tapes': [-0.448, 0.0, 0.448], 'boxes': [], 'start': [0.15, -0.224, 0.0]}


def load_track(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return NO_MAP


def small_font(size=9):
    f = QFont()
    f.setPointSize(size)
    return f


class MapView(QWidget):
    """Top: the whole track. Below: close-up that follows the robot (mouse wheel = zoom)."""
    TRAILS = (('truth', TRUTH, Qt.DashLine), ('enc', ENC, Qt.SolidLine), ('ekf', EKF, Qt.SolidLine))

    def __init__(self, track):
        super().__init__()
        self.track = track
        self.zoom_m = 3.0               # width of the close-up in metres
        self.trail = {k: [] for k, _, _ in self.TRAILS}
        self.st = None
        self.setMinimumHeight(260)

    def clear(self):
        for t in self.trail.values():
            t.clear()

    def set_status(self, st):
        self.st = st
        for k, t in self.trail.items():
            p = st.get(k)
            if p and (not t or math.hypot(p[0] - t[-1].x(), p[1] - t[-1].y()) > 0.01):
                t.append(QPointF(p[0], p[1]))
                if len(t) > 12000:
                    del t[::2]
        self.update()

    def wheelEvent(self, e):
        self.zoom_m = min(22.0, max(0.8, self.zoom_m * (0.85 if e.angleDelta().y() > 0 else 1.18)))
        self.update()

    def draw_view(self, q, rect, cx, cy, scale, robot_min_px):
        q.save()
        q.setClipRect(rect)
        q.fillRect(rect, QColor('#0b0f15'))
        X = lambda x: rect.center().x() + (x - cx) * scale
        Y = lambda y: rect.center().y() - (y - cy) * scale
        tr = self.track
        ys = tr['tapes']
        q.fillRect(QRectF(X(0), Y(max(ys)), tr['length'] * scale, (max(ys) - min(ys)) * scale), QColor('#1d2430'))
        q.setPen(Qt.NoPen)
        for y in ys:
            h = max(1.5, tr['tape_width'] * scale)
            q.fillRect(QRectF(X(0), Y(y) - h / 2, tr['length'] * scale, h), QColor('#566176'))
        for b in tr['boxes']:
            q.setBrush(QColor('#8a6a42'))
            q.drawRect(QRectF(X(b['x'] - b['size'][0] / 2), Y(b['y'] + b['size'][1] / 2), b['size'][0] * scale, b['size'][1] * scale))
        q.setRenderHint(QPainter.Antialiasing)
        for k, col, style in self.TRAILS:
            if len(self.trail[k]) > 1:
                q.setBrush(Qt.NoBrush)
                q.setPen(QPen(QColor(col), 2, style))
                q.drawPolyline(QPolygonF([QPointF(X(p.x()), Y(p.y())) for p in self.trail[k]]))
        if self.st:
            for k, col, _ in self.TRAILS:
                p = self.st.get(k)
                if not p:
                    continue
                c, s = math.cos(p[2]), math.sin(p[2])
                f = max(1.0, robot_min_px / (0.25 * scale))
                # base_footprint is under the rear axle: the CAD robot reaches 0.25 m forward and 0.045 m back, 0.29 m over the wheels
                pts = [QPointF(X(p[0] + (u * c - v * s) * f), Y(p[1] + (u * s + v * c) * f))
                       for u, v in ((0.25, 0.0), (0.17, 0.145), (-0.045, 0.145), (-0.045, -0.145), (0.17, -0.145))]
                fill = QColor(col)
                fill.setAlpha(60)
                q.setPen(QPen(QColor(col), 2))
                q.setBrush(fill)
                q.drawPolygon(QPolygonF(pts))
        q.restore()
        return X, Y

    def paintEvent(self, _):
        q = QPainter(self)
        w, h = self.width(), self.height()
        tr = self.track
        strip_h = 64
        q.setFont(small_font())
        ox = (w - 8) / (tr['length'] + 0.6)
        strip = QRectF(0, 0, w, strip_h)
        X, _ = self.draw_view(q, strip, tr['length'] / 2, 0.0, ox, 12)
        q.setPen(QColor(MUTED))
        for m in range(0, int(tr['length']) + 1, 2):
            q.drawText(QRectF(X(m) - 20, strip_h + 1, 40, 14), Qt.AlignCenter, f'{m} m')
        body = QRectF(0, strip_h + 20, w, h - strip_h - 20)
        ref = (self.st or {}).get('truth') or (self.st or {}).get('ekf') or tr['start']
        scale = w / self.zoom_m
        # keep the estimate in view too: centre between the truth and the EKF
        est = (self.st or {}).get('ekf') or ref
        cx = (ref[0] + est[0]) / 2
        cy = (ref[1] + est[1]) / 2 if body.height() / scale < 1.4 else 0.0
        self.draw_view(q, body, cx, cy, scale, 0)
        bar = 0.5 if self.zoom_m < 5 else 2.0
        q.setPen(QPen(QColor(INK2), 2))
        y = body.bottom() - 10
        q.drawLine(QPointF(12, y), QPointF(12 + bar * scale, y))
        q.drawText(QPointF(16, y - 5), f'{bar:g} m')


class StripPlot(QWidget):
    """Scrolling time plot, one axis. series: [(label, colour)]. Hover shows the values at that time."""

    def __init__(self, title, unit, series, floor, symmetric=False):
        super().__init__()
        self.title, self.unit, self.series = title, unit, series
        self.floor, self.symmetric = floor, symmetric
        self.data = deque(maxlen=int(WINDOW * 25))
        self.hover = None
        self.setMouseTracking(True)
        self.setMinimumHeight(120)

    def add(self, t, values):
        self.data.append((t, values))
        self.update()

    def mouseMoveEvent(self, e):
        self.hover = e.pos().x()
        self.update()

    def leaveEvent(self, _):
        self.hover = None
        self.update()

    def paintEvent(self, _):
        q = QPainter(self)
        q.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        q.setFont(small_font())
        fm = q.fontMetrics()
        q.setPen(QColor(INK2))
        q.drawText(QPointF(0, 11), f'{self.title} ({self.unit})')
        if len(self.series) > 1:                    # legend
            x = w
            for label, col in reversed(self.series):
                x -= fm.horizontalAdvance(label) + 4
                q.setPen(QColor(INK2))
                q.drawText(QPointF(x, 11), label)
                q.setPen(QPen(QColor(col), 2))
                q.drawLine(QPointF(x - 16, 7), QPointF(x - 4, 7))
                x -= 26
        r = QRectF(38, 18, w - 42, h - 34)
        vals = [abs(v) if self.symmetric else v for _, vs in self.data for v in vs if v is not None]
        top = self.nice(max([self.floor] + vals))
        lo = -top if self.symmetric else 0.0
        Y = lambda v: r.bottom() - (v - lo) / (top - lo) * r.height()
        for v in (lo, (lo + top) / 2, top):
            q.setPen(QPen(QColor(GRID), 1))
            q.drawLine(QPointF(r.left(), Y(v)), QPointF(r.right(), Y(v)))
            q.setPen(QColor(MUTED))
            q.drawText(QRectF(0, Y(v) - 8, 34, 16), Qt.AlignRight | Qt.AlignVCenter, f'{v:g}')
        q.drawText(QRectF(r.left(), h - 15, 80, 14), Qt.AlignLeft, f'−{WINDOW:g} s')
        q.drawText(QRectF(r.right() - 80, h - 15, 80, 14), Qt.AlignRight, 'now')
        if not self.data:
            return
        t1 = self.data[-1][0]
        X = lambda t: r.right() - (t1 - t) / WINDOW * r.width()
        rows = [d for d in self.data if 0 <= t1 - d[0] <= WINDOW]
        for i, (_, col) in enumerate(self.series):
            pts = [QPointF(X(t), Y(v[i])) for t, v in rows if v[i] is not None]
            if len(pts) > 1:
                q.setPen(QPen(QColor(col), 2))
                q.drawPolyline(QPolygonF(pts))
        if self.hover is not None and rows and r.left() <= self.hover <= r.right():
            t, v = min(rows, key=lambda d: abs(X(d[0]) - self.hover))
            q.setPen(QPen(QColor(MUTED), 1))
            q.drawLine(QPointF(X(t), r.top()), QPointF(X(t), r.bottom()))
            lines = [f'{t - t1:.1f} s'] + [f'{s[0]}  {x:.2f} {self.unit}' for s, x in zip(self.series, v) if x is not None]
            bw = max(fm.horizontalAdvance(s) for s in lines) + 12
            bx = X(t) + 8 if X(t) + 8 + bw < w else X(t) - 8 - bw
            box = QRectF(bx, r.top(), bw, 15 * len(lines) + 6)
            q.setBrush(QColor('#0b0f15'))
            q.drawRect(box)
            q.setPen(QColor(INK))
            for k, s in enumerate(lines):
                q.drawText(QPointF(bx + 6, r.top() + 14 + 15 * k), s)

    @staticmethod
    def nice(v):
        e = 10 ** math.floor(math.log10(v))
        return next(m * e for m in (1, 2, 4, 6, 10) if v <= m * e * 1.0001)


class LocalizationTab(QWidget):
    SENSORS = (('IMU gyro', 'use_imu', (('gyro_noise', 'Noise °/s', 0, 20, 0.1), ('gyro_bias', 'Bias °/s', -10, 10, 0.05))),
               ('IMU heading', 'use_compass', (('compass_noise', 'Noise °', 0, 45, 0.5), ('compass_bias', 'Bias °', -45, 45, 0.5))),
               ('Wheel encoders', 'use_enc', (('enc_noise', 'Noise m/s', 0, 1, 0.01), ('enc_scale_error', 'Scale error %', -20, 20, 0.5))))

    def __init__(self, track, card, set_param, reset):
        """card(title) -> (frame, layout); set_param(name, value); reset() restarts the filter at the start pose."""
        super().__init__()
        self.set_param = set_param
        self.epoch = None
        self.last_t = None
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(10)
        left = QVBoxLayout()
        left.setSpacing(10)
        lay.addLayout(left, 1)

        mcard, mlay = card('Track map')
        leg = QHBoxLayout()
        for text, col, dash in (('True pose (simulator)', TRUTH, True), ('EKF: encoders + IMU', EKF, False),
                                ('Encoders alone', ENC, False)):
            key = QFrame()
            key.setFixedSize(20, 4)
            key.setStyleSheet(f'border:0;border-top:2px {"dashed" if dash else "solid"} {col};background:transparent')
            leg.addWidget(key)
            t = QLabel(text)
            t.setStyleSheet(f'color:{INK2};background:transparent')
            leg.addWidget(t)
            leg.addSpacing(14)
        leg.addStretch(1)
        hint = QLabel('mouse wheel on the map = zoom')
        hint.setObjectName('muted')
        leg.addWidget(hint)
        mlay.addLayout(leg)
        self.map = MapView(track)
        mlay.addWidget(self.map, 1)
        left.addWidget(mcard, 5)

        self.plots = {
            'pos': StripPlot('Position error', 'cm', [('EKF', EKF), ('Encoders', ENC)], 2),
            'yaw': StripPlot('Heading error', '°', [('EKF', EKF), ('Encoders', ENC)], 2, symmetric=True),
            'gyro': StripPlot('Turn rate', '°/s', [('True', TRUTH), ('Gyro', GYRO)], 5, symmetric=True),
            'wheel': StripPlot('Wheel speed from encoders', 'm/s', [('Left', LEFT), ('Right', RIGHT)], 0.1, symmetric=True)}
        pcard, play = card('Errors and raw sensor data')
        grid = QGridLayout()
        grid.setHorizontalSpacing(18)
        grid.setVerticalSpacing(10)
        for k, pl in enumerate(self.plots.values()):
            grid.addWidget(pl, k // 2, k % 2)
        play.addLayout(grid, 1)
        left.addWidget(pcard, 5)

        right = QVBoxLayout()
        right.setSpacing(10)
        ecard, elay = card('Pose and error')
        self.pose_lbl = QLabel('waiting for /localization/status …')
        self.pose_lbl.setTextFormat(Qt.RichText)
        self.pose_lbl.setStyleSheet('background:transparent')
        elay.addWidget(self.pose_lbl)
        right.addWidget(ecard)
        rcard, rlay = card('Raw data')
        self.raw_lbl = QLabel('—')
        self.raw_lbl.setTextFormat(Qt.RichText)
        self.raw_lbl.setStyleSheet('background:transparent')
        rlay.addWidget(self.raw_lbl)
        right.addWidget(rcard)

        scard, slay = card('Sensors in the filter')
        self.checks, self.spins = {}, {}
        g = QGridLayout()
        r = 0
        for title, use, fields in self.SENSORS:
            c = QCheckBox(title)
            c.setStyleSheet('font-weight:bold;background:transparent')
            c.setChecked(True)
            c.toggled.connect(lambda on, n=use: self.set_param(n, bool(on)))
            g.addWidget(c, r, 0, 1, 2)
            self.checks[use] = c
            r += 1
            for name, label, lo, hi, step in fields:
                s = QDoubleSpinBox()
                s.setRange(lo, hi)
                s.setSingleStep(step)
                s.setDecimals(2)
                s.setKeyboardTracking(False)
                s.valueChanged.connect(lambda v, n=name: self.set_param(n, float(v)))
                s.editingFinished.connect(s.clearFocus)      # give the arrow keys back to driving
                l = QLabel(label)
                l.setObjectName('muted')
                g.addWidget(l, r, 0)
                g.addWidget(s, r, 1)
                self.spins[name] = s
                r += 1
        slay.addLayout(g)
        b = QPushButton('↺ Restart filter at start pose')
        b.setToolTip('Restarts the filter at the start pose. Use Reset to also put the robot back there.')
        b.clicked.connect(reset)
        slay.addWidget(b)
        right.addWidget(scard)
        right.addStretch(1)
        rw = QWidget()
        rw.setLayout(right)
        rw.setFixedWidth(300)
        lay.addWidget(rw)
        self.synced = False

    def set_status(self, st):
        if st['epoch'] != self.epoch:
            self.epoch = st['epoch']
            self.map.clear()
            for p in self.plots.values():
                p.data.clear()
        if not self.synced:                     # show the values the node started with
            self.synced = True
            for n, w in {**self.checks, **self.spins}.items():
                w.blockSignals(True)
                (w.setChecked if n in self.checks else w.setValue)(st['params'][n])
                w.blockSignals(False)
        self.map.set_status(st)
        t, e, truth, err = st['t'], st['ekf'], st['truth'], st.get('error')
        if t == self.last_t:
            return
        self.last_t = t
        if err:
            self.plots['pos'].add(t, (err['ekf']['pos'] * 100, err['enc']['pos'] * 100))
            self.plots['yaw'].add(t, (err['ekf']['yaw_deg'], err['enc']['yaw_deg']))
        imu, wh = st['imu'], st['wheels']
        self.plots['gyro'].add(t, (math.degrees(truth[4]) if truth else None, math.degrees(imu['gyro'])))
        self.plots['wheel'].add(t, (wh['left'][1], wh['right'][1]))

        td = lambda s: f'<td align="right">&nbsp;&nbsp;{s}</td>'
        row = lambda name, p: (f'<tr><td style="color:{MUTED}">{name}</td>' + (
            td(f'{p[0]:.3f}') + td(f'{p[1]:+.3f}') + td(f'{math.degrees(p[2]):+.1f}°') if p else td('—') * 3) + '</tr>')
        txt = (f'<table><tr style="color:{MUTED}"><td></td>{td("x m")}{td("y m")}{td("heading")}</tr>'
               + row('True', truth) + row('EKF', e) + row('Encoders', st['enc']) + '</table>')
        if err:
            erow = lambda name, d: (f'<tr><td style="color:{MUTED}">{name}</td>{td(f"{d["pos"] * 100:.1f}")}'
                                    f'{td(f"{d["rms"] * 100:.1f}")}{td(f"{d["max"] * 100:.1f}")}</tr>')
            txt += (f'<br><table><tr style="color:{MUTED}"><td>Error cm</td>{td("now")}{td("RMS")}{td("max")}</tr>'
                    + erow('EKF', err['ekf']) + erow('Encoders', err['enc']) + '</table>')
        self.pose_lbl.setText(txt)
        raw = lambda n, v: f'<tr><td style="color:{MUTED}">{n}</td>{td(v)}</tr>'
        self.raw_lbl.setText('<table>' + raw('Gyro z', f'{math.degrees(imu["gyro"]):+.2f} °/s')
                             + raw('Estimated gyro bias', f'{math.degrees(e[4]):+.3f} °/s')
                             + raw('IMU heading', f'{math.degrees(imu["heading"]):+.1f}°')
                             + raw('Accel x / y', f'{imu["ax"]:+.2f} / {imu["ay"]:+.2f} m/s²')
                             + raw('Left wheel', f'{wh["left"][0]:.1f} rad, {wh["left"][1]:+.3f} m/s')
                             + raw('Right wheel', f'{wh["right"][0]:.1f} rad, {wh["right"][1]:+.3f} m/s')
                             + raw('EKF speed', f'{e[3]:+.3f} m/s') + '</table>')
