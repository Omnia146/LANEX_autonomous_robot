#!/usr/bin/env python3
"""LANEX track autonomy: camera-only lane following on black tape + sonar-triggered lane change.

States:
  IDLE    waiting for "start" (or autostart:=true)
  FOLLOW  keep the centre of the current lane
  CHANGE  an obstacle is ahead in the current lane (centre sonar < obstacle_trigger): steer to the other lane
  DONE    the tape ended (no lines for line_lost_stop seconds after moving): stop
  STOPPED stopped by the user
  MANUAL  the user drives: /lanex/manual_cmd (Twist) is passed on; no command for manual_timeout s -> stop

Inputs : ZED left image + camera_info (wrapper names), /sonar/{left,center,right}/range, /odom (distance only)
Outputs: /cmd_vel, /lanex/debug/image (overlay), /lanex/debug/bev, /lanex/state (JSON)
Commands on /lanex/command (std_msgs/String): start | stop | manual | change | reset | lane right | lane left
"""
import json
import math
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Range
from std_msgs.msg import String
import tf2_ros

from lane_vision import BirdEye, TapeDetector, camera_pose_from_params, lane_centres, rotation_from_quaternion


def img_to_bgr(msg):
    a = np.frombuffer(msg.data, np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        a = a.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else a.copy()
    if msg.encoding in ('rgba8', 'bgra8'):
        a = a.reshape(msg.height, msg.step)[:, :msg.width * 4].reshape(msg.height, msg.width, 4)
        return cv2.cvtColor(a, cv2.COLOR_RGBA2BGR if msg.encoding == 'rgba8' else cv2.COLOR_BGRA2BGR)
    raise ValueError(f'unsupported encoding {msg.encoding}')


def bgr_to_img(bgr, header):
    m = Image()
    m.header = header
    m.height, m.width = bgr.shape[:2]
    m.encoding = 'bgr8'
    m.step = m.width * 3
    m.data = np.ascontiguousarray(bgr).tobytes()
    return m


class Autonomy(Node):
    def __init__(self):
        super().__init__('lanex_autonomy')
        p = self.declare_parameter
        self.image_topic = p('image_topic', '/zed/zed_node/left/image_rect_color').value
        self.info_topic = p('camera_info_topic', '/zed/zed_node/left/camera_info').value
        self.base_frame = p('base_frame', 'base_footprint').value
        # fallback camera pose (used only if TF base_frame -> camera frame is missing)
        self.cam_fallback = (p('cam_x', 0.19).value, p('cam_y', 0.0315).value, p('cam_z', 0.25).value,
                             math.radians(p('cam_pitch_deg', 30.0).value))
        self.lane_pitch = p('lane_pitch', 0.448).value          # line-to-line distance (lane 0.40 + tape 0.048)
        self.speed = p('speed', 0.25).value
        self.change_speed = p('change_speed', 0.20).value
        self.lookahead = p('lookahead', 0.70).value
        self.change_lookahead = p('change_lookahead', 0.80).value
        self.max_w = p('max_angular', 1.5).value
        self.obstacle_trigger = p('obstacle_trigger', 1.0).value
        self.change_cooldown = p('change_cooldown', 1.2).value  # m driven after a change before the next trigger
        self.line_lost_stop = p('line_lost_stop', 0.7).value    # s without lines -> DONE
        self.start_lane = p('start_lane', 'right').value
        self.autostart = p('autostart', False).value
        self.dark_threshold = p('dark_threshold', 70).value
        self.manual_timeout = p('manual_timeout', 0.4).value
        self.max_v = p('max_manual_speed', 0.6).value
        self.publish_debug = p('publish_debug', True).value
        self.add_on_set_parameters_callback(self.on_params)

        self.detector = TapeDetector(dark_threshold=self.dark_threshold)
        self.K = None
        self.bird = None
        self.valid = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.t_start = time.monotonic()

        self.state = 'FOLLOW' if self.autostart else 'IDLE'
        self.lane = self.start_lane            # which lane we are in / heading to
        self.target_y = 0.0                     # tracked lateral offset of the lane centre at the lookahead
        self.lost_since = None
        self.sonar = {'left': float('inf'), 'center': float('inf'), 'right': float('inf')}
        self.dist = 0.0
        self.last_odom = None
        self.dist_at_change = -1e9
        self.n_changes = 0
        self.cmd = (0.0, 0.0)
        self.t_manual = 0.0
        self.lane_seen = None                   # lane the robot is in according to the visible lines
        self.fps = 0.0
        self.t_last = None
        self.pose_src = 'none'

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_dbg = self.create_publisher(Image, '/lanex/debug/image', 2)
        self.pub_bev = self.create_publisher(Image, '/lanex/debug/bev', 2)
        self.pub_state = self.create_publisher(String, '/lanex/state', 10)
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
        for n in self.sonar:
            self.create_subscription(Range, f'/sonar/{n}/range', lambda m, n=n: self.on_sonar(n, m), 10)
        self.create_subscription(Odometry, p('odom_topic', '/odom').value, self.on_odom, 10)
        self.create_subscription(String, '/lanex/command', self.on_command, 10)
        self.create_subscription(Twist, '/lanex/manual_cmd', self.on_manual, 10)
        self.create_timer(0.1, self.manual_watchdog)
        self.get_logger().info(f'autonomy ready, state {self.state}, start lane {self.lane}')

    # ---------------- inputs ----------------
    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == 'dark_threshold':
                self.detector.dark_threshold = prm.value
            elif hasattr(self, prm.name) and prm.name not in ('state',):
                setattr(self, prm.name, prm.value)
        return SetParametersResult(successful=True)

    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=float).reshape(3, 3)
            self.cam_frame = msg.header.frame_id

    def on_sonar(self, name, msg):
        self.sonar[name] = msg.range if msg.range < msg.max_range - 1e-3 else float('inf')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.last_odom is not None:
            self.dist += math.hypot(p.x - self.last_odom[0], p.y - self.last_odom[1])
        self.last_odom = (p.x, p.y)

    def on_command(self, msg):
        c = msg.data.strip().lower()
        if c == 'start':
            if self.state not in ('FOLLOW', 'CHANGE'):
                self.state, self.target_y, self.lost_since = 'FOLLOW', 0.0, None
                if self.lane_seen:              # after manual driving the robot may be in the other lane
                    self.lane = self.lane_seen
        elif c == 'stop':
            self.state = 'STOPPED'
            self.send_cmd(0.0, 0.0)
        elif c == 'manual':
            self.state = 'MANUAL'
            self.send_cmd(0.0, 0.0)
        elif c == 'reset':
            self.state, self.lane, self.target_y, self.n_changes = 'IDLE', self.start_lane, 0.0, 0
            self.dist_at_change = -1e9
            self.dist, self.last_odom = 0.0, None
            self.send_cmd(0.0, 0.0)
        elif c == 'change':
            self.begin_change()
        elif c.startswith('lane '):
            self.lane = c.split()[1]
        self.get_logger().info(f'command "{c}" -> {self.state}')

    def send_cmd(self, v, w):
        self.cmd = (v, w)
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub_cmd.publish(t)

    def on_manual(self, msg):
        if self.state != 'MANUAL':
            return
        self.t_manual = time.monotonic()
        self.send_cmd(float(np.clip(msg.linear.x, -self.max_v, self.max_v)), float(np.clip(msg.angular.z, -3.0, 3.0)))

    def manual_watchdog(self):
        if self.state == 'MANUAL' and self.cmd != (0.0, 0.0) and time.monotonic() - self.t_manual > self.manual_timeout:
            self.send_cmd(0.0, 0.0)

    # ---------------- geometry ----------------
    def ensure_bird(self, shape):
        if self.bird is not None or self.K is None:
            return self.bird is not None
        frame = getattr(self, 'cam_frame', '') or 'zed_left_camera_optical_frame'
        try:
            tf = self.tf_buffer.lookup_transform(frame, self.base_frame, rclpy.time.Time())
            q, t = tf.transform.rotation, tf.transform.translation
            R = rotation_from_quaternion(q.x, q.y, q.z, q.w)
            tvec = np.array([t.x, t.y, t.z])
            self.pose_src = f'TF {self.base_frame}->{frame}'
        except Exception:
            if time.monotonic() - self.t_start < 3.0:
                return False
            R, tvec = camera_pose_from_params(*self.cam_fallback)
            self.pose_src = 'params (no TF)'
        self.bird = BirdEye(self.K, R, tvec)
        self.valid = self.bird.valid_mask(shape)
        self.get_logger().info(f'bird-eye view ready, camera pose from {self.pose_src}')
        return True

    # ---------------- control ----------------
    def begin_change(self):
        if self.state not in ('FOLLOW', 'CHANGE'):
            return
        to_left = self.lane == 'right'
        self.lane = 'left' if to_left else 'right'
        self.target_y += self.lane_pitch if to_left else -self.lane_pitch
        self.state = 'CHANGE'
        self.dist_at_change = self.dist
        self.n_changes += 1
        self.get_logger().info(f'lane change #{self.n_changes} -> {self.lane} lane (sonar {self.sonar["center"]:.2f} m)')

    def on_image(self, msg):
        now = time.monotonic()
        if self.t_last:
            self.fps = 0.9 * self.fps + 0.1 / max(1e-3, now - self.t_last)
        self.t_last = now
        img = img_to_bgr(msg)
        if not self.ensure_bird(img.shape):
            return
        bird = self.bird
        bev = bird.warp(img)
        mask = self.detector.mask(bev, self.valid)
        lines = self.detector.find_lines(mask, bird)

        L = self.change_lookahead if self.state == 'CHANGE' else self.lookahead
        cands = lane_centres(lines, L, self.lane_pitch)
        driving = self.state in ('FOLLOW', 'CHANGE')
        if not driving:
            self.target_y = 0.0         # not following: look at the lane the robot stands in
            # three lines = two lanes: the line 1.5 pitches away tells which lane we are in
            far = [l.y_at(L) for l in lines if abs(abs(l.y_at(L)) - 1.5 * self.lane_pitch) < 0.3 * self.lane_pitch]
            # (only when roughly lined up with the track, else the offsets mean nothing)
            if len(far) == 1 and abs(np.median([l.b for l in lines])) < 0.35:
                self.lane_seen = 'right' if far[0] > 0 else 'left'
                if self.state == 'MANUAL':
                    self.lane = self.lane_seen
        best = None
        if cands:
            # nearest candidate to the tracked target, pairs preferred
            best = min(cands, key=lambda c: abs(c[0] - self.target_y) - 0.05 * c[1])
            if abs(best[0] - self.target_y) > self.lane_pitch * 0.45 and driving:
                best = None     # nothing believable near the target: keep the old estimate one frame
        if best is not None:
            self.target_y = 0.6 * best[0] + 0.4 * self.target_y if self.state != 'CHANGE' else best[0]
            self.lost_since = None
        elif self.lost_since is None:
            self.lost_since = now

        heading = math.atan(np.median([l.b for l in lines])) if lines else 0.0

        # obstacle -> lane change
        if (self.state == 'FOLLOW' and self.sonar['center'] < self.obstacle_trigger
                and self.dist - self.dist_at_change > self.change_cooldown):
            self.begin_change()
        if self.state == 'CHANGE' and abs(self.target_y) < 0.05 and abs(heading) < 0.15:
            self.state = 'FOLLOW'
        if self.state in ('FOLLOW', 'CHANGE') and self.lost_since and now - self.lost_since > self.line_lost_stop:
            self.state = 'DONE'
            self.get_logger().info(f'tape ended after {self.dist:.2f} m, {self.n_changes} lane changes: DONE')

        v = w = 0.0
        if self.state in ('FOLLOW', 'CHANGE'):
            v = self.change_speed if self.state == 'CHANGE' else self.speed
            if self.lost_since:
                v *= 0.5
            # pure pursuit to the lane centre at the lookahead
            Ld2 = L * L + self.target_y * self.target_y
            w = float(np.clip(v * 2.0 * self.target_y / Ld2, -self.max_w, self.max_w))
        if self.state == 'MANUAL':
            v, w = self.cmd             # sent by on_manual / manual_watchdog
        else:
            self.send_cmd(v, w)

        st = {'state': self.state, 'lane': self.lane, 'lines': len(lines),
              'line_y': [round(l.y_at(L), 3) for l in lines], 'target_y': round(self.target_y, 3),
              'heading_deg': round(math.degrees(heading), 1), 'v': round(v, 3), 'w': round(w, 3),
              'sonar': {k: (round(x, 3) if math.isfinite(x) else None) for k, x in self.sonar.items()},
              'dist': round(self.dist, 2), 'changes': self.n_changes, 'fps': round(self.fps, 1),
              'pose_src': self.pose_src, 'lookahead': L}
        self.pub_state.publish(String(data=json.dumps(st)))

        if self.publish_debug and (self.pub_dbg.get_subscription_count() or self.pub_bev.get_subscription_count()):
            self.draw_debug(img, bev, mask, lines, L, st, msg.header)

    # ---------------- debug drawing ----------------
    def draw_debug(self, img, bev, mask, lines, L, st, header):
        bird = self.bird
        colors = [(0, 200, 255), (255, 120, 0), (0, 255, 0), (255, 0, 255), (0, 128, 255)]
        over = img.copy()
        xs = np.linspace(bird.x_min, bird.x_max, 30)
        for i, l in enumerate(lines):
            uv, ok = bird.ground_to_img(np.column_stack((xs, l.y_at(xs))))
            pts = uv[ok].astype(np.int32)
            if len(pts) > 1:
                cv2.polylines(over, [pts], False, colors[i % len(colors)], 3, cv2.LINE_AA)
        # target point + path
        uv, ok = bird.ground_to_img(np.array([[L, self.target_y]]))
        if ok[0]:
            cv2.circle(over, tuple(uv[0].astype(int)), 9, (0, 0, 255), -1)
        uv, ok = bird.ground_to_img(np.column_stack((xs[:10] * 0 + np.linspace(0.3, L, 10),
                                                     np.linspace(0, self.target_y, 10))))
        cv2.polylines(over, [uv[ok].astype(np.int32)], False, (0, 0, 255), 2, cv2.LINE_AA)
        txt = [f'{st["state"]}  lane: {st["lane"]}  lines: {st["lines"]}',
               f'v {st["v"]:.2f} m/s  w {st["w"]:+.2f} rad/s  target y {st["target_y"]:+.3f} m',
               'sonar L/C/R: ' + ' / '.join('--' if v is None else f'{v:.2f}' for v in st['sonar'].values()),
               f'dist {st["dist"]:.2f} m  changes {st["changes"]}  {st["fps"]:.0f} fps']
        for k, s in enumerate(txt):
            cv2.putText(over, s, (8, 20 + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(over, s, (8, 20 + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        self.pub_dbg.publish(bgr_to_img(over, header))

        b = bev.copy()
        b[mask > 0] = (0, 0, 255)
        b[self.valid == 0] = (b[self.valid == 0] * 0.3).astype(np.uint8)
        for i, l in enumerate(lines):
            c0, r0 = bird.ground_to_bev(l.x_lo, l.y_at(l.x_lo))
            c1, r1 = bird.ground_to_bev(l.x_hi, l.y_at(l.x_hi))
            cv2.line(b, (int(c0), int(r0)), (int(c1), int(r1)), colors[i % len(colors)], 2, cv2.LINE_AA)
        c, r = bird.ground_to_bev(L, self.target_y)
        cv2.circle(b, (int(c), int(r)), 6, (0, 0, 255), -1)
        c0, r0 = bird.ground_to_bev(bird.x_min, 0.0)
        cv2.arrowedLine(b, (int(c0), int(r0)), (int(c), int(r)), (0, 0, 255), 2, tipLength=0.08)
        for xm in np.arange(0.5, bird.x_max, 0.5):           # distance marks
            _, r = bird.ground_to_bev(xm, 0)
            cv2.putText(b, f'{xm:.1f} m', (2, int(r)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (40, 40, 40), 1)
        self.pub_bev.publish(bgr_to_img(b, header))


def main():
    rclpy.init()
    node = Autonomy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.pub_cmd.publish(Twist())   # stop the robot
        except Exception:
            pass                            # context already shut down (Ctrl+C / window closed)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
