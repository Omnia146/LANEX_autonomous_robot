#!/usr/bin/env python3
"""Perception node: black-tape lane detection from the camera only.

Subscribes
  /zed/zed_node/left/image_rect_color   sensor_msgs/Image       camera image (ZED wrapper name, same on the real robot)
  /zed/zed_node/left/camera_info        sensor_msgs/CameraInfo  intrinsics K
  /lane_follower/target                 geometry_msgs/PointStamped  the controller's aim point (only drawn on the view)
  TF base_footprint -> camera optical frame (from robot_state_publisher), for the bird's-eye view
Publishes
  /lane/lines         std_msgs/Float32MultiArray  one row per tape line seen, in base_footprint (x fwd, y left, metres):
                      [a, b, x_lo, x_hi, n_pixels] with  y = a + b*x  between x_lo and x_hi.
                      An empty array = a frame with no tape in view. One message per camera frame.
  /lane/debug/image   sensor_msgs/Image  live camera view with the detected lines, aim point and state drawn on it
  /lane/debug/bev     sensor_msgs/Image  bird's-eye view with the tape mask (red) and the fitted lines

No pose from Gazebo and no map: only the image.
"""
import json
import math
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32MultiArray, MultiArrayDimension, String
import tf2_ros

from lane_vision import BirdEye, TapeDetector, camera_pose_from_params, rotation_from_quaternion

COLORS = [(0, 200, 255), (255, 120, 0), (0, 255, 0), (255, 0, 255), (0, 128, 255)]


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


class LaneDetector(Node):
    def __init__(self):
        super().__init__('lane_detector')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.image_topic = p('image_topic', '/zed/zed_node/left/image_rect_color')
        self.info_topic = p('camera_info_topic', '/zed/zed_node/left/camera_info')
        self.base_frame = p('base_frame', 'base_footprint')
        self.cam_fallback = (p('cam_x', 0.2422), p('cam_y', 0.0314), p('cam_z', 0.1758),
                             math.radians(p('cam_pitch_deg', 0.0)))
        self.detector = TapeDetector(dark_threshold=p('dark_threshold', 70))
        self.K = None
        self.cam_frame = ''
        self.bird = None
        self.valid = None
        self.pose_src = ''
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.t_start = time.monotonic()
        self.fps, self.t_last = 0.0, None
        self.target = None              # (x, y) aim point from the controller
        self.ctrl_state = {}

        self.add_on_set_parameters_callback(self.on_params)   # dark_threshold from the dashboard
        self.pub_lines = self.create_publisher(Float32MultiArray, '/lane/lines', 10)
        self.pub_dbg = self.create_publisher(Image, '/lane/debug/image', 2)
        self.pub_bev = self.create_publisher(Image, '/lane/debug/bev', 2)
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(PointStamped, '/lane_follower/target',
                                 lambda m: setattr(self, 'target', (m.point.x, m.point.y)), 10)
        self.create_subscription(String, '/lane_follower/state', self.on_state, 10)
        self.get_logger().info(f'lane detector on {self.image_topic}')

    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == 'dark_threshold':
                self.detector.dark_threshold = prm.value
        return SetParametersResult(successful=True)

    def on_state(self, msg):
        try:
            self.ctrl_state = json.loads(msg.data)
        except ValueError:
            pass

    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=float).reshape(3, 3)
            self.cam_frame = msg.header.frame_id

    def ensure_bird(self, shape):
        if self.bird is not None or self.K is None:
            return self.bird is not None
        frame = self.cam_frame or 'zed_left_camera_optical_frame'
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

    def on_image(self, msg):
        now = time.monotonic()
        if self.t_last:
            self.fps = 0.9 * self.fps + 0.1 / max(1e-3, now - self.t_last)
        self.t_last = now
        img = img_to_bgr(msg)
        if not self.ensure_bird(img.shape):
            return
        bev = self.bird.warp(img)
        mask = self.detector.mask(bev, self.valid)
        lines = self.detector.find_lines(mask, self.bird)

        out = Float32MultiArray()
        out.layout.dim = [MultiArrayDimension(label='lines', size=len(lines), stride=5 * len(lines)),
                          MultiArrayDimension(label='a,b,x_lo,x_hi,n', size=5, stride=5)]
        out.data = [float(v) for l in lines for v in (l.a, l.b, l.x_lo, l.x_hi, l.n)]
        self.pub_lines.publish(out)

        if self.pub_dbg.get_subscription_count() or self.pub_bev.get_subscription_count():
            self.draw_debug(img, bev, mask, lines, msg.header)

    def draw_debug(self, img, bev, mask, lines, header):
        bird = self.bird
        over = img.copy()
        # tape pixels found, projected back into the camera image (green tint)
        xs = np.linspace(bird.x_min, bird.x_max, 30)
        for i, l in enumerate(lines):
            seg = np.linspace(l.x_lo, l.x_hi, 30)
            uv, ok = bird.ground_to_img(np.column_stack((seg, l.y_at(seg))))
            pts = uv[ok].astype(np.int32)
            if len(pts) > 1:
                cv2.polylines(over, [pts], False, COLORS[i % len(COLORS)], 4, cv2.LINE_AA)
        st = self.ctrl_state
        if self.target is not None:
            L, ty = self.target
            uv, ok = bird.ground_to_img(np.column_stack((np.linspace(bird.x_min, L, 12), np.linspace(0, ty, 12))))
            cv2.polylines(over, [uv[ok].astype(np.int32)], False, (0, 0, 255), 2, cv2.LINE_AA)
            uv, ok = bird.ground_to_img(np.array([[L, ty]]))
            if ok[0]:
                cv2.circle(over, tuple(uv[0].astype(int)), 9, (0, 0, 255), -1)
        sonar = st.get('sonar', {})
        txt = [f'LANE DETECTION  lines: {len(lines)}  {self.fps:.0f} fps',
               f'{st.get("task", "")}  state: {st.get("state", "-")}  lane: {st.get("lane", "-")}',
               f'v {st.get("v", 0):.2f} m/s  w {st.get("w", 0):+.2f} rad/s  offset {st.get("lateral_err", 0):+.3f} m',
               'sonar C: ' + ('--' if sonar.get('center') is None else f'{sonar["center"]:.2f} m') +
               f'   odom x {st.get("odom", [0, 0, 0])[0]:.2f} m  changes {st.get("changes", 0)}']
        for k, s in enumerate(txt):
            cv2.putText(over, s, (8, 22 + 22 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(over, s, (8, 22 + 22 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        self.pub_dbg.publish(bgr_to_img(over, header))

        b = bev.copy()
        b[mask > 0] = (0, 0, 255)
        b[self.valid == 0] = (b[self.valid == 0] * 0.3).astype(np.uint8)
        for i, l in enumerate(lines):
            c0, r0 = bird.ground_to_bev(l.x_lo, l.y_at(l.x_lo))
            c1, r1 = bird.ground_to_bev(l.x_hi, l.y_at(l.x_hi))
            cv2.line(b, (int(c0), int(r0)), (int(c1), int(r1)), COLORS[i % len(COLORS)], 3, cv2.LINE_AA)
        if self.target is not None:
            c, r = bird.ground_to_bev(*self.target)
            c0, r0 = bird.ground_to_bev(bird.x_min, 0.0)
            cv2.arrowedLine(b, (int(c0), int(r0)), (int(c), int(r)), (0, 0, 255), 2, tipLength=0.08)
        for xm in np.arange(0.5, bird.x_max, 0.5):
            _, r = bird.ground_to_bev(xm, 0)
            cv2.putText(b, f'{xm:.1f} m', (2, int(r)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (40, 40, 40), 1)
        self.pub_bev.publish(bgr_to_img(b, header))


def main():
    rclpy.init()
    node = LaneDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
