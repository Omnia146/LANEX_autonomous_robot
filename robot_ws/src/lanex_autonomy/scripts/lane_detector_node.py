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
import array
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Float32MultiArray, Header, MultiArrayDimension, String
import tf2_ros

from lane_vision import (BirdEye, camera_looks_moved, RidgeDetector, camera_pose_from_params, measure_camera,
                         rotation_from_quaternion)

CAMERA_FILE = os.path.expanduser('~/lanex_camera.json')   # height and tilt set or measured on the control page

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
    m.data = array.array('B', np.ascontiguousarray(bgr).tobytes())   # bytes would be copied one by one
    return m


class LaneDetector(Node):
    def __init__(self, direct=False):
        super().__init__('lane_detector')
        self.lock = threading.RLock()                # pictures and page commands arrive in different threads
        self.slot, self.slot_cond = None, threading.Condition()        # newest picture (feed)
        self.draw_slot, self.draw_cond = None, threading.Condition()   # newest result to draw for the page
        p = lambda n, d: self.declare_parameter(n, d).value
        self.image_topic = p('image_topic', '/zed/zed_node/left/image_rect_color')
        self.info_topic = p('camera_info_topic', '/zed/zed_node/left/camera_info')
        self.base_frame = p('base_frame', 'base_footprint')
        self.cam_fallback = (p('cam_x', 0.2422), p('cam_y', 0.0314), p('cam_z', 0.1758),
                             math.radians(p('cam_pitch_deg', 0.0)))
        self.detector = RidgeDetector(dark_threshold=p('dark_threshold', 70))
        self.x_max = p('detect_far', 3.0)            # m, how far ahead the lines are followed
        self.spacing = p('lane_pitch', 0.448)        # m, real distance between the lines, for the camera measurement
        self.camera = None                           # [height m, tilt deg]; None = the pose of the robot description
        self.camera_msg, self.camera_n, self.shots = '', 0, None
        self.blind = 0                               # checks in a row without a pair of lines
        self.auto = []                               # measurements for the automatic correction
        self.camera_warn, self.moved, self.t_check = '', 0, 0.0      # does the camera still stand as saved?
        try:
            with open(CAMERA_FILE) as f:
                c = json.load(f)
            self.camera = [float(c['height']), float(c['tilt'])]
        except (OSError, ValueError, KeyError, TypeError):
            pass
        self.K = None
        self.cam_frame = ''
        self.bird = None
        self.valid = None
        self.pose_src = ''
        self.t_start = time.monotonic()
        self.fps, self.t_last = 0.0, None
        self.target = None              # (x, y) aim point from the controller
        self.ctrl_state = {}

        self.tf_buffer = None
        if self.camera is None:
            self.need_tf()
        self.debug_fps, self.t_debug = p('debug_fps', 30.0), 0.0   # pictures/s drawn for the page; detection runs on all
        self.add_on_set_parameters_callback(self.on_params)   # dark_threshold from the dashboard
        self.pub_lines = self.create_publisher(Float32MultiArray, '/lane/lines', 10)
        self.pub_dbg = self.create_publisher(Image, '/lane/debug/image', 2)
        self.pub_cam = self.create_publisher(String, '/lane/camera', 5)
        self.create_subscription(String, '/lane/camera/set', self.on_camera, 5)
        self.create_timer(0.5, self.send_camera)
        self.pub_bev = self.create_publisher(Image, '/lane/debug/bev', 2)
        self.pub_dbg_jpg = self.create_publisher(CompressedImage, '/lane/debug/image/compressed', 1)
        self.pub_bev_jpg = self.create_publisher(CompressedImage, '/lane/debug/bev/compressed', 1)
        if direct:                                   # pictures come from the camera in the same program: feed()
            threading.Thread(target=self.feed_loop, daemon=True).start()
        else:
            self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
            self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
        threading.Thread(target=self.draw_loop, daemon=True).start()
        self.create_subscription(PointStamped, '/lane_follower/target',
                                 lambda m: setattr(self, 'target', (m.point.x, m.point.y)), 10)
        self.create_subscription(String, '/lane_follower/state', self.on_state, 10)
        self.get_logger().info('lane detector on the camera of this program' if direct else f'lane detector on {self.image_topic}')

    def need_tf(self):
        if self.tf_buffer is None:                   # only without a camera position from the page
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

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

    def on_camera(self, msg):
        """{"measure": true} or {"height": m, "tilt": deg}"""
        try:
            c = json.loads(msg.data)
            with self.lock:
              if c.get('measure'):
                self.shots = []
              else:
                self.use_camera(float(np.clip(c['height'], 0.08, 0.7)), float(np.clip(c['tilt'], -8, 45)), 'Camera position saved.')
        except (ValueError, KeyError, TypeError, AttributeError):
            pass

    def use_camera(self, height, tilt, text):
        self.camera, self.bird = [round(height, 4), round(tilt, 2)], None
        with open(CAMERA_FILE, 'w') as f:
            json.dump({'height': self.camera[0], 'tilt': self.camera[1]}, f)
        self.camera_msg, self.camera_n = text, self.camera_n + 1
        self.camera_warn, self.moved, self.auto = '', 0, []
        self.get_logger().info(f'{text} height {self.camera[0]:.3f} m, tilt {self.camera[1]:.1f} deg')

    def send_camera(self):
        h, t = self.camera or (None, None)
        self.pub_cam.publish(String(data=json.dumps({'height': h, 'tilt': t, 'msg': self.camera_msg, 'n': self.camera_n,
                                                     'warn': self.camera_warn, 'dark': int(self.detector.dark_threshold),
                                                     'measuring': self.shots is not None})))

    def check_camera(self, grey, mask):
        """Once a second: warn when the saved height and tilt no longer fit what the camera sees."""
        moved = camera_looks_moved(self.detector.find_lines(mask, self.bird, False), self.spacing)
        self.blind = self.blind + 1 if moved is None else 0
        if moved is None:                        # no pair of lines: perhaps because the angle is far off
            if self.blind % 3 or self.ctrl_state.get('state') not in ('IDLE', 'DONE', 'STOPPED', 'MANUAL'):
                return
            h, t = self.camera
            m = measure_camera(grey, self.K, *self.cam_fallback[:2], h, t, self.spacing, self.detector, x_max=self.x_max)
            if not m or (abs(m[1] - t) < 1.5 and abs(m[0] - h) < 0.015):
                return
            moved, self.moved = True, 4
        self.moved = min(4, self.moved + 1) if moved else max(0, self.moved - 1)
        if self.moved == 0:
            far = self.sight()
            self.auto = []
            self.camera_warn = '' if far > 1.9 else (f'The camera points too far down: it sees only {far:.1f} m ahead. '
                                                     'Tilt it up to about 20 degrees, then press Measure camera.')
        elif self.moved == 4:
            state = self.ctrl_state.get('state')
            if state in ('FOLLOW', 'CHANGE'):        # measuring takes a moment: only while not following
                return
            h, t = self.camera
            m = measure_camera(grey, self.K, *self.cam_fallback[:2], h, t, self.spacing, self.detector, x_max=self.x_max)
            if not m or (abs(m[1] - t) < 1.5 and abs(m[0] - h) < 0.015):       # crooked view, or still right
                self.moved, self.auto = 0, []
                return
            # standing in the lane and three measurements agree: correct it, nobody has to press a button
            self.auto = self.auto + [m] if state in ('IDLE', 'DONE', 'STOPPED') else []
            if len(self.auto) >= 3:
                a = np.array(self.auto[-3:])
                if np.ptp(a[:, 0]) < 0.012 and np.ptp(a[:, 1]) < 1.0:
                    return self.use_camera(*(float(v) for v in np.median(a, axis=0)),
                                           'The camera had moved. It was measured again by itself.')
            now = f' It seems to be {m[0] * 100:.0f} cm high and {m[1]:.0f} degrees down now.'
            self.camera_warn = (f'The camera has moved: the page uses {self.camera[0] * 100:.0f} cm and {self.camera[1]:.0f} '
                                f'degrees, and that no longer fits the lines.{now} Fix it at about 20 degrees, put the robot '
                                'straight in the lane and press Measure camera.')

    def sight(self):
        """How far ahead of the wheels the camera sees the floor, in m."""
        rows = np.flatnonzero(self.valid[:, int(self.bird.y_half / self.bird.res)])
        return self.bird.x_max - rows[0] * self.bird.res if len(rows) else 0.0

    def seen_end(self, l):
        """x where the line ends. A line cut off by the edge of the picture goes on: that is not the end of the tape."""
        x = l.x_hi + 0.12
        for dy in (-0.07, 0.0, 0.07):
            c, r = self.bird.ground_to_bev(x, l.y_at(x) + dy)
            if not (0 <= int(r) < self.valid.shape[0] and 0 <= int(c) < self.valid.shape[1]) or not self.valid[int(r), int(c)]:
                return max(l.x_hi, self.x_max)
        return l.x_hi

    def measure(self, grey):
        """One picture of the measurement; the median of the good ones counts."""
        h, t = self.camera or (self.cam_fallback[2], math.degrees(self.cam_fallback[3]))
        self.shots.append(measure_camera(grey, self.K, *self.cam_fallback[:2], h, t, self.spacing, self.detector,
                                         x_max=self.x_max))
        if len(self.shots) < 7:
            return
        good, self.shots = [s for s in self.shots if s], None
        if len(good) < 4 or np.ptp([g[1] for g in good]) > 4:
            self.camera_msg, self.camera_n = 'Camera not measured: both lines of the lane must be clearly in view.', self.camera_n + 1
            return
        h, t = np.median(np.array(good), axis=0)
        self.use_camera(float(h), float(t), 'Camera measured.')

    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=float).reshape(3, 3)
            self.cam_frame = msg.header.frame_id

    def ensure_bird(self, shape):
        if self.bird is not None or self.K is None:
            return self.bird is not None
        frame = self.cam_frame or 'zed_left_camera_optical_frame'
        if self.camera:
            R, tvec = camera_pose_from_params(*self.cam_fallback[:2], self.camera[0], math.radians(self.camera[1]))
            self.pose_src = f'the control page: height {self.camera[0]:.3f} m, tilt {self.camera[1]:.1f} deg'
            return self.make_bird(R, tvec, shape)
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
        return self.make_bird(R, tvec, shape)

    def make_bird(self, R, tvec, shape):
        self.bird = BirdEye(self.K, R, tvec, x_max=self.x_max, res=0.01)
        self.bird_view = BirdEye(self.K, R, tvec, x_max=self.x_max)      # finer, only for the top view
        self.valid = self.bird.valid_mask(shape)
        self.get_logger().info(f'bird-eye view ready, camera pose from {self.pose_src}')
        return True

    def feed(self, stamp, img, K):
        with self.slot_cond:
            self.slot = (stamp, img, K)
            self.slot_cond.notify()

    def feed_loop(self):
        while rclpy.ok():
            with self.slot_cond:
                self.slot_cond.wait_for(lambda: self.slot is not None, 1.0)
                slot, self.slot = self.slot, None
            if slot is None:
                continue
            if self.K is None:
                self.K = np.array(slot[2], dtype=float)
            try:
                self.process(slot[1], Header(stamp=slot[0], frame_id='zed_left_camera_optical_frame'))
            except Exception as e:                   # one bad picture must not end the detection
                if rclpy.ok():
                    self.get_logger().error(f'picture not used: {type(e).__name__}: {e}', throttle_duration_sec=5.0)

    def on_image(self, msg):
        self.process(img_to_bgr(msg), msg.header)

    def process(self, img, header):
        with self.lock:
            self.find(img, header)

    def find(self, img, header):
        now = time.monotonic()
        if self.t_last:
            self.dt_avg = 0.95 * getattr(self, 'dt_avg', 0.1) + 0.05 * (now - self.t_last)
            self.fps = 1.0 / max(1e-3, self.dt_avg)
        self.t_last = now
        if not self.ensure_bird(img.shape):
            return
        grey = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if self.shots is not None:
            self.measure(grey)
            if not self.ensure_bird(img.shape):
                return
        mask = self.detector.mask(self.bird.warp(cv2.blur(grey, (3, 3))), self.valid, self.bird.res)
        lines = self.detector.find_lines(mask, self.bird)

        out = Float32MultiArray()
        out.layout.dim = [MultiArrayDimension(label='lines', size=len(lines), stride=5 * len(lines)),
                          MultiArrayDimension(label='a,b,x_lo,x_hi,n', size=5, stride=5)]
        out.data = [float(v) for l in lines for v in (l.a, l.b, l.x_lo, self.seen_end(l), l.n)]
        # age of the picture in ms: the steering must know where the robot was when it was taken
        age = (self.get_clock().now() - rclpy.time.Time.from_msg(header.stamp)).nanoseconds * 1e-6
        out.layout.data_offset = int(age) if 1 <= age < 400 else 0
        self.pub_lines.publish(out)
        if self.camera and self.shots is None and now - self.t_check > 1.0:
            self.t_check = now
            self.check_camera(grey, mask)

        if now - self.t_debug > 0.8 / self.debug_fps and any(
                p.get_subscription_count() for p in (self.pub_dbg, self.pub_bev, self.pub_dbg_jpg, self.pub_bev_jpg)):
            self.t_debug = now
            with self.draw_cond:                     # drawn in another thread: it does not hold up the next picture
                self.draw_slot = (img, mask, lines, header, self.bird, self.bird_view)
                self.draw_cond.notify()

    def draw_loop(self):
        while rclpy.ok():
            with self.draw_cond:
                self.draw_cond.wait_for(lambda: self.draw_slot is not None, 1.0)
                slot, self.draw_slot = self.draw_slot, None
            if slot is not None:
                try:
                    self.draw_debug(*slot)
                except Exception as e:
                    if rclpy.ok():
                        self.get_logger().error(f'view not drawn: {type(e).__name__}: {e}', throttle_duration_sec=5.0)

    def show(self, raw, jpg, img, header):
        if raw.get_subscription_count():
            raw.publish(bgr_to_img(img, header))
        if jpg.get_subscription_count():
            ok, data = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 65])
            if ok:
                jpg.publish(CompressedImage(header=header, format='jpeg', data=array.array('B', data.tobytes())))

    def draw_debug(self, img, mask, lines, header, bird, bird_view):
        if self.pub_dbg.get_subscription_count() or self.pub_dbg_jpg.get_subscription_count():
            self.draw_camera(img, lines, header, bird)
        if self.pub_bev.get_subscription_count() or self.pub_bev_jpg.get_subscription_count():
            self.draw_top(img, mask, lines, header, bird_view)

    def draw_camera(self, img, lines, header, bird):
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
        end = self.end_line()
        if end is not None:
            uv, ok = bird.ground_to_img(end)
            if ok.sum() > 1:
                pts = uv[ok].astype(np.int32)
                cv2.polylines(over, [pts], False, (255, 255, 255), 9, cv2.LINE_AA)
                cv2.polylines(over, [pts], False, (255, 0, 255), 5, cv2.LINE_AA)
                x, y = pts[len(pts) // 2]
                for color, thick in (((0, 0, 0), 4), ((255, 255, 255), 2)):
                    cv2.putText(over, f'END LINE {st["finish_ahead"]:.2f} m', (int(np.clip(x - 90, 5, over.shape[1] - 200)), int(np.clip(y - 12, 112, over.shape[0] - 8))),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, thick, cv2.LINE_AA)
        sonar = st.get('sonar', {})
        txt = [f'LANE DETECTION  lines: {len(lines)}  {self.fps:.0f} fps',
               f'{st.get("task", "")}  state: {st.get("state", "-")}  lane: {st.get("lane", "-")}',
               f'v {st.get("v", 0):.2f} m/s  w {st.get("w", 0):+.2f} rad/s  offset {st.get("lateral_err", 0):+.3f} m',
               'sonar C: ' + ('--' if sonar.get('center') is None else f'{sonar["center"]:.2f} m') +
               f'   odom x {st.get("odom", [0, 0, 0])[0]:.2f} m  changes {st.get("changes", 0)}']
        for k, s in enumerate(txt):
            cv2.putText(over, s, (8, 22 + 22 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(over, s, (8, 22 + 22 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        self.show(self.pub_dbg, self.pub_dbg_jpg, over, header)

    def end_line(self):
        """Points of the end line across the track, in front of the robot (None = not seen yet)"""
        st = self.ctrl_state
        d = st.get('finish_ahead')
        if d is None or not 0.0 < d < 4.0:
            return None
        k = math.tan(math.radians(st.get('heading_deg', 0.0)))          # across the lane, not across the robot
        side = np.linspace(-0.7, 0.7, 40)
        return np.column_stack((d - k * side, st.get('lateral_err', 0.0) + k * d + side))

    def draw_top(self, img, mask, lines, header, bird):
        b = bird.warp(img)
        b[cv2.resize(mask, (bird.cols, bird.rows), interpolation=cv2.INTER_NEAREST) > 0] = (0, 0, 255)
        for i, l in enumerate(lines):
            c0, r0 = bird.ground_to_bev(l.x_lo, l.y_at(l.x_lo))
            c1, r1 = bird.ground_to_bev(l.x_hi, l.y_at(l.x_hi))
            cv2.line(b, (int(c0), int(r0)), (int(c1), int(r1)), COLORS[i % len(COLORS)], 3, cv2.LINE_AA)
        end = self.end_line()
        if end is not None:
            (c0, r0), (c1, r1) = bird.ground_to_bev(*end[0]), bird.ground_to_bev(*end[-1])
            cv2.line(b, (int(c0), int(r0)), (int(c1), int(r1)), (255, 0, 255), 4, cv2.LINE_AA)
        if self.target is not None:
            c, r = bird.ground_to_bev(*self.target)
            c0, r0 = bird.ground_to_bev(bird.x_min, 0.0)
            cv2.arrowedLine(b, (int(c0), int(r0)), (int(c), int(r)), (0, 0, 255), 2, tipLength=0.08)
        for xm in np.arange(0.5, bird.x_max, 0.5):
            _, r = bird.ground_to_bev(xm, 0)
            cv2.putText(b, f'{xm:.1f} m', (2, int(r)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (40, 40, 40), 1)
        self.show(self.pub_bev, self.pub_bev_jpg, b, header)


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
