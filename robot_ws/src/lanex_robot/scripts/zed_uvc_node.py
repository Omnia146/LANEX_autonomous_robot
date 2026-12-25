#!/usr/bin/env python3
"""ZED Mini as a plain UVC camera (no ZED SDK, no NVIDIA): ZED ROS 2 wrapper topic names, CPU stereo depth, web stream.

The ZED Mini sends both eyes side by side (YUYV). By default it runs in HD (2560x720: 1280x720 per eye).

  /zed/zed_node/left/image_rect_color        bgr8 672x376 (out_width/out_height: the size the sim and the lane detector
  /zed/zed_node/left/camera_info             use), undistorted with the factory calibration, K scaled to match, D = 0
  /zed/zed_node/left_hd/image_rect_color     bgr8 1280x720, only computed while something subscribes
  /zed/zed_node/left_hd/camera_info
  /zed/zed_node/depth/depth_registered       32FC1 metres (NaN = unknown), OpenCV semi-global block matching on the
  /zed/zed_node/depth/camera_info            rectified pair at depth_width x depth_height, depth_fps; only computed
                                             while something subscribes or the browser shows /depth

Browser (any computer on the cable):  http://10.42.0.111:8080   left eye in HD + colour depth map.
/small = the lane detector's 672x376 image, light enough for the control page (web_gui_node, port 8000).
frame_id zed_left_camera_optical_frame, so lane_detector runs unchanged. The ZED SDK's depth needs an NVIDIA GPU;
this CPU depth is coarser (a few Hz, noisy on plain floor, good on textured objects such as boxes).

Factory calibration: https://calib.stereolabs.com/?SN=<serial>, passed as calib_file. Without it: nominal field of
view, no undistortion, no depth.
"""
import array
import configparser
import json
import math
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Range
from std_msgs.msg import String

from depth_obstacle import DepthObstacle

# calibration file section for each side-by-side capture size
SECTION = {(2560, 720): 'HD', (1344, 376): 'VGA', (3840, 1080): 'FHD', (4416, 1242): '2K'}

PAGE = b"""<!doctype html><html><head><title>LANEX ZED Mini</title>
<style>body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
img{width:49%;max-width:1280px;vertical-align:top}p{margin:6px}</style></head><body>
<img src="/stream"><img src="/depth"><p>left eye (HD, undistorted) &nbsp;|&nbsp; depth: red = near, blue = far,
black = unknown (0.25 to 4 m)</p></body></html>"""


def turn_calib(calib, w, h):
    """Calibration of the same camera mounted upside down, for pictures turned back by 180 degrees.
    The eyes swap: the robot's left eye is then the camera's right one."""
    KL, DL, KR, DR, R, T = calib
    S = np.diag([-1.0, -1.0, 1.0])

    def turn(K, D):
        K = K.copy()
        K[0, 2], K[1, 2] = w - 1 - K[0, 2], h - 1 - K[1, 2]
        return K, D * np.array([1.0, 1.0, -1.0, -1.0, 1.0])
    return (*turn(KR, DR), *turn(KL, DL), S @ R.T @ S, -S @ R.T @ T)


class ZedUvc(Node):
    def __init__(self, sink=None):
        super().__init__('zed_uvc')
        self.sink = sink                               # sink(stamp, picture, K): a detector in the same program
        p = lambda n, d: self.declare_parameter(n, d).value
        self.device = p('device', '/dev/video0')
        self.width = p('width', 2560)                  # both eyes: 2560x720 = HD, 1344x376 = VGA
        self.height = p('height', 720)
        self.fps = p('fps', 30)
        self.out_size = (p('out_width', 672), p('out_height', 376))   # image for the lane detector
        self.calib_file = p('calib_file', '')
        self.hfov = p('fallback_hfov', 1.52)           # rad, only without calib_file (same as the sim)
        self.frame_id = p('frame_id', 'zed_left_camera_optical_frame')
        self.http_port = p('http_port', 8080)          # 0 = no web stream
        self.http_fps = p('http_fps', 15.0)
        self.http_quality = p('http_quality', 80)
        self.depth_size = (p('depth_width', 448), p('depth_height', 252))
        self.depth_fps = p('depth_fps', 5.0)
        self.depth_min, self.depth_max = p('depth_min', 0.25), p('depth_max', 4.0)
        self.num_disp = p('depth_num_disparities', 64)  # multiple of 16; sets the nearest depth (~0.25 m here)
        self.block = p('depth_block_size', 5)

        self.upside_down = p('upside_down', False)      # camera mounted upside down: turn the pictures by 180 degrees

        q = qos_profile_sensor_data
        self.pub_img = self.create_publisher(Image, '/zed/zed_node/left/image_rect_color', q)
        self.pub_info = self.create_publisher(CameraInfo, '/zed/zed_node/left/camera_info', q)
        self.pub_hd = self.create_publisher(Image, '/zed/zed_node/left_hd/image_rect_color', q)
        self.pub_hd_info = self.create_publisher(CameraInfo, '/zed/zed_node/left_hd/camera_info', q)
        self.pub_depth = self.create_publisher(Image, '/zed/zed_node/depth/depth_registered', q)
        self.pub_depth_info = self.create_publisher(CameraInfo, '/zed/zed_node/depth/camera_info', q)

        # obstacle in the robot's path from the depth picture, only while the lane follower uses the camera for it
        self.front = p('depth_front', 0.065)
        self.pub_obst = self.create_publisher(Range, '/camera/obstacle/range', 10)
        self.want_obst, self.finder, self.path = False, None, None
        self.cam_ahead = p('cam_x', 0.1845)              # m, lens in front of the wheels
        self.create_subscription(String, '/lane_follower/state', self.on_state, 10)

        self.eye_w = self.width // 2
        self.calib = self.read_calib()
        self.setup_maps()

        self.cap = None
        self.slot = None                   # (seq, stamp, raw frame) from the grab thread
        self.slot_cond = threading.Condition()
        self.n, self.n_grab, self.t_rate = 0, 0, time.monotonic()
        self.view = {'left': None, 'small': None, 'depth': None}      # newest images for the browser
        self.view_cond = threading.Condition()
        self.viewers = {'left': 0, 'small': 0, 'depth': 0}
        if self.http_port:
            self.start_http()
        for target in (self.grab_loop, self.process_loop, self.depth_loop):
            threading.Thread(target=target, daemon=True).start()

    def on_state(self, m):
        try:
            st = json.loads(m.data)
            self.want_obst = st.get('obstacle_sensor', 'tof') != 'tof'
            # far ahead the robot's path is its lane; in a lane change it is where the robot points
            k = math.tan(math.radians(max(-40.0, min(40.0, float(st.get('heading_deg', 0.0))))))
            self.path = ((float(st['lateral_err']) + k * self.cam_ahead, k)
                         if st.get('state') == 'FOLLOW' and st.get('lines') else None)
        except (ValueError, AttributeError, KeyError, TypeError):
            pass

    def obstacle(self, stamp, depth):
        if self.finder is None:
            self.finder = DepthObstacle(self.depth_K, self.depth_size, self.depth_min, self.depth_max, self.num_disp)
        x, sight = self.finder.find(depth, self.path)
        m = Range()
        m.header.stamp, m.header.frame_id = stamp, self.frame_id
        m.radiation_type, m.field_of_view = Range.INFRARED, 1.5
        m.min_range, m.max_range = 0.0, self.depth_max
        m.range = max(0.0, x - self.front) if math.isfinite(x) else self.depth_max      # max_range = the path is clear
        self.pub_obst.publish(m)

    # ---------------- calibration ----------------
    def read_calib(self):
        if not self.calib_file:
            return None
        res = SECTION.get((self.width, self.height), 'VGA')
        c = configparser.ConfigParser()
        if not c.read(self.calib_file):
            raise SystemExit(f'cannot read calib_file {self.calib_file}')

        def cam(side):
            s = c[f'{side}_CAM_{res}']
            g = lambda k: float(s.get(k, '0'))
            return (np.array([[g('fx'), 0, g('cx')], [0, g('fy'), g('cy')], [0, 0, 1]]),
                    np.array([g('k1'), g('k2'), g('p1'), g('p2'), g('k3')]))
        KL, DL = cam('LEFT')
        KR, DR = cam('RIGHT')
        st = c['STEREO']
        R = cv2.Rodrigues(np.array([float(st[f'RX_{res}']), float(st[f'CV_{res}']), float(st[f'RZ_{res}'])]))[0]
        T = np.array([-float(st['Baseline']), float(st['TY']), float(st['TZ'])]) / 1000.0     # mm -> m
        self.get_logger().info(f'calibration {res}: left fx {KL[0, 0]:.1f}, baseline {-T[0] * 1000:.1f} mm')
        calib = (KL, DL, KR, DR, R, T)
        if self.upside_down:
            self.get_logger().info('camera mounted upside down: pictures turned by 180 degrees')
            calib = turn_calib(calib, self.eye_w, self.height)
        return calib

    def setup_maps(self):
        w, h = self.eye_w, self.height
        if self.calib is None:
            f = (w / 2) / math.tan(self.hfov / 2)
            self.get_logger().warn(f'no calib_file: fx = fy = {f:.1f} from hfov, no undistortion, no depth')
            self.K, D = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]]), None
        else:
            self.K, D = self.calib[0], self.calib[1]
        sx, sy = self.out_size[0] / w, self.out_size[1] / h
        self.K_out = np.array([[self.K[0, 0] * sx, 0, (self.K[0, 2] + 0.5) * sx - 0.5],
                               [0, self.K[1, 1] * sy, (self.K[1, 2] + 0.5) * sy - 0.5], [0, 0, 1]])
        self.maps_full = self.maps_out = self.depth_maps = None
        if D is None:
            return
        # same K: only the lens distortion is removed. The detector's small image comes from the raw eye in one remap.
        self.maps_full = cv2.initUndistortRectifyMap(self.K, D, None, self.K, (w, h), cv2.CV_16SC2)
        self.maps_out = cv2.initUndistortRectifyMap(self.K, D, None, self.K_out, self.out_size, cv2.CV_16SC2)
        KL, DL, KR, DR, R, T = self.calib
        R1, R2, P1, P2, _, _, _ = cv2.stereoRectify(KL, DL, KR, DR, (w, h), R, T, flags=cv2.CALIB_ZERO_DISPARITY,
                                                    alpha=0, newImageSize=self.depth_size)
        self.depth_maps = (cv2.initUndistortRectifyMap(KL, DL, R1, P1, self.depth_size, cv2.CV_16SC2),
                           cv2.initUndistortRectifyMap(KR, DR, R2, P2, self.depth_size, cv2.CV_16SC2))
        self.depth_K = P1[:3, :3].copy()
        self.depth_fb = P1[0, 0] * abs(T[0])          # depth = f * baseline / disparity
        self.sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=self.num_disp, blockSize=self.block,
                                          P1=8 * 3 * self.block ** 2, P2=32 * 3 * self.block ** 2,
                                          disp12MaxDiff=1, uniquenessRatio=10, speckleWindowSize=100,
                                          speckleRange=2, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)

    # ---------------- web stream ----------------
    def start_http(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                key = {'/stream': 'left', '/small': 'small', '/depth': 'depth'}.get(self.path.split('?')[0])
                if key is None:
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html')
                    self.end_headers()
                    self.wfile.write(PAGE)
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-cache')
                # lets the control page (same robot address, port 8000) save photos from this stream
                host = self.headers.get('Host', '').rsplit(':', 1)[0]
                self.send_header('Access-Control-Allow-Origin', f'http://{host}:8000')
                self.end_headers()
                # a small send buffer: on slow Wi-Fi pictures are skipped instead of arriving late
                self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
                node.viewers[key] += 1
                try:
                    period, last, sent = 0.8 / max(1.0, node.http_fps), 0.0, None
                    while rclpy.ok():
                        with node.view_cond:
                            node.view_cond.wait(1.0)
                            img = node.view[key]
                        if img is None or img is sent or time.monotonic() - last < period:
                            continue
                        last, sent = time.monotonic(), img
                        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, int(node.http_quality)])
                        if ok:
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n'
                                             % len(jpg) + jpg.tobytes() + b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    node.viewers[key] -= 1

        try:
            srv = ThreadingHTTPServer(('0.0.0.0', self.http_port), Handler)
        except OSError as e:
            self.get_logger().error(f'web stream: port {self.http_port}: {e}')
            return
        srv.daemon_threads = True
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.get_logger().info(f'web stream on port {self.http_port}')

    def show(self, key, img):
        with self.view_cond:
            self.view[key] = img
            self.view_cond.notify_all()

    # ---------------- camera ----------------
    def open(self):
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            return None
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'YUYV'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)           # raw YUYV: only what is needed gets converted to colour
        got = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        if got != (self.width, self.height):
            self.get_logger().error(f'camera gave {got}, asked {self.width}x{self.height}')
        self.get_logger().info(f'{self.device}: {got[0]}x{got[1]} @ {cap.get(cv2.CAP_PROP_FPS):.0f} fps')
        return cap

    def grab_loop(self):
        """Only reads frames, so the camera never waits for the processing (a slow reader halves the frame rate)."""
        seq = 0
        while rclpy.ok():
            if self.cap is None:
                self.cap = self.open()
                if self.cap is None:
                    self.get_logger().warn(f'cannot open {self.device}', throttle_duration_sec=5.0)
                    time.sleep(1.0)
                    continue
            ok, frame = self.cap.read()
            if not ok:
                self.get_logger().warn('frame grab failed, reopening the camera')
                self.cap.release()
                self.cap = None
                time.sleep(0.5)
                continue
            seq += 1
            self.n_grab += 1
            with self.slot_cond:
                self.slot = (seq, self.get_clock().now().to_msg(), frame)
                self.slot_cond.notify_all()

    def wait_frame(self, last_seq, timeout=1.0):
        with self.slot_cond:
            self.slot_cond.wait_for(lambda: self.slot is not None and self.slot[0] != last_seq, timeout)
            return self.slot

    def eye(self, frame, right=False):
        part = np.ascontiguousarray(frame[:, self.eye_w:] if right != self.upside_down else frame[:, :self.eye_w])
        if frame.ndim == 3 and frame.shape[2] == 2:     # raw YUYV (h, w, 2), else the driver gave BGR already
            part = cv2.cvtColor(part, cv2.COLOR_YUV2BGR_YUYV)
        return cv2.rotate(part, cv2.ROTATE_180) if self.upside_down else part

    def info_msg(self, stamp, K, size):
        m = CameraInfo()
        m.header.stamp, m.header.frame_id = stamp, self.frame_id
        m.width, m.height = size
        m.distortion_model = 'plumb_bob'
        m.d = [0.0] * 5
        m.k = [float(x) for x in K.flatten()]
        m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        m.p = [float(x) for x in (K[0, 0], 0.0, K[0, 2], 0.0, 0.0, K[1, 1], K[1, 2], 0.0, 0.0, 0.0, 1.0, 0.0)]
        return m

    def img_msg(self, stamp, a, encoding='bgr8'):
        img = Image()
        img.header.stamp, img.header.frame_id = stamp, self.frame_id
        img.height, img.width = a.shape[:2]
        img.encoding, img.is_bigendian = encoding, 0
        img.step = a.strides[0]
        img.data = array.array('B', a.tobytes())        # bytes would be copied one by one
        return img

    def process_loop(self):
        seq = None
        while rclpy.ok():
            slot = self.wait_frame(seq)
            if slot is None or slot[0] == seq:
                continue
            seq, stamp, frame = slot
            eye = self.eye(frame)
            if self.maps_out is not None:
                small = cv2.remap(eye, self.maps_out[0], self.maps_out[1], cv2.INTER_LINEAR)
            elif eye.shape[1::-1] == self.out_size:
                small = eye
            else:
                small = cv2.resize(eye, self.out_size, interpolation=cv2.INTER_AREA)
            if self.sink is not None:
                self.sink(stamp, small, self.K_out)
            if self.sink is None or self.pub_img.get_subscription_count():
                self.pub_img.publish(self.img_msg(stamp, small))
                self.pub_info.publish(self.info_msg(stamp, self.K_out, self.out_size))
            if self.viewers['small']:
                self.show('small', small)
            want_hd = self.pub_hd.get_subscription_count() > 0
            if want_hd or self.viewers['left']:          # full-resolution undistorted eye, only when wanted
                left = eye if self.maps_full is None else cv2.remap(eye, *self.maps_full, cv2.INTER_LINEAR)
                if want_hd:
                    self.pub_hd.publish(self.img_msg(stamp, left))
                    self.pub_hd_info.publish(self.info_msg(stamp, self.K, (self.eye_w, self.height)))
                if self.viewers['left']:
                    self.show('left', left)
            self.n += 1
            if time.monotonic() - self.t_rate > 10.0:
                dt = time.monotonic() - self.t_rate
                self.get_logger().info(f'{self.n / dt:.1f} fps (camera {self.n_grab / dt:.1f}), web viewers '
                                       f'{self.viewers["left"] + self.viewers["small"]} image / {self.viewers["depth"]} depth')
                self.n, self.n_grab, self.t_rate = 0, 0, time.monotonic()

    def depth_loop(self):
        seq, period = None, 1.0 / max(0.5, self.depth_fps)
        while rclpy.ok():
            if self.depth_maps is None or not (self.want_obst or self.pub_depth.get_subscription_count() or self.viewers['depth']):
                time.sleep(0.2)
                continue
            t0 = time.monotonic()
            slot = self.wait_frame(seq)
            if slot is None or slot[0] == seq:
                continue
            seq, stamp, frame = slot
            (ml, mr) = self.depth_maps
            gl = cv2.cvtColor(cv2.remap(self.eye(frame), *ml, cv2.INTER_LINEAR), cv2.COLOR_BGR2GRAY)
            gr = cv2.cvtColor(cv2.remap(self.eye(frame, right=True), *mr, cv2.INTER_LINEAR), cv2.COLOR_BGR2GRAY)
            disp = self.sgbm.compute(gl, gr).astype(np.float32) / 16.0
            with np.errstate(divide='ignore', invalid='ignore'):
                depth = np.where(disp > 0.5, self.depth_fb / disp, np.nan).astype(np.float32)
            depth[(depth < self.depth_min) | (depth > self.depth_max)] = np.nan
            if self.want_obst:
                try:
                    self.obstacle(stamp, depth)
                except Exception as e:                # no message = the page shows "no data"
                    self.get_logger().error(f'obstacle from depth: {e}', throttle_duration_sec=5.0)
            if self.pub_depth.get_subscription_count():
                self.pub_depth.publish(self.img_msg(stamp, depth, '32FC1'))
                self.pub_depth_info.publish(self.info_msg(stamp, self.depth_K, self.depth_size))
            if self.viewers['depth']:
                ok = np.isfinite(depth)
                v = np.zeros(depth.shape, np.uint8)
                v[ok] = np.clip(255 * (1 - (depth[ok] - self.depth_min) / (self.depth_max - self.depth_min)), 0, 255)
                col = cv2.applyColorMap(v, cv2.COLORMAP_JET)
                col[~ok] = 0
                self.show('depth', cv2.resize(col, (self.eye_w, self.height), interpolation=cv2.INTER_NEAREST))
            time.sleep(max(0.0, period - (time.monotonic() - t0)))


def main():
    # OpenCV's default thread pool (one worker per core) starves the camera reader on a Pi 4: 14 instead of 30 fps
    cv2.setNumThreads(2)
    rclpy.init()
    node = ZedUvc()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.cap is not None:
            node.cap.release()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
