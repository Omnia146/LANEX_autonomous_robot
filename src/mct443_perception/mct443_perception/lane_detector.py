"""Lane detector: camera image -> lane centre offset / heading in the robot frame.

Pipeline: white-pixel mask (HSV) -> project pixels onto the ground plane using the
camera intrinsics and the TF base_footprint<-camera (so mounting height/tilt come
from the URDF, not from code) -> bird's-eye occupancy grid -> connected components
-> merge components into lane lines -> pick the lines around the robot.

Sub:  <image_topic>        sensor_msgs/Image       (sim: /camera/image_raw)
      <camera_info_topic>  sensor_msgs/CameraInfo
Pub:  /perception/lane        mct443_interfaces/LaneState   (camera rate, ~15 Hz)
      /perception/lane/debug  sensor_msgs/Image (bgr8 overlay, every Nth frame)
"""
import math

import cv2
import numpy as np
import rclpy
from mct443_interfaces.msg import LaneState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from .geometry import bgr_to_msg, ground_lut, quat_to_rot, to_bgr


class LaneDetector(Node):
    def __init__(self):
        super().__init__('lane_detector')
        p = self.declare_parameter
        p('image_topic', '/camera/image_raw')
        p('camera_info_topic', '/camera/camera_info')
        p('optical_frame', '')            # '' = use image header frame_id
        p('base_frame', 'base_footprint')
        p('pixel_step', 2)                # process every Nth pixel
        p('white_v_min', 170)             # HSV value threshold
        p('white_s_max', 70)              # HSV saturation threshold
        p('lane_width', 0.60)             # [m]
        p('lookahead', 0.60)              # [m] where offsets are evaluated
        p('roi_x', [0.15, 1.60])          # [m] forward range used
        p('roi_y', 1.30)                  # [m] +- lateral range used
        p('grid_res', 0.02)               # [m] bird's-eye cell size
        p('min_line_cells', 6)
        p('center_line_dashed', True)    # track has a dashed centre line, solid edges
        p('dash_max_len', 0.40)           # [m] a single piece shorter than this counts as a dash
        p('debug_every', 3)               # publish debug image every N frames (0 = off)
        self.prm = {n: self.get_parameter(n).value for n in [
            'optical_frame', 'base_frame', 'pixel_step', 'white_v_min', 'white_s_max',
            'lane_width', 'lookahead', 'roi_x', 'roi_y', 'grid_res', 'min_line_cells', 'debug_every',
            'center_line_dashed', 'dash_max_len']}

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.K = None
        self.lut = None
        self.frame = 0
        self.lane_hist = []               # recent lane id votes (hysteresis)
        self.current_lane = LaneState.LANE_UNKNOWN
        self.prev_center = None

        self.pub = self.create_publisher(LaneState, '/perception/lane', 10)
        self.dbg_pub = self.create_publisher(Image, '/perception/lane/debug', 1)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.on_image, qos_profile_sensor_data)

    # ------------------------------------------------------------------ setup
    def on_info(self, msg: CameraInfo):
        if self.K is None:
            self.K = list(msg.k)
            self.size = (msg.width, msg.height)

    def build_lut(self, frame_id):
        opt = self.prm['optical_frame'] or frame_id
        try:
            tf = self.tf_buf.lookup_transform(self.prm['base_frame'], opt, Time())
        except Exception as e:  # noqa: BLE001
            self.get_logger().info(f'waiting for TF {self.prm["base_frame"]}<-{opt}: {e}',
                                   throttle_duration_sec=5.0)
            return False
        R = quat_to_rot(tf.transform.rotation)
        tr = tf.transform.translation
        t = np.array([tr.x, tr.y, tr.z])
        gx, gy, us, vs = ground_lut(self.K, self.size[0], self.size[1], self.prm['pixel_step'], R, t)
        self.lut = (gx, gy, us, vs)
        self.get_logger().info(f'ground LUT ready (camera {t.round(3).tolist()} m in {self.prm["base_frame"]})')
        return True

    # ------------------------------------------------------------------ main
    def on_image(self, msg: Image):
        if self.K is None:
            return
        if self.lut is None and not self.build_lut(msg.header.frame_id):
            return
        img = to_bgr(msg)
        if (img.shape[1], img.shape[0]) != tuple(self.size):
            img = cv2.resize(img, tuple(self.size))
        gx, gy, us, vs = self.lut
        small = img[np.ix_(vs, us)]
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        mask = (hsv[..., 2] >= self.prm['white_v_min']) & (hsv[..., 1] <= self.prm['white_s_max'])
        x0, x1 = self.prm['roi_x']
        ylim = self.prm['roi_y']
        sel = mask & np.isfinite(gx) & (gx >= x0) & (gx <= x1) & (np.abs(gy) <= ylim)
        px, py = gx[sel], gy[sel]

        lines = self.find_lines(px, py)
        out = self.make_state(msg, lines, len(px))
        self.pub.publish(out)

        self.frame += 1
        de = self.prm['debug_every']
        if de and self.frame % de == 0 and self.dbg_pub.get_subscription_count() > 0:
            self.publish_debug(img, msg, lines, out)

    def find_lines(self, px, py):
        """Return list of polynomials (np.poly1d, y = f(x)) for each lane line, sorted by y at lookahead."""
        if len(px) < self.prm['min_line_cells']:
            return []
        res = self.prm['grid_res']
        x0, x1 = self.prm['roi_x']
        ylim = self.prm['roi_y']
        nx = int((x1 - x0) / res) + 1
        ny = int(2 * ylim / res) + 1
        grid = np.zeros((nx, ny), np.uint8)
        ix = ((px - x0) / res).astype(int)
        iy = ((py + ylim) / res).astype(int)
        grid[ix, iy] = 255
        grid = cv2.dilate(grid, np.ones((5, 3), np.uint8))   # bridge sparse far rows (x), keep dash gaps
        n, labels, stats, _ = cv2.connectedComponentsWithStats(grid, connectivity=8)
        comps = []
        for k in range(1, n):
            if stats[k, cv2.CC_STAT_AREA] < self.prm['min_line_cells']:
                continue
            cx, cy = np.nonzero(labels == k)
            xs = x0 + cx * res
            ys = -ylim + cy * res
            span = xs.max() - xs.min()
            if span < 0.06:          # blobs (e.g. reflections) are not lines
                continue
            comps.append([xs, ys])
        # merge components that lie on the same curve (dashes of one line)
        comps.sort(key=lambda c: -len(c[0]))
        merged = []
        for xs, ys in comps:
            placed = False
            for m in merged:
                f = self.fit(m[0], m[1])
                if np.median(np.abs(f(xs) - ys)) < 0.08:
                    m[0] = np.concatenate([m[0], xs])
                    m[1] = np.concatenate([m[1], ys])
                    m[2] += 1
                    placed = True
                    break
            if not placed:
                merged.append([xs, ys, 0])
        polys = []
        for xs, ys, n in merged:
            if len(xs) < 2 * self.prm['min_line_cells']:
                continue
            # dashed = several pieces, or one short piece that does not reach the ROI edges
            short = (xs.max() - xs.min()) < self.prm['dash_max_len'] and xs.max() < x1 - 0.1
            polys.append((self.fit(xs, ys), n >= 1 or short))
        la = self.prm['lookahead']
        polys.sort(key=lambda t: t[0](la))
        # drop duplicates closer than 1/3 lane width at the lookahead
        out = []
        for f, dashed in polys:
            if not out or abs(f(la) - out[-1][0](la)) > self.prm['lane_width'] / 3:
                out.append((f, dashed))
        return out

    @staticmethod
    def fit(xs, ys):
        deg = 2 if (xs.max() - xs.min()) > 0.5 and len(xs) > 30 else 1
        return np.poly1d(np.polyfit(xs, ys, deg))

    def make_state(self, msg, lines, npts):
        W = self.prm['lane_width']
        la = self.prm['lookahead']
        s = LaneState()
        s.header = msg.header
        s.header.frame_id = self.prm['base_frame']
        s.lookahead_m = la
        s.lane_width_m = W
        s.left_lane_offset_m = math.nan
        s.right_lane_offset_m = math.nan
        if not lines:
            self.prev_center = None
            s.valid = False
            s.current_lane = self.current_lane
            return s
        dashed = [d for _, d in lines]
        lines = [f for f, _ in lines]
        ys = [f(la) for f in lines]
        center = slope = None

        # (A) absolute reference: the dashed centre line separates the two lanes
        if self.prm['center_line_dashed'] and dashed.count(True) == 1:
            i = dashed.index(True)
            yd, fd = ys[i], lines[i]
            self.current_lane = LaneState.LANE_RIGHT if yd > 0 else LaneState.LANE_LEFT
            self.lane_hist = []
            center = yd - W / 2 if yd > 0 else yd + W / 2
            slope = fd.deriv()(la)
            # refine with the solid edge line on the other side, if seen
            edge = [(y, f) for y, f, d in zip(ys, lines, dashed)
                    if not d and abs(abs(y - yd) - W) < W / 3 and (y < yd) == (yd > 0)]
            if edge:
                ye, fe = edge[0]
                center = (yd + ye) / 2
                slope = (fd.deriv()(la) + fe.deriv()(la)) / 2
                s.lane_width_m = float(abs(yd - ye))

        # (B) relative: nearest lines left / right of the robot
        if center is None:
            left = [(y, f) for y, f in zip(ys, lines) if y > 0]
            right = [(y, f) for y, f in zip(ys, lines) if y <= 0]
            if left and right:
                yl, fl = min(left, key=lambda t: t[0])
                yr, fr = max(right, key=lambda t: t[0])
                center = (yl + yr) / 2
                slope = (fl.deriv()(la) + fr.deriv()(la)) / 2
                s.lane_width_m = float(yl - yr)
            elif left:
                yl, fl = min(left, key=lambda t: t[0])
                center, slope = yl - W / 2, fl.deriv()(la)
            else:
                yr, fr = max(right, key=lambda t: t[0])
                center, slope = yr + W / 2, fr.deriv()(la)

            # lane id by continuity: crossing a line makes the centre jump by ~W
            if self.prev_center is not None and self.current_lane != LaneState.LANE_UNKNOWN:
                jump = center - self.prev_center
                if abs(jump) > 0.6 * W:
                    self.current_lane = LaneState.LANE_LEFT if jump > 0 else LaneState.LANE_RIGHT
                    self.lane_hist = []
            # lane id by counting: a two-lane road has 3 lines
            n_left = sum(1 for y in ys if y > center + 0.05)
            n_right = sum(1 for y in ys if y < center - 0.05)
            vote = LaneState.LANE_UNKNOWN
            if n_left >= 2 and n_right <= 1:
                vote = LaneState.LANE_RIGHT
            elif n_right >= 2 and n_left <= 1:
                vote = LaneState.LANE_LEFT
            if vote != LaneState.LANE_UNKNOWN:
                self.lane_hist = (self.lane_hist + [vote])[-5:]
                if self.lane_hist.count(vote) >= 3:
                    self.current_lane = vote
        self.prev_center = center
        s.current_lane = self.current_lane

        s.valid = True
        s.confidence = float(min(1.0, len(lines) / 3.0) * min(1.0, npts / 150.0))
        s.center_offset_m = float(center)
        s.heading_error_rad = float(math.atan(slope))
        if self.current_lane == LaneState.LANE_RIGHT:
            s.right_lane_offset_m, s.left_lane_offset_m = float(center), float(center + W)
        elif self.current_lane == LaneState.LANE_LEFT:
            s.left_lane_offset_m, s.right_lane_offset_m = float(center), float(center - W)
        return s

    def publish_debug(self, img, msg, lines, st):
        dbg = img.copy()
        gx, gy, us, vs = self.lut
        # draw detected lines by colouring pixels whose ground point lies on a line
        valid = np.isfinite(gx)
        for i, (f, d) in enumerate(lines):
            on = valid & (np.abs(np.where(valid, f(np.nan_to_num(gx)), 1e3) - np.nan_to_num(gy)) < 0.025)
            vv, uu = np.nonzero(on)
            for v, u in zip(vs[vv], us[uu]):
                cv2.circle(dbg, (int(u), int(v)), 1, (0, 165, 255) if d else (0, 255, 255), -1)
        names = {0: '?', 1: 'RIGHT', 2: 'LEFT'}
        txt = (f'lane={names[st.current_lane]} off={st.center_offset_m:+.2f}m '
               f'hdg={math.degrees(st.heading_error_rad):+.1f}deg lines={len(lines)}'
               if st.valid else 'NO LANE')
        cv2.putText(dbg, txt, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        out = bgr_to_msg(dbg, msg.header)
        self.dbg_pub.publish(out)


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
