#!/usr/bin/env python3
"""ZED Mini calibration in Gazebo with a checkerboard, the same way it is done on the real camera.

  ros2 launch lanex_sim calibration.launch.py         (starts the calibration world and this node)

1. Intrinsics: the board is moved to N poses in front of the robot (set_pose service). In every image the 8x6 inner
   corners are found (OpenCV findChessboardCorners + cornerSubPix) and cv2.calibrateCamera estimates
   fx, fy, cx, cy and the lens distortion k1 k2 p1 p2 k3. The result is compared with the camera_info K.
2. Extrinsics (camera height / position / tilt on the robot): the board poses are known in the world, so every corner
   has a known 3D position. solvePnP with the calibrated K gives the camera pose, which is turned into the robot frame
   (base_footprint) and compared with the URDF transform the lane detector uses (TF).
Results: <out_dir>/zed_calibration.yaml, calibration_report.png (detections + reprojection errors), printed summary.
"""
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import CameraInfo, Image
import tf2_ros

COLS, ROWS, SQUARE = 8, 6, 0.04       # inner corners and square size of the board in worlds/calibration_track.sdf


def quat(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2),
                              math.cos(yaw / 2), math.sin(yaw / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def rot(roll, pitch, yaw):
    x, y, z, w = quat(roll, pitch, yaw)
    return rot_q(x, y, z, w)


def rot_q(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy_of(R):
    return (math.atan2(R[2, 1], R[2, 2]), math.asin(-max(-1.0, min(1.0, R[2, 0]))), math.atan2(R[1, 0], R[0, 0]))


def board_points_local():
    """Inner corners in the board model frame (printed side faces -x), row by row as OpenCV returns them."""
    pts = []
    for r in range(ROWS):
        for c in range(COLS):
            pts.append((0.0, (c - (COLS - 1) / 2) * SQUARE, ((ROWS - 1) / 2 - r) * SQUARE))
    return np.array(pts)


def img_to_gray(msg):
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    bgr = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else a.copy()
    return bgr, cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)


class Calibrator(Node):
    def __init__(self):
        super().__init__('zed_calibration')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.n_poses = p('poses', 30)
        self.out_dir = os.path.expanduser(p('out_dir', '~/lanex_calibration'))
        self.world = p('world', 'calibration_track')
        self.image = self.info = self.truth = None
        self.create_subscription(Image, '/zed/zed_node/left/image_rect_color', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/zed/zed_node/left/camera_info',
                                 lambda m: setattr(self, 'info', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/ground_truth/odom', lambda m: setattr(self, 'truth', m), 10)
        self.cli = self.create_client(SetEntityPose, f'/world/{self.world}/set_pose')
        self.tf_buf = tf2_ros.Buffer()
        self.tf_l = tf2_ros.TransformListener(self.tf_buf, self)

    def on_image(self, m):
        self.image = (time.monotonic(), m)

    def spin_for(self, s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def move_board(self, xyz, rpy):
        req = SetEntityPose.Request()
        req.entity = Entity(name='checkerboard', type=Entity.MODEL)
        req.pose = Pose()
        req.pose.position.x, req.pose.position.y, req.pose.position.z = map(float, xyz)
        q = quat(*rpy)
        req.pose.orientation.x, req.pose.orientation.y, req.pose.orientation.z, req.pose.orientation.w = q
        f = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=3.0)
        return f.result() is not None and f.result().success

    def fresh_image(self, after, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.image and self.image[0] > after:
                return self.image[1]
        return None

    def run(self):
        self.get_logger().info('waiting for camera, camera_info, set_pose service and TF ...')
        while rclpy.ok() and (self.image is None or self.info is None or self.truth is None
                              or not self.cli.service_is_ready()):
            self.spin_for(0.5)
        frame = self.info.header.frame_id or 'zed_left_camera_optical_frame'
        for _ in range(40):
            try:
                tf = self.tf_buf.lookup_transform('base_footprint', frame, rclpy.time.Time())
                break
            except Exception:
                self.spin_for(0.25)
        t, q = tf.transform.translation, tf.transform.rotation
        R_bc_urdf, t_bc_urdf = rot_q(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])
        K_true = np.array(self.info.k).reshape(3, 3)
        W, H = self.info.width, self.info.height
        tp = self.truth.pose.pose
        R_wb = rot_q(tp.orientation.x, tp.orientation.y, tp.orientation.z, tp.orientation.w)
        t_wb = np.array([tp.position.x, tp.position.y, tp.position.z])
        R_wc_nom, t_wc_nom = R_wb @ R_bc_urdf, R_wb @ t_bc_urdf + t_wb      # nominal camera pose, only to pick poses

        rng = np.random.default_rng(7)
        local = board_points_local()
        obj = np.array([[c * SQUARE, r * SQUARE, 0.0] for r in range(ROWS) for c in range(COLS)], np.float32)
        views, tries = [], 0
        while len(views) < self.n_poses and tries < self.n_poses * 4 and rclpy.ok():
            tries += 1
            d = rng.uniform(0.45, 1.1)
            xyz = t_wc_nom + R_wb @ np.array([d, rng.uniform(-0.35, 0.35) * d, rng.uniform(-0.22, 0.18) * d])
            rpy = (rng.uniform(-0.5, 0.5), rng.uniform(-0.45, 0.45), rng.uniform(-0.5, 0.5))
            R_wo = rot(*rpy)
            pw = (R_wo @ local.T).T + xyz
            pc = (R_wc_nom.T @ (pw - t_wc_nom).T).T
            if np.any(pc[:, 2] < 0.2):
                continue
            uv = (K_true @ (pc / pc[:, 2:3]).T).T[:, :2]
            if np.any(uv < 15) or np.any(uv[:, 0] > W - 15) or np.any(uv[:, 1] > H - 15):
                continue                                   # keep the whole board in the image
            if not self.move_board(xyz, rpy):
                self.get_logger().warn('set_pose failed')
                continue
            t0 = time.monotonic()
            self.spin_for(0.35)
            msg = self.fresh_image(t0 + 0.3)
            if msg is None:
                continue
            bgr, gray = img_to_gray(msg)
            ok, corners = cv2.findChessboardCorners(gray, (COLS, ROWS), cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
            if not ok:
                self.get_logger().info(f'pose {tries}: board not found')
                continue
            corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                                       (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-3))
            # which known 3D corner is which detected corner: OpenCV may start the grid at any corner, so try the
            # four grid orientations and keep the one closest to where the corners should appear
            c2 = corners.reshape(ROWS, COLS, 2)
            cands = [c2, c2[::-1], c2[:, ::-1], c2[::-1, ::-1]]
            errs = [np.linalg.norm(c.reshape(-1, 2) - uv, axis=1).mean() for c in cands]
            img_pts = cands[int(np.argmin(errs))].reshape(-1, 2).copy()
            views.append({'corners': corners, 'img': img_pts, 'world': pw, 'bgr': bgr, 'match_px': float(min(errs))})
            self.get_logger().info(f'view {len(views)}/{self.n_poses}: board at {d:.2f} m')
        self.move_board((5.0, 5.0, 0.3), (0, 0, 0))
        if len(views) < 8:
            self.get_logger().error(f'only {len(views)} views, need at least 8')
            return

        # ---- 1. intrinsics ----
        rms, K, dist, rvecs, tvecs = cv2.calibrateCamera([obj] * len(views), [v['corners'] for v in views], (W, H), None, None)
        per_view = []
        for v, rv, tv in zip(views, rvecs, tvecs):
            proj, _ = cv2.projectPoints(obj, rv, tv, K, dist)
            per_view.append(float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - v['corners'].reshape(-1, 2)) ** 2, 1)))))

        # ---- 2. extrinsics: all corners with known world positions, one PnP ----
        P = np.vstack([v['world'] for v in views])
        Ppix = np.vstack([v['img'] for v in views])
        rv0, _ = cv2.Rodrigues(R_wc_nom.T)
        tv0 = -R_wc_nom.T @ t_wc_nom
        ok, rv, tv = cv2.solvePnP(P, Ppix, K, dist, rv0.copy(), tv0.reshape(3, 1).copy(), useExtrinsicGuess=True,
                                  flags=cv2.SOLVEPNP_ITERATIVE)
        R_cw, _ = cv2.Rodrigues(rv)
        R_wc, t_wc = R_cw.T, -R_cw.T @ tv.reshape(3)
        R_bc, t_bc = R_wb.T @ R_wc, R_wb.T @ (t_wc - t_wb)
        proj, _ = cv2.projectPoints(P, rv, tv, K, dist)
        pnp_rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - Ppix) ** 2, 1))))
        # optical frame (z forward, x right, y down) -> camera body angles: roll/pitch/yaw of the camera's forward axis
        OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)     # optical -> body (x fwd, y left, z up)
        rpy_cal = np.degrees(rpy_of(R_bc @ OPT.T))
        rpy_urdf = np.degrees(rpy_of(R_bc_urdf @ OPT.T))

        res = {
            'views': len(views), 'image_size': [W, H],
            'intrinsics': {'fx': float(K[0, 0]), 'fy': float(K[1, 1]), 'cx': float(K[0, 2]), 'cy': float(K[1, 2]),
                           'distortion_k1_k2_p1_p2_k3': [float(x) for x in dist.ravel()[:5]],
                           'rms_reprojection_px': float(rms)},
            'camera_info': {'fx': float(K_true[0, 0]), 'fy': float(K_true[1, 1]), 'cx': float(K_true[0, 2]), 'cy': float(K_true[1, 2])},
            'extrinsics_base_footprint': {'x': float(t_bc[0]), 'y': float(t_bc[1]), 'z': float(t_bc[2]),
                                          'roll_deg': float(rpy_cal[0]), 'pitch_deg': float(-rpy_cal[1]), 'yaw_deg': float(rpy_cal[2]),
                                          'pnp_rms_px': pnp_rms},
            'urdf': {'x': float(t_bc_urdf[0]), 'y': float(t_bc_urdf[1]), 'z': float(t_bc_urdf[2]),
                     'roll_deg': float(rpy_urdf[0]), 'pitch_deg': float(-rpy_urdf[1]), 'yaw_deg': float(rpy_urdf[2])},
        }
        os.makedirs(self.out_dir, exist_ok=True)
        self.write_yaml(res)
        self.report(views, per_view, res, K, dist, rvecs, tvecs, obj)
        print(json.dumps(res, indent=1))

    def write_yaml(self, r):
        i, c, e, u = r['intrinsics'], r['camera_info'], r['extrinsics_base_footprint'], r['urdf']
        txt = f"""# ZED Mini (left eye, {r['image_size'][0]}x{r['image_size'][1]}) calibrated in Gazebo by lanex_sim/scripts/camera_calibration.py
# {r['views']} checkerboard views (8x6 inner corners, 40 mm squares).
camera_matrix: {{fx: {i['fx']:.3f}, fy: {i['fy']:.3f}, cx: {i['cx']:.3f}, cy: {i['cy']:.3f}}}
distortion_k1_k2_p1_p2_k3: [{', '.join(f'{x:.5f}' for x in i['distortion_k1_k2_p1_p2_k3'])}]
rms_reprojection_px: {i['rms_reprojection_px']:.3f}
camera_info_K: {{fx: {c['fx']:.3f}, fy: {c['fy']:.3f}, cx: {c['cx']:.3f}, cy: {c['cy']:.3f}}}   # what Gazebo publishes
# camera (left optical centre) on the robot, base_footprint frame (x fwd, y left, z up), angles of the viewing axis
extrinsics: {{x: {e['x']:.4f}, y: {e['y']:.4f}, z: {e['z']:.4f}, roll_deg: {e['roll_deg']:.2f}, pitch_down_deg: {e['pitch_deg']:.2f}, yaw_deg: {e['yaw_deg']:.2f}}}
urdf:       {{x: {u['x']:.4f}, y: {u['y']:.4f}, z: {u['z']:.4f}, roll_deg: {u['roll_deg']:.2f}, pitch_down_deg: {u['pitch_deg']:.2f}, yaw_deg: {u['yaw_deg']:.2f}}}
# lane detector parameters (config/tasks.yaml) that match this calibration:
cam_x: {e['x']:.4f}
cam_y: {e['y']:.4f}
cam_z: {e['z']:.4f}
cam_pitch_deg: {e['pitch_deg']:.2f}
"""
        with open(os.path.join(self.out_dir, 'zed_calibration.yaml'), 'w') as f:
            f.write(txt)

    def report(self, views, per_view, r, K, dist, rvecs, tvecs, obj):
        tiles = []
        for k in np.linspace(0, len(views) - 1, 6).astype(int):
            im = views[k]['bgr'].copy()
            cv2.drawChessboardCorners(im, (COLS, ROWS), views[k]['corners'], True)
            proj, _ = cv2.projectPoints(obj, rvecs[k], tvecs[k], K, dist)
            for p in proj.reshape(-1, 2):
                cv2.circle(im, (int(round(p[0])), int(round(p[1]))), 3, (0, 0, 255), 1, cv2.LINE_AA)
            cv2.putText(im, f'view {k + 1}: reprojection {per_view[k]:.2f} px', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
            cv2.putText(im, f'view {k + 1}: reprojection {per_view[k]:.2f} px', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            tiles.append(im)
        rows = [np.hstack(tiles[i:i + 3]) for i in (0, 3)]
        grid = np.vstack(rows)
        i, c, e, u = r['intrinsics'], r['camera_info'], r['extrinsics_base_footprint'], r['urdf']
        lines = [f"ZED Mini calibration in Gazebo: {r['views']} checkerboard views, RMS reprojection {i['rms_reprojection_px']:.3f} px",
                 f"fx {i['fx']:.1f} (camera_info {c['fx']:.1f})   fy {i['fy']:.1f} ({c['fy']:.1f})   cx {i['cx']:.1f} ({c['cx']:.1f})   cy {i['cy']:.1f} ({c['cy']:.1f})"
                 f"   distortion k1 {i['distortion_k1_k2_p1_p2_k3'][0]:+.4f} k2 {i['distortion_k1_k2_p1_p2_k3'][1]:+.4f}",
                 f"camera on robot: x {e['x']*1000:.1f} mm (URDF {u['x']*1000:.1f})   y {e['y']*1000:.1f} ({u['y']*1000:.1f})   height {e['z']*1000:.1f} mm ({u['z']*1000:.1f})"
                 f"   pitch {e['pitch_deg']:+.2f} deg ({u['pitch_deg']:+.2f})   roll {e['roll_deg']:+.2f} ({u['roll_deg']:+.2f})   yaw {e['yaw_deg']:+.2f} ({u['yaw_deg']:+.2f})"]
        band = np.full((30 * len(lines) + 16, grid.shape[1], 3), 255, np.uint8)
        for k, s in enumerate(lines):
            cv2.putText(band, s, (10, 28 + 30 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.62 if k else 0.75, (20, 20, 20), 2 if k == 0 else 1, cv2.LINE_AA)
        cv2.imwrite(os.path.join(self.out_dir, 'calibration_report.png'), np.vstack([band, grid]))


def main():
    rclpy.init()
    n = Calibrator()
    try:
        n.run()
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
