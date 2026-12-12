"""Obstacle detector: 3 sonars (+ optional depth camera) -> ObstacleState.

Sonars give the distance in three cones (left / centre / right). The optional
depth image is projected to 3-D in the base frame; points higher than
`min_obstacle_height` are binned into the robot's lane corridor and the left /
right neighbour corridors. Each zone reports the minimum of both sources.

Sub:  /sonar/left, /sonar/center, /sonar/right  sensor_msgs/Range [m]
      <depth_topic>, <depth_info_topic>          sensor_msgs/Image (32FC1 m or 16UC1 mm)
Pub:  /perception/obstacles  mct443_interfaces/ObstacleState   20 Hz
"""
import math

import numpy as np
import rclpy
from mct443_interfaces.msg import ObstacleState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Range
from tf2_ros import Buffer, TransformListener

from .geometry import image_to_numpy, pixel_rays, quat_to_rot


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        p = self.declare_parameter
        p('use_sonar', True)
        p('use_depth', True)
        p('depth_topic', '/camera/depth/image_raw')
        p('depth_info_topic', '/camera/depth/camera_info')
        p('optical_frame', '')
        p('base_frame', 'base_footprint')
        p('rate', 20.0)
        p('warn_distance', 1.3)           # [m] blocked_ahead threshold
        p('side_clear_distance', 1.0)     # [m] side considered free beyond this
        p('lane_width', 0.60)             # [m] corridor width for depth zones
        p('min_obstacle_height', 0.05)    # [m] above ground
        p('max_obstacle_height', 0.60)
        p('max_range', 4.0)
        p('sensor_timeout', 0.5)          # [s] stale readings are ignored
        p('depth_pixel_step', 4)
        self.g = lambda n: self.get_parameter(n).value

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.sonar = {}                   # name -> (range, stamp_s)
        self.depth = {}                   # zone -> (dist, stamp_s)
        self.dK = None
        self.rays = None
        self.R = self.t = None

        if self.g('use_sonar'):
            for name in ('left', 'center', 'right'):
                self.create_subscription(Range, f'/sonar/{name}',
                                         lambda m, n=name: self.on_sonar(n, m), qos_profile_sensor_data)
        if self.g('use_depth'):
            self.create_subscription(CameraInfo, self.g('depth_info_topic'), self.on_info,
                                     qos_profile_sensor_data)
            self.create_subscription(Image, self.g('depth_topic'), self.on_depth, qos_profile_sensor_data)
        self.pub = self.create_publisher(ObstacleState, '/perception/obstacles', 10)
        self.create_timer(1.0 / self.g('rate'), self.tick)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_sonar(self, name, m: Range):
        r = m.range if math.isfinite(m.range) and m.min_range <= m.range <= m.max_range else math.inf
        self.sonar[name] = (r, self.now_s())

    def on_info(self, m: CameraInfo):
        if self.dK is None:
            self.dK = (list(m.k), m.width, m.height)

    def on_depth(self, m: Image):
        if self.dK is None:
            return
        if self.R is None:
            frame = self.g('optical_frame') or m.header.frame_id
            try:
                tf = self.tf_buf.lookup_transform(self.g('base_frame'), frame, Time())
            except Exception:  # noqa: BLE001
                return
            self.R = quat_to_rot(tf.transform.rotation)
            tr = tf.transform.translation
            self.t = np.array([tr.x, tr.y, tr.z])
            K, w, h = self.dK
            step = self.g('depth_pixel_step')
            self.rays, self.us, self.vs = pixel_rays(K, w, h, step)
        d = image_to_numpy(m)
        d = d.astype(np.float32) * (0.001 if d.dtype == np.uint16 else 1.0)
        z = d[np.ix_(self.vs, self.us)]
        ok = np.isfinite(z) & (z > 0.05) & (z < self.g('max_range'))
        pts = (self.rays[ok] * z[ok, None]) @ self.R.T + self.t      # N x 3 in base frame
        hgt = pts[:, 2]
        pts = pts[(hgt > self.g('min_obstacle_height')) & (hgt < self.g('max_obstacle_height'))]
        W = self.g('lane_width')
        now = self.now_s()
        for zone, (ylo, yhi) in {'center': (-W / 2.5, W / 2.5), 'left': (W / 2, 1.5 * W),
                                 'right': (-1.5 * W, -W / 2)}.items():
            sel = pts[(pts[:, 1] > ylo) & (pts[:, 1] < yhi) & (pts[:, 0] > 0.05)]
            dist = float(np.percentile(sel[:, 0], 5)) if len(sel) > 10 else math.inf
            self.depth[zone] = (dist, now)

    def zone(self, name):
        now = self.now_s()
        tmo = self.g('sensor_timeout')
        vals, srcs = [], []
        if name in self.sonar and now - self.sonar[name][1] < tmo:
            vals.append(self.sonar[name][0]); srcs.append('sonar')
        if name in self.depth and now - self.depth[name][1] < tmo:
            vals.append(self.depth[name][0]); srcs.append('depth')
        return (min(vals) if vals else math.inf), srcs

    def tick(self):
        ahead, s1 = self.zone('center')
        left, s2 = self.zone('left')
        right, s3 = self.zone('right')
        msg = ObstacleState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.g('base_frame')
        msg.ahead_distance_m = float(ahead)
        msg.left_distance_m = float(left)
        msg.right_distance_m = float(right)
        msg.blocked_ahead = ahead < self.g('warn_distance')
        msg.left_clear = left > self.g('side_clear_distance')
        msg.right_clear = right > self.g('side_clear_distance')
        msg.source = '+'.join(sorted(set(s1 + s2 + s3))) or 'none'
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
