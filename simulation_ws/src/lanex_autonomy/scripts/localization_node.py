#!/usr/bin/env python3
"""Localization from the wheel encoders and the IMU (EKF, see localization_ekf.py).

Subscribes
  /joint_states       wheel encoders (angle rad, speed rad/s of left_wheel_joint / right_wheel_joint)
  /imu/data           gyro z, accelerometer x, heading (orientation)
  /ground_truth/odom  simulation only: the true pose. Used ONLY to compute the error, never by the filter
Publishes
  /odometry/filtered          nav_msgs/Odometry  EKF pose in `map` (the track frame: x along the track, y left) + speed
  /localization/encoder_odom  nav_msgs/Odometry  the encoders alone, to show the drift the IMU removes
  TF map -> odom              so that map->odom * odom->base_footprint = the EKF pose
  /localization/status        std_msgs/String (JSON): everything the dashboard's Localization tab shows
Service
  /localization/reset  std_srvs/Trigger   start again from init_x, init_y, init_yaw

Simulated sensor errors (parameters, can be changed live). Names and values come from the weeding robot's
agri_localization_node. Set them all to 0 on the real robot: its sensors bring their own errors.
  gyro_noise, gyro_bias [deg/s]   compass_noise, compass_bias [deg]   enc_noise [m/s per wheel]   enc_scale_error [%]
The filter is told the noise levels, not the biases or the scale error. sigma_* are the levels it assumes at least.
"""
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Trigger
import tf2_ros

from localization_ekf import DiffDriveEKF, wrap

LIVE = ('use_imu', 'use_enc', 'use_compass', 'gyro_noise', 'gyro_bias', 'compass_noise', 'compass_bias',
        'enc_noise', 'enc_scale_error')


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class Localization(Node):
    def __init__(self):
        super().__init__('lanex_localization')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.r = p('wheel_radius', 0.0325)
        self.b = p('wheel_separation', 0.184)
        self.left, self.right = p('left_joint', 'left_wheel_joint'), p('right_joint', 'right_wheel_joint')
        self.map_f, self.odom_f, self.base_f = p('map_frame', 'map'), p('odom_frame', 'odom'), p('base_frame', 'base_footprint')
        self.init = [p('init_x', 0.15), p('init_y', -0.224), p('init_yaw', 0.0)]
        self.sig = {'gyro': p('sigma_gyro_min', 0.05), 'compass': p('sigma_compass_min', 0.5), 'enc': p('sigma_enc_min', 0.005)}
        defaults = (True, True, True, 0.2, 0.05, 2.0, 0.0, 0.02, 0.0)
        self.p = {n: p(n, d) for n, d in zip(LIVE, defaults)}
        self.add_on_set_parameters_callback(self.on_params)
        self.rng = np.random.default_rng()
        self.reset()

        self.pub_odom = self.create_publisher(Odometry, '/odometry/filtered', 20)
        self.pub_enc = self.create_publisher(Odometry, '/localization/encoder_odom', 20)
        self.pub_status = self.create_publisher(String, '/localization/status', 10)
        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.tf_br = tf2_ros.TransformBroadcaster(self)
        self.create_subscription(Imu, p('imu_topic', '/imu/data'), self.on_imu, 50)
        self.create_subscription(JointState, p('joint_topic', '/joint_states'), self.on_joints, 50)
        self.create_subscription(Odometry, p('truth_topic', '/ground_truth/odom'), self.on_truth, 20)
        # camera heading: the lane lines' direction in the image gives the robot's heading against the track, an
        # absolute heading the MPU6050 (no magnetometer) cannot give. Straight tracks: lanes run along map x (lane_yaw).
        self.use_cam = p('use_camera_heading', True)
        self.lane_yaw = p('lane_yaw', 0.0)
        self.cam_sigma = math.radians(p('camera_heading_sigma_deg', 1.5))
        self.cam_min_len = p('camera_min_line_length', 0.4)
        self.create_subscription(Float32MultiArray, p('lines_topic', '/lane/lines'), self.on_lines, 10)
        self.create_service(Trigger, '/localization/reset', self.on_reset)
        self.create_timer(0.05, self.publish)
        self.get_logger().info(f'localization ready (EKF: encoders + IMU), start pose {self.init}')

    # ---------------- state / parameters ----------------
    def reset(self):
        self.ekf = DiffDriveEKF(*self.init)
        self.enc_pose = list(self.init)         # encoders alone
        self.t_imu = self.t_enc = None
        self.enc_v = self.enc_w = 0.0
        self.wheels = {'left': [0.0, 0.0], 'right': [0.0, 0.0]}     # measured angle (rad), ground speed (m/s)
        self.angle0 = None
        self.imu = {'gyro': 0.0, 'ax': 0.0, 'ay': 0.0, 'heading': 0.0}
        self.gyro_sum, self.gyro_n, self.imu_n = 0.0, 0, 0
        self.truth = None
        self.sq = {'ekf': [0.0, 0.0], 'enc': [0.0, 0.0]}
        self.n_err, self.worst = 0, {'ekf': 0.0, 'enc': 0.0}
        self.cam = {'heading': None, 'used': 0, 'rejected': 0, 'innovation_deg': 0.0}
        self.cam_reject_run = []
        self.epoch = getattr(self, 'epoch', -1) + 1

    def on_reset(self, _req, res):
        self.reset()
        res.success, res.message = True, 'localization restarted at the start pose'
        return res

    def on_params(self, params):
        for q in params:
            if q.name.startswith('init_'):
                self.init[('init_x', 'init_y', 'init_yaw').index(q.name)] = float(q.value)
            if q.name in LIVE:
                if q.name.endswith('_noise') and q.value < 0:
                    return SetParametersResult(successful=False, reason=f'{q.name} must be >= 0')
                self.p[q.name] = q.value
        return SetParametersResult(successful=True)

    def sigma(self, name):
        """Noise level the filter assumes: gyro rad/s, compass rad, enc m/s per wheel."""
        s = max(self.p[f'{name}_noise'], self.sig[name])
        return s if name == 'enc' else math.radians(s)

    # ---------------- sensors ----------------
    def on_imu(self, m):
        p, n = self.p, self.rng.normal
        gz = m.angular_velocity.z + math.radians(p['gyro_bias'] + p['gyro_noise'] * n())
        heading = wrap(yaw_of(m.orientation) + math.radians(p['compass_bias'] + p['compass_noise'] * n()))
        a = m.linear_acceleration
        self.imu = {'gyro': gz, 'ax': a.x, 'ay': a.y, 'heading': heading}
        t = stamp_s(m.header)
        dt = t - self.t_imu if self.t_imu is not None else 0.0
        self.t_imu = t
        if not 0.0 < dt < 0.5:
            return
        self.imu_n += 1
        if p['use_imu']:
            self.gyro_sum += gz
            self.gyro_n += 1
            self.ekf.predict(dt, gz, a.x, self.sigma('gyro'))
            if p['use_compass'] and self.imu_n % 5 == 0 and m.orientation_covariance[0] >= 0.0:
                self.ekf.update_yaw(heading, self.sigma('compass'))
        else:                                   # encoders give the turn rate; without them nothing is known
            w = self.enc_w if p['use_enc'] else 0.0
            self.ekf.predict(dt, w, 0.0, math.sqrt(2) * self.sigma('enc') / self.b, rate_is_gyro=False)

    def on_joints(self, m):
        try:
            i, j = m.name.index(self.left), m.name.index(self.right)
        except ValueError:
            return
        if len(m.velocity) < len(m.name):
            return
        p = self.p
        k = self.r * (1 + p['enc_scale_error'] / 100)
        vl = m.velocity[i] * k + p['enc_noise'] * self.rng.normal()
        vr = m.velocity[j] * k + p['enc_noise'] * self.rng.normal()
        if self.angle0 is None:
            self.angle0 = (m.position[i], m.position[j])
        self.wheels = {'left': [m.position[i] - self.angle0[0], vl], 'right': [m.position[j] - self.angle0[1], vr]}
        self.enc_v, self.enc_w = (vl + vr) / 2, (vr - vl) / self.b
        t = stamp_s(m.header)
        dt = t - self.t_enc if self.t_enc is not None else 0.0
        self.t_enc = t
        if not 0.0 < dt < 0.5:
            return
        x, y, th = self.enc_pose
        thm = th + self.enc_w * dt / 2
        self.enc_pose = [x + self.enc_v * math.cos(thm) * dt, y + self.enc_v * math.sin(thm) * dt, wrap(th + self.enc_w * dt)]
        if p['use_enc']:
            s = self.sigma('enc')
            self.ekf.update_speed(self.enc_v, s / math.sqrt(2))
            if p['use_imu'] and self.gyro_n:
                self.ekf.update_bias(self.gyro_sum / self.gyro_n - self.enc_w,
                                     math.hypot(math.sqrt(2) * s / self.b, self.sigma('gyro')))
                self.gyro_sum, self.gyro_n = 0.0, 0

    def on_lines(self, m):
        """/lane/lines rows [a, b, x_lo, x_hi, n], y = a + b x in base_footprint: the tape direction is atan(b)."""
        if not self.use_cam or self.t_imu is None and self.t_enc is None:
            return
        d = list(m.data)
        rows = [d[i:i + 5] for i in range(0, len(d) - 4, 5)]
        rows = [r for r in rows if r[3] - r[2] >= self.cam_min_len]
        if not rows:
            return
        angs = sorted((math.atan(r[1]), r[4]) for r in rows)        # weighted median over the lines seen
        half, acc = sum(w for _, w in angs) / 2, 0.0
        for a, w in angs:
            acc += w
            if acc >= half:
                break
        yaw = wrap(self.lane_yaw - a)
        P = self.ekf.P[2, 2]
        innov = wrap(yaw - self.ekf.x[2])
        self.cam['heading'] = yaw
        self.cam['innovation_deg'] = math.degrees(innov)
        if innov * innov / (P + self.cam_sigma ** 2) > 16.0:        # > 4 sigma: a bad frame, or the filter is lost
            self.cam['rejected'] += 1
            self.cam_reject_run.append(yaw)
            run = self.cam_reject_run[-8:]
            if len(run) == 8 and max(abs(wrap(y - run[-1])) for y in run) < math.radians(4.0):
                # 8 frames in a row agree with each other and not with the filter: the filter's heading is wrong
                # (e.g. the robot was put down at an angle). Take the camera's heading.
                self.ekf.P[2, 2] = max(P, innov * innov)
                self.ekf.update_yaw(yaw, self.cam_sigma)
                self.cam_reject_run = []
                self.get_logger().warn(f'camera says heading is {math.degrees(innov):+.1f} deg off: filter reset to the camera')
            return
        self.cam_reject_run = []
        self.cam['used'] += 1
        self.ekf.update_yaw(yaw, self.cam_sigma)

    def on_truth(self, m):
        q = m.pose.pose
        self.truth = [q.position.x, q.position.y, yaw_of(q.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z]

    # ---------------- outputs ----------------
    def odom_msg(self, stamp, pose, v, w):
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, self.map_f, self.base_f
        o.pose.pose.position.x, o.pose.pose.position.y = float(pose[0]), float(pose[1])
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = float(v), float(w)
        return o

    def publish(self):
        if self.t_imu is None and self.t_enc is None:
            return
        now = self.get_clock().now().to_msg()
        e, P = self.ekf.x, self.ekf.P
        wz = self.imu['gyro'] - e[4] if self.p['use_imu'] else self.enc_w
        o = self.odom_msg(now, e, e[3], wz)
        c = o.pose.covariance
        c[0], c[1], c[6], c[7], c[35] = (float(v) for v in (P[0, 0], P[0, 1], P[1, 0], P[1, 1], P[2, 2]))
        o.twist.covariance[0] = float(P[3, 3])
        self.pub_odom.publish(o)
        self.pub_enc.publish(self.odom_msg(now, self.enc_pose, self.enc_v, self.enc_w))
        self.publish_tf(now, e)

        st = {'t': self.t_imu or self.t_enc, 'epoch': self.epoch,
              'ekf': [float(v) for v in e], 'enc': list(self.enc_pose), 'truth': self.truth,
              'sigma': [math.sqrt(P[0, 0]), math.sqrt(P[1, 1]), math.sqrt(P[2, 2])],
              'cov': [float(P[0, 0]), float(P[0, 1]), float(P[1, 1])],
              'imu': self.imu, 'wheels': self.wheels, 'enc_v': self.enc_v, 'enc_w': self.enc_w, 'wz': float(wz),
              'params': self.p, 'camera': self.cam}
        if self.truth:
            self.n_err += 1
            err = {}
            for key, pose in (('ekf', e), ('enc', self.enc_pose)):
                d = math.hypot(pose[0] - self.truth[0], pose[1] - self.truth[1])
                h = math.degrees(wrap(pose[2] - self.truth[2]))
                self.sq[key][0] += d * d
                self.sq[key][1] += h * h
                self.worst[key] = max(self.worst[key], d)
                err[key] = {'pos': d, 'yaw_deg': h, 'rms': math.sqrt(self.sq[key][0] / self.n_err),
                            'yaw_rms_deg': math.sqrt(self.sq[key][1] / self.n_err), 'max': self.worst[key]}
            st['error'] = err
        self.pub_status.publish(String(data=json.dumps(st)))

    def publish_tf(self, stamp, e):
        try:
            t = self.tf_buf.lookup_transform(self.odom_f, self.base_f, rclpy.time.Time()).transform
        except Exception:
            return                              # no odom -> base yet
        yaw = wrap(e[2] - yaw_of(t.rotation))
        c, s = math.cos(yaw), math.sin(yaw)
        o = TransformStamped()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, self.map_f, self.odom_f
        o.transform.translation.x = float(e[0] - (c * t.translation.x - s * t.translation.y))
        o.transform.translation.y = float(e[1] - (s * t.translation.x + c * t.translation.y))
        o.transform.rotation.z, o.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf_br.sendTransform(o)


def main():
    rclpy.init()
    node = Localization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
