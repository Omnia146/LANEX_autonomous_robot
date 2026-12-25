#!/usr/bin/env python3
"""Extended Kalman filter for a differential-drive robot: wheel encoders + IMU. No ROS in here, so it can be tested alone.

State  x = [x, y, yaw, v, bg]      position (m), heading (rad), forward speed (m/s), gyro bias (rad/s)
Predict  gyro z (minus the estimated bias) turns the heading, the accelerometer changes the speed
Update   encoders: forward speed, and the wheels' yaw rate against the gyro (shows the gyro bias)
         IMU heading (fused orientation, like the BNO085 gives)
"""
import math

import numpy as np


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class DiffDriveEKF:
    def __init__(self, x=0.0, y=0.0, yaw=0.0, q_pos=1e-3, q_yaw=2e-3, q_vel=0.5, q_bias=1e-5):
        self.x = np.array([x, y, yaw, 0.0, 0.0])
        self.P = np.diag([1e-4, 1e-4, math.radians(1.0) ** 2, 1e-4, math.radians(0.5) ** 2])
        self.q = np.array([q_pos, q_pos, q_yaw, q_vel, q_bias]) ** 2    # densities (per sqrt(s))

    def predict(self, dt, yaw_rate, accel, sigma_rate, rate_is_gyro=True):
        """yaw_rate: gyro z (rate_is_gyro) or the encoders' yaw rate; sigma_rate: its 1-sigma noise per sample."""
        x, y, th, v, bg = self.x
        wz = yaw_rate - (bg if rate_is_gyro else 0.0)
        thm = th + 0.5 * wz * dt
        c, s = math.cos(thm), math.sin(thm)
        self.x = np.array([x + v * c * dt, y + v * s * dt, wrap(th + wz * dt), v + accel * dt, bg])
        F = np.eye(5)
        F[0, 2], F[0, 3] = -v * s * dt, c * dt
        F[1, 2], F[1, 3] = v * c * dt, s * dt
        if rate_is_gyro:
            F[2, 4] = -dt
        Q = self.q * dt
        Q[2] += (sigma_rate * dt) ** 2
        self.P = F @ self.P @ F.T + np.diag(Q)

    def _update(self, H, innovation, r):
        S = float(H @ self.P @ H) + r
        K = self.P @ H / S
        self.x = self.x + K * innovation
        self.x[2] = wrap(self.x[2])
        A = np.eye(5) - np.outer(K, H)
        self.P = A @ self.P @ A.T + np.outer(K, K) * r

    def update_speed(self, v, sigma):
        self._update(np.array([0.0, 0, 0, 1, 0]), v - self.x[3], sigma ** 2)

    def update_bias(self, gyro_minus_wheels, sigma):
        self._update(np.array([0.0, 0, 0, 0, 1]), gyro_minus_wheels - self.x[4], sigma ** 2)

    def update_yaw(self, yaw, sigma):
        self._update(np.array([0.0, 0, 1, 0, 0]), wrap(yaw - self.x[2]), sigma ** 2)
