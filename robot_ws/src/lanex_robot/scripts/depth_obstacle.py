#!/usr/bin/env python3
"""Nearest obstacle in the robot's path, from one depth picture of the ZED (no ROS in here).

1. The floor is fitted as a plane in every picture, so the camera may move: its height and tilt are measured on the way.
2. What stands higher than z_min above that plane, inside the width of the robot, is an obstacle.
3. A plain or shiny box can have no depth at all. When most of the path right in front of the robot has none, that counts
   as an obstacle too. (Farther away it cannot be told apart from lamps mirrored in a polished floor.)"""
import json
import math
import os

import numpy as np

CAMERA_FILE = os.path.expanduser('~/lanex_camera.json')       # height and tilt from the page: only the first guess


class DepthObstacle:
    def __init__(self, K, size, d_min, d_max, blind_left, cam_y=0.0315, half_width=0.16, z_min=0.035, z_max=0.35, step=3):
        self.f, self.cx, self.cy = K[0, 0], K[0, 2], K[1, 2]
        self.d_min, self.d_max = d_min, d_max
        self.cam_y, self.half, self.z_min, self.z_max = cam_y, half_width, z_min, z_max
        self.step = step
        v, u = np.mgrid[0:size[1]:step, 0:size[0]:step].astype(np.float32)
        self.ray = np.stack([(u - self.cx) / self.f, (v - self.cy) / self.f, np.ones_like(u)], -1)
        self.usable = u >= blind_left                 # the matcher finds nothing in the first columns
        self.plane = None                             # (n, h): n points down to the floor, n . p = h on the floor
        self.rng = np.random.default_rng(1)

    def guess(self):
        try:
            with open(CAMERA_FILE) as f:
                c = json.load(f)
            h, t = float(c['height']), math.radians(float(c['tilt']))
        except (OSError, ValueError, KeyError, TypeError):
            h, t = 0.22, math.radians(30)
        return np.array([0.0, math.cos(t), math.sin(t)]), h

    @staticmethod
    def sane(n, h):
        """A floor: below the camera, not a wall or the front of a box."""
        return 0.08 < h < 0.6 and abs(n[0]) < 0.17 and -0.1 < n[2] < 0.87 and n[1] > 0

    def refine(self, P, n, h, tol):
        for t in tol:
            m = np.abs(P @ n - h) < t
            if m.sum() < 60:
                return None
            w = 1.0 / P[m, 2] ** 2                    # far points are less exact
            x = np.linalg.lstsq(P[m] * w[:, None], w, rcond=None)[0]
            h = 1.0 / np.linalg.norm(x)
            n = x * h
            if not self.sane(n, h):
                return None
        return n, h, float((np.abs(P @ n - h) < 0.02).mean())

    def fit_floor(self, P):
        n, h = self.plane or self.guess()
        r = self.refine(P, n, h, (0.05, 0.03, 0.02))
        if r is None or r[2] < 0.45:                  # the camera moved, or something big is in view: search again
            Q = P[self.rng.integers(0, len(P), 700)]
            best, found = 0.35, None
            for a, b, c in Q[self.rng.integers(0, len(Q), (90, 3))]:
                k = np.cross(b - a, c - a)
                l = np.linalg.norm(k)
                if l < 1e-5:
                    continue
                k = k / l * (1 if k[1] > 0 else -1)
                d = float(k @ a)
                if self.sane(k, d):
                    s = float((np.abs(Q @ k - d) < 0.02).mean())
                    if s > best:
                        best, found = s, (k, d)
            r2 = self.refine(P, *found, (0.03, 0.02)) if found else None
            if r2 is not None and (r is None or r2[2] > r[2] + 0.1):
                r = r2
        if r is not None and r[2] > 0.25:
            self.plane = (r[0], r[1])
        return self.plane or (n, h)

    def centre(self, x, lane):
        """Middle of the path, x m ahead: straight ahead when close, along the lane when far. lane = (offset, slope) or None"""
        return 0.0 if lane is None else (lane[0] + lane[1] * x) * np.clip((x - 0.4) / 0.6, 0.0, 1.0)

    def find(self, depth, lane=None):
        """-> (distance from the lens along the floor in m, or inf; how far the floor can be seen in m)"""
        d = depth[::self.step, ::self.step]
        ok = np.isfinite(d) & self.usable
        if ok.sum() < 80:
            return (0.0, 0.0)                         # no depth at all: the lens is covered or something touches it
        P = self.ray[ok] * d[ok][:, None]
        n, h = self.fit_floor(P)
        fwd = np.array([0.0, 0.0, 1.0]) - n * n[2]
        fwd /= np.linalg.norm(fwd)
        left = np.cross(fwd, n)
        left *= -np.sign(left[0])                     # the picture's x axis points right
        x, y, z = P @ fwd, P @ left + self.cam_y, h - P @ n
        path = np.abs(y - self.centre(x, lane)) < self.half

        # things that stand on the floor
        near = np.inf
        xs = np.sort(x[path & (z > np.maximum(self.z_min, 0.03 * x)) & (z < self.z_max)])
        if len(xs) >= 8:                              # 8 points close together: not single wrong pixels (far = less exact)
            i = np.flatnonzero(xs[7:] - xs[:-7] < np.maximum(0.05, 0.08 * xs[:-7] ** 2))
            if len(i):
                near = float(xs[i[0]])

        # the part of the path that should be floor in view, and the first 35 cm of it
        down = self.ray @ n
        t = np.where(down > 1e-3, h / np.maximum(down, 1e-3), np.inf)
        gx, gy = (self.ray @ fwd) * np.minimum(t, 50), (self.ray @ left) * np.minimum(t, 50) + self.cam_y
        want = self.usable & (t > self.d_min * 1.15) & (t < self.d_max * 0.8) & (np.abs(gy) < self.half)
        if want.sum() < 30:
            return near, 0.0
        begin = float(gx[want].min())
        close = want & (gx < begin + 0.35)
        if (ok & close).sum() < 0.3 * close.sum():
            near = min(near, begin)                   # hardly any depth right in front of the robot
        return near, float(gx[want].max())
