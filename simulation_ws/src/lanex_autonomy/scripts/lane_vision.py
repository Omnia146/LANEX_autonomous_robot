#!/usr/bin/env python3
"""Black-tape lane detection from one (rectified) camera image. No ROS in here, so it can be tested offline.

Pipeline:
  1. Inverse perspective mapping: the image is warped to a bird's-eye view (BEV) of the floor, using the camera
     intrinsics K and the camera pose above the floor (flat-floor assumption).
  2. Dark pixels (tape) are thresholded in the BEV.
  3. Lines are found with a column histogram + sliding windows and fitted as  y = a + b*x  (floor frame of the robot:
     x forward, y left, metres).

Frames: "ground" = base_footprint (on the floor under the robot, x forward, y left, z up).
"""
import math

import cv2
import numpy as np


class BirdEye:
    def __init__(self, K, R_cam_ground, t_cam_ground, x_min=0.30, x_max=2.0, y_half=0.9, res=0.005):
        """K: 3x3 intrinsics. R, t: transform of a ground point into the camera OPTICAL frame (p_cam = R p + t)."""
        self.res = res
        self.x_min, self.x_max, self.y_half = x_min, x_max, y_half
        self.rows = int(round((x_max - x_min) / res))
        self.cols = int(round(2 * y_half / res))
        # homography ground(z=0) -> image
        self.H_img_ground = K @ np.column_stack((R_cam_ground[:, 0], R_cam_ground[:, 1], t_cam_ground))
        # BEV pixel (col j, row i) -> ground (x, y):  x = x_max - i*res,  y = y_half - j*res
        self.M_ground_bev = np.array([[0.0, -res, x_max],
                                      [-res, 0.0, y_half],
                                      [0.0, 0.0, 1.0]])
        self.H_img_bev = self.H_img_ground @ self.M_ground_bev
        self.H_img_bev /= self.H_img_bev[2, 2]

    def warp(self, img):
        return cv2.warpPerspective(img, self.H_img_bev, (self.cols, self.rows),
                                   flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                                   borderMode=cv2.BORDER_CONSTANT, borderValue=255)

    def valid_mask(self, img_shape):
        """BEV pixels that come from inside the camera image."""
        ones = np.full(img_shape[:2], 255, np.uint8)
        m = cv2.warpPerspective(ones, self.H_img_bev, (self.cols, self.rows),
                                flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP, borderValue=0)
        return cv2.erode(m, np.ones((5, 5), np.uint8))

    def ground_to_bev(self, x, y):
        return (self.y_half - y) / self.res, (self.x_max - x) / self.res   # (col, row)

    def ground_to_img(self, pts_xy):
        pts = np.column_stack((pts_xy, np.ones(len(pts_xy))))
        p = (self.H_img_ground @ pts.T).T
        ok = p[:, 2] > 1e-6
        uv = p[:, :2] / np.where(ok, p[:, 2], 1.0)[:, None]
        return uv, ok


def rotation_from_quaternion(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def camera_pose_from_params(cam_x, cam_y, cam_z, pitch_down_rad):
    """Fallback when there is no TF: camera at (cam_x, cam_y, cam_z) in base_footprint, looking forward, tilted down.
    Returns R, t with p_optical = R p_ground + t."""
    cp, sp = math.cos(pitch_down_rad), math.sin(pitch_down_rad)
    # camera link (x fwd, y left, z up) pitched down about y: R_ground_link
    R_gl = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    # optical (z fwd, x right, y down) expressed in link axes
    R_lo = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    R_go = R_gl @ R_lo                 # optical -> ground
    c = np.array([cam_x, cam_y, cam_z])
    R = R_go.T
    return R, -R @ c


class Line:
    def __init__(self, a, b, n, xs, ys):
        self.a, self.b, self.n = a, b, n     # y = a + b x
        self.x_lo, self.x_hi = float(xs.min()), float(xs.max())
        self.xs, self.ys = xs, ys

    def y_at(self, x):
        return self.a + self.b * x


class TapeDetector:
    def __init__(self, dark_threshold=70, min_line_sep=0.20, window_half=0.05, n_windows=14,
                 min_pixels=60, min_span=0.25):
        self.dark_threshold = dark_threshold
        self.min_line_sep = min_line_sep
        self.window_half = window_half
        self.n_windows = n_windows
        self.min_pixels = min_pixels
        self.min_span = min_span

    def mask(self, bev_bgr, valid):
        gray = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2GRAY)
        m = ((gray < self.dark_threshold) & (valid > 0)).astype(np.uint8) * 255
        return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    def find_lines(self, mask, be: BirdEye):
        rows, cols = mask.shape
        res = be.res
        sep_px = int(self.min_line_sep / res)
        half_px = max(3, int(self.window_half / res))
        # histogram of the nearer 45 % of the view
        hist = (mask[int(rows * 0.55):, :] > 0).sum(axis=0).astype(np.float32)
        hist = cv2.GaussianBlur(hist.reshape(1, -1), (1, 9), 0).ravel()
        peaks = []
        h = hist.copy()
        while True:
            j = int(np.argmax(h))
            if h[j] < 15:
                break
            peaks.append(j)
            h[max(0, j - sep_px):j + sep_px + 1] = 0
        lines = []
        win_h = rows // self.n_windows
        for j0 in peaks:
            cx = j0
            sel_r, sel_c = [], []
            for w in range(self.n_windows):
                r_hi = rows - w * win_h
                r_lo = r_hi - win_h
                # pixels of this window only (slicing the window is ~100x faster than masking all pixels on a Pi)
                c0, c1 = max(0, cx - half_px), min(cols, max(0, cx + half_px))
                wr, wc = np.nonzero(mask[max(0, r_lo):r_hi, c0:c1]) if c1 > c0 else (np.empty(0, int), np.empty(0, int))
                if len(wr) > 8:
                    sel_r.append(wr + max(0, r_lo))
                    sel_c.append(wc + c0)
                    cx = int(sel_c[-1].mean())
                elif len(sel_r) >= 2:   # follow the current trend through gaps (box shadows, occlusion)
                    rr = np.concatenate(sel_r)
                    cc = np.concatenate(sel_c)
                    if np.ptp(rr) > 10:
                        k = np.polyfit(rr, cc, 1)
                        cx = int(np.polyval(k, r_lo - win_h / 2))
            if not sel_r:
                continue
            rr = np.concatenate(sel_r)
            cc = np.concatenate(sel_c)
            if len(rr) < self.min_pixels:
                continue
            gx = be.x_max - rr * res
            gy = be.y_half - cc * res
            if np.ptp(gx) < self.min_span:
                continue
            b, a = np.polyfit(gx, gy, 1)
            # reject wide blobs (box shadow / robot parts): residual spread must look like tape
            resid = gy - (a + b * gx)
            if np.std(resid) > 0.03:
                continue
            lines.append(Line(a, b, len(rr), gx, gy))
        return lines


def lane_centres(lines, x_ref, lane_pitch, tol=0.12):
    """Candidate lane centres (lateral offset at x_ref) from the detected lines.
    Pairs of neighbouring lines one pitch apart give a strong candidate; a single line gives one on each side."""
    ys = sorted(l.y_at(x_ref) for l in lines)
    cands = []
    for i in range(len(ys) - 1):
        if abs((ys[i + 1] - ys[i]) - lane_pitch) < tol:
            cands.append(((ys[i] + ys[i + 1]) / 2, 2))
    for y in ys:
        cands.append((y + lane_pitch / 2, 1))
        cands.append((y - lane_pitch / 2, 1))
    return cands
