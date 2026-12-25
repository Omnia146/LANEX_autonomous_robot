"""Adaptive lane keeping. No ROS in here, so it can be tested offline.

The camera is accurate but slow (20-30 pictures/s, each one ~0.15 s old). The wheels + gyro are fast (50/s). So the lane
centre line is kept in the odometry frame: every picture corrects it, and between pictures the robot's own motion tells
where it is in the lane. The steering runs at the fast rate, on the position the robot will have when the motors react.

Gains depend on the place in the lane: gentle in the middle (no swinging), up to 3x stronger close to a line, and the
robot slows down there. The gyro loop that makes the robot really turn as asked is in lanex_base_bridge.py (YawRate).
"""
import collections
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def ramp(x, lo, hi):
    u = min(1.0, max(0.0, (x - lo) / (hi - lo)))
    return u * u * (3 - 2 * u)


class LaneKeeper:
    def __init__(self, cam_delay=0.15, motor_delay=0.12, margin=0.07, soft=0.45, hard=0.25):
        self.cam_delay, self.motor_delay = cam_delay, motor_delay      # s
        self.margin = margin            # m from the lane centre where the robot's side comes close to the line
        self.soft, self.hard = soft, hard   # m, distance in which an offset is steered away: in the middle / near a line
        self.poses = collections.deque(maxlen=60)
        self.vel = (0.0, 0.0)
        self.reset()

    def reset(self):
        self.lane = None                # (x, y, angle) of the lane centre line in the odom frame
        self.bias = 0.0                 # learned curvature, 1/m
        self.e = self.psi = self.edge = 0.0

    # ---------------- inputs ----------------
    def odom(self, t, x, y, yaw, v, w):
        self.poses.append((t, x, y, yaw))
        self.vel = (v, w)

    def pose_at(self, t):
        for a, b in zip(reversed(self.poses), list(reversed(self.poses))[1:]):
            if b[0] <= t:
                u = min(1.0, (t - b[0]) / max(1e-6, a[0] - b[0]))
                return (b[1] + u * (a[1] - b[1]), b[2] + u * (a[2] - b[2]), b[3] + u * wrap(a[3] - b[3]))
        return self.poses[0][1:]

    def relative(self, pose):
        """(offset of the robot to the left of the lane centre, heading of the robot relative to the lane)"""
        x, y, a = self.lane
        return -(pose[0] - x) * math.sin(a) + (pose[1] - y) * math.cos(a), wrap(pose[2] - a)

    def see(self, t, ahead, offset, angle, trust):
        """A picture taken cam_delay before t: lane centre `offset` m left at `ahead` m, direction `angle`; trust 0..1"""
        if not self.poses:
            return
        x, y, yaw = self.pose_at(t - self.cam_delay)
        lx = x + ahead * math.cos(yaw) - offset * math.sin(yaw)
        ly = y + ahead * math.sin(yaw) + offset * math.cos(yaw)
        la = yaw + angle
        if self.lane is not None:                          # blend with where the lane was expected
            ox, oy, oa = self.lane
            side = -(lx - ox) * math.sin(oa) + (ly - oy) * math.cos(oa)
            la = oa + trust * wrap(la - oa)
            lx, ly = lx + (1 - trust) * side * math.sin(oa), ly - (1 - trust) * side * math.cos(oa)
        self.lane = (lx, ly, la)

    def expected(self, t, ahead):
        """Where the lane centre should be at `ahead` m in a picture that arrives at t (None = no lane yet)"""
        if self.lane is None or not self.poses:
            return None
        e, psi = self.relative(self.pose_at(t - self.cam_delay))
        return (-e - ahead * math.sin(psi)) / max(0.5, math.cos(psi))

    def shift(self, dy):
        """Lane change: from now on the lane centre is dy m to the left of the old one."""
        x, y, a = self.lane
        self.lane = (x - dy * math.sin(a), y + dy * math.cos(a), a)

    # ---------------- steering ----------------
    def steer(self, v_set, strength, ki, dt, change_angle=None, near=0.0):
        """(v, w) for the wheels. change_angle (rad): crossing to another lane, at most this steep and without slowing down.
        near 0..1: how close the obstacle was; 1 = turn as hard as it can"""
        if self.lane is None or not self.poses:
            return v_set * 0.5, 0.0
        x, y, yaw = self.poses[-1][1:]
        v, w = self.vel
        self.e, self.psi = self.relative((x, y, yaw))
        tm = self.motor_delay
        psi = self.psi + w * tm
        e = self.e + v * tm * math.sin((self.psi + psi) / 2)
        self.edge = ramp(abs(e), 0.2 * self.margin, 1.1 * self.margin)       # 0 = middle, 1 = close to a line
        k = (1.5 / max(0.3, strength)) ** 0.7
        L = self.soft * k * (1 - self.edge) + self.hard * min(1.0, k) * self.edge
        v_out = v_set * (1 - 0.45 * max(ramp(abs(e), 0.5 * self.margin, 1.5 * self.margin), ramp(abs(psi), 0.15, 0.45)))
        if change_angle:
            v_out = v_set
        L = L * (1 - near) + 0.15 * near
        L = max(0.15, L, v_out / 2.0)                      # the reaction time limits how hard it may steer at speed
        steep = change_angle or 0.45
        want = -max(-steep, min(steep, e / (1.8 * L)))        # heading that leads back to the centre, at most ~26 deg
        if abs(e) < 2 * self.margin and abs(psi) < 0.25 and v > 0.03:   # uneven wheels: learned per metre driven
            self.bias = max(-1.0, min(1.0, self.bias - 4.0 * ki * e * v * dt))
        return v_out, v_out * (1.8 / L * (want - math.sin(psi)) + self.bias)


class PathHome:
    """Remembers the path of a run (wheel odometry) and drives it back in reverse, to where the run started.

    The odometry drifts, so every point also keeps where the robot stood between the lane lines. On the way back the camera
    still looks at the same lines, and the difference corrects the odometry. There is no sensor at the back."""
    STEP = 0.03             # m between two points
    FAR = 0.45              # m beside the path: stop

    def __init__(self, pitch=0.448, motor_delay=0.12):
        self.pitch, self.motor_delay = pitch, motor_delay
        self.clear()

    def clear(self):
        self.pts = []                                   # x, y, yaw, metres from the start, (offset, heading) in the lane or None
        self.i, self.lat, self.pull = 0, 0.0, 0.0       # pull: learned turn rate that keeps a car that pulls to one side straight
        self.fix = (0.0, 0.0, 0.0)                      # odometry frame -> path frame: turn, then x, y

    def add(self, pose, lane):
        pose = self.corrected(pose)
        if self.pts:
            x, y, a, s, _ = self.pts[-1]
            dx, dy = pose[0] - x, pose[1] - y
            d = math.hypot(dx, dy)
            if d > 0.5 or dx * math.cos(a) + dy * math.sin(a) < self.STEP:
                return
            s += d
        else:
            s = 0.0
        self.pts.append((*pose, s, lane))

    def end(self):
        """The way back stopped here: the rest of the path is used up."""
        del self.pts[self.i + 1:]

    def left(self):
        """metres to the start, along the path"""
        return self.pts[self.i][3] if self.pts else 0.0

    def corrected(self, pose):
        a, tx, ty = self.fix
        c, s = math.cos(a), math.sin(a)
        return c * pose[0] - s * pose[1] + tx, s * pose[0] + c * pose[1] + ty, wrap(pose[2] + a)

    def begin(self, pose):
        """Finds the place on the path. Returns False when the robot does not stand on it."""
        pose, best = self.corrected(pose), None
        for i, p in enumerate(self.pts):
            if abs(wrap(pose[2] - p[2])) < 0.6:
                d = math.hypot(pose[0] - p[0], pose[1] - p[1])
                if best is None or d <= best[0]:
                    best = (d, i)
        if best is None or best[0] > self.FAR:
            return False
        self.i, self.pull = best[1], 0.0
        return True

    def at(self, q, i):
        """(offset to the left of the path, heading against it, distance behind(-)/ahead(+) of point i) of a corrected pose"""
        x, y, a = self.pts[i][:3]
        dx, dy = q[0] - x, q[1] - y
        return -dx * math.sin(a) + dy * math.cos(a), wrap(q[2] - a), dx * math.cos(a) + dy * math.sin(a)

    def see(self, pose, offset, heading, trust):
        """The lane seen by the camera from `pose`: the robot is `offset` m left of a lane centre, turned by `heading`."""
        q = self.corrected(pose)
        i = min(range(max(0, self.i - 5), min(len(self.pts), self.i + 25)), key=lambda k: abs(self.at(q, k)[2]))
        lane = self.pts[i][4]
        if lane is None or abs(lane[1]) > 0.8 or abs(heading) > 0.8:
            return
        lat, psi, _ = self.at(q, i)
        lane_dir = self.pts[i][2] - lane[1]
        de = offset - (lane[0] + lat * math.cos(lane[1]))
        de -= self.pitch * round(de / self.pitch)       # all lanes look the same
        da = wrap(heading - (lane[1] + psi))
        if abs(de) > 0.12 or abs(da) > 0.2:             # could be the next lane or a wrong line
            return
        de, da = max(-0.006, min(0.006, trust * de)), max(-0.006, min(0.006, trust * da))        # one wrong picture does little
        nx, ny = q[0] - de * math.sin(lane_dir), q[1] + de * math.cos(lane_dir)
        a = self.fix[0] + da
        self.fix = (a, nx - math.cos(a) * pose[0] + math.sin(a) * pose[1], ny - math.sin(a) * pose[0] - math.cos(a) * pose[1])

    def steer(self, pose, w_now, v_set, dt=0.02):
        """(v, w) in reverse, or None when the start is reached"""
        q = self.corrected(pose)
        while self.i > 0 and self.at(q, self.i)[2] < 0.0:
            self.i -= 1
        lat, psi, along = self.at(q, self.i)
        self.lat = lat
        left = self.pts[self.i][3] + (along if self.i == 0 else 0.0)
        if left < 0.02:
            return None
        v = min(v_set, max(0.08, 1.1 * left))
        v *= 1 - 0.5 * max(ramp(abs(lat), 0.04, 0.12), ramp(abs(psi), 0.15, 0.4))
        a, b = self.pts[max(0, self.i - 4)], self.pts[min(len(self.pts) - 1, self.i + 2)]       # the bend just behind
        bend = wrap(b[2] - a[2]) / max(self.STEP, b[3] - a[3])
        bend = max(-3.0, min(3.0, bend))
        v = min(v, max(0.18, v_set * (1 - 0.6 * min(1.0, abs(bend)))))      # slower through a lane change
        psi += (w_now + v * bend) * self.motor_delay                    # where it will be when the motors react
        lat -= v * self.motor_delay * math.sin(psi)
        L = 0.30
        want = max(-0.45, min(0.45, lat / (1.8 * L)))                   # backwards: turned left = moving to the right
        miss = want - math.sin(psi)
        if abs(miss) < 0.35:
            self.pull = max(-0.6, min(0.6, self.pull + 1.0 * miss * dt))
        return -v, v * 1.8 / L * miss - v * bend + self.pull
