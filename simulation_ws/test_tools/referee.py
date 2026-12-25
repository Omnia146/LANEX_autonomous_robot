#!/usr/bin/env python3
"""Referee (not part of the robot): Gazebo true pose -> tape and box clearance.  referee.py task1|task2 out.csv"""
import json, math, sys, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String
TASK, OUT = sys.argv[1], sys.argv[2]
FP = [(-0.0256, 0.1251), (-0.0256, -0.1251), (0.2247, 0.1251), (0.2247, -0.1251), (0.0445, 0.125), (0.0445, -0.125), (-0.0445, 0.125), (-0.0445, -0.125)]
TAPES = [-0.224, 0.224] if TASK == 'task1' else [-0.448, 0.0, 0.448]
BOXES = [] if TASK == 'task1' else [(3.9, 4.1, -0.324, -0.124), (7.9, 8.1, 0.124, 0.324)]
rclpy.init(); n = Node('referee'); st = {}; f = open(OUT, 'w')
f.write('t,x,y,yaw,miny,maxy,state,odom_x,odom_y,odom_yaw,k_int\n')
R = {'outer': 9, 'lane': 9, 'box': 9, 'lat_follow': 0, 'x': 0, 'n': 0}
n.create_subscription(String, '/lane_follower/state', lambda m: st.update(json.loads(m.data)), 10)
L = {'n': 0, 'sq': 0.0, 'max': 0.0, 'last': None, 'enc_last': None, 'cam': None, 'max_after1m': 0.0}
def on_loc(m):
    d = json.loads(m.data); e = d.get('error')
    if not e or st.get('state') not in ('FOLLOW', 'CHANGE', 'DONE'): return
    y = e['ekf']['yaw_deg']; L['n'] += 1; L['sq'] += y * y; L['max'] = max(L['max'], abs(y)); L['last'] = y
    if R['x'] > 1.0: L['max_after1m'] = max(L['max_after1m'], abs(y))
    L['enc_last'] = e['enc']['yaw_deg']; L['cam'] = d.get('camera')
n.create_subscription(String, '/localization/status', on_loc, 10)
def cb(m):
    p = m.pose.pose.position; q = m.pose.pose.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); c, s = math.cos(yaw), math.sin(yaw)
    pts = [(p.x + fx*c - fy*s, p.y + fx*s + fy*c) for fx, fy in FP]; ys = [b for _, b in pts]
    state = st.get('state', '?')
    if 'start' not in R:
        R['start'] = (p.x, p.y, yaw); R['start_clear'] = min(min(ys) - (TAPES[0] + 0.024), (TAPES[-1] - 0.024) - max(ys))
    moved = math.hypot(p.x - R['start'][0], p.y - R['start'][1]) > 0.005 or abs(yaw - R['start'][2]) > 0.01
    if p.x > 0.0 and moved:
        R['outer'] = min(R['outer'], min(ys) - (TAPES[0] + 0.024), (TAPES[-1] - 0.024) - max(ys))
        if state in ('FOLLOW', 'DONE'):
            for a, b in zip(TAPES[:-1], TAPES[1:]):
                if a < p.y < b:
                    R['lane'] = min(R['lane'], min(ys) - (a + 0.024), (b - 0.024) - max(ys))
                    if p.x > 0.5: R['lat_follow'] = max(R['lat_follow'], abs(p.y - (a + b) / 2))
        for bx0, bx1, by0, by1 in BOXES:
            for px, py in pts:
                R['box'] = min(R['box'], math.hypot(max(bx0 - px, 0, px - bx1), max(by0 - py, 0, py - by1)))
    R['x'] = p.x
    o = st.get('odom', [0, 0, 0])
    f.write(f"{m.header.stamp.sec+m.header.stamp.nanosec*1e-9:.3f},{p.x:.4f},{p.y:.4f},{yaw:.5f},{min(ys):.4f},{max(ys):.4f},{state},{o[0]},{o[1]},{o[2]},{st.get('k_int')}\n")
n.create_subscription(Odometry, '/ground_truth/odom', cb, 50)
k = 0
while k < 20:
    rclpy.spin_once(n, timeout_sec=0.5)
    if st.get('state') == 'DONE': k += 1
f.close()
o = st.get('odom', [0, 0, 0])
print(json.dumps({'start_clear_cm': round(R.get('start_clear', 0) * 100, 1), 'final_x': round(R['x'], 3), 'state': st.get('state'), 'changes': st.get('changes'),
  'min_outer_clear_cm': round(R['outer']*100, 1), 'min_lane_clear_follow_cm': round(R['lane']*100, 1),
  'max_lat_follow_cm': round(R['lat_follow']*100, 2), 'min_box_clear_cm': None if not BOXES else round(R['box']*100, 1),
  'k_int': st.get('k_int'), 'odom': o,
  'ekf_yaw_err_deg': None if not L['n'] else {'rms': round((L['sq'] / L['n']) ** 0.5, 2), 'max': round(L['max'], 2),
      'max_after_1m': round(L['max_after1m'], 2), 'final': round(L['last'], 2), 'encoders_final': round(L['enc_last'], 1),
      'camera_used': (L['cam'] or {}).get('used'), 'camera_rejected': (L['cam'] or {}).get('rejected')}}))
