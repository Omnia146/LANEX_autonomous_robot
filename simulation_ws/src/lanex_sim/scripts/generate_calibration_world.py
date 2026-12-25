#!/usr/bin/env python3
"""Camera calibration world: empty floor + a printed checkerboard on a thin board that camera_calibration.py moves.

  python3 generate_calibration_world.py [out_dir]   -> worlds/calibration_track.sdf

Board: SQUARES_X x SQUARES_Y squares of SQUARE m (inner corners (SQUARES_X-1) x (SQUARES_Y-1)), white border.
The board lies in its model's y-z plane, the printed side faces -x (towards a robot looking along +x).
Model origin = centre of the printed checker area. The model has no gravity and no collision: set_pose moves it freely.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from generate_track_worlds import world  # noqa: E402

SQUARES_X, SQUARES_Y, SQUARE = 9, 7, 0.04          # 8 x 6 inner corners, 40 mm squares (A3 print)
BORDER = 0.03


def board():
    w, h = SQUARES_X * SQUARE + 2 * BORDER, SQUARES_Y * SQUARE + 2 * BORDER
    vis = [f"""        <visual name="plate">
          <cast_shadows>false</cast_shadows>
          <pose>0.003 0 0 0 0 0</pose>
          <geometry><box><size>0.004 {w:.4f} {h:.4f}</size></box></geometry>
          <material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse><emissive>0.35 0.35 0.35 1</emissive></material>
        </visual>
"""]
    for i in range(SQUARES_X):
        for j in range(SQUARES_Y):
            if (i + j) % 2:
                continue
            y = (i - (SQUARES_X - 1) / 2) * SQUARE
            z = ((SQUARES_Y - 1) / 2 - j) * SQUARE
            vis.append(f"""        <visual name="sq_{i}_{j}">
          <cast_shadows>false</cast_shadows>
          <pose>0.0005 {y:.4f} {z:.4f} 0 0 0</pose>
          <geometry><box><size>0.001 {SQUARE:.4f} {SQUARE:.4f}</size></box></geometry>
          <material><ambient>0.02 0.02 0.02 1</ambient><diffuse>0.02 0.02 0.02 1</diffuse><specular>0 0 0 1</specular></material>
        </visual>
""")
    return f"""
    <model name="checkerboard">
      <pose>1.0 0 0.25 0 0 0</pose>
      <link name="link">
        <gravity>false</gravity>
        <inertial><mass>0.1</mass><inertia><ixx>1e-3</ixx><iyy>1e-3</iyy><izz>1e-3</izz></inertia></inertial>
{''.join(vis)}      </link>
    </model>
"""


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), "..", "worlds")
    with open(os.path.join(out, "calibration_track.sdf"), "w") as f:
        f.write(world("calibration_track", [board()]).replace(
            "generate_track_worlds.py", "generate_calibration_world.py"))
    print("wrote", os.path.join(out, "calibration_track.sdf"))


if __name__ == "__main__":
    main()
