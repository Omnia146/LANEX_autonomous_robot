#!/bin/bash
# Runs a task without windows and scores it from Gazebo's true pose. Needs the built workspace.
#   bash run_task.sh task1|task2 [launch arguments]      e.g.  bash run_task.sh task1 tilt_deg:=30 offset_y:=-0.05
# Prints clearances to the tape and boxes and the EKF heading error; writes results/<task>.csv and .log.
here="$(cd "$(dirname "$0")" && pwd)"
task="${1:?task1 or task2}"; shift
source /opt/ros/jazzy/setup.bash 2>/dev/null
source "$here/../install/setup.bash" || exit 1
export ROS_DOMAIN_ID=57 GZ_PARTITION=lanex_test PYTHONNOUSERSITE=1 QT_QPA_PLATFORM=offscreen   # apart from a running simulation
mkdir -p "$here/results"
setsid ros2 launch lanex_autonomy "$task.launch.py" headless:=true gui:=true "$@" > "$here/results/$task.log" 2>&1 &
sim=$!
trap 'kill -INT -- -$sim 2>/dev/null; sleep 4; kill -9 -- -$sim 2>/dev/null' EXIT
sleep 6
timeout "${LIMIT:-240}" python3 "$here/referee.py" "$task" "$here/results/$task.csv" || echo "No result within the time limit, see results/$task.log"
