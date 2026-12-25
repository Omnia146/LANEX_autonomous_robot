#!/bin/bash
# Started by lanex.service at power-on. Settings: /home/lanex/lanex_task.conf (TASK=task1|task2, SPEED=m/s, SONAR=on|off)
TASK=task1
SPEED=0.10
SONAR=on
[ -f /home/lanex/lanex_task.conf ] && . /home/lanex/lanex_task.conf
source /opt/ros/jazzy/setup.bash
source /home/lanex/lanex_ws/install/setup.bash
exec ros2 launch lanex_robot task.launch.py task:=$TASK speed:=$SPEED sonar:=$([ "$SONAR" = off ] && echo false || echo true)
