#!/bin/bash
# Raspberry Pi 4/5, Ubuntu 24.04 server (64-bit), user lanex. Run once: bash install_ros.sh
set -e
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install -y ros-jazzy-ros-base ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-tf2-ros \
  python3-colcon-common-extensions python3-opencv python3-numpy python3-serial build-essential cmake v4l-utils
sudo usermod -aG dialout,video $USER
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
