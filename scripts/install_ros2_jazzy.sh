#!/usr/bin/env bash
# ARES task A: install ROS 2 Jazzy (desktop), dev tools (colcon), and ros_gz (Gazebo Harmonic).
# Steps follow the official ROS 2 Jazzy "Ubuntu (deb packages)" page and the ros_gz README (jazzy branch).
# Needs sudo (apt installs only). Run it yourself in an Ubuntu terminal:  bash ~/ares/scripts/install_ros2_jazzy.sh
set -euo pipefail

echo "== 1/6 locale (ROS wants a UTF-8 locale)"
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

echo "== 2/6 enable the Ubuntu 'universe' repository"
sudo apt install -y software-properties-common
sudo add-apt-repository -y universe

echo "== 3/6 add the ROS 2 apt repository via the ros2-apt-source package"
sudo apt update && sudo apt install -y curl
ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
echo "ros-apt-source version: ${ROS_APT_SOURCE_VERSION}"
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

echo "== 4/6 refresh package lists and upgrade (docs recommend this before installing ROS)"
sudo apt update
sudo apt upgrade -y

echo "== 5/6 install dev tools (includes colcon) and ROS 2 Jazzy desktop"
sudo apt install -y ros-dev-tools
sudo apt install -y ros-jazzy-desktop

echo "== 6/6 install the ROS <-> Gazebo bridge packages (Jazzy pairs with Gazebo Harmonic)"
sudo apt install -y ros-jazzy-ros-gz

echo
echo "DONE. Open a NEW terminal (or run: source /opt/ros/jazzy/setup.bash) and tell Claude."
