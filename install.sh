#!/usr/bin/env bash
set -euo pipefail

# Prevent interactive prompts during package installation/upgrades
export DEBIAN_FRONTEND=noninteractive

echo "=== 1. Configuring Locales ==="
sudo apt-get update
sudo apt-get install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

echo "=== 2. Enabling Universe Repository & Base Tools ==="
sudo apt-get install -y software-properties-common curl lsb-release gnupg
sudo add-apt-repository -y universe

echo "=== 3. Adding ROS 2 APT Source ==="
ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
UBUNTU_CODENAME=$(. /etc/os-release && echo "${UBUNTU_CODENAME:-${VERSION_CODENAME}}")

curl -fsSL -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${UBUNTU_CODENAME}_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
rm -f /tmp/ros2-apt-source.deb

echo "=== 4. Adding Gazebo (OSRF) APT Source ==="
sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null

echo "=== 5. Updating System & Installing Gazebo Harmonic ==="
sudo apt-get update
sudo apt-get upgrade -y
sudo apt-get install -y gz-harmonic

echo "=== Setup Complete! ==="