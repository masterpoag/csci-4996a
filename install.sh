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
sudo apt-get install -y software-properties-common curl lsb-release gnupg git python3-colcon-common-extensions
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

echo "=== 5. Updating System & Installing Gazebo Harmonic + ROS 2 Humble Packages ==="
sudo apt-get update
sudo apt-get upgrade -y
sudo apt-get install -y \
  gz-harmonic \
  ros-humble-desktop \
  ros-humble-ros-gz \
  ros-humble-slam-toolbox \
  ros-humble-nav2-bringup \
  ros-humble-rviz2 \
  ros-humble-robot-state-publisher \
  ros-humble-tf2-ros \
  ros-humble-tf2-tools \
  ros-humble-topic-tools \
  ros-humble-mavros \
  ros-humble-mavros-extras \
  ros-humble-cv-bridge \
  python3-opencv \
  python3-numpy \
  python3-yaml \
  python3-matplotlib \
  python3-pip

echo "=== 6. Installing Python MAVLink & MAVProxy ==="
pip3 install --user pymavlink==2.4.50 MAVProxy

# Make mavproxy.py findable without duplicating lines on re-runs
if ! grep -qxF 'export PATH=$PATH:$HOME/.local/bin' ~/.bashrc; then
  echo 'export PATH=$PATH:$HOME/.local/bin' >> ~/.bashrc
fi
export PATH="$PATH:$HOME/.local/bin"

echo "=== 7. Cloning & Setting Up ArduPilot SITL ==="
mkdir -p ~/ardu_ws/src
cd ~/ardu_ws/src

git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git checkout 3e2234d2b3
git submodule update --init --recursive
Tools/environment_install/install-prereqs-ubuntu.sh -y
cd ~/ardu_ws/src

echo "=== 8. Cloning ROS 2 / Gazebo ArduPilot Integration Packages ==="
git clone https://github.com/ArduPilot/ardupilot_gz.git
git clone https://github.com/ArduPilot/ardupilot_gazebo.git
git clone https://github.com/ArduPilot/SITL_Models.git ardupilot_sitl_models

(cd ardupilot_gz && git checkout 8df4dc1)
(cd ardupilot_gazebo && git checkout cc0290d)
(cd ardupilot_sitl_models && git checkout d5d6017)

echo "=== 9. Cloning Project Repo & Applying Simulation Config ==="
mkdir -p ~/Documents
cd ~/Documents
git clone https://github.com/masterpoag/csci-4996a.git raytheon-avc-project

cd ~/Documents/raytheon-avc-project/sim_setup_manual
chmod +x apply_config.sh

# Source ROS 2 Humble so colcon is available inside apply_config.sh
set +u
source /opt/ros/humble/setup.bash
set -u

./apply_config.sh --dry-run
ARDU_WS="$HOME/ardu_ws" ./apply_config.sh

echo "=== Setup Complete! ==="
echo "Open a new terminal or run 'source ~/.bashrc' before launching the simulation."