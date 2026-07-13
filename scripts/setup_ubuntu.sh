#!/usr/bin/env bash
set -euo pipefail
if [[ "$(. /etc/os-release && echo "$VERSION_ID")" != "24.04" ]]; then
  echo "Warning: this setup is tested on Ubuntu 24.04."
fi
sudo apt-get update
sudo apt-get install -y curl git python3-pip python3-venv software-properties-common
sudo add-apt-repository universe -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
sudo apt-get update
sudo apt-get install -y ros-jazzy-desktop ros-dev-tools ros-jazzy-ros-gz ros-jazzy-ros2-control ros-jazzy-ros2-controllers libeigen3-dev
python3 -m pip install --break-system-packages -r requirements-dev.txt
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths ros2_ws/src --ignore-src -r -y
echo "source /opt/ros/jazzy/setup.bash" >> "$HOME/.bashrc"
