#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
cd "$ROOT/ros2_ws"
if [[ ! -f install/setup.bash ]]; then colcon build --symlink-install; fi
source install/setup.bash
ros2 launch ferroclimb_bringup demo.launch.py "$@"
