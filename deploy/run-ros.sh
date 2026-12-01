#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source "$HOME/sky-ros2/install/setup.bash"
exec ros2 launch target_bearing target.launch.py camera:=true config:="$HOME/sky-ros2/src/target_bearing/config/target.yaml"
