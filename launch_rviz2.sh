#!/usr/bin/env bash
set -eo pipefail
workspace_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace_root/install/setup.bash"

__NV_PRIME_RENDER_OFFLOAD=1
__GLX_VENDOR_LIBRARY_NAME=nvidia

ros2 run rviz2 rviz2   -d /home/spaaaaace/Code/HBUT2025_rm_vision/2027_navigation_ws/install/pb2025_nav_bringup/share/pb2025_nav_bringup/rviz/nav2_default_view.rviz   --ros-args   -r __ns:=/red_standard_robot1   -r /tf:=tf   -r /tf_static:=tf_static   -p use_sim_time:=true