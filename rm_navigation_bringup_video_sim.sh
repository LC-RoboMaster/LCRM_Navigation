#!/usr/bin/env bash
# RMUL 视频考核专用启动脚本（仿真）。
# 使用 simulation/nav2_params_video.yaml：执行阶段无视障碍、一次规划不中途重规划、无恢复行为。
# 使用空通道文件：只按静态地图规划，不加载通道标注，也不模拟机构反馈。
# 其他 launch 参数仍可通过命令行追加覆写。
set -eo pipefail
workspace_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace_root/install/setup.bash"

params_file="$(ros2 pkg prefix pb2025_nav_bringup)/share/pb2025_nav_bringup/config/simulation/nav2_params_video.yaml"
passage_file="$(ros2 pkg prefix pb2025_nav_bringup)/share/pb2025_nav_bringup/config/video/no_passages.json"

exec ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=scans \
  slam:=False \
  passage_file:="$passage_file" \
  simulate_deformation:=false \
  use_rviz:=false \
  params_file:="$params_file" \
  "$@"
