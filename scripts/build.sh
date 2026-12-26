#!/usr/bin/env bash
set -euo pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
if [[ "${ROS_VERSION:-2}" != 2 || "${CMAKE_PREFIX_PATH:-}" == *"/opt/ros/noetic"* ]]; then
  echo "请使用未加载 ROS 1 Noetic 的终端构建 ROS 2 Humble 工作区。" >&2
  exit 1
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "需要本机已有的 /opt/ros/humble/setup.bash。" >&2
  exit 1
fi
set +u
source /opt/ros/humble/setup.bash
set -u
command -v colcon >/dev/null || { echo "请先安装 python3-colcon-common-extensions。" >&2; exit 1; }

cd "$workspace_dir"
MAKEFLAGS="${MAKEFLAGS:--j2}" colcon build \
  --base-paths uav_system perception \
  --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  "$@"

printf "\n构建完成，当前终端加载：\nsource %q\n" "$workspace_dir/install/setup.bash"
