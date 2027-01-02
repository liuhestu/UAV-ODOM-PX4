#!/usr/bin/env bash
set -euo pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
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
# Clear stale setuptools build output and broken symlinks so deleted/moved files are never copied back into source.
rm -rf build/uav_system/build
find install/uav_system -xtype l -delete 2>/dev/null || true
MAKEFLAGS="${MAKEFLAGS:--j2}" colcon build \
  --base-paths uav_system perception \
  --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  "$@"

# Keep flat Python packages live-linked to source so edits to .py/.yaml/.launch.py take effect without rebuilding.
python3 - "$workspace_dir" << "LINK_PY"
import os, shutil, sys
from pathlib import Path

ws = Path(sys.argv[1])
py_ver = f"python{sys.version_info.major}.{sys.version_info.minor}"

def relink(dst: Path, src: Path):
    if not src.exists():
        return
    if dst.is_symlink() or dst.is_file():
        dst.unlink()
    elif dst.is_dir():
        shutil.rmtree(dst)
    dst.parent.mkdir(parents=True, exist_ok=True)
    os.symlink(src, dst)

uav_sp = ws / "install/uav_system/lib" / py_ver / "site-packages/uav_system"
if uav_sp.is_dir():
    root_mods = ("__init__.py", "geometry.py", "common.py", "odom_bridge.py", "mission_executor.py")
    for stale in ("fcu_serial.py", "position_mission.py", "flight_recorder.py", "dataset_recorder.py", "safety.py"):
        p = uav_sp / stale
        if p.is_symlink() or p.is_file():
            p.unlink()
    for name in root_mods:
        relink(uav_sp / name, ws / "uav_system" / name)
    for subpkg in ("mission", "recorder"):
        src_sub = ws / "uav_system" / subpkg
        dst_sub = uav_sp / subpkg
        if dst_sub.is_symlink():
            dst_sub.unlink()
        dst_sub.mkdir(parents=True, exist_ok=True)
        for src_file in sorted(src_sub.glob("*.py")):
            relink(dst_sub / src_file.name, src_file)
uav_share = ws / "install/uav_system/share/uav_system"
if uav_share.is_dir():
    # Keep real directories (ros2 launch uses os.walk without followlinks) and symlink each file inside.
    for sub in ("launch", "mission", "config/mission", "config/state_sources"):
        src_dir = ws / "uav_system" / sub
        dst_dir = uav_share / sub
        if dst_dir.is_symlink():
            dst_dir.unlink()
        dst_dir.mkdir(parents=True, exist_ok=True)
        for src_file in sorted(src_dir.iterdir()):
            if src_file.is_file() and src_file.suffix in (".py", ".yaml"):
                relink(dst_dir / src_file.name, src_file)

nokov_sp = ws / "install/nokov_odometry/lib" / py_ver / "site-packages/nokov_odometry"
if nokov_sp.is_dir():
    for name in ("__init__.py", "nokov_odometry_node.py"):
        relink(nokov_sp / name, ws / "perception/nokov" / name)
LINK_PY

printf "\n构建完成（Python 模块与配置已软链到源码，修改后免重编），当前终端加载：\nsource %q\n" "$workspace_dir/install/setup.bash"
