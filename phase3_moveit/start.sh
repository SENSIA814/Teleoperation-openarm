#!/bin/bash
# OpenArm V1.0 — upstream MoveIt demo with mock hardware only.
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
prefix="$here/install"
if [[ ! -f "$prefix/local_setup.bash" ]]; then
    prefix="$here/../phase4_hm/install"
fi
[[ -f "$prefix/local_setup.bash" ]] || { echo "请先运行 $here/../phase4_hm/build.sh"; exit 1; }
source /opt/ros/humble/setup.bash
source "$prefix/local_setup.bash"
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1 QT_QPA_PLATFORM=xcb
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export ROS_LOG_DIR="$here/../diagnostics/phase3/ros"
mkdir -p "$ROS_LOG_DIR"
exec 9>"$ROS_LOG_DIR/../moveit.lock"
flock -n 9 || { echo 'MoveIt 仿真已在运行，请切回原来的 RViz 窗口。'; exit 1; }
# Resource retriever cannot open mesh file:// URLs with spaces on this host.
alias_dir=$(mktemp -d /tmp/openarm-moveit-view.XXXXXXXX)
trap 'unlink "$alias_dir/ws"; rmdir "$alias_dir"' EXIT
ln -s "$prefix" "$alias_dir/ws"
export AMENT_PREFIX_PATH="$alias_dir/ws:$AMENT_PREFIX_PATH"
echo 'OpenArm V1.0 | MoveIt + RViz | 双臂仿真 | Ctrl+C 退出'
ros2 launch openarm_bimanual_moveit_config demo.launch.py arm_type:=v10 use_fake_hardware:=true
