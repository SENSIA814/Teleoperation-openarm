#!/bin/bash
# Read-only by default. Only the explicit --zero-torque option can enable the drives.
set -eo pipefail
if (( $# > 1 )) || [[ $# = 1 && $1 != --zero-torque && $1 != --help ]]; then
    echo "Usage: bash $0 [--zero-torque]" >&2
    exit 2
fi
if [[ ${1:-} = --help ]]; then
    echo "bash \"$0\"                 只读反馈，不使能"
    echo "bash \"$0\" --zero-torque   使能双臂和夹爪，发送零力矩指令。启动前支撑双臂，夹爪空载。"
    exit
fi
mode=("$@")
set --
cd "$(dirname "$0")"
here="$PWD"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export QT_QPA_PLATFORM=xcb
export ROS_LOG_DIR="$here/../diagnostics/phase2/ros"
mkdir -p "$ROS_LOG_DIR"
exec 9>"$here/../diagnostics/phase2/reader.lock"
flock -n 9 || { echo 'An OpenArm viewer is already running.'; exit 1; }
prefix=$(mktemp -d /tmp/openarm-view.XXXXXXXX)
trap 'rm -rf -- "$prefix"' EXIT
mkdir -p "$prefix/share/ament_index/resource_index/packages"
touch "$prefix/share/ament_index/resource_index/packages/openarm_description"
ln -s "$here/../Teleop/VR_to_Openarm/ros2_ws/src/openarm_description" "$prefix/share/openarm_description"
export AMENT_PREFIX_PATH="$prefix:$AMENT_PREFIX_PATH"
xacro "$prefix/share/openarm_description/assets/robot/openarm_v1.0/urdf/openarm_v10.urdf.xacro" bimanual:=true ros2_control:=false |
    /usr/bin/python3 "$here/view_model.py" > "$prefix/view.urdf"
/usr/bin/python3 -u "$here/feedback.py" "$prefix/view.urdf" "${mode[@]}" &
viewer=$!
stop_viewer() {
    trap '' INT TERM HUP
    kill -TERM "$viewer" 2>/dev/null || true
    wait "$viewer"
    exit $?
}
trap stop_viewer INT TERM HUP
wait "$viewer"
