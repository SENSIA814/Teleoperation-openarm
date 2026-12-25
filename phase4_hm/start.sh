#!/bin/bash
# OpenArm V1.0 HM, physical hardware. No arguments = status requests only.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
mode=${1:-read_only}
rviz=true
gravity=0
usage() {
    echo "用法  bash \"$0\" [read_only|zero_torque|hold|teach|execute] [--gravity-scale 0..1] [--no-rviz]"
    echo "teach 为拖动示教，默认补偿 1.0，要求大于 0。hold 和 execute 默认关闭补偿。"
}
case "$mode" in
    read_only|zero_torque|hold|execute) ;;
    teach) gravity=1.0 ;;
    -h|--help) usage; exit 0 ;;
    *) usage; exit 2 ;;
esac
if (( $# )); then shift; fi
while (( $# )); do
    case "$1" in
        --no-rviz) rviz=false; shift ;;
        --gravity-scale)
            [[ ${2:-} =~ ^(0(\.[0-9]+)?|1(\.0+)?|\.[0-9]+)$ ]] || { usage; exit 2; }
            gravity=$2
            shift 2 ;;
        *) usage; exit 2 ;;
    esac
done
if [[ $mode == teach && ! $gravity =~ [1-9] ]]; then
    echo "拖动示教需要开启重力补偿。"; exit 2
fi
if [[ ( $mode == read_only || $mode == zero_torque ) && $gravity =~ [1-9] ]]; then
    echo "只读和零力矩模式不能开启重力补偿。"; exit 2
fi
[[ -f "$here/install/local_setup.bash" ]] || { echo "请先运行 $here/build.sh"; exit 1; }
source /opt/ros/humble/setup.bash
source "$here/install/local_setup.bash"
export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1 QT_QPA_PLATFORM=xcb
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export ROS_LOG_DIR="$here/../diagnostics/phase4/ros"
mkdir -p "$ROS_LOG_DIR" "$here/../diagnostics/phase2"
exec 9>"$here/../diagnostics/phase2/reader.lock"
flock -n 9 || { echo "第二阶段或 HM 真机程序正在运行，请先退出。"; exit 1; }
# Keep mesh URLs and plugin lookup independent of spaces in the workspace path.
alias_dir=$(mktemp -d /tmp/openarm-hm-run.XXXXXXXX)
trap 'unlink "$alias_dir/ws"; rmdir "$alias_dir"' EXIT
ln -s "$here/install" "$alias_dir/ws"
export AMENT_PREFIX_PATH="$alias_dir/ws:$AMENT_PREFIX_PATH"
/usr/bin/python3 "$here/check_can.py"
echo "OpenArm V1.0 HM | 左臂 can1，右臂 can0 | 夹爪只读 | ROS_DOMAIN_ID=89"
confirm=false
if [[ $mode == read_only ]]; then
    echo "只读反馈和规划。不会使能电机。"
else
    echo "即将使能双臂 14 轴。必须支撑双臂，清空工作区，确保急停可用。"
    if [[ $gravity =~ [1-9] ]]; then
        echo "重力补偿比例 $gravity，2 秒渐入。按 V1.0 固定底座和空载夹爪计算，首次请先低比例 hold 验证。"
    else
        echo "重力补偿关闭。"
    fi
    echo "当 CAN_TIMEOUT 为 0 时，断线或强制退出进程无法保证失能，须能独立切断驱动电源。"
    case "$mode" in
        zero_torque) echo "零增益、零前馈，手臂可自由下落。" ;;
        teach)
            echo "拖动示教，不接受轨迹。先托稳双臂，等左右两侧都显示 READY。"
            echo "拖动时该侧仅保留阻尼和重力补偿。扶稳停住并看到 HOLD，再逐渐卸力。"
            echo "按速度判断拖动和停止，无法检测人手是否松开。补偿不足会下坠，过大会上抬。" ;;
        hold) echo "按当前位置输出保持力矩，未标定的增益可能无法托住手臂。" ;;
        execute) echo "按当前位置输出保持力矩，允许 MoveIt 和 ROS 轨迹控制器驱动真机。请先完成 hold 验证。" ;;
    esac
    read -r -p "已做好准备请键入 $mode 并回车，其他输入取消  " answer || exit 1
    [[ "$answer" == "$mode" ]] || { echo '已取消。'; exit 1; }
    confirm=true
fi
echo "先支撑双臂再按 Ctrl+C。使能后请等到 HM standby confirmed，未确认时请安全切断驱动电源。"
ros2 launch openarm_bimanual_moveit_config hm_v10.launch.py \
    "mode:=$mode" "confirm:=$confirm" "rviz:=$rviz" "gravity_scale:=$gravity"
