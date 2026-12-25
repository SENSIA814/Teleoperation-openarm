#!/bin/bash
# Launch one local V1.0 stack. Do not invoke the old DM/S600 bringup or kill other nodes.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
mode=${1:-simulate}
usage() {
    echo "bash \"$0\" [simulate|preview|calibrate|real] [--arms-only] [--scale 0.5] [--host IP] [--port 4443] [--no-rviz] [--no-panel]"
    echo "simulate 仿真，preview 真机只读，calibrate 失能标定夹爪，real 使能后自动屈肘。"
}
case "$mode" in
    simulate) domain=90 ;;
    preview|calibrate) domain=91 ;;
    real) domain=92 ;;
    -h|--help) usage; exit 0 ;;
    *) usage; exit 2 ;;
esac
if (( $# )); then shift; fi
host=; port=4443; scale=0.5; rviz=1; panel=1; fingers=1
while (( $# )); do
    case "$1" in
        --arms-only) fingers=0; shift ;;
        --no-rviz) rviz=0; shift ;;
        --no-panel) panel=0; shift ;;
        --host|--port|--scale)
            (( $# >= 2 )) || { usage; exit 2; }
            case "$1" in --host) host=$2;; --port) port=$2;; --scale) scale=$2;; esac
            shift 2 ;;
        *) usage; exit 2 ;;
    esac
done
prefix="$here/../phase4_hm/install"
xr="$HOME/venv-teleop-xr/bin/python"
[[ -f "$prefix/local_setup.bash" && -x "$xr" ]] || { echo '请先运行 phase4_hm/build.sh 并按 PICO 指南安装 TeleopXR。'; exit 1; }
source /opt/ros/humble/setup.bash
source "$prefix/local_setup.bash"
export ROS_DOMAIN_ID="$domain" ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export ROS_LOG_DIR="$here/../diagnostics/phase5/ros"
mkdir -p "$ROS_LOG_DIR" "$here/../diagnostics/phase2"
exec 8>"$here/../diagnostics/phase5/pico.lock"
flock -n 8 || { echo '已经有 PICO 遥操程序在运行。'; exit 1; }
alias_dir=$(mktemp -d /tmp/openarm-pico-run.XXXXXXXX)
trap 'unlink "$alias_dir/ws"; unlink "$alias_dir/app"; rmdir "$alias_dir"' EXIT
ln -s "$prefix" "$alias_dir/ws"
ln -s "$here" "$alias_dir/app"
export AMENT_PREFIX_PATH="$alias_dir/ws:$AMENT_PREFIX_PATH" PYTHONPATH="$alias_dir/app:$PYTHONPATH"
if [[ $mode != simulate ]]; then
    exec 9>"$here/../diagnostics/phase2/reader.lock"
    flock -n 9 || { echo '其他程序正在使用真机，请先退出。'; exit 1; }
    /usr/bin/python3 "$here/../phase4_hm/check_can.py"
fi
calibration="$here/grippers.local.json"
if [[ $mode == calibrate ]]; then
    /usr/bin/python3 -m openarm_vr.calibrate --output "$calibration"
    exit 0
fi
if [[ $mode == preview ]]; then fingers=0; fi
export PICO_GRIPPERS="$fingers"
if [[ -z "$host" ]]; then
    host=$(ip -4 -o addr show scope global | awk '$2 ~ /^wl/ {split($4,a,"/"); print a[1]; exit}')
fi
[[ -n "$host" ]] || { echo '未找到无线网卡地址，请用 --host 指定本机局域网 IPv4。'; exit 1; }
export PICO_HOST="$host" PICO_PORT="$port" PICO_SCALE="$scale" PICO_MODE="$mode"
export PICO_RVIZ="$rviz" PICO_PANEL="$panel" PICO_PYTHON="$xr"
unset PICO_CONFIRMED
"$xr" - <<'PY'
from pathlib import Path
import os, ssl, socket, subprocess, ipaddress
import teleop_xr, uvicorn, rclpy
host, port = str(ipaddress.IPv4Address(os.environ["PICO_HOST"])), int(os.environ["PICO_PORT"])
if host == '0.0.0.0' or not 1 <= port <= 65535 or not 0 < float(os.environ["PICO_SCALE"]) <= 1:
    raise SystemExit("需指定本机地址、有效端口及大于 0 且不超过 1 的倍率")
root = Path(teleop_xr.__file__).resolve().parent
cert = str(root / 'cert.pem')
ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER).load_cert_chain(cert, str(root / 'key.pem'))
if subprocess.call(['openssl','verify','-CAfile',cert,'-verify_ip',host,cert],stdout=subprocess.DEVNULL):
    raise SystemExit('TeleopXR 证书与当前 IP 不匹配，未启动。')
with socket.socket() as sock:
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((host,port))
PY
/usr/bin/python3 -c 'from openarm_vr.control import Controller'
if [[ $panel == 1 ]]; then /usr/bin/python3 -c 'import openarm_vr.panel'; fi
echo "OpenArm V1.0 | PICO 4 Ultra | $mode | https://$host:$port | 映射 $scale | ROS_DOMAIN_ID=$domain"
echo '中指握住跟随、松开保持。右手 A 双臂回位，B 切换倍率。'
if [[ $mode == real ]]; then
    if [[ $fingers == 1 ]]; then
        /usr/bin/python3 - "$calibration" <<'PY'
import math, sys
from openarm_vr.calibrate import load_calibration
try:
    values = load_calibration(sys.argv[1])
except (OSError, ValueError) as exc:
    sys.exit(f"夹爪标定无法读取，未使能。{exc}。请恢复本机标定文件，或仅运行 real --arms-only。")
for name, side in (("左", "left"), ("右", "right")):
    q = values[side]
    print(f"已加载{name}夹爪标定，闭合 {math.degrees(q['closed']):+.2f}°，张开 {math.degrees(q['open']):+.2f}°")
PY
        echo '将使能 16 轴。夹爪初始保持，跟随后食指扣下张开、松开闭合，注意防夹。'
        echo '右食指首次扣到面板提示的开度才接管，松开目标仍为 0%。右爪靠近闭合端时有短时张开辅助。'
        echo '请先空载测试。若夹爪受阻请停机排查，勿反复尝试。'
    else
        echo '将使能 14 轴，两侧夹爪只读。'
    fi
    echo '即使未连接头显，重力补偿渐入后双臂也将自动移动到 J4 +90°、其他臂关节 0°。面板可暂停，仍有力矩。'
    echo '支撑双臂并清空工作区。当电机 CAN_TIMEOUT 为 0 时，断线可能保持输出，确保能独立切断驱动电源。'
    echo '关窗或 Ctrl+C 前先支撑双臂，退出请核对 HM standby confirmed。'
    read -r -p '准备好后输入 real 并回车，其他输入取消  ' answer || exit 1
    [[ "$answer" == real ]] || { echo '已取消。'; exit 1; }
    export PICO_CONFIRMED=true
fi
ros2 launch "$alias_dir/app/pico.launch.py"
