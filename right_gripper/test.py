#!/usr/bin/python3 -B
"""One-shot right HM gripper tests. No ROS nodes, no arm or left-hand output."""
import argparse
import csv
import ctypes as ct
from datetime import datetime
import fcntl
import json
import math
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import termios
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from phase2_rviz import hm_bus as bus
from phase5_pico.openarm_vr.calibrate import load_calibration

CHANNEL, ID = 'can0', 8
REGISTERS = {13: 3, 20: 10., 21: 12.5, 22: 30., 23: 10.}
QUERIES = {rid: bus._frame(0x7ff, bytes([ID, 0, 0x33, rid, 0, 0, 0, 0])) for rid in REGISTERS}
READ_ONLY = frozenset([bus.READS[ID], *QUERIES.values()])
PERIOD = .010
LOG = ROOT / 'diagnostics' / 'right_gripper'


def check_link():
    # The verified PEAK dual-channel adapter exports channel 0 as dev_id 0.
    # Nothing on the other channel is required, opened or queried.
    root = Path('/sys/class/net') / CHANNEL
    if not root.exists():
        raise RuntimeError('找不到 can0，请检查 PCAN-USB Pro FD 通道 0。')
    device = root / 'device' / '..'
    if ((device / 'idVendor').read_text().strip(), (device / 'idProduct').read_text().strip(),
            int((root / 'dev_id').read_text(), 0)) != ('0c72', '0011', 0):
        raise RuntimeError('can0 与已验证的 PCAN-USB Pro FD 通道 0 不符，取消测试。')
    links = json.loads(subprocess.check_output(['ip', '-details', '-json', 'link', 'show', 'dev', CHANNEL]))
    link = next((x for x in links if x.get('ifname') == CHANNEL), {})
    info = link.get('linkinfo', {}).get('info_data', {})
    if not (link.get('operstate') == 'UP' and link.get('mtu') == 72 and
            info.get('state') == 'ERROR-ACTIVE' and 'FD' in info.get('ctrlmode', []) and
            info.get('bittiming', {}).get('bitrate') == 1000000 and
            info.get('data_bittiming', {}).get('bitrate') == 5000000):
        raise RuntimeError('can0 未就绪，需要 CAN-FD 1M/5M、UP、ERROR-ACTIVE。')


class RightOnly:
    """Apply the ID allowlist even to shared read and standby helpers."""
    def __init__(self, sock):
        self.sock = sock
        self.armed = False

    def fileno(self):
        return self.sock.fileno()

    def send(self, frame):
        if frame not in READ_ONLY:
            aid, size, flags, data = struct.unpack('=IBB2x64s', frame)
            if not self.armed or aid != ID or size != 8 or flags != 1 or any(data[8:]):
                raise RuntimeError('拒绝非右夹爪命令')
            if frame not in (bus.ENABLE[ID], bus.DISABLE[ID], bus.ZERO[ID]):
                raw = int.from_bytes(data[:8], 'big')
                # MIT only: no mode write, encoder zeroing, velocity or torque feedforward.
                if not (abs((raw >> 48) * 25 / 65535 - 12.5) < 2.1 and
                        (raw >> 36) & 4095 == 2047 and 24 <= (raw >> 24) & 4095 <= 36 and
                        (raw >> 12) & 4095 == 81 and raw & 4095 == 2047):
                    raise RuntimeError('拒绝异常的 ID 8 控制帧')
        return self.sock.send(frame)

    def recvmsg(self, size):
        frame, anc, flags, addr = self.sock.recvmsg(size)
        if (flags & (socket.MSG_TRUNC | socket.MSG_DONTROUTE) or len(frame) != 72 or
                struct.unpack_from('=IB', frame) != (0x18, 8)):
            raise RuntimeError('发现非预期报文或其他 CAN 控制进程，停止测试')
        return frame, anc, flags, addr


def native_stepper():
    # Compile only the small pure calculation wrapper, never a ROS launch file.
    install = ROOT / 'phase4_hm/install'
    hw = ROOT / 'Teleop/VR_to_Openarm/ros2_ws/src/openarm_ros2/openarm_hardware/src'
    with tempfile.TemporaryDirectory(prefix='hm-right-') as tmp:
        so = Path(tmp) / 'command.so'
        subprocess.run(['g++', '-std=c++17', '-shared', '-fPIC', '-O2', '-Wl,-z,defs',
                        '-I', str(hw), '-I', str(install / 'include'), str(Path(__file__).with_name('command.cpp')),
                        str(install / 'lib/libopenarm_can.a'), '-o', str(so)], check=True)
        fn = ct.CDLL(str(so)).right_step
    fn.argtypes = [ct.c_bool] + [ct.c_double] * 5 + [ct.POINTER(ct.c_double), ct.POINTER(ct.c_uint8)]
    fn.restype = ct.c_int
    out, packet = (ct.c_double * 3)(), (ct.c_uint8 * 8)()

    def step(reset, points, q, fraction, dt):
        err = fn(reset, points['closed'], points['open'], q, fraction, dt, out, packet)
        if err:
            raise RuntimeError(f'右夹爪位置、周期或编码异常，已停止 ({err})')
        return bus._frame(ID, bytes(packet)), *out
    return step


def read_status(s, state, *, entering=False):
    deadline = time.monotonic() + .020
    while time.monotonic() < deadline:
        if not select.select([s], [], [], max(0., deadline - time.monotonic()))[0]:
            break
        motor, raw = bus._receive(s)
        code = raw[0] >> 4
        if motor != ID or raw[0] & 15 != ID:
            raise RuntimeError('ID 8 反馈标识异常')
        if entering and code == 0:
            continue
        if code != state:
            raise RuntimeError(f'ID 8 状态异常，期望 {state}，实际 {code:#x}')
        q = int.from_bytes(raw[1:3], 'big') * 25. / 65535 - 12.5
        speed = (int.from_bytes(raw[3:5], 'big') >> 4) * 60. / 4095 - 30.
        torque = (int.from_bytes(raw[4:6], 'big') & 4095) * 20. / 4095 - 10.
        return q, speed, torque
    raise TimeoutError('can0 ID 8 反馈超时')


def idle(s, seconds=0.):
    if select.select([s], [], [], seconds)[0]:
        raise RuntimeError('can0 正在通信，请先关闭其他控制程序。')


def fraction(q, points):
    closed, opened = points['closed'], points['open']
    if not min(closed, opened) - .08727 <= q <= max(closed, opened) + .08727:
        raise RuntimeError(f'电机角度 {q:+.5f} rad（{math.degrees(q):+.2f}°）超出标定行程及 5° 余量，停止测试。')
    return min(1., max(0., (q - closed) / (opened - closed)))


def motion_summary(rows):
    first, last = rows[0], rows[-1]
    return (f'标定开度 {first[5]:.1%} → {last[5]:.1%}，'
            f'编码器 {math.degrees(first[6]):+.2f}° → {math.degrees(last[6]):+.2f}°'
            f'（变化 {math.degrees(last[6] - first[6]):+.2f}°），'
            f'峰值力矩反馈 {max(abs(r[8]) for r in rows):.3f} N·m。')


def preflight(s, points):
    idle(s, .30)
    for rid, packet in QUERIES.items():
        bus._send(s, packet)
        if not select.select([s], [], [], .025)[0]:
            raise TimeoutError(f'can0 ID 8 参数 {rid} 读取超时')
        motor, reply = bus._receive(s)
        expected = packet[8:12] + struct.pack('<i' if rid == 13 else '<f', REGISTERS[rid])
        if motor != ID or reply != expected:
            raise RuntimeError(f'ID 8 电机参数 {rid} 不符，取消测试。')
    idle(s)
    bus._send(s, bus.READS[ID])
    q, speed, tau = read_status(s, 0)
    print(f'can0 ID 8 待机 | 标定开度 {fraction(q, points):.1%} | {q:+.5f} rad（{math.degrees(q):+.2f}°） | '
          f'{speed:+.3f} rad/s | {tau:+.3f} N·m', flush=True)
    return q, speed


def move(s, points, step, goal, rows):
    if not 0. <= goal <= 1.:
        raise ValueError('开度需要在 0–100% 内')
    q0, speed = preflight(s, points)
    if abs(speed) > .15:
        raise RuntimeError('右夹爪仍在移动，请等静止后测试。')
    if abs(fraction(q0, points) - goal) < .005:
        return '已接近目标，本次未使能。'
    # Set the cleanup obligation before the first FC attempt. No blocking
    # input, file writes or terminal output while the motor is enabled.
    idle(s)
    s.armed = True
    try:
        bus._send(s, bus.ENABLE[ID])
        bus._send(s, bus.ZERO[ID])
        read_status(s, 1, entering=True)
        time.sleep(.002)
        bus._drain(s, CHANNEL, check=True)
        bus._send(s, bus.ZERO[ID])
        q, speed, _ = read_status(s, 1)
        if abs(q - q0) > .02 or abs(speed) > .15:
            raise RuntimeError('使能时检测到意外移动，停止测试。')
        start = prev = progress = time.monotonic()
        initial = fraction(q, points)
        # Display clamps to 0–100%. Travel within the allowed margins still
        # counts as progress toward the working range.
        span = points['open'] - points['closed']
        goal_rad = points['closed'] + span * goal
        best_rad = abs(goal_rad - q)
        tolerance_rad = min(.025 * abs(span), .4 * best_rad)
        settled = 0
        for i in range(260):
            now = time.monotonic()
            dt = now - prev if i else PERIOD
            if now - start >= 2.5 or dt > .035:
                raise TimeoutError('动作或控制周期超时')
            prev = now
            frame, cmd, ref, kp = step(i == 0, points, q, goal, dt)
            idle(s)
            bus._send(s, frame)
            q, speed, torque = read_status(s, 1)
            pos = fraction(q, points)
            rows.append((now - start, goal, cmd, ref, kp, pos, q, speed, torque))
            if abs(speed) > 2.5 or (goal > initial and q > q0 + .035) or (goal < initial and q < q0 - .035):
                raise RuntimeError('检测到异常速度或反向运动，请检查传动机构和标定。')
            error_rad = abs(goal_rad - q)
            if error_rad <= tolerance_rad and abs(cmd - goal) < .001 and abs(speed) < .15:
                settled += 1
                if settled >= 5:
                    return '已到达目标附近。'
            else:
                settled = 0
            if error_rad < best_rad - .005 * abs(span):
                best_rad, progress = error_rad, now
            if now - progress > .35:
                return '约 0.35 秒内编码器未继续有效接近目标，可能受阻。请断电检查，勿反复加力。'
            time.sleep(max(0., now + PERIOD - time.monotonic()))
        raise TimeoutError('动作超时')
    finally:
        # A second Ctrl+C must not interrupt the disable/readback retries.
        old = {sig: signal.signal(sig, signal.SIG_IGN) for sig in STOP_SIGNALS}
        try:
            bus._standby({s: CHANNEL}, [(s, ID)])
            print('can0 ID 8 已确认失能（待机）。', flush=True)
        finally:
            s.armed = False
            for sig, handler in old.items():
                signal.signal(sig, handler)


STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGQUIT, signal.SIGTSTP)


def interrupt(*_):
    raise KeyboardInterrupt


def run():
    parser = argparse.ArgumentParser(description='OpenArm V1.0 仅右夹爪 can0 ID 8，无 ROS')
    parser.add_argument('--status', action='store_true', help='仅读取 ID 8 待机反馈，不使能')
    args = parser.parse_args()
    if not args.status and not sys.stdin.isatty():
        raise RuntimeError('动作测试需要在交互终端运行。')
    points = load_calibration(ROOT / 'phase5_pico/grippers.local.json')['right']
    if not points['open'] < points['closed']:
        raise RuntimeError('右夹爪张开角应小于闭合角，请核对安装方向和标定。')
    for sig in STOP_SIGNALS:
        signal.signal(sig, interrupt)
    lock = ROOT / 'diagnostics/phase2/reader.lock'
    lock.parent.mkdir(parents=True, exist_ok=True)
    with lock.open('a') as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('已有真机程序占用，请先关闭 VR、拖动示教或其他控制程序。') from None
        check_link()
        step = None if args.status else native_stepper()
        with bus.connect(CHANNEL) as sock:
            s = RightOnly(sock)
            preflight(s, points)
            if args.status:
                return
            print('仅右夹爪 can0 ID 8。其余电机不使能，双臂必须稳固支撑。')
            print('确认右爪接通道 0、空载、无硬卡，手指远离夹持区。断联可能保持力矩，请备好独立断电。')
            print('每条动作指令都会短时使能右爪，结束后失能。输入的是绝对开度，请从当前开度附近小幅测试。')
            if input('准备好后输入 right8 并回车，其他输入取消  ').strip() != 'right8':
                return
            LOG.mkdir(parents=True, exist_ok=True)
            while True:
                termios.tcflush(sys.stdin, termios.TCIFLUSH)
                text = input('开度 0–100（0 闭合 / 100 张开），r 读反馈，q 退出 > ').strip().lower()
                if text == 'q':
                    return
                if text == 'r':
                    preflight(s, points)
                    continue
                if not text.isascii() or not text.isdecimal() or len(text) > 3 or int(text) > 100:
                    print('请输入 0 到 100 的整数、r 或 q。')
                    continue
                rows = []
                path = LOG / (datetime.now().strftime('%Y%m%d-%H%M%S-%f') + '.csv')
                try:
                    result = move(s, points, step, int(text) / 100., rows)
                    print(result)
                finally:
                    if rows:
                        with path.open('x', newline='') as log:
                            writer = csv.writer(log)
                            writer.writerow(('seconds', 'goal_fraction', 'command_fraction', 'ref_rad',
                                             'kp', 'feedback_fraction', 'motor_rad', 'rad_s', 'motor_Nm'))
                            writer.writerows(rows)
                        print(f'{motion_summary(rows)}记录 {path}')


if __name__ == '__main__':
    try:
        run()
    except (KeyboardInterrupt, EOFError):
        print('测试已中止。')
        sys.exit(130)
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as exc:
        sys.exit(f'右夹爪测试停止。{exc}')
