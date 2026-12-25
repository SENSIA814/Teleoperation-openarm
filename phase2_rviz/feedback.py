"""OpenArm V1.0 CAN-FD to RViz viewer. Enabling requires --zero-torque."""
import argparse
import contextlib
import json
import math
from pathlib import Path
import select
import signal
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

from hm_bus import IDS, SOURCES, ZeroTorque, connect, preflight, read_disabled

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "diagnostics" / "phase2"
HZ = 30
JOINT_NAMES = [f"openarm_{arm}_{name}" for _, arm, _ in SOURCES
               for name in [*(f"joint{i}" for i in IDS if i < 8), "finger_joint1"]]


def to_joints(q):
    # Arm angles stay unmodified. Gripper is a provisional single-finger travel in m.
    p = list(q)
    for k in (7, 15):
        p[k] = min(.044, max(0., -.044 * q[k] / 1.0472))
    return p


def save_snapshot(snapshot):
    temp = OUT / 'live.tmp'
    temp.write_text(json.dumps(snapshot, indent=2))
    temp.replace(OUT / 'live.json')


def label(idx, y, z, text, size, rgb, stamp, frame="world"):
    m = Marker()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.ns, m.id, m.type, m.action = 'feedback', idx, Marker.TEXT_VIEW_FACING, Marker.ADD
    m.pose.position.y, m.pose.position.z = float(y), float(z)
    m.pose.orientation.w = 1.0
    m.scale.z, m.text = size, text
    m.color.r, m.color.g, m.color.b = rgb
    m.color.a = 1.0
    m.lifetime.sec = 1
    return m


def labels(deg, moved, now, stamp, enabled):
    # RViz Ogre text can render ASCII spaces with a very large advance.
    banner = 'ENABLED/ZERO-CMD/16' if enabled else 'READ-ONLY/16-ONLINE'
    color = (1., .72, .22) if enabled else (.53, .93, .75)
    markers = [label(0, 0, .888, banner, .029, color, stamp)]
    for side, (ch, arm, sign) in enumerate(SOURCES):
        tint = (.39, .82, 1.) if sign > 0 else (1., .69, .35)
        y = sign * .52
        markers.append(label(1+side, y, .765, arm.upper() + '/' + ch + '(deg)', .034, tint, stamp))
        markers.append(label(3+side, sign * .161, .815, arm[0].upper(), .043, tint, stamp))
        for j in range(8):
            k = side * 8 + j
            name = f"J{j+1}" if j < 7 else 'GRIP'
            active = moved[k][0] > now
            symbol = ('[+]' if moved[k][1] > 0 else '[-]') if active else ''
            markers.append(label(10+k, y, .68 - j * .074,
                                 f'{name}:{deg[k]:+.2f}{symbol}', .032,
                                 (1., .93, .32) if active else (.82, .88, .95), stamp))
    return MarkerArray(markers=markers)


def run(model, enabled=False):
    root = ET.parse(model).getroot()
    names = {j.get('name') for j in root.findall('joint') if j.get('type') != 'fixed' and j.find('mimic') is None}
    if root.findall('.//ros2_control') or names != set(JOINT_NAMES):
        raise RuntimeError('Expected a visualization-only V1.0 model with 16 independent joints')
    if enabled:
        print('将使能双臂及夹爪共 16 个电机。请先支撑双臂，夹爪空载，确保可以立即断电。')
        print('Kp=Kd=0，前馈力矩指令为零，无重力补偿。按 Ctrl+C 或关闭 RViz 退出。')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('hm_zero_torque_viewer' if enabled else 'hm_feedback_readonly')
    joints = node.create_publisher(JointState, '/joint_states', 3)
    panel = node.create_publisher(MarkerArray, '/openarm_readonly/labels', 3)
    children = []
    control = snapshot = None
    stop = threading.Event()
    interrupted = False

    def request_stop(*args):
        nonlocal interrupted
        interrupted = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, request_stop)
    try:
        with contextlib.ExitStack() as stack:
            sockets = {stack.enter_context(connect(ch)): ch for ch, _, _ in SOURCES}
            if select.select(list(sockets), [], [], .4)[0]:
                raise RuntimeError('CAN bus already active, not starting a second reader')
            first, _ = read_disabled(sockets)
            print('16/16 disabled motors. Starting viewer.')
            rsp = subprocess.Popen(['/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher',
                                    str(model), '--ros-args', '-p', 'publish_frequency:=60.0'])
            children.append(rsp)
            rviz = subprocess.Popen(['/opt/ros/humble/lib/rviz2/rviz2', '-d', str(HERE / 'feedback.rviz')])
            children.append(rviz)
            if enabled:
                # Never energize while RViz is loading or when its GUI has failed to start.
                deadline = time.monotonic() + 15.
                while not (joints.get_subscription_count() and panel.get_subscription_count()):
                    if interrupted or not rclpy.ok():
                        return
                    if rviz.poll() is not None or rsp.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError('RViz or robot_state_publisher unavailable, motors not enabled')
                    rclpy.spin_once(node, timeout_sec=.05)
                first = preflight(sockets)
            if node.count_publishers('/joint_states') > 1:
                raise RuntimeError('A second joint state publisher is present')
            if interrupted or not rclpy.ok() or rviz.poll() is not None or rsp.poll() is not None:
                return
            if enabled:
                control = ZeroTorque(sockets, stop, lambda: interrupted)
                stack.enter_context(control.running())
            started = time.monotonic()
            scheduled = last_good = next_ui = next_log = started
            prev = lo = hi = list(map(math.degrees, first))
            moved = [(0, 0)] * 16
            count = lost = 0
            while not interrupted and not stop.is_set() and rclpy.ok() and rviz.poll() is None:
                if rsp.poll() is not None:
                    raise RuntimeError('robot_state_publisher exited')
                rclpy.spin_once(node, timeout_sec=0.)
                now = time.monotonic()
                if now < scheduled:
                    stop.wait(scheduled - now)
                if interrupted or stop.is_set():
                    break
                scheduled = max(scheduled + 1/HZ, time.monotonic() + 0.001)
                if enabled:
                    values = control.poll()
                    if values is None:
                        if time.monotonic() - started > .5:
                            raise TimeoutError('Timed out entering zero-torque mode')
                        continue
                    q, tau = values
                    if not count:
                        print('16/16 ENABLED/ZERO-CMD | Kp=0 Kd=0 Tff=0 | 无重力补偿')
                else:
                    try:
                        q, tau = read_disabled(sockets)
                    except TimeoutError:
                        lost += 1
                        if time.monotonic() - last_good > .45:
                            raise RuntimeError('Feedback lost, stopped visualization')
                        continue
                now = time.monotonic()
                count += 1
                last_good = now
                stamp = node.get_clock().now().to_msg()
                js = JointState()
                js.header.stamp, js.name, js.position = stamp, JOINT_NAMES, to_joints(q)
                joints.publish(js)
                deg = list(map(math.degrees, q))
                lo = [min(a,b) for a,b in zip(lo,deg)]
                hi = [max(a,b) for a,b in zip(hi,deg)]
                if now >= next_ui:
                    for k, (old, x) in enumerate(zip(prev,deg)):
                        if abs(x-old) > (.65 if k % 8 == 0 else .25):
                            moved[k] = now + .80, x-old
                    prev = deg
                    panel.publish(labels(deg, moved, now, stamp, enabled))
                    next_ui = now + .085
                if now >= next_log:
                    snapshot = dict(time=time.time(), running=True, elapsed_s=round(now-started,2),
                        frames=count, incomplete_cycles=lost, mode='zero_torque' if enabled else 'read_only',
                        motors_disabled=0 if enabled else 16, motors_enabled=16 if enabled else 0,
                        torque_feedback_nm=[round(x,5) for x in tau],
                        joint_subscribers=joints.get_subscription_count(),
                        marker_subscribers=panel.get_subscription_count(),
                        inputs=[f'{ch}:{i}' for ch,_,_ in SOURCES for i in IDS],
                        joint_names=JOINT_NAMES, angle_deg=[round(x,3) for x in deg],
                        min_deg=[round(x,3) for x in lo], max_deg=[round(x,3) for x in hi])
                    save_snapshot(snapshot)
                    next_log = now + .35
            if not interrupted and rviz.poll() not in (None,0):
                raise RuntimeError(f'RViz exited: {rviz.returncode}')
    finally:
        if control is not None and control.attempted:
            # Never leave an enabled snapshot presented as live after the shutdown handshake.
            confirmed = control.standby_confirmed and len(control.attempted) == 16
            snapshot = snapshot or dict(mode='zero_torque')
            snapshot.update(running=False, stopped_at=time.time(), standby_confirmed=control.standby_confirmed,
                            enable_attempts=len(control.attempted), motors_disabled=16 if confirmed else None,
                            motors_enabled=0 if confirmed else None)
        elif snapshot is not None:
            snapshot.update(running=False, stopped_at=time.time())
        if snapshot is not None:
            with contextlib.suppress(OSError):
                save_snapshot(snapshot)
        for proc in children:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print('Viewer stopped, sockets closed.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('model', type=Path)
    parser.add_argument('--zero-torque', action='store_true',
                        help='使能两臂和夹爪并发送零力矩指令。无重力补偿，请先支撑双臂。')
    args = parser.parse_args()
    try:
        run(args.model, args.zero_torque)
    except (RuntimeError, OSError) as exc:
        sys.exit(f'OpenArm: {exc}')
