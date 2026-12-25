"""PICO control for V1.0. Only this process can turn a preview into arm commands."""
import argparse
import json
import math
from pathlib import Path
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.srv import GetStateValidity
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool

from .follow import controllers, Follower, SIDES, JOINTS, NAMES, FINGERS
from .preview_ik import PreviewIK
from .grip import Grips, opening
from .home import Home

FRESH = .2
SCENE_TIMEOUT = .1


class Controller(Node):
    """Single-threaded ROS callbacks. Scene queries never block grip or pause events."""
    def __init__(self, args):
        super().__init__('openarm_vr_control')
        self.mode = args.mode
        urdf = args.urdf.read_text()
        self.follow = Follower(PreviewIK(urdf), args.scale)
        self.log_dir = args.log_dir
        self.actual, self.hands = {}, {}
        self.robot_time = self.input_time = self.ik_ms = self.check_ms = 0.
        self.feedback_age_at_receive = 0.
        self.start_time = self.last_step = time.monotonic()
        self.session = None
        self.sequence = self.iterations = 0
        self.enabled = False
        self.home = Home(self.start_time, startup=True) if self.mode != 'preview' else None
        self.home_done = self.mode == 'preview'
        self.grips = Grips(urdf if self.mode == 'real' and args.grippers else None)
        self.pending = None
        self.blocked = True
        self.incomplete_since = None
        self.last_pause = ''
        self.message = '等待手柄和机械臂反馈'
        self.validity = self.create_client(GetStateValidity, '/check_state_validity')
        self.arm = {}
        self.finger = {}
        self.controllers_ok = 0.
        self.manager = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.listing = None
        if self.mode != 'preview':
            for s in SIDES:
                self.arm[s] = self.create_publisher(
                    Float64MultiArray, f'/{s}_forward_position_controller/commands', 1)
                if args.grippers:
                    self.finger[s] = self.create_publisher(
                        Float64MultiArray, f'/{s}_gripper_forward_position_controller/commands', 1)
        self.preview = self.create_publisher(String, '/openarm/vr/preview', 1)
        self.visual_joints = self.create_publisher(JointState, '/openarm/vr/visual_joints', 1)
        self.status = self.create_publisher(String, '/openarm/vr/status', 1)
        self.create_subscription(String, '/openarm/vr/input', self.on_input, 1)
        self.create_subscription(JointState, '/joint_states', self.on_robot, qos_profile_sensor_data)
        self.create_service(SetBool, '/openarm/vr/enable', self.enable)
        self.create_timer(.01, self.tick)
        self.create_timer(.1, self.publish_status)
        self.create_timer(.4, self.check_controllers)

    def check_controllers(self):
        if self.listing is not None:
            if not self.listing.done():
                if time.monotonic() - self.list_time < 1.:
                    return
                self.manager.remove_pending_request(self.listing)
            else:
                active = {c.name for c in self.listing.result().controller if c.state == 'active'}
                expected = {'joint_state_broadcaster'} | {s + '_forward_position_controller' for s in self.arm}
                expected.update(s + '_gripper_forward_position_controller' for s in self.finger)
                self.controllers_ok = self.list_time if active == expected else 0.
            self.listing = None
        if self.manager.service_is_ready():
            self.list_time = time.monotonic()
            self.listing = self.manager.call_async(ListControllers.Request())

    def cancel_checks(self):
        if self.pending:
            for future in self.pending[-1]:
                if not future.done():
                    self.validity.remove_pending_request(future)
            self.pending = None

    def event(self, name, reason):
        # The status snapshot is overwritten at 10 Hz. Preserve transitions separately.
        record = dict(time=time.time(), event=name, reason=reason, frame=self.sequence,
                      enabled=self.enabled, tracked=list(self.hands),
                      age_ms=round((time.monotonic()-self.input_time)*1000, 1) if self.input_time else None)
        try:
            with (self.log_dir / 'events.jsonl').open('a', encoding='utf-8') as out:
                out.write(json.dumps(record, ensure_ascii=False) + '\n')
        except OSError as exc:
            self.get_logger().warning(f'跟随事件记录失败 {exc}', throttle_duration_sec=5.)

    def stop_output(self):
        self.cancel_checks()
        self.grips.reset()
        self.follow.reset()
        self.blocked = True

    def pause(self, reason):
        interrupted = self.enabled or (self.home is not None and not self.home_done)
        self.stop_output()
        self.incomplete_since = None
        if self.home:
            self.home.cancel(self.validity)
            self.home = None
        self.enabled = False
        self.message = reason
        if interrupted:
            self.last_pause = reason
            self.event('pause', reason)

    def on_input(self, msg):
        try:
            data = json.loads(msg.data)
            stamp, seq, session = data['received_monotonic'], data['sequence'], data['session_id']
            if not 0 <= time.monotonic() - stamp < FRESH or not session or type(seq) is not int:
                raise ValueError('手柄输入过期')
            if session == self.session and (seq <= self.sequence or stamp <= self.input_time):
                raise ValueError('手柄数据乱序')
            hands = controllers(data)
            previous_time = self.input_time
            fresh = session == self.session and 0 < stamp - self.input_time < FRESH
            pressed_a = (fresh and len(self.hands) == 2 and self.hands['right'].a is False
                         and 'right' in hands and hands['right'].a is True)
            if not fresh and not (self.home and self.home.startup):
                self.pause('头显连接已切换，请重新开启' if session != self.session
                           else '手柄数据间隔达到 200 ms，请重新开启')
            self.input_time, self.session, self.sequence = stamp, session, seq
            self.hands = hands
            if self.finger:
                self.grips.observe(hands, self.enabled and not self.blocked and len(hands) == 2)
            if self.home and self.home.startup:
                return
            if self.incomplete_since is not None and time.monotonic() - self.incomplete_since >= FRESH:
                self.pause('双手柄定位中断达到 200 ms，请重新开启')
            if len(hands) != 2:
                if self.enabled:
                    if self.incomplete_since is None:
                        # Never finish a queued command or retain clutch anchors across a gap.
                        self.stop_output()
                        self.incomplete_since = previous_time
                        self.message = '手柄定位短暂丢失，保持最后目标'
                        self.event('tracking_hold', self.message)
                    return
                self.pause('等待双手柄定位，恢复后重新开启跟随')
                return
            if self.incomplete_since is not None:
                self.incomplete_since = None
                self.message = '定位已恢复，请先松开两侧中指、食指和 A 键'
                self.event('tracking_restored', self.message)
            if self.home:
                return
            if pressed_a and self.mode != 'preview' and self.healthy(time.monotonic()):
                self.pause('已暂停跟随，准备屈肘回位')
                self.event('return', '右手 A 键请求双臂回位')
                self.home_done = False
                self.home = Home(time.monotonic(), startup=False)
                return
            if self.enabled and self.blocked and not self.released():
                return
            if self.follow.observe(hands):
                self.cancel_checks()
            if self.released():
                if self.enabled and self.blocked:
                    self.event('released', '按键已松开，可重新握持')
                self.blocked = False
        except (KeyError, ValueError, TypeError, AttributeError, OverflowError) as exc:
            self.hands = {}
            self.pause(f'已暂停，手柄数据异常 {exc}')

    def on_robot(self, msg):
        q = dict(zip(msg.name, msg.position))
        age = (self.get_clock().now().nanoseconds - msg.header.stamp.sec * 10**9
               - msg.header.stamp.nanosec) * 1e-9
        if not -.05 <= age < FRESH or not all(math.isfinite(q.get(n, math.nan)) for n in NAMES):
            self.robot_time = 0.
            self.pause('关节反馈过期或不完整')
            return
        self.actual = {n: q[n] for n in NAMES}
        self.robot_time = time.monotonic()
        self.feedback_age_at_receive = max(0., age)

    def released(self):
        return len(self.hands) == 2 and all(not h.grip and h.trigger <= .05 and h.a is not True
                                            for h in self.hands.values())

    def healthy(self, now):
        return len(self.hands) == 2 and now - self.input_time < FRESH and self.robot_ready(now)

    def robot_ready(self, now):
        return not self.robot_issue(now)

    def robot_issue(self, now):
        if now - self.robot_time >= FRESH:
            return '关节反馈已超过 200 ms'
        if now - self.controllers_ok >= 1.5:
            return '未确认所有位置控制器和反馈广播器激活'
        if not self.validity.service_is_ready():
            return 'MoveIt 场景检查服务未就绪'
        if self.mode == 'real' and now - self.start_time < 2.2:
            return '重力补偿正在渐入'
        if not all(pub.get_subscription_count() for pub in [*self.arm.values(), *self.finger.values()]):
            return '位置命令通道未连接'
        return ''

    def start_issue(self, now):
        if self.mode == 'preview':
            return '当前为只读预览'
        if not self.home_done:
            return '屈肘未完成，若已暂停，请按右手 A 重试'
        if now - self.input_time >= FRESH:
            return '等待头显 XR 实时数据' if not self.input_time else '手柄数据中断达到 200 ms'
        if len(self.hands) != 2:
            return '等待左右手柄同时定位'
        if not self.released():
            return '请先松开两侧中指、食指和右手 A 键'
        return self.robot_issue(now)

    def enable(self, req, reply):
        if not req.data:
            self.pause('屈肘已停止，按右手 A 重新回位' if not self.home_done else '已暂停跟随，保持最后指令')
            reply.success = True
        elif issue := self.start_issue(time.monotonic()):
            reply.success = False
            reply.message = issue
            self.event('start_refused', issue)
            return reply
        else:
            self.cancel_checks()
            self.follow.reset()
            self.grips.reset()
            self.enabled = True
            self.blocked = False
            self.last_pause = ''
            self.incomplete_since = None
            self.last_step = time.monotonic()
            self.message = '跟随已开启，按住对应侧握键移动'
            reply.success = True
        reply.message = self.message
        self.event('start_accepted' if req.data else 'stop_requested', self.message)
        return reply

    def scene_check(self, q):
        request = GetStateValidity.Request()
        js = request.robot_state.joint_state
        js.name, js.position = list(q), list(q.values())
        return self.validity.call_async(request)

    def send_arms(self, candidate, active):
        for side in active:
            self.arm[side].publish(Float64MultiArray(data=[candidate[n] for n in JOINTS[side]]))

    def show(self, positions):
        visual = dict(positions)
        if not self.home and (not self.enabled or not self.finger):
            for side, h in self.hands.items():
                if h.trigger > .05:
                    visual[FINGERS[side]] = opening(h.trigger)
        self.preview.publish(String(data=json.dumps(dict(monotonic=time.monotonic(), positions=visual))))
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name, js.position = list(visual), list(visual.values())
        self.visual_joints.publish(js)

    def finish(self, now):
        started, input_time, feedback_time, candidate, velocity, active, changing, futures = self.pending
        if now - started > SCENE_TIMEOUT:
            raise TimeoutError('MoveIt 场景检查超时')
        if not all(f.done() for f in futures):
            return False
        self.pending = None
        self.check_ms = (now - started) * 1000.
        if now - min(input_time, feedback_time) >= FRESH:
            raise TimeoutError('目标已过期')
        for future in futures:
            response = future.result()
            if not response.valid:
                contacts = {c.contact_body_1 + '/' + c.contact_body_2 for c in response.contacts}
                raise ValueError('场景检查未通过 ' + ' '.join(sorted(contacts)[:2]))
        # A grip change, reconnect or stop cancels pending work in its callback.
        if not all(self.hands[s].grip for s in active):
            return False
        self.follow.commit(candidate, velocity, active, self.enabled)
        sent = []
        if self.enabled:
            self.send_arms(candidate, active)
            for side, goal in changing.items():
                q = candidate[FINGERS[side]]
                before = self.grips.held.get(side, self.actual[FINGERS[side]])
                # A reversed trigger cancels this pending increment immediately.
                if (opening(self.hands[side].trigger) - before) * (goal - before) <= 0:
                    candidate[FINGERS[side]] = before
                    continue
                self.finger[side].publish(Float64MultiArray(data=[q]))
                self.grips.held[side] = q
                self.grips.sent[side] += 1
                sent.append(side)
        if not active and not sent:
            return True
        self.show(candidate)
        self.iterations += 1
        names = {'left': '左', 'right': '右'}
        parts = [names[s] + '臂' for s in active] + [names[s] + '夹爪' for s in sent]
        self.message = ('跟随中' if self.enabled else '仅预览') + ' · ' + ' + '.join(parts)
        return True

    def finish_left(self, pending):
        # The single-threaded executor runs this on scene completion. Ignore
        # callbacks for cancelled/replaced requests, including after A or loss.
        if self.pending is not pending or not all(f.done() for f in pending[-1]):
            return
        now = time.monotonic()
        try:
            if (self.enabled and not self.blocked and self.home is None and self.home_done
                    and self.incomplete_since is None and self.healthy(now)):
                self.finish(now)
        except Exception as exc:
            self.pause(f'已暂停，{exc}')
            self.get_logger().warning(self.message, throttle_duration_sec=1.)

    def tick(self):
        now = time.monotonic()
        try:
            if now - self.input_time >= FRESH:
                self.hands = {}
            if self.home:
                if self.home.tick(self, now):
                    self.home_done = True
                    self.pause('屈肘到位，松开握键和扳机后可开启跟随')
                    self.last_pause = ''
                    self.event('homed', self.message)
                return
            if not self.home_done:
                return
            if self.incomplete_since is not None:
                issue = self.robot_issue(now)
                if issue or now - self.incomplete_since >= FRESH:
                    self.pause(issue or '双手柄定位中断达到 200 ms，请重新开启')
                return
            if not self.healthy(now):
                if self.enabled or self.pending or not self.blocked:
                    self.pause(self.robot_issue(now) or '手柄数据中断达到 200 ms，请重新开启')
                return
            if self.blocked:
                return
            if self.pending and not self.finish(now):
                return
            dt = max(0., min(.025, now - self.last_step))
            self.last_step = now
            base, candidate, velocity, active = self.follow.propose(
                self.actual, self.hands, self.enabled, dt)
            changing = (self.grips.propose(self.hands, self.actual, base, candidate, dt,
                                           now - self.robot_time + self.feedback_age_at_receive)
                        if self.enabled and self.finger else {})
            if not active and not changing:
                if self.enabled:
                    self.message = '保持中，中指控制离合' + ('，食指控制夹爪' if self.finger else '，夹爪只读')
                else:
                    self.message = '仅预览，可握住手柄检查方向'
                return
            self.ik_ms = (time.monotonic() - now) * 1000.
            # Sample the endpoint and both measured/commanded midpoints, as in 2.0.
            checks = [self.scene_check(candidate)]
            for origin in (self.actual, base):
                if origin is base and base == self.actual:
                    continue
                checks.append(self.scene_check({n: (origin[n] + candidate[n]) / 2 for n in NAMES}))
            self.pending = (now, self.input_time, self.robot_time, candidate, velocity, active, changing, checks)
            if not active and changing.keys() == {'left'}:
                # Do not wait another timer period after all checks pass.
                # Arm and right-hand command batches retain their existing timing.
                work = self.pending
                for future in checks:
                    future.add_done_callback(lambda _, pending=work: self.finish_left(pending))
        except Exception as exc:
            self.pause(f'已暂停，{exc}')
            self.get_logger().warning(self.message, throttle_duration_sec=1.)

    def publish_status(self):
        now = time.monotonic()
        connected = now - self.input_time < FRESH and len(self.hands) == 2
        issue = '' if self.enabled else self.start_issue(now)
        ready = not self.enabled and not issue
        mode = 'VR' if self.enabled else ('PREVIEW' if self.mode == 'preview' else 'HOLD')
        if self.home:
            mode = 'HOMING'
        if now - self.robot_time >= FRESH:
            mode = 'DISCONNECTED'
        report = dict(time=time.time(), connected=connected, enabled=self.enabled, ready=ready,
                      age_ms=(now-self.input_time)*1000. if self.input_time else None,
                      robot_mode=mode, simulation=self.mode == 'simulate', message=self.message,
                      last_pause=self.last_pause, start_issue=issue, tracking_hold=self.enabled and self.blocked,
                      grippers=bool(self.finger), homed=self.home_done and self.mode != 'preview',
                      grips={s: h.grip for s, h in self.hands.items()},
                      triggers={s: h.trigger for s, h in self.hands.items()},
                      frames=self.sequence, iterations=self.iterations, mapping_scale=self.follow.scale,
                      ik_ms=self.ik_ms, check_ms=self.check_ms)
        if self.finger:
            state = self.grips.status(self.hands if connected else {},
                                      self.actual if now - self.robot_time < FRESH else {}, now)
            report['gripper_state'] = state
            # Keep a time series after returning home or shutting down. This
            # runs on the 10 Hz status timer, outside the driver write loop.
            sample = dict(time=report['time'], frame=self.sequence, enabled=self.enabled,
                          tracking_hold=report['tracking_hold'], scene_ms=round(self.check_ms, 2),
                          left_advance_mm=round(self.grips.left_advance * 1000, 3), **state)
            try:
                with (self.log_dir / 'grippers.jsonl').open('a', encoding='utf-8') as out:
                    out.write(json.dumps(sample, separators=(',', ':')) + '\n')
            except OSError as exc:
                self.get_logger().warning(f'夹爪反馈记录失败 {exc}', throttle_duration_sec=5.)
        if self.actual and not self.pending and (not self.home or self.home.phase != 'moving'):
            self.show(self.actual)
        raw = json.dumps(report, ensure_ascii=False)
        self.status.publish(String(data=raw))
        tmp = self.log_dir / 'control.tmp'
        tmp.write_text(raw)
        tmp.replace(self.log_dir / 'control.json')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['real', 'preview', 'simulate'], required=True)
    parser.add_argument('--scale', type=float, default=.5)
    parser.add_argument('--grippers', action='store_true')
    parser.add_argument('--urdf', type=Path, required=True)
    parser.add_argument('--log-dir', type=Path, required=True)
    args = parser.parse_args()
    # The terminal and ros2 launch may both send SIGINT. Finish cleanup only once.
    running = True
    def stop(*_):
        nonlocal running
        running = False
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = Controller(args)
    try:
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)
        while running and rclpy.ok():
            executor.spin_once(timeout_sec=.025)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
