"""Synchronized V1.0 arm return. No gripper targets are sent along this path."""
import math

from .follow import JOINTS, SIDES, NAMES

READY = {name: math.pi / 2 if i == 4 else 0.
         for side in SIDES for i, name in enumerate(JOINTS[side], 1)}


def max_error(positions):
    return max(abs(positions[n] - v) for n, v in READY.items())


def duration(distance):
    # Peak speed/acceleration of a quintic with zero endpoint derivatives.
    return max(1., 1.875 * distance / .4, math.sqrt(10 / math.sqrt(3) * distance / .5))


class Home:
    """Preflight the entire joint segment, then check each setpoint before publication."""
    def __init__(self, now, startup):
        self.startup = startup
        self.phase = 'wait'
        self.deadline = now + (12. if startup else 1.)
        self.pending = []
        self.stable = 0

    def cancel(self, client):
        for f in self.pending:
            if not f.done():
                client.remove_pending_request(f)
        self.pending.clear()

    def sample(self, fraction):
        q = self.origin.copy()
        for n, goal in READY.items():
            q[n] += (goal - q[n]) * fraction
        return q

    def begin(self, actual, held, now):
        self.origin = {**actual, **held}
        self.seconds = duration(max_error(self.origin))
        self.deadline = now + self.seconds * 2 + 6.
        self.phase = 'preflight'
        # Check the bridge from feedback to the latched command as well as
        # the command path, including the measured posture and both endpoints.
        bridge = max(abs(actual[n] - self.origin[n]) for n in READY)
        count = math.ceil(bridge / .03)
        self.samples = [{n: actual[n] + (self.origin[n]-actual[n])*i/count for n in NAMES}
                        for i in range(count)]
        count = max(1, math.ceil(max_error(self.origin) / .03))
        self.samples.extend(self.sample(i/count) for i in range(count + 1))
        self.elapsed = 0.

    def tick(self, node, now):
        if now > self.deadline:
            raise TimeoutError('屈肘动作超时，确认反馈和工作区后按 A 重试')
        if not self.startup and not node.healthy(now):
            raise ValueError('手柄或机械臂断开，已停止回位')
        if not node.robot_ready(now):
            if self.phase == 'wait':
                node.message = '等待重力补偿和控制器就绪，即将自动屈肘'
                return False
            raise ValueError('反馈、控制器或场景服务丢失，已停止回位')
        if self.phase == 'wait':
            self.begin(node.actual, node.follow.command, now)
        if self.phase == 'settle':
            if node.robot_time > self.last_feedback:
                self.last_feedback = node.robot_time
                self.stable = self.stable + 1 if max_error(node.actual) <= math.radians(4.) else 0
            node.message = f'等待屈肘到位，最大偏差 {math.degrees(max_error(node.actual)):.1f}°'
            return self.stable >= 5
        if self.pending:
            if now - self.sent > .1:
                raise TimeoutError('屈肘场景检查超时')
            if not all(f.done() for f in self.pending):
                return False
            for f in self.pending:
                if not f.result().valid:
                    raise ValueError('屈肘路径未通过 MoveIt 检查，保持当前目标')
            self.pending.clear()
            if self.phase == 'moving':
                node.send_arms(self.candidate, SIDES)
                node.follow.command.update({n: self.candidate[n] for n in READY})
                node.show(self.candidate)
                if self.elapsed >= self.seconds:
                    self.phase = 'settle'
                    self.last_feedback = node.robot_time
                    self.deadline = now + 3.
                    return False
        self.sent = now
        if self.samples:
            node.message = '正在检查双臂屈肘路径'
            for _ in range(min(6, len(self.samples))):
                self.pending.append(node.scene_check(self.samples.pop(0)))
            return False
        if self.phase == 'preflight':
            self.phase, self.last = 'moving', now
        self.elapsed = min(self.seconds, self.elapsed + min(.02, now - self.last))
        self.last = now
        u = self.elapsed / self.seconds
        self.candidate = self.sample(u**3 * (10. + u * (-15. + 6. * u)))
        node.message = f'双臂屈肘中 {u:.0%}，夹爪保持'
        self.pending.append(node.scene_check(self.candidate))
        self.pending.append(node.scene_check({n: (node.actual[n]+self.candidate[n])*.5 for n in NAMES}))
        return False
