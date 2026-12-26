"""Index triggers are independent of the two middle-finger arm clutches."""
import xml.etree.ElementTree as ET

from .calibrate import MIN_SPAN_RAD, MAX_SPAN_RAD
from .follow import FINGERS, SIDES

STROKE = .044
SPEED = {'left': .256, 'right': .160}  # one finger, m/s


def opening(trigger):
    return STROKE * min(1., max(0., trigger))


class Grips:
    def __init__(self, real_urdf=None):
        self.calibrated = real_urdf is not None
        if real_urdf is not None:
            # Use the exact snapshot loaded by ros2_control, never re-read a
            # calibration file that may have changed since launch.
            params = {p.get('name'): p.text for p in
                      ET.fromstring(real_urdf).findall('ros2_control/hardware/param')}
            for s in SIDES:
                span = abs(float(params[s + '_open']) - float(params[s + '_closed']))
                if not MIN_SPAN_RAD <= span <= MAX_SPAN_RAD:
                    raise ValueError(f'{s} 夹爪标定行程无效')
        self.held = {}
        self.sent = dict.fromkeys(SIDES, 0)
        self.peak = dict.fromkeys(SIDES, 0.)
        self.live_peak = dict.fromkeys(SIDES, 0.)
        self.pressed_without_value = dict.fromkeys(SIDES, 0)
        self.reset()

    def reset(self):
        # Require a fresh trigger movement after startup, A, pause or disconnect.
        # An untouched trigger must not close a gripper that was left open.
        self.engaged = set()
        self.lag = {}

    def observe(self, hands, live):
        # Retain short presses between 10 Hz status updates and across A/pause.
        for side, hand in hands.items():
            self.peak[side] = max(self.peak[side], hand.trigger)
            if live:
                self.live_peak[side] = max(self.live_peak[side], hand.trigger)
            if hand.index_pressed and hand.trigger == 0.:
                self.pressed_without_value[side] += 1

    def pickup(self, side, measured):
        # On the real right hand, a slow first squeeze from mid-stroke must
        # not command a close before the trigger reaches the current opening.
        if self.calibrated and side == 'right':
            return min(STROKE, max(0., measured))
        return 0.

    def can_pickup(self, side, trigger, measured):
        return trigger > .05 and opening(trigger) >= self.pickup(side, measured)

    def commit(self, side, target):
        self.engaged.add(side)
        self.held[side] = target
        self.sent[side] += 1

    def status(self, hands, actual, now):
        def percent(m):
            return round(100. * max(0., m) / STROKE, 2) if m is not None else None

        report = {}
        for s in SIDES:
            q, measured = self.held.get(s), actual.get(FINGERS[s])
            engaged = s in self.engaged
            # Diagnose a persistent gap with little motion. Contact with an
            # object is also possible, so never increase effort on this signal.
            if not engaged or q is None or measured is None or abs(q - measured) < .0015:
                self.lag.pop(s, None)
            elif s not in self.lag or abs(measured - self.lag[s][1]) >= .0005:
                self.lag[s] = (now, measured)
            report[s] = dict(trigger=hands[s].trigger if s in hands else None,
                             peak=self.peak[s], live_peak=self.live_peak[s],
                             pressed_without_value=self.pressed_without_value[s],
                             engaged=engaged, sent=self.sent[s], command_pct=percent(q),
                             feedback_pct=percent(measured),
                             lagging=s in self.lag and now - self.lag[s][0] >= .5)
            if self.calibrated and s == 'right' and not engaged and measured is not None:
                report[s]['pickup_pct'] = percent(max(.05 * STROKE, self.pickup(s, measured)))
        return report

    def propose(self, hands, actual, base, candidate, dt):
        changing = {}
        for side, hand in hands.items():
            n = FINGERS[side]
            measured = actual[n]
            before = self.held.get(side, measured)
            base[n] = candidate[n] = before
            goal = opening(hand.trigger)
            taking_over = side not in self.engaged
            if taking_over and not self.can_pickup(side, hand.trigger, measured):
                continue
            # Ramp from feedback on pickup or when reversing across a stalled
            # finger. Otherwise keep advancing all the way to the trigger goal.
            crossing = (goal - measured) * (before - measured) <= 0.
            q = measured if taking_over or crossing else before
            step = min(.025, dt) * SPEED[side]
            if self.calibrated and side == 'right' and measured <= 1e-8 and goal > q >= .05 * STROKE:
                step *= .5
            target = q + max(-step, min(step, goal - q))
            if abs(target - before) < 1e-8:
                # No publish is needed to pick up at the current opening.
                # Changing targets engage only after a successful scene check.
                if taking_over and (dt > 0. or abs(goal - before) < 1e-8):
                    self.engaged.add(side)
                continue
            candidate[n] = target
            changing[side] = (q, goal)
        return changing
