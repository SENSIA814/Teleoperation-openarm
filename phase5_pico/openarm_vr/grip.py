"""Index triggers are independent of the two middle-finger arm clutches."""
import xml.etree.ElementTree as ET

from .calibrate import MIN_SPAN_RAD, MAX_SPAN_RAD
from .follow import FINGERS, SIDES

STROKE = .044
SPEED = {'left': .064, 'right': .040}  # one finger, m/s
# Mirror hm::Gripper::target. The driver independently enforces this in raw
# motor radians, even if the encoder is outside the displayed working stroke.
MOTOR_LEAD_RAD = .10


def opening(trigger):
    return STROKE * min(1., max(0., trigger))


class Grips:
    def __init__(self, real_urdf=None):
        self.calibrated = real_urdf is not None
        self.lead = dict.fromkeys(SIDES, .002)  # uncalibrated GenericSystem only
        if real_urdf is not None:
            # Use the exact snapshot loaded by ros2_control, never re-read a
            # calibration file that may have changed since launch.
            params = {p.get('name'): p.text for p in
                      ET.fromstring(real_urdf).findall('ros2_control/hardware/param')}
            for s in SIDES:
                span = abs(float(params[s + '_open']) - float(params[s + '_closed']))
                if not MIN_SPAN_RAD <= span <= MAX_SPAN_RAD:
                    raise ValueError(f'{s} 夹爪标定行程无效')
                self.lead[s] = STROKE * MOTOR_LEAD_RAD / span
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
        self.left_previous = None
        self.left_motion = self.left_advance = 0.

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
            return min(STROKE, max(measured, self.held.get(side, measured)))
        return 0.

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

    def left_lookahead(self, measured, command, goal, dt, feedback_age):
        # Only compensate one 100 Hz sample of observed travel. The hardware
        # still bounds its reference against the latest raw motor encoder.
        previous, motion = self.left_previous, self.left_motion
        self.left_previous = measured
        self.left_motion = 0.
        if (not self.calibrated or previous is None or not .005 <= dt <= .020
                or not 0. <= feedback_age <= .020 or abs(goal - command) <= self.lead['left']):
            return 0.
        step = measured - previous
        if step * (goal - command) <= 0. or step * (command - measured) <= 0.:
            return 0.
        self.left_motion = step
        if step * motion <= 0.:
            return 0.
        return min(abs(step), abs(motion), SPEED['left'] * .010)

    def propose(self, hands, actual, base, candidate, dt, feedback_age=0.):
        changing = {}
        for side, hand in hands.items():
            n = FINGERS[side]
            q = self.held.get(side, actual[n])
            base[n] = candidate[n] = q
            goal = opening(hand.trigger)
            if side not in self.engaged:
                if hand.trigger <= .05 or goal < self.pickup(side, actual[n]):
                    continue
                self.engaged.add(side)
            # Avoid building up a large target behind a stalled finger.
            step = min(.025, dt) * SPEED[side]
            # The motor can still be moving before the calibrated 0% point.
            # Ease the last part of this first opening ramp into the lead
            # limit instead of saturating the command in about 100 ms.
            if self.calibrated and side == 'right' and actual[n] <= 1e-8 and goal > q >= .05 * STROKE:
                step *= .5
            # Clip the last fractional step. Discarding a whole step made
            # breakaway torque dependent on the ROS timer's jitter.
            lead = self.lead[side]
            if side == 'left':
                self.left_advance = self.left_lookahead(actual[n], q, goal, dt, feedback_age)
                lead += self.left_advance
            high = max(0., actual[n] + lead - q)
            low = min(0., actual[n] - lead - q)
            delta = max(-step, low, min(step, high, goal - q))
            if abs(delta) < 1e-8:
                continue
            candidate[n] = q + delta
            changing[side] = goal
        return changing
