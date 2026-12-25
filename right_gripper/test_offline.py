"""Fake CAN-FD with a pipe for select(). Never creates a CAN socket."""
from collections import deque
import contextlib
import io
import os
from pathlib import Path
import signal
import socket
import struct
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from right_gripper import test as app
from phase2_rviz import hm_bus as bus

POINTS = dict(closed=-.07801174944686018, open=-1.1526283665217054)


class Motor:
    def __init__(self):
        self.r, self.w = os.pipe()
        self.inbox = deque()
        self.trace = []
        self.q = -.04063
        self.enabled = False
        self.bad_register = self.jam = self.reverse = self.drop = self.fail_fc = False
        self.ignore_disable = self.fc_reply = self.wrong_id = self.fault = False
        self.no_zero = self.interrupt = False

    def fileno(self):
        return self.r

    def close(self):
        os.close(self.r)
        os.close(self.w)

    def push(self, data, flags=0):
        self.inbox.append((bus._frame(0x18, data), [], flags, None))
        os.write(self.w, b'x')

    def recvmsg(self, _):
        if not self.inbox:
            raise BlockingIOError
        os.read(self.r, 1)
        return self.inbox.popleft()

    def status(self, state):
        raw = round((self.q + 12.5) * 65535 / 25)
        self.push(bytes([state * 16 + (7 if self.wrong_id else 8)]) +
                  raw.to_bytes(2, 'big') + bytes.fromhex('7ff7ff1818'))

    def send(self, frame):
        aid, dlc, brs, data = struct.unpack('=IBB2x64s', frame)
        assert dlc == 8 and brs == 1 and data[8:] == bytes(56)
        self.trace.append(frame)
        if aid == 0x7ff:
            assert data[0] == 8 and data[1] == 0 and data[4:8] == bytes(4)
            if data[2] == 0x33:
                reg = data[3]
                value = {13:3, 20:10., 21:12.5, 22:30., 23:10.}[reg]
                self.push(data[:4] + struct.pack('<i' if reg == 13 else '<f', value + self.bad_register))
            else:
                assert data[2:4] == b'\xcc\0'
                self.status(int(self.enabled))
            return 72
        assert aid == 8
        if frame == bus.ENABLE[8]:
            self.enabled = True
            if self.fail_fc:
                raise OSError('lost enable acknowledgement')
            if self.fc_reply:
                self.status(0)
        elif frame == bus.DISABLE[8]:
            if self.ignore_disable:
                self.ignore_disable -= 1
            else:
                self.enabled = False
        elif frame == bus.ZERO[8]:
            assert self.enabled
            if not self.no_zero:
                self.status(1)
        else:
            assert self.enabled
            if self.interrupt:
                self.interrupt = False
                os.kill(os.getpid(), signal.SIGINT)
            if self.drop:
                return 72
            v = int.from_bytes(data[:8], 'big')
            assert (v >> 36 & 4095, v >> 12 & 4095, v & 4095) == (2047, 81, 2047)
            assert 24 <= (v >> 24 & 4095) <= 36
            ref = (v >> 48) * 25 / 65535 - 12.5
            assert abs(ref - self.q) < .1005
            if self.reverse:
                self.q += .04
            elif not self.jam:
                self.q = ref
            self.status(9 if self.fault else 1)
        return 72


class TestRight(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.step = staticmethod(app.native_stepper())

    def setUp(self):
        self.motor = Motor()
        self.addCleanup(self.motor.close)
        self.s = app.RightOnly(self.motor)
        self.rows = []
        self.clock = 10.
        def advance(dt):
            self.clock += dt
        # Only replace the app's clock. CAN cleanup uses real select deadlines.
        from types import SimpleNamespace
        fake = SimpleNamespace(monotonic=lambda:self.clock, sleep=advance)
        for context in (patch.object(app, 'time', fake), contextlib.redirect_stdout(io.StringIO())):
            context.__enter__()
            self.addCleanup(context.__exit__, None, None, None)

    def move(self, goal=1.):
        return app.move(self.s, POINTS, self.step, goal, self.rows)

    def check_off(self):
        self.assertFalse(self.s.armed)
        self.assertFalse(self.motor.enabled)
        self.assertEqual(self.motor.trace[-2:], [bus.DISABLE[8], bus.READS[8]])

    def test_read_only_never_sends_control(self):
        app.preflight(self.s, POINTS)
        self.assertEqual(self.motor.trace, [*app.QUERIES.values(), bus.READS[8]])
        with self.assertRaises(RuntimeError):
            self.s.send(bus.ENABLE[8])

    def test_rejects_every_other_motor_and_writes(self):
        self.s.armed = True
        for i in range(1, 8):
            for cmd in (bus.ENABLE, bus.DISABLE, bus.ZERO, bus.READS):
                with self.assertRaises(RuntimeError):
                    self.s.send(cmd[i])
        for frame in (bus._frame(8, b'\xff'*7+b'\xfe'), bus._frame(8, bytes(8)),
                      bus._frame(0x7ff, bytes.fromhex('0800550900000000'))):
            with self.assertRaises(RuntimeError):
                self.s.send(frame)
        self.assertFalse(self.motor.trace)

    def test_open_partial_full_close_and_each_time_standby(self):
        self.motor.fc_reply = True
        for goal in [.20, 1., .50, 0.]:
            self.rows.clear()
            q0 = self.motor.q
            self.assertIn('已到达', self.move(goal))
            self.assertAlmostEqual(self.rows[0][3], q0, delta=.0004)
            self.assertAlmostEqual(app.fraction(self.motor.q, POINTS), goal, delta=.002)
            self.check_off()
        self.assertEqual(self.motor.trace.count(bus.ENABLE[8]), 4)

    def test_jammed_drops_to_standby_both_directions(self):
        self.motor.jam = True
        for start, goal in [(-.04063,1.),(-.68,0.)]:
            self.rows.clear()
            self.motor.q = start
            self.assertIn('受阻', self.move(goal))
            self.assertLess(self.rows[-1][0], .38)
            self.check_off()

    def test_progress_beyond_working_endpoints_counts_until_motion_stops(self):
        # Approach the working range for 0.2 s, then stall just outside it.
        # The displayed percentage never changes during either movement.
        self.motor.jam = True
        for start, goal, displayed, delta in [(-.04063, .2, 0., -.0016),
                                                (-1.19, .8, 1., .0016)]:
            with self.subTest(goal=goal):
                self.rows.clear()
                self.motor.q = start
                def slow_step(*args):
                    if 1 <= len(self.rows) <= 20:
                        self.motor.q += delta
                    return self.step(*args)
                result = app.move(self.s, POINTS, slow_step, goal, self.rows)
                self.assertIn('受阻', result)
                self.assertTrue(all(row[5] == displayed for row in self.rows))
                self.assertAlmostEqual(self.rows[-1][6] - self.rows[0][6], delta * 20, delta=.0004)
                self.assertIn('变化 ' + ('-' if delta < 0 else '+'), app.motion_summary(self.rows))
                self.assertGreater(self.rows[-1][0], .50)
                self.assertLess(self.rows[-1][0], .58)
                self.check_off()

    def test_manual_open_beyond_margin_never_enables(self):
        self.motor.q = -1.2476157778286403
        with self.assertRaisesRegex(RuntimeError, '71.48°'):
            self.move(.8)
        self.assertTrue(set(self.motor.trace) <= app.READ_ONLY)
        self.assertFalse(self.motor.enabled)

    def test_active_faults_and_interrupt_always_disable(self):
        for name, exc in [('fail_fc',OSError),('no_zero',TimeoutError),('drop',TimeoutError),
                          ('fault',RuntimeError),('reverse',RuntimeError),('interrupt',KeyboardInterrupt)]:
            with self.subTest(name=name):
                self.motor.q = -.04063
                setattr(self.motor, name, True)
                with self.assertRaises(exc):
                    self.move()
                setattr(self.motor, name, False)
                self.check_off()

    def test_bad_preflight_does_not_enable_or_disable(self):
        for name in ['bad_register', 'wrong_id', 'enabled']:
            setattr(self.motor, name, True)
            with self.assertRaises(RuntimeError):
                self.move()
            setattr(self.motor, name, False)
        self.assertTrue(set(self.motor.trace) <= app.READ_ONLY)

    def test_busy_bus_aborts_before_any_output(self):
        self.motor.push(bytes(8),socket.MSG_DONTROUTE)
        with self.assertRaises(RuntimeError):
            self.move()
        self.assertFalse(self.motor.trace)

    def test_retry_standby_and_report_failure(self):
        self.motor.ignore_disable = 1
        self.move(.15)
        self.assertEqual(self.motor.trace.count(bus.DISABLE[8]), 2)
        self.check_off()
        self.motor.ignore_disable = 3
        with self.assertRaisesRegex(RuntimeError, '未确认失能'):
            self.move(.40)
        self.assertEqual(self.motor.trace.count(bus.DISABLE[8]), 5)
        self.assertFalse(self.s.armed)

    def test_same_target_and_invalid_input_never_enable(self):
        self.assertIn('未使能', self.move(0.))
        for x in [float('nan'), -.01, 1.01]:
            with self.assertRaises(ValueError):
                self.move(x)
        self.assertTrue(set(self.motor.trace) <= app.READ_ONLY)


if __name__ == '__main__':
    unittest.main()
