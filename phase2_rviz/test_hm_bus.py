"""Offline only. Simulated CAN descriptors are pipes. Never bind a CAN socket."""
from collections import deque
import json
import os
from pathlib import Path
import socket
import struct
import threading
import time
import unittest

import hm_bus as bus

def synthetic_trace():
    # Fixed protocol vectors let a clean clone test the decoder without a
    # robot or a private capture. Include both signed limits and midpoints.
    registers, samples = {}, {}
    for ch in ('can1', 'can0'):
        registers[ch], samples[ch] = {}, {}
        for i in range(1, 9):
            kind, ratio, vmax, tmax = ((1, 9, 45, 54) if i <= 2 else
                                       (2, 36, 8, 28) if i <= 4 else (3, 10, 30, 10))
            registers[ch][str(i)] = dict(type=kind, gr=ratio, p_max=12.5, v_max=vmax,
                                         t_max=tmax, status=[dict(hex=f'{i:02x}7fff7ff7ff1818')])
            rows = samples[ch][str(i)] = []
            for k in range(100):
                pos, torque = round(k * 65535 / 99), round((99 - k) * 4095 / 99)
                rows.append(dict(hex=f'{i:02x}{pos:04x}7ff{torque:03x}1818',
                                 q_rad=25. * pos / 65535 - 12.5, tau=tmax * (2. * torque / 4095 - 1.)))
    return dict(registers=registers, samples=samples)


TRACE = (json.loads(Path(os.environ['HM_TEST_TRACE']).read_text())
         if os.environ.get('HM_TEST_TRACE') else synthetic_trace())
FC = bytes.fromhex('ff ff ff ff ff ff ff fc')
FD = bytes.fromhex('ff ff ff ff ff ff ff fd')
MIT_ZERO = bytes.fromhex('7f ff 7f f0 00 00 07 ff')


class SimBus:
    def __init__(self, ch):
        self.ch = ch
        self.reg = TRACE['registers'][ch]
        self.r, self.w = os.pipe2(os.O_NONBLOCK)
        self.queue = deque()
        self.sent = []
        self.on = set()
        self.bad_profile = self.drop = self.fault = self.stuck = None
        self.torque_raw = {}
        self.fail_fc = self.no_mit = self.broken = self.fc_reply = False

    def close(self):
        os.close(self.r)
        os.close(self.w)

    def fileno(self):
        return self.r

    def push(self, i, data, flags=0):
        self.queue.append((struct.pack('=IBB2x64s', 16+i, 8, 1, data), [], flags, None))
        os.write(self.w, b'x')

    def recvmsg(self, size):
        os.read(self.r, 1)
        return self.queue.popleft()

    def send(self, pkt):
        if self.broken:
            raise OSError("bus offline")
        aid, size, brs, payload = struct.unpack('=IBB2x64s', pkt)
        assert size == 8 and brs == 1 and payload[8:] == bytes(56)
        data = payload[:8]
        self.sent.append((aid, data))
        i = data[0] if aid == 0x7ff else aid
        entry = self.reg[str(i)]
        if aid == 0x7ff and data[2] == 0x33:
            rid = data[3]
            key = {13:'type', 20:'gr', 21:'p_max', 22:'v_max', 23:'t_max'}[rid]
            v = entry[key] + int(i == self.bad_profile)
            self.push(i, data[:4] + struct.pack('<i' if rid == 13 else '<f', v))
            return len(pkt)
        if aid == 0x7ff:
            assert data == bytes([i, 0, 0xcc, 0, 0, 0, 0, 0])
        elif data == FC:
            self.on.add(i)
            if i == self.fail_fc:
                raise OSError('FC write failed')
            if not self.fc_reply:
                return len(pkt)
        elif data == FD:
            if i != self.stuck:
                self.on.discard(i)
            return len(pkt)
        else:
            assert data == MIT_ZERO and i in self.on
            if self.no_mit or i == self.drop:
                return len(pkt)
        b = bytearray.fromhex(entry['status'][0]['hex'])
        if i in self.torque_raw:
            code = self.torque_raw[i]
            b[4] = (b[4] & 0xf0) | (code >> 8)
            b[5] = code & 0xff
        if i in self.on:
            b[0] |= 0xa0 if i == self.fault else 0x10
        self.push(i, b)
        return len(pkt)


class TestHM(unittest.TestCase):
    def setUp(self):
        self.a, self.b = SimBus('can1'), SimBus('can0')
        self.addCleanup(self.a.close)
        self.addCleanup(self.b.close)
        self.socks = {self.a: 'can1', self.b: 'can0'}
        self.stop = threading.Event()
        self.worker = bus.ZeroTorque(self.socks, self.stop)

    def start_ok(self):
        end = time.monotonic() + .5
        while time.monotonic() < end and not self.stop.is_set():
            if self.worker.poll() is not None:
                return
            time.sleep(.002)
        self.fail("No handoff to RViz")

    def test_zero_command_encoding(self):
        for i in bus.IDS:
            cmd = int.from_bytes(bus.ZERO[i][8:16], 'big')
            self.assertEqual((cmd>>48, cmd>>36 & 4095, cmd>>24 & 4095,
                              cmd>>12 & 4095, cmd & 4095), (32767, 2047, 0, 0, 2047))

    def test_status_samples(self):
        count = 0
        for s, ch in self.socks.items():
            for n, rows in TRACE['samples'][ch].items():
                for val in rows:
                    s.push(int(n), bytes.fromhex(val['hex']))
                    i, state, q, tau = bus._status(s, ch)
                    self.assertEqual((i, state), (int(n), 0))
                    self.assertAlmostEqual(q, val['q_rad'], delta=.000006)
                    self.assertAlmostEqual(tau, val['tau'], delta=.000006)
                    count += 1
        self.assertEqual(count, 1600)

    def test_read_only_and_profile(self):
        q, tau = bus.read_disabled(self.socks)
        self.assertEqual((len(q), len(tau)), (16, 16))
        for s in self.socks:
            self.assertEqual([a for a, _ in s.sent], [0x7ff]*8)
            self.assertTrue(all(d[2] == 0xcc for _, d in s.sent))
        bus.check_profiles(self.socks)
        self.b.bad_profile = 5
        with self.assertRaisesRegex(RuntimeError, 'register'):
            bus.check_profiles(self.socks)
        self.assertTrue(all(a == 0x7ff for s in self.socks for a, _ in s.sent))

    def test_already_enabled(self):
        self.b.on.add(3)
        with self.assertRaisesRegex(RuntimeError, 'expected state 0'):
            bus.read_disabled(self.socks)
        self.assertTrue(all(a == 0x7ff for s in self.socks for a, _ in s.sent))

    def test_standby_torque_is_telemetry_only(self):
        self.b.torque_raw[4] = 2040
        self.assertEqual(len(bus.preflight(self.socks)), 16)
        _, tau = bus.read_disabled(self.socks)
        self.assertAlmostEqual(tau[11], -.102564, places=5)
        self.assertTrue(all(a == 0x7ff for s in self.socks for a, _ in s.sent))

    def test_normal_and_optional_fc_reply(self):
        self.a.fc_reply = True
        with self.worker.running():
            self.start_ok()
            time.sleep(.025)
            self.assertEqual(len(self.worker.poll()[0]), 16)
        for s in self.socks:
            self.assertFalse(s.on)
            for i in bus.IDS:
                frames = [d for a, d in s.sent if a == i]
                self.assertEqual(frames[0], FC)
                self.assertEqual(frames[-1], FD)
                self.assertGreaterEqual(len(frames), 4)
                self.assertTrue(all(d == MIT_ZERO for d in frames[1:-1]))

    def test_fc_ack_alone_insufficient(self):
        self.a.fc_reply = self.a.no_mit = True
        with self.assertRaises(TimeoutError), self.worker.running():
            self.stop.wait(.2)
        self.assertIsNone(self.worker.latest)
        self.assertFalse(self.a.on or self.b.on)

    def test_partial_startup(self):
        self.a.fail_fc = 3
        with self.assertRaisesRegex(OSError, 'FC write'), self.worker.running():
            self.stop.wait(.2)
        self.assertFalse(self.a.on or self.b.on)
        self.assertIn((3, FD), self.a.sent)
        self.assertNotIn((3, FC), self.b.sent)
        self.assertNotIn((4, FC), self.a.sent)

    def test_fault(self):
        self.a.fault = 4
        with self.assertRaisesRegex(RuntimeError, '0xa'), self.worker.running():
            self.stop.wait(.2)
        self.assertFalse(self.a.on or self.b.on)

    def test_j4_torque_does_not_interrupt_zero_commands(self):
        # can1 ID 4 reported +0.103 Nm during manual movement.
        self.a.torque_raw[4] = 2055
        with self.worker.running():
            self.start_ok()
            self.assertAlmostEqual(self.worker.poll()[1][3], .102564, places=5)
            self.assertFalse(self.stop.wait(.03))
            self.assertGreaterEqual(self.a.sent.count((4, MIT_ZERO)), 3)
            self.assertNotIn((4, FD), self.a.sent)
        self.assertTrue(self.worker.standby_confirmed)
        self.assertFalse(self.a.on or self.b.on)

    def test_delayed_feedback_checks_state_only(self):
        self.a.push(4, bytes.fromhex('14 80 00 7f f8 07 19 19'))
        bus._drain(self.a, 'can1', check=True)
        self.a.push(4, bytes.fromhex('a4 80 00 7f f8 07 19 19'))
        with self.assertRaisesRegex(RuntimeError, 'unsafe state 0xa'):
            bus._drain(self.a, 'can1', check=True)

    def test_lost_motor(self):
        with self.assertRaisesRegex(TimeoutError, 'can0:7'), self.worker.running():
            self.start_ok()
            self.b.drop = 7
            self.stop.wait(.2)
        self.assertFalse(self.a.on or self.b.on)

    def test_one_stuck(self):
        with self.assertRaisesRegex(RuntimeError, r"\['can0:4'\]"), self.worker.running():
            self.start_ok()
            self.b.stuck = 4
        self.assertEqual(self.b.on, {4})
        self.assertEqual(self.b.sent.count((4, FD)), 3)
        self.assertFalse(self.a.on)

    def test_disconnected_bus(self):
        with self.assertRaisesRegex(RuntimeError, '未确认失能'), self.worker.running():
            self.start_ok()
            self.a.broken = True
            self.stop.wait(.2)
        self.assertFalse(self.b.on)
        self.assertFalse(self.worker.standby_confirmed)

    def test_duplicate_controller(self):
        with self.assertRaisesRegex(RuntimeError, 'local process'), self.worker.running():
            self.start_ok()
            self.a.push(1, bytes(8), socket.MSG_DONTROUTE)
            self.stop.wait(.2)
        self.assertFalse(self.a.on or self.b.on)

    def test_viewer_stalled(self):
        with self.assertRaisesRegex(TimeoutError, 'heartbeat'), self.worker.running():
            self.start_ok()
            self.stop.wait(.6)
        self.assertFalse(self.a.on or self.b.on)

    def test_interrupt(self):
        with self.assertRaises(KeyboardInterrupt), self.worker.running():
            self.start_ok()
            raise KeyboardInterrupt
        self.assertFalse(self.a.on or self.b.on)


if __name__ == '__main__':
    unittest.main()
