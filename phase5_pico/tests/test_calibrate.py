"""Offline only. The real HM decoder uses fake channels that accept reads only."""

import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

from openarm_vr import calibrate as cal


class Channel:
    def __init__(self, bus):
        self.bus = bus
        self.response = None
        self.registers = set()
        self.position = 0.
        self.closed = self.active = self.wrong_profile = False
        self.noise = iter(())

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.closed = True

    def send(self, packet):
        can_id, length, flags, buf = struct.unpack("=IBB2x64s", packet)
        if can_id != 0x7ff or length != 8 or flags != 1 or buf[4:] != bytes(60):
            raise AssertionError("Non-read CAN packet")
        i, reserved, op, rid = buf[:4]
        if reserved != 0 or i not in self.bus.IDS:
            raise AssertionError("Unexpected HM address")
        if op == 0x33:
            kind, ratio, speed, torque = self.bus.PROFILE[i]
            value = {13: kind, 20: ratio, 21: 12.5, 22: speed, 23: torque}[rid]
            self.registers.add((i, rid))
            if self.wrong_profile and i == 8 and rid == 23:
                value += 1
            reply = buf[:4] + struct.pack("<i" if rid == 13 else "<f", value)
        elif op == 0xcc and rid == 0:
            position = self.position + next(self.noise, 0.) if i == 8 else 0.
            raw = round((position + 12.5) * 65535 / 25)
            status = i | (0x10 if self.active and i == 8 else 0)
            reply = bytes([status]) + raw.to_bytes(2, "big") + bytes.fromhex("7f f7 ff 20 20")
        else:
            raise AssertionError("Only status and profile queries are permitted")
        self.response = struct.pack("=IBB2x64s", i + 16, 8, 1, reply)
        return len(packet)

    def recvmsg(self, size):
        data, self.response = self.response, None
        return data, [], 0, None


class CalibrationTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "grippers.json"
        self.enterContextCompat(patch("socket.socket", side_effect=AssertionError("No real sockets")))
        self.bus = cal._load_bus()
        self.channels = {name: Channel(self.bus) for name in ("can1", "can0")}
        self.bus.connect = self.channels.__getitem__
        self.enterContextCompat(patch("time.sleep"))
        self.enterContextCompat(patch("builtins.print"))
        self.enterContextCompat(patch("select.select", side_effect=lambda r, w, x, t:
                                      ([s for s in r if s.response is not None], [], [])))

    def enterContextCompat(self, patcher):
        patcher.start()
        self.addCleanup(patcher.stop)

    def measure(self, unstable=False):
        actions = iter([("左", "闭合", "can1", -.05), ("左", "张开", "can1", -1.21),
                        ("右", "闭合", "can0", -.08), ("右", "张开", "can0", .79)])

        def prompt(message):
            label, action, name, position = next(actions)
            self.assertIn(label, message)
            self.assertIn(action, message)
            channel = self.channels[name]
            channel.position = position
            channel.noise = iter(([0.04] if unstable else [0.004]) + [0.] * 14)
            return ""

        cal.calibrate(self.path, self.bus, prompt)

    def test_opposite_directions_medians_and_all_profiles_read(self):
        self.measure()
        values = cal.load_calibration(self.path)
        for side, closed, opened in (("left", -.05, -1.21), ("right", -.08, .79)):
            self.assertAlmostEqual(values[side]["closed"], closed, delta=.0002)
            self.assertAlmostEqual(values[side]["open"], opened, delta=.0002)
        for ch in self.channels.values():
            self.assertTrue(ch.closed)
            self.assertEqual(ch.registers, {(i, r) for i in range(1, 9) for r in (13, 20, 21, 22, 23)})

    def test_active_motor_and_mismatched_profile_abort_before_prompt(self):
        for attr in ("active", "wrong_profile"):
            with self.subTest(attr=attr):
                setattr(self.channels["can0"], attr, True)
                with self.assertRaises(RuntimeError):
                    cal.calibrate(self.path, self.bus, lambda _: self.fail("Should fail preflight"))
                self.assertFalse(self.path.exists())
                setattr(self.channels["can0"], attr, False)
                for ch in self.channels.values():
                    ch.response = None

    def test_unstable_and_cancel_keep_existing_file(self):
        self.path.write_text("previous")
        with self.assertRaisesRegex(ValueError, "不稳定"):
            self.measure(unstable=True)
        with self.assertRaisesRegex(ValueError, "取消"):
            cal.calibrate(self.path, self.bus, lambda _: "cancel")
        self.assertEqual(self.path.read_text(), "previous")

    def test_invalid_feedback(self):
        for q, tau in [([0.] * 15, [0.] * 16), ([0.] * 15 + [float("nan")], [0.] * 16),
                       ([0.] * 16, [float("inf")] * 16), ([0.] * 15 + [2.2], [0.] * 16)]:
            with patch.object(self.bus, "read_disabled", return_value=(q, tau)):
                with self.assertRaises(ValueError):
                    cal._read(self.bus, {})

    def test_loader_fails_closed_on_invalid_or_missing_data(self):
        with self.assertRaises(FileNotFoundError):
            cal.load_calibration(self.path)
        self.measure()
        good = self.path.read_text()
        for key, value in [("version", True), ("version", 2), ("model", "DM"), ("unit", "deg"),
                           ("grippers", {}), ("grippers", {"left": {"closed": 0, "open": 1}})]:
            self.path.write_text(json.dumps({**json.loads(good), key: value}))
            with self.assertRaises(ValueError):
                cal.load_calibration(self.path)
        for v in [True, None, "0.9", float("inf"), float("nan"), 2.1, -.06, 1.9]:
            obj = json.loads(good)
            obj["grippers"]["left"]["open"] = v
            self.path.write_text(json.dumps(obj))
            with self.assertRaises(ValueError):
                cal.load_calibration(self.path)
        self.path.write_text(good.replace('"version": 1', '"version": 1, "version": 1'))
        with self.assertRaises(ValueError):
            cal.load_calibration(self.path)


if __name__ == "__main__":
    unittest.main()
