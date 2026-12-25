"""CAN-FD for the two phase-1 HM buses. No generic motion or register-write API."""
import contextlib
from pathlib import Path
import select
import socket
import struct
import threading
import time

SOURCES = (("can1", "left", 1), ("can0", "right", -1))
IDS = range(1, 9)
# type, reduction, velocity and torque ranges read back on BOTH arms in phase 1.
PROFILE = {i: (1, 9, 45, 54) if i <= 2 else (2, 36, 8, 28) if i <= 4
           else (3, 10, 30, 10) for i in IDS}


def _frame(can_id, data):
    return struct.pack("=IBB2x64s", can_id, 8, 1, data)  # CAN-FD, BRS


READS = {i: _frame(0x7ff, bytes([i, 0, 0xcc, 0, 0, 0, 0, 0])) for i in IDS}
ENABLE = {i: _frame(i, b'\xff' * 7 + b'\xfc') for i in IDS}
DISABLE = {i: _frame(i, b'\xff' * 7 + b'\xfd') for i in IDS}
# HM V1.06 MIT: p=0, v=0, Kp=Kd=0, torque_ff=0. Truncate the signed midpoints.
# Eight zero BYTES would request maximum NEGATIVE torque. 0xFE changes the encoder zero.
ZERO = {i: _frame(i, bytes.fromhex('7f ff 7f f0 00 00 07 ff')) for i in IDS}
PERIOD = .010
VIEWER_TIMEOUT = .30


def connect(ch):
    root = Path("/sys/class/net") / ch
    if (root / "operstate").read_text().strip() != "up" or int((root / "mtu").read_text()) != 72:
        raise RuntimeError(f"{ch} must already be UP in CAN-FD mode")
    sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        sock.bind((ch,))
        sock.setblocking(False)
        return sock
    except BaseException:
        sock.close()
        raise


def _send(s, packet):
    if s.send(packet) != len(packet):
        raise OSError("Short CAN write")


def _receive(s):
    frame, _, flags, _ = s.recvmsg(72)
    if flags & socket.MSG_DONTROUTE:
        raise RuntimeError("Another local process is transmitting on CAN")
    if len(frame) != 72:
        raise RuntimeError("Unexpected non-FD bus traffic")
    aid, length = struct.unpack_from("=IB", frame)
    if length != 8 or aid - 16 not in IDS:
        raise RuntimeError(f"Unexpected CAN frame {aid:#x} length {length}")
    return aid - 16, frame[8:16]


def _status(s, channel):
    i, b = _receive(s)
    if b[0] & 15 != i:
        raise RuntimeError(f"{channel} ID {i}: invalid feedback {b.hex()}")
    q = int.from_bytes(b[1:3], "big") * (25.0 / 65535) - 12.5
    raw = ((b[4] & 15) << 8) | b[5]
    # Feedback torque is telemetry only; it does not change the zero command.
    tau = (raw * 2 / 4095 - 1) * PROFILE[i][3]
    return i, b[0] >> 4, q, tau


def _collect(sockets, ids, enabled, *, entering=False):
    """Require a reply from each requested motor. FC replies alone do not start the viewer."""
    waiting = {(s, i) for s in sockets for i in ids}
    data = {}
    end = time.monotonic() + .020
    while waiting:
        remaining = end - time.monotonic()
        if remaining <= 0:
            break
        ready = select.select(list(sockets), [], [], remaining)[0]
        if not ready:
            break
        for s in ready:
            ch = sockets[s]
            i, state, q, tau = _status(s, ch)
            if entering and state == 0 and (s, i) in waiting:
                continue  # some firmware replies to FC before entering run mode
            if state != int(enabled):
                raise RuntimeError(f"{ch} ID {i}: expected state {int(enabled)}, got {state:#x}")
            if (s, i) in waiting:
                data[ch, i] = (q, tau)
                waiting.remove((s, i))
    if waiting:
        missing = ', '.join(f'{sockets[s]}:{i}' for s, i in waiting)
        raise TimeoutError(f"No fresh motor feedback from {missing}")
    return data


def _ordered(data):
    return tuple(zip(*(data[ch, i] for ch, _, _ in SOURCES for i in IDS)))


def read_disabled(sockets):
    data = {}
    for i in IDS:
        for s in sockets:
            _send(s, READS[i])
        data.update(_collect(sockets, [i], False))
    return _ordered(data)


def check_profiles(sockets):
    """Read only. Refuse to enable anything unless all 16 match the tested HM mapping."""
    for i, (kind, ratio, speed, torque) in PROFILE.items():
        for rid, value in ((13, kind), (20, ratio), (21, 12.5), (22, speed), (23, torque)):
            prefix = bytes([i, 0, 0x33, rid])
            packet = _frame(0x7ff, prefix + bytes(4))
            for s in sockets:
                _send(s, packet)
            for s, ch in sockets.items():
                if not select.select([s], [], [], .025)[0]:
                    raise TimeoutError(f"{ch} ID {i}: register {rid} timed out")
                motor, data = _receive(s)
                expected = prefix + struct.pack("<i" if rid == 13 else "<f", value)
                if motor != i or data != expected:
                    raise RuntimeError(f"{ch} ID {i}: unexpected HM register {rid}, aborting")


def preflight(sockets):
    check_profiles(sockets)
    q, _ = read_disabled(sockets)
    return q


def _drain(s, ch, *, check):
    # Bound the work even if an unrelated transmitter continuously fills the bus.
    for _ in range(64):
        try:
            if check:
                i, state, _, tau = _status(s, ch)
                if state != 1:
                    raise RuntimeError(f"{ch} ID {i}: unsafe state {state:#x}, {tau:+.3f} Nm")
            else:
                s.recvmsg(72)
        except BlockingIOError:
            return
    raise RuntimeError(f"{ch}: unexpected continuous traffic")


def _standby(sockets, attempted):
    """Send FD on both buses first. A dead bus must not prevent cleanup on the other."""
    pending = set(attempted)
    for _ in range(3):
        for s, i in sorted(pending, key=lambda p: p[1]):
            try:
                _send(s, DISABLE[i])
            except OSError:
                continue
        time.sleep(.006)
        for s, ch in sockets.items():
            ids = [i for i in IDS if (s, i) in pending]
            if not ids:
                continue
            try:
                _drain(s, ch, check=False)
                queried = set()
                for i in ids:
                    try:
                        _send(s, READS[i])
                        queried.add(i)
                    except OSError:
                        continue
                end = time.monotonic() + .025
                while queried and time.monotonic() < end:
                    if not select.select([s], [], [], max(0., end - time.monotonic()))[0]:
                        break
                    i, state, _, _ = _status(s, ch)
                    if i in queried and state == 0:
                        queried.remove(i)
                        pending.remove((s, i))
            except (OSError, RuntimeError, ValueError):
                continue
        if not pending:
            return
    missing = sorted(f'{sockets[s]}:{i}' for s, i in pending)
    raise RuntimeError(f"未确认失能，请保持支撑并立即安全断电！未确认的电机 {missing}")


class ZeroTorque:
    """Keep periodic output independent of ROS, RViz and file I/O, with a viewer heartbeat."""
    def __init__(self, sockets, stop, interrupted=lambda: False):
        self.sockets = sockets
        self.stop = stop
        self.interrupted = interrupted
        self.latest = None
        self.error = None
        self.attempted = []
        self.standby_confirmed = False
        self.heartbeat = time.monotonic()

    def _check(self):
        if self.stop.is_set() or self.interrupted():
            raise InterruptedError("Stopping")
        if time.monotonic() - self.heartbeat > VIEWER_TIMEOUT:
            raise TimeoutError("Viewer heartbeat lost")

    def _control(self):
        try:
            for i in IDS:
                for s in self.sockets:
                    self._check()
                    self.attempted.append((s, i))
                    _send(s, ENABLE[i])
                    _send(s, ZERO[i])
                _collect(self.sockets, [i], True, entering=True)
            # Discard optional mode acknowledgements before requiring a full MIT response cycle.
            time.sleep(.002)
            while not self.stop.is_set():
                self._check()
                start = time.monotonic()
                for s, ch in self.sockets.items():
                    _drain(s, ch, check=True)
                for i in IDS:
                    for s in self.sockets:
                        _send(s, ZERO[i])
                result = _ordered(_collect(self.sockets, IDS, True))
                self.latest = (time.monotonic(), result)
                self.stop.wait(max(0, start + PERIOD - time.monotonic()))
        except InterruptedError as exc:
            if not self.stop.is_set() and not self.interrupted():
                self.error = exc
        except BaseException as exc:
            self.error = exc
        finally:
            self.stop.set()
            if self.attempted:
                try:
                    _standby(self.sockets, self.attempted)
                    self.standby_confirmed = True
                except BaseException as exc:
                    self.error = exc

    @contextlib.contextmanager
    def running(self):
        thread = threading.Thread(target=self._control, name="hm-zero-command")
        self.heartbeat = time.monotonic()
        thread.start()
        try:
            yield self
        finally:
            self.stop.set()
            thread.join()
            if self.standby_confirmed:
                total = len(self.attempted)
                print(f'{total}/{total} 已确认失能（待机）')
            if self.error is not None:
                raise self.error

    def poll(self):
        self.heartbeat = time.monotonic()
        latest = self.latest
        if latest is None:
            return None
        stamp, data = latest
        if self.heartbeat - stamp > .06:
            raise TimeoutError("Motor feedback stale")
        return data
