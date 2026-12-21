"""Checks stage1_bench.py without hardware:  python test_stage1_bench.py

A fake RS02 answers with the real CAN frames, through both kinds of CANable: a serial one (slcan, over
a local socket) and a candleLight one (a fake USB device). Like the real motor, it lets go if the PC is
silent for longer than the CAN timeout, so a control loop that stalls fails these tests.
"""
import contextlib
import io
import os
import queue
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

import stage1_bench as sb


class FakeRS02:
    def __init__(self, motor_id=3, drop_every=0, fault_after=None):
        self.id, self.drop_every, self.fault_after = motor_id, drop_every, fault_after
        self.m = sb.SimLink(0.0, 17.0, bar=False)
        self.n, self.last, self.gaps, self.times, self.timed_out = 0, None, [], [], False

    def status(self):
        s = self.m._st()
        arb = (2 << 24) | ((2 if self.m.on else 0) << 22) | (self.id << 8) | sb.HOST_ID
        enc = lambda x, r: max(0, min(65535, round((x / r + 1) * 0x7FFF)))
        return arb, struct.pack(">HHHH", enc(s["q"], sb.P_MAX), enc(s["dq"], sb.V_MAX), enc(s["tau"], sb.T_MAX), round(s["temp"] * 10))

    def handle(self, arb, data):
        """One frame in, the reply frame (or None) out."""
        kind, extra, dest, now = arb >> 24, (arb >> 8) & 0xFFFF, arb & 0xFF, sb.clock()
        if dest != self.id:
            return None
        limit = self.m.p["canTimeout"] / 20000
        if self.m.on and limit and self.last and now - self.last > limit:
            self.m.on, self.timed_out = False, True
        gap, self.last = now - (self.last or now), now
        names = {i: (n, f) for n, (i, f) in sb.PARAMS.items()}
        if kind == sb.T_GET_ID:
            return (self.id << 8) | 0xFE, bytes(range(8))
        if kind == sb.T_ENABLE:
            self.m.enable()
        elif kind == sb.T_STOP:
            self.m.disable()
        elif kind == sb.T_ZERO:
            self.m.set_zero()
        elif kind == sb.T_READ:
            n, f = names[struct.unpack("<H", data[:2])[0]]
            v = self.m.read(n)
            return (sb.T_READ << 24) | (self.id << 8) | sb.HOST_ID, data[:4] + struct.pack(f, v if f == "<f" else int(v))
        elif kind == sb.T_WRITE:
            n, f = names[struct.unpack("<H", data[:2])[0]]
            self.m.write(n, struct.unpack(f, data[4:])[0])
        elif kind == sb.T_REPORT:
            return None
        elif kind == sb.T_MIT:
            self.n += 1
            self.gaps.append(gap)
            self.times.append(now)
            if self.fault_after and self.n > self.fault_after:
                return (sb.T_FAULT << 24) | (self.id << 8) | sb.HOST_ID, struct.pack("<LL", 1 << 3, 0)
            if self.drop_every and self.n % self.drop_every == 0:
                return None
            q, dq, kp, kd = struct.unpack(">HHHH", data)
            d = lambda u, r: (u / 0x7FFF - 1) * r
            self.m.mit(d(q, sb.P_MAX), kp / 65535 * sb.KP_MAX, kd / 65535 * sb.KD_MAX, d(dq, sb.V_MAX), d(extra, sb.T_MAX))
        return self.status()


class SerialCanable:
    """Stock CANable firmware: text lines, 'T' + 8 hex id + length + data. Unplugs itself after `die_after` control frames."""

    def __init__(self, motor, die_after=None):
        self.motor, self.die_after = motor, die_after
        self.srv = socket.create_server(("127.0.0.1", 0))
        self.channel = "socket://127.0.0.1:%d" % self.srv.getsockname()[1]
        threading.Thread(target=self.serve, daemon=True).start()

    def serve(self):
        c, _ = self.srv.accept()
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        buf = b""
        with c, contextlib.suppress(OSError):
            while chunk := c.recv(4096):
                *lines, buf = (buf + chunk).split(b"\r")
                for l in lines:
                    if l[:1] != b"T":
                        c.sendall(b"\r")
                        continue
                    reply = self.motor.handle(int(l[1:9], 16), bytes.fromhex(l[10:].decode()))
                    out = b"Z\r"
                    if reply:
                        out += b"T%08X8%s\r" % (reply[0], reply[1].hex().upper().encode())
                    c.sendall(out)
                    if self.die_after and self.motor.n >= self.die_after:
                        c.close()
                        return

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.srv.close()


class CandleCanable:
    """candleLight firmware as pyusb sees it: 24-byte frames with a timestamp, and an echo of every frame sent."""
    idVendor, idProduct, channel = 0x1D50, 0x606F, "0"

    def __init__(self, motor):
        self.motor, self.q = motor, queue.Queue()

    def reset(self): pass
    def is_kernel_driver_active(self, _): return False

    def ctrl_transfer(self, kind, req, *a):
        if kind == 0xC1 and req == 4:                           # features (hardware timestamp), 48 MHz clock, timing limits
            return struct.pack("<10I", 0x10, 48_000_000, 1, 16, 1, 8, 4, 1, 1024, 1)

    def write(self, ep, data):
        echo, can_id, dlc = struct.unpack("<IIB", bytes(data[:9]))
        self.q.put(bytes(data[:20]).ljust(20, b"\0") + bytes(4))
        reply = self.motor.handle(can_id & 0x1FFFFFFF, bytes(data[12:12 + dlc]))
        if reply:
            self.q.put(struct.pack("<IIBBBB8sI", 0xFFFFFFFF, reply[0] | 0x80000000, 8, 0, 0, 0, reply[1], 0))

    def read(self, ep, size, timeout):
        import usb.core
        try:
            return self.q.get(timeout=timeout / 1000)
        except queue.Empty:
            raise usb.core.USBError("timed out")

    def __enter__(self):
        self.p = mock.patch("can.interfaces.gs_usb._find_gs_usb_devices", lambda *a, **k: [self])
        self.p.start()
        return self

    def __exit__(self, *_):
        self.p.stop()


def run(*args):
    """Runs the script as if from the command line, in a scratch folder. Returns what it printed."""
    out, here = io.StringIO(), os.getcwd()
    with tempfile.TemporaryDirectory() as d:
        os.chdir(d)
        try:
            with mock.patch.object(sys, "argv", ["stage1_bench.py", *map(str, args)]), contextlib.redirect_stdout(out):
                try:
                    sb.main()
                except SystemExit as e:
                    print(e.code)
        finally:
            os.chdir(here)
    return out.getvalue()


class ThroughAdapter:
    adapter = None

    def go(self, *args, motor=None, **kw):
        motor = motor or FakeRS02()
        with self.adapter(motor, **kw) as ad:
            return run(*args, "--channel", ad.channel), motor

    def test_scan_and_info(self):
        out, _ = self.go("scan")
        self.assertIn("Motor at ID 3", out)
        out, _ = self.go("info", "--id", 3)
        self.assertRegex(out, r"VBUS +48\.")

    def test_step_keeps_its_rate(self):
        out, m = self.go("step", "--id", 3)
        self.assertIn("Ended: done", out)
        self.assertFalse(m.timed_out, "the loop went silent for longer than the motor's CAN timeout")
        control = [t for t in m.times if t < m.times[0] + 2.4]
        rate = (len(control) - 1) / (control[-1] - control[0])
        print(f"\n  {self.adapter.__name__}: {rate:.0f} Hz, longest gap {1000 * max(m.gaps):.1f} ms", file=sys.stderr)
        self.assertGreater(rate, 185)
        self.assertEqual(m.m.p["canTimeout"], 0)
        self.assertFalse(m.m.on)

    def test_dropped_replies_are_survived(self):
        out, m = self.go("damp", "--id", 3, "--seconds", 1, motor=FakeRS02(drop_every=20))
        self.assertIn("Ended: done", out)

    def test_fault_stops_the_test(self):
        out, m = self.go("damp", "--id", 3, "--seconds", 3, motor=FakeRS02(fault_after=100))
        self.assertIn("motor fault: overvoltage", out)
        self.assertFalse(m.m.on)

    def test_wrong_id(self):
        out, _ = self.go("damp", "--id", 9)
        self.assertIn("No reply from motor 9", out)

    def test_ctrl_c_damps_then_disables(self):
        t = threading.Timer(1.0, signal.raise_signal, [signal.SIGINT])
        t.start()
        out, m = self.go("damp", "--id", 3, "--seconds", 20)
        self.assertIn("stopped by Ctrl-C", out)
        self.assertIn("Logged", out)
        self.assertFalse(m.m.on)


class Serial(ThroughAdapter, unittest.TestCase):
    adapter = SerialCanable

    def test_unplugged_mid_test(self):
        out, m = self.go("damp", "--id", 3, "--seconds", 5, die_after=100)
        self.assertRegex(out, "Ended: .*(adapter|missed)")
        self.assertIn("Logged", out)


class CandleLight(ThroughAdapter, unittest.TestCase):
    adapter = CandleCanable


class FindingTheAdapter(unittest.TestCase):
    def pick(self, ports, candles=(), channel=None):
        P = [types.SimpleNamespace(device=d, vid=v, pid=p, description="USB Serial") for d, v, p in ports]
        with mock.patch("serial.tools.list_ports.comports", lambda: P), \
             mock.patch("can.interfaces.gs_usb._find_gs_usb_devices", lambda *a, **k: list(candles)), \
             mock.patch("os.path.exists", lambda p: False), contextlib.redirect_stdout(io.StringIO()):
            return sb.pick_adapter(channel)

    def test_serial_canable_is_found_beside_the_robstride_adapter(self):
        self.assertEqual(self.pick([("COM3", 0x1A86, 0x7523), ("COM7", 0xAD50, 0x60C4)]), ("slcan", "COM7"))

    def test_candlelight_is_found(self):
        self.assertEqual(self.pick([("COM1", None, None)], ["dev"]), ("gs_usb", "0"))

    def test_robstride_adapter_alone_is_explained(self):
        with self.assertRaisesRegex(sb.LinkError, "COM3.*Motor Studio only"):
            self.pick([("COM3", 0x1A86, 0x7523)])

    def test_two_adapters_ask_for_a_choice(self):
        with self.assertRaisesRegex(sb.LinkError, "--channel COM7"):
            self.pick([("COM7", 0xAD50, 0x60C4)], ["dev"])

    def test_channel_names(self):
        for given, want in {"COM5": "slcan", "0": "gs_usb", "can0": "socketcan", "/dev/ttyACM0": "slcan"}.items():
            self.assertEqual(self.pick([], channel=given), (want, given))


    def test_a_stalled_loop_would_be_noticed(self):
        real, m = sb.SimLink.mit, FakeRS02()

        def slow(self, *a, **k):
            time.sleep(0.06)                                    # longer than the motor's 50 ms patience
            return real(self, *a, **k)
        with mock.patch.object(sb.SimLink, "mit", slow), SerialCanable(m) as ad:
            out = run("damp", "--id", 3, "--seconds", 1, "--channel", ad.channel)
        self.assertNotIn("Ended: done", out)
        self.assertTrue(m.timed_out)


@unittest.skipUnless(sb.WINDOWS, "Windows only")
class RealConsole(unittest.TestCase):
    """Opens a real console window, because output captured by a test runner has none."""

    def console(self, code):
        with tempfile.TemporaryDirectory() as d:
            res = os.path.join(d, "result.txt")
            pre = (f"import sys, os, ctypes, threading, time; sys.path.insert(0, {os.path.dirname(os.path.abspath(sb.__file__))!r}); "
                   f"os.chdir({d!r}); k = ctypes.WinDLL('kernel32')\ndef say(t): open({res!r}, 'a').write(str(t) + '\\n')\n")
            subprocess.run([sys.executable, "-c", pre + code], creationflags=subprocess.CREATE_NEW_CONSOLE, timeout=40)
            if not os.path.exists(res):
                return ""
            with open(res) as f:
                return f.read()

    def test_clicking_the_window_cannot_freeze_a_test(self):
        out = self.console("""
import stage1_bench as sb
from ctypes import wintypes
k.GetStdHandle.restype = ctypes.c_void_p
k.GetConsoleMode.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32)]
k.SetConsoleMode.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
h, m = k.GetStdHandle(-10 & 0xFFFFFFFF), ctypes.c_uint32()
k.SetConsoleMode(h, 0x1F7 | 0x80)                               # click-to-select on, as in a classic console
k.GetConsoleMode(h, ctypes.byref(m)); say(('before', bool(m.value & 0x40)))
sb.prepare_windows()
k.GetConsoleMode(h, ctypes.byref(m)); say(('during', bool(m.value & 0x40)))
import atexit; atexit._run_exitfuncs()
k.GetConsoleMode(h, ctypes.byref(m)); say(('after', bool(m.value & 0x40)))
""")
        self.assertEqual(out.split("\n")[:3], ["('before', True)", "('during', False)", "('after', True)"])

    def test_real_ctrl_c(self):
        out = self.console("""
import stage1_bench as sb, glob
sys.argv = ['x', 'damp', '--sim', '--seconds', '20']
t0 = time.time()
threading.Timer(1.5, lambda: k.GenerateConsoleCtrlEvent(0, 0)).start()
sb.main()
say(('seconds', round(time.time() - t0), 'csv', len(glob.glob('*.csv'))))
""")
        self.assertRegex(out, r"'seconds', [23], 'csv', 1")


if __name__ == "__main__":
    unittest.main(verbosity=2)
