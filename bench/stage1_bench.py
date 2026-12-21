#!/usr/bin/env python3
"""Stage 1 one-joint bench for the Catcher arm: one RobStride 02 on a CANable. Windows, Linux or Mac.

Talks RobStride's private CAN protocol (the motor's factory default) directly through
python-can, using the frame layouts in the RS02 user manual (section 4.1) and the same
scaling as RobStride's robstride-dynamics SDK. Every test runs the motor in operation-control
(MIT) mode at a fixed rate, logs time, command, position, velocity, torque and temperature
to CSV, and ends with half a second of pure damping before torque off. Ctrl-C does the same;
a second Ctrl-C aborts at once.

Windows: see WINDOWS.md. The CANable is found by itself, with its stock (slcan) or candleLight firmware.
  py -m pip install -r requirements.txt
  py stage1_bench.py ports
Linux, candleLight firmware:
  pip install -r requirements.txt
  sudo ip link set can0 up type can bitrate 1000000 && sudo ip link set can0 txqueuelen 1000

  python stage1_bench.py ports                         # list the CAN adapters this computer can see
  python stage1_bench.py scan                          # find the motor (new ones are often ID 127)
  python stage1_bench.py info   --id 3
  python stage1_bench.py zero   --id 3                 # zero here, -pi..pi convention, save
  python stage1_bench.py damp   --id 3                 # pure damping: feel it by hand
  python stage1_bench.py step   --id 3 --amp 0.5       # bar off: step response
  python stage1_bench.py sweep  --id 3 --amp 0.5 --hz 1   # bar off
  python stage1_bench.py speed  --id 3 --vmax 40       # bar off: no-load speed
  python stage1_bench.py limitcheck --id 3             # does limit_torque cap MIT torque?
  python stage1_bench.py hold   --id 3 --seconds 20    # bar + weight on, level: holding torque
  python stage1_bench.py torque --id 3 --nm 3          # constant torque for the luggage-scale check
  python stage1_bench.py sweep  --id 3 --hz 0.5 --load-nm 5.9   # loaded, gravity feed-forward
  python stage1_bench.py heat   --id 3 --minutes 10

Add --sim to any test to run it against a simulated motor (no hardware needed).
Angles are radians at the motor output, measured from the position when the test starts.
"""
import argparse
import atexit
import csv
import math
import os
import queue
import re
import signal
import struct
import sys
import threading
import time

WINDOWS = sys.platform == "win32"

# ---- limits that keep a first test survivable -------------------------------------------
TORQUE_LIMIT = 6.0        # N·m, written to limit_torque (0x700B); RS02 rated 6, peak 17
CAN_TIMEOUT_MS = 50       # the motor drops to reset mode if the PC stops talking this long
TEMP_ABORT_C = 80.0       # stop any test here; the motor's own trip is 135 °C
RANGE_RAD = 1.6           # soft travel limit either side of the start position
RATE_HZ = 200
MAX_MISSED = 5            # consecutive missed replies before a test stops
HOST_ID = 0xFD

# ---- RobStride private protocol, RS02 scaling (manual 4.1; SDK table.py) ----------------
P_MAX, V_MAX, T_MAX, KP_MAX, KD_MAX = 4 * math.pi, 44.0, 17.0, 500.0, 5.0
T_GET_ID, T_MIT, T_STATUS, T_ENABLE, T_STOP, T_ZERO = 0, 1, 2, 3, 4, 6
T_READ, T_WRITE, T_FAULT, T_SAVE, T_REPORT = 17, 18, 21, 22, 24
PARAMS = {  # index, struct format of the 4-byte value
    "run_mode": (0x7005, "<bxxx"), "limit_torque": (0x700B, "<f"), "mechPos": (0x7019, "<f"),
    "mechVel": (0x701B, "<f"), "VBUS": (0x701C, "<f"), "canTimeout": (0x7028, "<L"),
    "zero_sta": (0x7029, "<Bxxx"),
}
MODES = {0: "reset", 1: "calibration", 2: "run"}
STATUS_BITS = {16: "undervoltage", 17: "overcurrent", 18: "over-temperature",
               19: "encoder fault", 20: "stall/overload", 21: "uncalibrated"}
FAULT_BITS = {0: "over-temperature", 1: "driver chip", 2: "undervoltage", 3: "overvoltage",
              4: "phase B overcurrent", 5: "phase C overcurrent", 7: "encoder uncalibrated",
              8: "hardware ID", 9: "position init", 14: "stall", 16: "phase A overcurrent"}


clock = time.perf_counter     # time.monotonic only ticks every 15.6 ms on Windows before Python 3.13


def prepare_windows():
    """Make a Windows PC steady enough for a 200 Hz loop. Everything is undone when the script ends."""
    import ctypes
    k32, winmm = ctypes.WinDLL("kernel32"), ctypes.WinDLL("winmm")
    k32.GetStdHandle.restype = k32.GetCurrentProcess.restype = ctypes.c_void_p
    k32.GetConsoleMode.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32)]
    k32.SetConsoleMode.argtypes = k32.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    k32.SetThreadExecutionState.argtypes = [ctypes.c_uint32]
    winmm.timeBeginPeriod(1)                                    # 1 ms sleeps instead of 15.6 ms
    atexit.register(winmm.timeEndPeriod, 1)
    k32.SetPriorityClass(k32.GetCurrentProcess(), 0x80)         # high priority
    k32.SetThreadExecutionState(0x80000001)                     # don't go to sleep during a long test
    # In the classic console, clicking the window freezes the program until a key is pressed. Mid-test
    # that would silence the PC and the motor would let go of the bar, so turn click-to-select off.
    h, mode = k32.GetStdHandle(-10 & 0xFFFFFFFF), ctypes.c_uint32()
    if k32.GetConsoleMode(h, ctypes.byref(mode)):
        k32.SetConsoleMode(h, (mode.value & ~0x40) | 0x80)
        atexit.register(k32.SetConsoleMode, h, mode.value | 0x80)


def u16(x, r):
    return max(0, min(0xFFFF, int((x / r + 1.0) * 0x7FFF)))


class Fault(RuntimeError):
    pass


class LinkError(RuntimeError):
    """The CAN adapter can't be opened, or stopped sending or receiving."""


# ---- finding and opening the CAN adapter -------------------------------------------------
SLCAN_USB = {(0xAD50, 0x60C4): "CANable, stock slcan firmware", (0x16D0, 0x117E): "CANable 2.0, stock slcan firmware",
             (0x0483, 0x5740): "STM32 serial device, probably a CANable clone with slcan firmware"}
CH340_VID = 0x1A86        # RobStride's own debug adapter uses this chip, and speaks a different protocol


def usb_ready():
    """pyusb needs the libusb library; on Windows it comes from the libusb-package module."""
    try:
        import libusb_package
        libusb_package.get_libusb1_backend()        # pyusb keeps it for every later call
    except ImportError:
        pass


def find_adapters():
    """[(interface, channel, description)] for adapters this script can use, and [text] for the rest."""
    good, other = [], []
    try:
        usb_ready()
        from can.interfaces import gs_usb
        for i, _ in enumerate(gs_usb._find_gs_usb_devices() if hasattr(gs_usb, "_find_gs_usb_devices")
                              else gs_usb.GsUsb.scan()):
            good.append(("gs_usb", str(i), "CANable, candleLight firmware"))
    except Exception as e:                          # library missing, or no libusb: the serial kind may still work
        other.append(f"candleLight adapters not checked ({type(e).__name__}: {e})")
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            if (p.vid, p.pid) in SLCAN_USB:
                good.append(("slcan", p.device, SLCAN_USB[p.vid, p.pid]))
            elif p.vid == CH340_VID:
                other.append(f"{p.device}: CH340 serial chip. If this is RobStride's debug adapter, use it with Motor Studio only.")
            elif p.vid is not None:
                other.append(f"{p.device}: {p.description}. If this is your CANable, add --channel {p.device}")
    except ImportError:
        other.append("serial ports not checked: run  pip install -r requirements.txt")
    return good, other


def pick_adapter(channel):
    """Turn --channel into (interface, channel). Without one: can0 on Linux if it is up, else search."""
    if channel is None:
        if os.path.exists("/sys/class/net/can0"):
            return "socketcan", "can0"
        good, other = find_adapters()
        if len(good) == 1:
            print(f"Using {good[0][2]} ({good[0][1]})")
            return good[0][:2]
        if good:
            raise LinkError("More than one CAN adapter found. Pick one with --channel:\n" +
                            "\n".join(f"  --channel {c}   {d}" for _, c, d in good))
        raise LinkError("No CANable found. Is it plugged in, with a data cable (not charge-only)?" +
                        "".join(f"\n  {o}" for o in other))
    if channel.isdigit():
        return "gs_usb", channel
    if re.fullmatch(r"v?can\d+", channel):
        return "socketcan", channel
    return "slcan", channel                         # COM5, /dev/ttyACM0, /dev/cu.usbmodem...


def open_bus(channel=None):
    import can
    interface, channel = pick_adapter(channel)
    try:
        if interface == "gs_usb":
            usb_ready()
            return can.Bus(interface=interface, channel=int(channel), bitrate=1_000_000)
        if interface == "slcan":
            bus = can.Bus(interface=interface, channel=channel, bitrate=1_000_000, sleep_after_open=0.3)
            bus.serialPortOrig.timeout = 0.02       # returns as soon as a byte arrives; this is only the idle wait
            # write() already waits for the data to go. On Windows flush() can add a 50 ms sleep, and the
            # motor stops listening after 50 ms of silence.
            bus.serialPortOrig.flush = lambda: None
            return bus
        return can.Bus(interface=interface, channel=channel)
    except Exception as e:
        tip = {"slcan": "Close any other program using the port, such as Motor Studio, and check the number with 'ports'.",
               "gs_usb": "Unplug the CANable, plug it back in and close other CAN programs.",
               "socketcan": "Bring it up: sudo ip link set can0 up type can bitrate 1000000"}[interface]
        raise LinkError(f"Can't open the CAN adapter ({interface} {channel}): {e}\n{tip}") from e


class Link:
    """One RS02 on a CAN bus. Every request drops stale frames first and then waits only for the
    reply type it expects from this motor, so stray or late frames can't shift later replies.
    A type-21 fault frame raises Fault.

    A thread does the receiving. Asking a USB adapter "anything there?" costs at least 1 ms and up
    to 16 ms on Windows; looking in a queue costs nothing, so the control loop keeps its rate."""

    def __init__(self, bus, motor_id):
        import can
        self.can, self.bus, self.id = can, bus, motor_id
        self.rx, self.error, self.closing = queue.SimpleQueue(), None, False
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()

    def _read_loop(self):
        while not self.closing:
            try:
                f = self.bus.recv(0.05)
            except Exception as e:                  # unplugged: hand it to the main thread
                self.error = e
                self.rx.put(None)
                return
            if f is not None and f.is_rx and f.is_extended_id and not f.is_error_frame:
                self.rx.put(f)

    def close(self):
        self.closing = True
        self.reader.join(1.0)
        self.bus.shutdown()

    def _drain(self):
        try:
            while True:
                self.rx.get_nowait()
        except queue.Empty:
            pass

    def _send(self, ctype, extra, data=bytes(8), motor_id=None):
        arb = (ctype << 24) | ((extra & 0xFFFF) << 8) | (motor_id or self.id)
        if self.error:
            raise LinkError(f"the CAN adapter stopped responding ({self.error})")
        try:
            self.bus.send(self.can.Message(arbitration_id=arb, is_extended_id=True, data=data))
        except (self.can.CanError, OSError) as e:
            raise LinkError(f"the CAN adapter can't send ({e}). Either it was unplugged, or nothing on the bus is "
                            "answering: check motor power, CAN_H/CAN_L and the 120 Ω resistors") from e

    def _wait(self, want, timeout, motor_id=None):
        end = clock() + timeout
        while (left := end - clock()) > 0:
            try:
                f = self.rx.get(timeout=left)
            except queue.Empty:
                break
            if f is None:
                raise LinkError(f"the CAN adapter stopped responding ({self.error})")
            ctype, src = (f.arbitration_id >> 24) & 0x1F, (f.arbitration_id >> 8) & 0xFF
            if src != (motor_id or self.id):
                continue
            if ctype == T_FAULT:
                fault, warn = struct.unpack("<LL", bytes(f.data))
                names = [n for b, n in FAULT_BITS.items() if fault >> b & 1] or [f"0x{fault:x}"]
                raise Fault("motor fault: " + ", ".join(names) + (" (warning: hot)" if warn & 1 else ""))
            if ctype == want:
                return f
        return None

    def xfer(self, ctype, extra, data, want, timeout=0.05):
        self._drain()
        self._send(ctype, extra, data)
        return self._wait(want, timeout)

    @staticmethod
    def decode(f):
        x = (f.arbitration_id >> 8) & 0xFFFF
        flags = [n for b, n in STATUS_BITS.items() if f.arbitration_id >> b & 1]
        p, v, t, temp = struct.unpack(">HHHH", bytes(f.data))
        return dict(q=(p / 0x7FFF - 1) * P_MAX, dq=(v / 0x7FFF - 1) * V_MAX, tau=(t / 0x7FFF - 1) * T_MAX,
                    temp=temp * 0.1, mode=MODES.get((f.arbitration_id >> 22) & 3, "?"), flags=flags, id=x & 0xFF)

    def status_cmd(self, ctype, data=bytes(8), timeout=0.1):
        f = self.xfer(ctype, HOST_ID, data, T_STATUS, timeout)
        return self.decode(f) if f else None

    def enable(self):
        return self.status_cmd(T_ENABLE)

    def disable(self, clear_fault=False):
        return self.status_cmd(T_STOP, bytes([1 if clear_fault else 0]) + bytes(7))

    def set_zero(self):
        return self.status_cmd(T_ZERO, bytes([1]) + bytes(7))

    def save(self):
        return self.status_cmd(T_SAVE, bytes(range(1, 9)))

    def report_off(self):
        self._drain(); self._send(T_REPORT, HOST_ID, bytes([1, 2, 3, 4, 5, 6, 0, 0]))
        time.sleep(0.02); self._drain()

    def read(self, name):
        idx, fmt = PARAMS[name]
        f = self.xfer(T_READ, HOST_ID, struct.pack("<HHL", idx, 0, 0), T_READ, 0.1)
        if f is None:
            raise TimeoutError(f"no reply reading {name}")
        return struct.unpack(fmt, bytes(f.data)[4:8])[0]

    def write(self, name, value):
        idx, fmt = PARAMS[name]
        f = self.xfer(T_WRITE, HOST_ID, struct.pack("<HH", idx, 0) + struct.pack(fmt, value), T_STATUS, 0.1)
        if f is None:
            raise TimeoutError(f"no reply writing {name}")

    def mit(self, q, kp, kd, dq=0.0, tau=0.0, timeout=0.02):
        data = struct.pack(">HHHH", u16(q, P_MAX), u16(dq, V_MAX),
                           int(max(0.0, min(KP_MAX, kp)) / KP_MAX * 0xFFFF), int(max(0.0, min(KD_MAX, kd)) / KD_MAX * 0xFFFF))
        f = self.xfer(T_MIT, u16(tau, T_MAX), data, T_STATUS, timeout)
        return self.decode(f) if f else None

    def ping(self, motor_id):
        self._drain()
        self._send(T_GET_ID, HOST_ID, bytes(8), motor_id)
        f = self._wait(T_GET_ID, 0.02, motor_id)
        return bytes(f.data).hex() if f else None


class SimLink:
    """Stand-in motor for --sim: inertia, viscous friction and an optional gravity load
    (load_nm at the bar's level position), driven by the MIT law with the torque clamp.
    A blocked=True motor can't move (for limitcheck)."""

    def __init__(self, load_nm, limit, blocked=False, bar=True):
        self.q, self.dq, self.tau, self.temp = 0.0, 0.0, 0.0, 28.0
        # bar + 2 kg at 0.3 m is about 0.19 kg·m²; the hub alone is tiny
        self.J, self.b = (0.19, 0.05) if bar else (0.004, 0.01)
        self.load, self.limit, self.blocked = load_nm, limit, blocked
        self.cmd, self.on, self.t = (0.0, 0.0, 0.0, 0.0, 0.0), False, clock()
        self.p = {"run_mode": 0, "limit_torque": 17.0, "VBUS": 48.1, "canTimeout": 0, "zero_sta": 0}

    def _st(self):
        return dict(q=self.q, dq=self.dq, tau=self.tau, temp=self.temp, mode="run" if self.on else "reset", flags=[], id=1)

    def close(self): pass
    def report_off(self): pass
    def enable(self): self.on = True; self.t = clock(); return self._st()
    def disable(self, clear_fault=False): self.on = False; return self._st()
    def set_zero(self): self.q = 0.0; return self._st()
    def save(self): return self._st()
    def ping(self, i): return "51" * 8 if i == 1 else None
    def read(self, n): return self.q if n == "mechPos" else self.p.get(n, 0)
    def write(self, n, v): self.p[n] = v; self.limit = self.p["limit_torque"]

    def mit(self, q, kp, kd, dq=0.0, tau=0.0, timeout=0.02):
        now = clock(); dt = min(now - self.t, 0.02); self.t = now
        t = kp * (q - self.q) + kd * (dq - self.dq) + tau if self.on else 0.0
        self.tau = max(-self.limit, min(self.limit, t))
        if self.blocked:
            self.dq = 0.0
        else:
            self.dq += (self.tau - self.load * math.cos(self.q) - self.b * self.dq) / self.J * dt
            self.dq = max(-V_MAX, min(V_MAX, self.dq)); self.q += self.dq * dt
        self.temp += (0.004 * self.tau ** 2 - 0.002 * (self.temp - 28.0)) * dt
        return self._st()


def open_link(a):
    if a.sim:
        bar_off = a.cmd in ("speed", "damp", "step")
        load = a.sim_load if a.sim_load is not None else (0.0 if bar_off else 5.9)
        return SimLink(load, 17.0, blocked=a.cmd == "limitcheck", bar=not bar_off)
    try:
        return Link(open_bus(a.channel), a.id)
    except ImportError as e:
        sys.exit(f"Missing library ({e.name}). Run:  {'py' if WINDOWS else 'python3'} -m pip install -r requirements.txt")


class Abort(Exception):
    pass


class Bench:
    def __init__(self, a):
        self.a, self.link, self.rows, self.stop, self.q0 = a, open_link(a), [], False, None

    def _sigint(self, *_):
        print("\nStopping: damping, then torque off. Ctrl-C again to abort at once.")
        self.stop = True
        signal.signal(signal.SIGINT, signal.default_int_handler)

    def setup(self):
        L, a = self.link, self.a
        L.report_off()
        st = L.disable(clear_fault=True)
        if st is None:
            raise Abort(f"No reply from motor {a.id}. Check power, wiring, termination and the ID (run scan).")
        L.write("run_mode", 0)                                  # operation control (MIT); only while disabled
        L.write("limit_torque", float(min(a.max_torque, 14.0)))  # 0x700B accepts 0-14 N·m
        L.write("canTimeout", int(CAN_TIMEOUT_MS * 20))           # 20000 counts = 1 s
        print(f"Bus {L.read('VBUS'):.1f} V, torque limit {a.max_torque} N·m, CAN timeout {CAN_TIMEOUT_MS} ms")
        st = L.enable()
        if st is None or st["mode"] != "run":
            raise Abort(f"Motor did not enter run mode ({st and st['mode']}, {st and st['flags']}).")
        st = L.mit(0.0, 0.0, 0.0)                               # zero gains: limp, just read
        if st is None:
            raise Abort("No reply to the first control frame.")
        self.q0 = st["q"]
        if abs(self.q0) + min(a.range, 2 * math.pi) > P_MAX - 0.2:
            raise Abort(f"Start position {self.q0:+.2f} rad is near the ±4π wrap. Power-cycle or re-zero first.")
        print(f"Start {self.q0:+.3f} rad, {st['temp']:.1f} °C" + (f", flags {st['flags']}" if st["flags"] else ""))

    def run(self, seconds, law):
        """Call law(t, last) -> (pos, kp, kd, vel, ff) at the set rate until done, Ctrl-C or a limit."""
        a, L = self.a, self.link
        signal.signal(signal.SIGINT, self._sigint)
        last, missed, why = None, 0, "done"
        try:
            self.setup()
            t0 = clock(); period = 1.0 / a.rate; nxt = t0
            while not self.stop:
                t = clock() - t0
                if t >= seconds:
                    break
                pos, kp, kd, vel, ff = law(t, last)
                st = L.mit(self.q0 + pos, kp, kd, vel, ff)
                if st is None:
                    missed += 1
                    if missed >= MAX_MISSED:
                        why = f"{missed} replies missed in a row"; break
                else:
                    missed = 0
                    rel = st["q"] - self.q0
                    last = (rel, st["dq"], st["tau"], st["temp"])
                    self.rows.append((round(t, 4), pos, vel, ff, rel, st["dq"], st["tau"], st["temp"]))
                    if st["mode"] != "run":
                        why = f"motor left run mode ({st['mode']}, {st['flags']})"; break
                    if abs(rel) > a.range:
                        why = f"soft limit: {rel:+.2f} rad is past ±{a.range} rad"; break
                    if st["temp"] > TEMP_ABORT_C:
                        why = f"temperature {st['temp']:.1f} °C is over {TEMP_ABORT_C} °C"; break
                nxt = max(nxt + period, clock())
                time.sleep(max(0.0, nxt - clock()))
            if self.stop:
                why = "stopped by Ctrl-C"
        except (Abort, Fault, LinkError, TimeoutError) as e:
            why = str(e)
        finally:
            self.shutdown()
            signal.signal(signal.SIGINT, signal.default_int_handler)
        print("Ended:", why)
        return why == "done"

    def shutdown(self):
        L = self.link
        self.save()                                     # data first, whatever happens next
        if self.q0 is not None:
            end = clock() + 0.5                # pure damping lets a loaded bar settle, not drop
            while clock() < end:
                try:
                    L.mit(self.q0, 0.0, 3.0, timeout=0.005)
                except Exception:
                    pass
                time.sleep(1.0 / self.a.rate)
        for step in (lambda: L.disable(), lambda: L.disable(), lambda: L.write("canTimeout", 0)):
            try:
                step()
            except Exception as e:
                print("Shutdown step failed:", e)
        try:
            L.close()
        except Exception:
            pass

    def save(self):
        if not self.rows:
            return
        name = self.a.log or f"{self.a.cmd}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        with open(name, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "pos_cmd_rad", "vel_cmd_rad_s", "ff_nm", "pos_rad", "vel_rad_s", "torque_nm", "temp_c"])
            w.writerows(self.rows)
        n, dur = len(self.rows), self.rows[-1][0] or 1e-9
        print(f"Logged {n} cycles over {dur:.1f} s ({n / dur:.0f} Hz achieved) to {name}")


def gravity_ff(a, rel):
    """Feed-forward for the bar: --load-nm is the holding torque measured by `hold` with the bar
    level; --start-deg is the bar's angle above level when the test starts."""
    return a.load_nm * math.cos(math.radians(a.start_deg) + rel)


# ---- tests ------------------------------------------------------------------------------------
def t_hold(a):
    b = Bench(a)
    b.run(a.seconds, lambda t, last: (0.0, a.kp, a.kd, 0.0, 0.0))
    tail = [r[6] for r in b.rows[len(b.rows) // 2:]]
    if tail:
        m = sum(tail) / len(tail)
        print(f"Holding torque (second-half mean): {m:+.2f} N·m. With the weight hung for 5.9 N·m (2 kg at 300 mm, or 2.27 kg at 265 mm), expect about ±5.9 N·m. "
              f"Use --load-nm {m:.2f} for loaded sweeps.")


def t_torque(a):
    print(f"Constant {a.nm:+.2f} N·m, no position control. Hook the luggage scale 300 mm out and pull "
          f"to hold the bar level: it should read about {abs(a.nm) / 0.3 / 9.81:.2f} kg.")
    b = Bench(a)
    b.run(a.seconds, lambda t, last: (last[0] if last else 0.0, 0.0, 0.3, 0.0, a.nm))
    tail = [r[6] for r in b.rows[len(b.rows) // 2:]]
    if tail:
        print(f"Motor reported {sum(tail) / len(tail):+.2f} N·m.")


def t_sweep(a):
    b = Bench(a); w = 2 * math.pi * a.hz
    def law(t, last):
        k = min(1.0, t)                                          # ramp the amplitude in over 1 s
        rel = last[0] if last else 0.0
        return k * a.amp * math.sin(w * t), a.kp, a.kd, k * a.amp * w * math.cos(w * t), gravity_ff(a, rel)
    b.run(a.seconds, law)
    err = [abs(r[4] - r[1]) for r in b.rows if r[0] > 1.5]
    if err:
        rms = math.sqrt(sum(e * e for e in err) / len(err))
        print(f"Tracking at {a.hz} Hz, ±{a.amp} rad: RMS error {math.degrees(rms):.2f}°, max {math.degrees(max(err)):.2f}°")


def t_step(a):
    if a.amp == 0:
        sys.exit("--amp must be non-zero")
    b = Bench(a)
    b.run(2.5, lambda t, last: ((a.amp if t > 0.5 else 0.0), a.kp, a.kd, 0.0, gravity_ff(a, last[0] if last else 0.0)))
    pre = [r[4] for r in b.rows if 0.3 < r[0] <= 0.5]
    after = [(r[0], r[4]) for r in b.rows if r[0] > 0.5]
    if pre and after:
        s, q_pre = math.copysign(1, a.amp), sum(pre) / len(pre)
        x = [(t, s * (q - q_pre)) for t, q in after]
        final = sum(v for t, v in x if t > 2.0) / max(1, sum(1 for t, v in x if t > 2.0))
        rise = next((t - 0.5 for t, v in x if v >= 0.9 * final), float("nan"))
        over = 100 * (max(v for _, v in x) / final - 1) if final > 0 else float("nan")
        print(f"Step {a.amp} rad: 90% rise {rise * 1000:.0f} ms, overshoot {over:.1f}%, "
              f"steady-state error {math.degrees(abs(a.amp) - final):.2f}°")


def t_speed(a):
    b = Bench(a); ramp = a.vmax / 2.0                            # reach vmax in 2 s, hold 1 s, ramp down
    a.range = 1e9                                                # continuous rotation is the point here
    def law(t, last):
        v = min(a.vmax, ramp * t) if t < 3.0 else max(0.0, a.vmax - ramp * (t - 3.0))
        return (last[0] if last else 0.0), 0.0, a.kd_speed, v, 0.0
    b.run(5.0, law)
    peak = max((abs(r[5]) for r in b.rows), default=0.0)
    print(f"Peak speed {peak:.1f} rad/s ({peak * 60 / (2 * math.pi):.0f} rpm). Data sheet: 410 rpm ±10% "
          f"(39-45 rad/s) no-load at 48 V. Watch the regen clamp's blue LED during the ramp-down.")


def t_heat(a):
    b = Bench(a); mark = [0.0]
    def law(t, last):
        if last and t - mark[0] >= 10:
            mark[0] = t
            print(f"  {t / 60:5.1f} min  torque {last[2]:+.2f} N·m  temp {last[3]:.1f} °C")
        return 0.0, a.kp, a.kd, 0.0, gravity_ff(a, last[0] if last else 0.0)
    b.run(a.minutes * 60, law)
    if b.rows:
        print(f"Temperature {b.rows[0][7]:.1f} → {b.rows[-1][7]:.1f} °C over {b.rows[-1][0] / 60:.1f} min")


def t_damp(a):
    print("Pure damping (kp = 0). Move the bar by hand: it should feel like thick oil, never push back.")
    Bench(a).run(a.seconds, lambda t, last: ((last[0] if last else 0.0), 0.0, a.kd_damp, 0.0, 0.0))


def t_limitcheck(a):
    print(f"Hold the bar firmly (or block it). kp ramps up against a 0.5 rad error; with the limit working "
          f"the torque stops at about {a.max_torque} N·m instead of 17.")
    b = Bench(a)
    def law(t, last):
        if last and abs(last[0]) > 0.15:
            raise Abort("the bar moved more than 0.15 rad: block it and try again")
        if last and abs(last[2]) > a.max_torque + 1.0:
            raise Abort(f"torque reached {last[2]:+.1f} N·m: limit_torque does NOT cap MIT torque. "
                        "Rely on low kp and soft limits instead.")
        return 0.5, min(40.0, 15.0 * t), a.kd, 0.0, 0.0
    b.run(3.0, law)
    if b.rows:
        print(f"Largest torque seen {max(abs(r[6]) for r in b.rows):.2f} N·m.")


def t_ports(a):
    good, other = find_adapters()
    if os.path.exists("/sys/class/net/can0"):
        good.insert(0, ("socketcan", "can0", "SocketCAN network interface"))
    for _, ch, d in good:
        print(f"Ready to use: {d}   (--channel {ch})")
    for o in other:
        print(f"Skipped: {o}")
    if not good:
        print("No CANable found. Plug it in with a data cable (not charge-only) and run this again.")


def t_scan(a):
    L = open_link(a)
    try:
        found = [(i, r) for i in range(1, 128) if (r := L.ping(i))]
    finally:
        L.close()
    for i, uid in found:
        print(f"Motor at ID {i}, unique ID {uid}")
    if not found:
        print("Nothing answered on IDs 1-127. Check 48 V, CAN_H/CAN_L, 120 Ω at both ends and the bitrate.")


def t_info(a):
    L = open_link(a)
    try:
        st = L.disable()
        if st is None:
            sys.exit(f"No reply from ID {a.id}")
        print(f"mode {st['mode']}, {st['temp']:.1f} °C, flags {st['flags'] or 'none'}")
        for n in ("VBUS", "mechPos", "run_mode", "limit_torque", "canTimeout", "zero_sta"):
            print(f"{n:13s} {L.read(n)}")
    finally:
        L.close()


def t_zero(a):
    L = open_link(a)
    try:
        if L.disable() is None:
            sys.exit(f"No reply from ID {a.id}")
        L.write("zero_sta", 1)          # report -pi..pi after power-up, so zero never comes up a turn off
        L.set_zero()
        L.save()
        print(f"Zeroed and saved. Position now {L.read('mechPos'):+.4f} rad. Power-cycle the motor and run "
              "info: mechPos should still be near 0. If not, set zero in Motor Studio instead.")
    finally:
        L.close()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("cmd", choices=["ports", "scan", "info", "zero", "hold", "torque", "sweep", "step", "speed",
                                   "heat", "damp", "limitcheck"])
    p.add_argument("--channel", help="CAN adapter: COM5 (serial), 0 (first candleLight) or can0 (Linux). Default: find it")
    p.add_argument("--id", type=int, default=1)
    p.add_argument("--sim", action="store_true", help="simulated motor, no hardware")
    p.add_argument("--sim-load", type=float, help="simulated load at level, N·m (default 5.9; 0 for speed/damp/step)")
    p.add_argument("--rate", type=float, default=RATE_HZ)
    p.add_argument("--max-torque", type=float, default=TORQUE_LIMIT)
    p.add_argument("--range", type=float, default=RANGE_RAD, help="soft limit, rad either side of start")
    p.add_argument("--kp", type=float, default=40.0)
    p.add_argument("--kd", type=float, default=1.5)
    p.add_argument("--kd-speed", type=float, default=0.5)
    p.add_argument("--kd-damp", type=float, default=2.0)
    p.add_argument("--amp", type=float, default=0.5)
    p.add_argument("--hz", type=float, default=1.0)
    p.add_argument("--vmax", type=float, default=40.0)
    p.add_argument("--nm", type=float, default=3.0)
    p.add_argument("--load-nm", type=float, default=0.0, help="gravity feed-forward: holding torque at level")
    p.add_argument("--start-deg", type=float, default=0.0, help="bar angle above level at the start")
    p.add_argument("--seconds", type=float, default=10.0)
    p.add_argument("--minutes", type=float, default=10.0)
    p.add_argument("--log", help="CSV file name (default: <test>_<time>.csv)")
    a = p.parse_args()
    for out in (sys.stdout, sys.stderr):
        if hasattr(out, "reconfigure"):
            out.reconfigure(errors="replace")       # an old console that can't show "→" prints ? instead of crashing
    if WINDOWS:
        prepare_windows()
    tests = {"ports": t_ports, "scan": t_scan, "info": t_info, "zero": t_zero, "hold": t_hold, "torque": t_torque,
             "sweep": t_sweep, "step": t_step, "speed": t_speed, "heat": t_heat, "damp": t_damp, "limitcheck": t_limitcheck}
    try:
        tests[a.cmd](a)
    except (LinkError, Fault, TimeoutError) as e:
        sys.exit(f"Stopped: {e}")


if __name__ == "__main__":
    main()
