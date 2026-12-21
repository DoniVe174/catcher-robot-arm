# Stage 1 bench: one RobStride 02

| File | What it is |
|---|---|
| `stage1_bench.py` | Test script: scan, info, zero, damp, step, sweep, speed, limitcheck, hold, torque, heat. Runs on Windows, Linux and Mac. Add `--sim` to rehearse any test without hardware. |
| `test_stand.py` | CadQuery model of the printed stand and output hub. It imports the arm's interface geometry from `../cad/catcher.py`. |
| `out/` | `stand.stl`, `hub.stl` and STEP files, `test_stand_assembly.step`, `test_stand.json` (sizes, interference and swing checks) |
| [`STAGE1.md`](STAGE1.md) | **Start here:** wiring, test stand and the 14 tests with their pass targets |
| [`WINDOWS.md`](WINDOWS.md) | Setup and commands for a Windows PC |
| `test_stage1_bench.py` | Checks the test script against a fake motor, no hardware needed |
| `wiring.svg` | The wiring diagram |
| `phase1_links.md` | Where each part can be bought, with alternatives and stock notes |

## Setup

On Windows, follow [WINDOWS.md](WINDOWS.md). On Linux, with candleLight firmware on the CANable:

```bash
pip install -r requirements.txt
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can0 txqueuelen 1000
python stage1_bench.py scan
```

New motors often answer as ID 127. Set ID 3 (the arm's J3) in RobStride Motor Studio, using RobStride's USB‑CAN adapter.

The script speaks RobStride's private CAN protocol, which is the motor's factory default. If you switched the motor to MIT or CANopen in Motor Studio, switch it back first.

## Safety behaviour

- Each test writes `run_mode = 0`, `limit_torque` (default 6 N·m) and a 50 ms CAN timeout. The CAN timeout is reset to 0 when the test ends.
- A test stops on any of these:
  - the soft travel limit (±1.6 rad from the start);
  - 80 °C;
  - a fault frame;
  - the motor leaving run mode;
  - five missed replies in a row;
  - Ctrl‑C.
- Shutdown always does the same things, in this order: save the CSV, damp for 0.5 s, disable, then reset the CAN timeout.
- A second Ctrl‑C aborts at once.
- A start position within 0.2 rad of the ±4π wrap is refused.

## Verified so far, and not yet

**Verified:**
- Every test runs against the built‑in simulator.
- The real CAN code path runs against a fake motor that answers like an RS02, on Windows and Linux, through both types of CANable. The checks cover dropped replies, a fault frame, a wrong ID, an unplugged adapter and Ctrl-C.
- The loop holds 200 Hz on Windows. Its longest pause there was under 10 ms; the motor lets go after 50 ms.

**Not yet verified on hardware:**
- Frame timing on a real CANable.
- Whether `limit_torque` caps torque in MIT mode. The `limitcheck` test tells you.
- Whether a zero set over CAN survives a power cycle. The `zero` command saves it and tells you how to check.

[STAGE1.md](STAGE1.md) lists the pass target for each step.
