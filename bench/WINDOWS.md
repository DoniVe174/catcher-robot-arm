# Motor tests on a Windows PC

Do the setup and the rehearsal now. They need no hardware. The rest follows the 14 steps in
[STAGE1.md](STAGE1.md), which has the wiring, the pass targets and the safety notes.

## 1. Set up (once, about 10 minutes)

1. **Install Python** from [python.org/downloads](https://www.python.org/downloads/). Python 3.12 or newer.
2. **Download the project:** on the repository's main page, choose **Code > Download ZIP**, then right-click the
   ZIP and choose **Extract All**.
3. **Open a terminal in the `bench` folder:** open the folder in File Explorer, click the address bar, type
   `cmd` and press Enter.
4. **Install the libraries:**

```bat
py -m pip install -r requirements.txt
```

If Windows says `py` isn't recognized, close the terminal, open a new one and try again.

## 2. Rehearse without the motor

`--sim` swaps in a simulated motor, so nothing here can move.

```bat
py stage1_bench.py step --sim
```

You should see `Ended: done` and a line with the rise time and overshoot. Each test also saves a CSV file in
the folder, which opens in Excel.

## 3. Install RobStride Motor Studio

You need it for step 4: finding the new motor, updating its firmware and setting its ID to 3. It only works
with RobStride's own debug adapter. The test script only works with the CANable.

| Adapter | Program | Used for |
|---|---|---|
| RobStride USB-to-CAN debug adapter | Motor Studio | Step 4, setup |
| CANable-type USB-CAN adapter | `stage1_bench.py` | Steps 5 to 14, every test |

Close Motor Studio before you use the script.

## 4. Check the CANable

Turn on its 120 Ω terminator, plug it in with a data cable, and run:

```bat
py stage1_bench.py ports
```

It should say **Ready to use**. You don't need to flash new firmware: both the stock (slcan) and the
candleLight versions work.

If it only lists a "Skipped" COM port and you know that port is your CANable, name it in every command, for
example `--channel COM5`.

## 5. Run the tests

Only after steps 1 to 4 of [STAGE1.md](STAGE1.md) have passed. Wear safety glasses.

| Step | Bar and weight | Command |
|---|---|---|
| 5. Find the motor | Off | `py stage1_bench.py scan` then `py stage1_bench.py info --id 3` |
| 6. Zero | Off | `py stage1_bench.py zero --id 3`, power-cycle the motor, then `info` again |
| 7. Feel it | Off | `py stage1_bench.py damp --id 3` |
| 8. Tune | Off | `py stage1_bench.py step --id 3 --kp 20 --kd 1` then `py stage1_bench.py sweep --id 3 --kp 20 --kd 1` |
| 9. Speed | Off, regen clamp fitted | `py stage1_bench.py speed --id 3 --vmax 40` |
| 10. Torque cap | Bar on, no weight, blocked | `py stage1_bench.py limitcheck --id 3` |
| 11. Load | Bar and weight, level | `py stage1_bench.py hold --id 3 --seconds 20` then `py stage1_bench.py torque --id 3 --nm 3` |
| 12. Loaded tracking | Bar and weight | `py stage1_bench.py sweep --id 3 --hz 0.5 --load-nm 5.9` |
| 13. Heat | Bar and weight | `py stage1_bench.py heat --id 3 --minutes 10` |
| 14. Stops | Bar and weight | See below |

**To stop any test:** press **Ctrl+C** once. The motor damps for half a second and switches off. If anything
looks wrong, press the e-stop.

**Step 14 on Windows:** start `hold`, stand clear, and pull the CANable's USB cable. The motor should go limp
almost at once. Then repeat with the e-stop during a `sweep`.

## If something goes wrong

| Message | What to do |
|---|---|
| `No CANable found` | Try another USB cable; many are charge-only. Then run `ports` again. |
| `Can't open the CAN adapter` | Close Motor Studio and any other CAN program, then unplug the CANable and plug it back in. |
| `Nothing answered on IDs 1-127` | Check 48 V at the motor, CAN_H and CAN_L not swapped, and a 120 Ω resistor at both ends. |
| `the CAN adapter can't send` | Same checks: nothing on the bus is answering. |
| `No reply from motor 3` | Run `scan`. A new motor is often ID 127 until you change it in Motor Studio. |
| `replies missed in a row` | Plug the CANable straight into the PC, not a hub. Close heavy programs and plug the laptop into power. |

## What has been checked

The script is tested automatically on Windows and Linux against a fake motor, through both types of CANable.
The fake motor lets go after 50 ms of silence, like the real one. The tests run in
[test_stage1_bench.py](test_stage1_bench.py). It has not run on a real CANable or a real motor yet.
