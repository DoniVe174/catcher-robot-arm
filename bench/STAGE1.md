# Stage 1: wire, build and test one motor

**On a Windows PC?** [WINDOWS.md](WINDOWS.md) has the setup and the exact command for every test.

The parts are in the [shopping list](../docs/SHOPPING.md). The files to print are [stand.stl](out/stand.stl), [hub.stl](out/hub.stl) and the two RS02 coupons in [cad/out/coupons](../cad/out/coupons).

## Stage 1 wiring

![Stage 1 wiring: mains through a fused inlet to the 48 V supply, then the fuse, contactor and regen clamp to the RobStride 02. The e-stop feeds the contactor coil. The PC reaches the motor over CAN through a USB isolator and a CANable.](wiring.svg)

*The e-stop never carries motor current: it drops the contactor’s 122 mA coil, and the contactor breaks the 48 V line. The contactor sits before the regen clamp, so the brake resistor stays connected to the motor when it opens.*

- **Reset sequence:** switch mains off, release the e-stop, switch mains on. The supply’s soft start then charges the clamp’s 800 µF gently instead of across the contactor.
- **Polarity:** the clamp has no reverse-polarity protection, and the contactor’s main terminals are marked: +A1 to the supply side. Wire the clamp with mains off.
- **Fuses:** use 58 V-rated fuses (Littelfuse MINI 997 series; the TAC line is discontinued). Ordinary blade fuses are rated 32 V DC.
- **CAN:** twist CAN_H with CAN_L, put 120 Ω at both ends (the CANable’s switch, and a resistor in the motor lead), and join the CANable’s ground to 0 V at one point near the motor. The USB isolator keeps that return out of your PC.
- **Keep the supply at 48 V.** Its adjust pot goes to 52.8 V, but the contactor coil is rated to 52 V and the motor to 60 V.
- Verify the brake still works with the contactor open: during the speed test, press the e-stop on the ramp-down and watch the clamp’s blue LED.

## Test stand

![Printed test stand clamped at the table edge: an orange upright holds the RobStride 02 by its front face, a white hub on the output clamps an aluminium flat bar, and a 2 kg weight hangs 300 mm from the axis beyond the table edge.](../docs/bench_stand.png)

*Two prints, about 430 g of PETG-CF. The bar swings 36 mm beyond the table edge, so the weight clears the table through a full turn.*

The stand uses the same RS02 interfaces as the arm’s cheek, so it doubles as a test of those prints. The motor’s axis sits 62 mm above the table. Clamp the base with its front face flush with the table edge, using two F-clamps or 4 × M6.

- **Motor:** 9 × M3 × 12 from the front of the upright
- **Hub:** 6 × M4 × 12 and 3 dowels into the output. Bolt it on before fitting the bar, and press the two M5 nuts into the back of the hub first.
- **Bar:** 25 × 3 mm aluminium, 340 mm. Drill Ø5.5 holes 30 and 55 mm from one end for 2 × M5 × 45, and a hanging hole 290 mm from that end, 300 mm from the axis, for a 2.00 kg weight. For any other weight, drill it 600 ÷ mass(kg) mm from the axis instead: 265 mm (255 mm from the bar end) for a 5 lb plate.

The CAD checks find no interference between the stand, hub, bar and motor, and no collision through a full 360° swing.

## Stage 1 test procedure

Fourteen steps, each with a pass target. The commands belong to `stage1_bench.py`, which talks to the motor through python-can. Every test logs to CSV, stops at a soft travel limit, 80 °C or a motor fault, and ends by damping before torque off. Add `--sim` to rehearse any test without hardware. Wear safety glasses whenever the motor is enabled.

| # | Step | Command | Pass target |
|---|---|---|---|
| 1 | **Print.** Fit coupons RS02_output and RS02_mount, then the stand and hub (PETG-CF, 6 walls, 50% gyroid; stand on its base, hub flange down, about 6 h). | — | Bolts and dowels go in by hand; the motor’s spigot slides into the stand. |
| 2 | **Wiring, power off.** Check polarity on every lead, earth the supply’s FG terminal, set nothing on the bench that can short the open terminals. | — | No short between +48 V and 0 V; FG to earth. |
| 3 | **Power, motor unplugged.** Switch on. Press the e-stop; release it with mains off, then switch on again (the supply’s soft start charges the clamp gently). | — | 48 V at the clamp output; 0 V within a blink of pressing the e-stop, every time. |
| 4 | **Meet the motor.** Plug in the motor with the RobStride adapter (its DIP 2 on). In Motor Studio: detect it (new motors are often ID 127), update firmware, set ID 3, leave the private protocol. | Motor Studio | Detected, blue LED blinking, no faults. |
| 5 | **Switch to the CANable.** Close Motor Studio, check that the adapter shows up, then find and read the motor. | `ports, scan, then info --id 3` | Found at ID 3; about 48 V; mode reset; no flags. |
| 6 | **Zero.** Hub on, bar off. Zero, then power-cycle the motor and read it again. | `zero, then info` | mechPos still near 0 after the power cycle. If not, zero in Motor Studio. |
| 7 | **Feel it.** Move the hub by hand while the motor damps. Press Ctrl-C once to stop. | `damp` | Smooth, like thick oil; never pushes back. |
| 8 | **Tune, bar off.** Start at kp 20, kd 1. Raise kp toward 40–80 until the step just overshoots, then add kd. | `step, sweep` | Target: overshoot under 10%, 1 Hz sweep error under 1–2° RMS. Note the gains. |
| 9 | **Speed and regen.** Bar off, regen clamp fitted. | `speed --vmax 40` | Peak 39–45 rad/s; the clamp’s blue LED flashes on the ramp-down; no faults. |
| 10 | **Torque cap.** Fit the bar without the weight and hold or block it. | `limitcheck` | Torque stops near 6 N·m. If it climbs past 7, limit_torque doesn’t cap MIT mode: keep kp low. |
| 11 | **Load.** Hang the weight from its hole (5.9 N·m) with the bar level. Then a constant 3 N·m with the luggage scale at 300 mm. | `hold, then torque --nm 3` | Hold reads 5.9 N·m ±10%; the scale reads about 1.02 kg ±10%. |
| 12 | **Loaded tracking.** Use the holding torque from the last step as gravity feed-forward. | `sweep --hz 0.5 --load-nm 5.9` | Target: under 2° RMS. At 1 Hz the 6 N·m cap saturates: 5.9 for gravity plus 3.9 to accelerate. |
| 13 | **Heat.** Ten minutes holding 5.9 N·m. The script stops at 80 °C. | `heat --minutes 10` | Record the rise. The 6 N·m rating assumes a large heat sink; on a printed stand expect it to run warm. |
| 14 | **Stops.** During hold, kill the script hard (kill -9 or pull the USB), then press the e-stop during a sweep. Stand clear of the swing. | — | Both go limp at once: the 50 ms CAN timeout and the contactor work. |

What stage 1 gives you: tuned gains, measured speed, a torque-constant check, a thermal curve and a proven stop chain. Feed the numbers into the MuJoCo model before you buy the other four actuators. The targets are starting points from the data sheet, not RobStride figures.
