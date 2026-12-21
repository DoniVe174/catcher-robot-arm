# Stage 3: the catcher core

Stage 3 is the first time the whole arm stands up and catches. The plan used to fix the cup to the forearm and leave the wrist for later. A 3-axis simulation of that build, run for this stage, says it isn’t good enough. Three axes can put the cup anywhere, but they can’t tip its mouth to face the ball, so most balls glance off the rim. Buying one wrist motor now, J5 (pitch), fixes most of that. J4 and J6 stay printed stand-ins until stage 4, so nothing gets reprinted later.

![Left: with the cup fixed to the forearm, the best catch rate rises from 3% at 0 degrees to 54% of tosses at 75 degrees mouth-up, then falls to 43% at 90; fast throws peak at 25%. Right: bars for three builds. Fixed cup at its best angle, 54% of tosses and 25% of fast throws. Adding J5 wrist pitch, 76% and 57%. The full six-axis arm, 99.5% and 92%.](s3_sim.png)

*Stage 3 options in the MuJoCo model: 100 throws per fixed-cup point, 200 for the J5 build. The fixed-cup curve is the best cup speed at each angle. The simulation still carries the J4 and J6 motors’ mass, so its torque figures are on the safe side.*

- **The fixed cup peaks at 75° mouth-up:** 54% of tosses and 25% of fast throws. Nearly every miss is a bounce off the rim.
- **J5 adds 22 points on tosses and 32 on fast throws** (76% and 57%), for about $150. With the cup tilting toward the ball, J2 peaks at 73% of its torque on tosses, against 100% with the fixed cup.
- **J4 and J6 add the last 24 points** (99.5% in the full model). J6 spins the cup about its own axis; the cup is round, so J6 only matters for the release latch.

## Parts to buy

The list with links is in [SHOPPING.md](SHOPPING.md#stage-3-shopping-list). It adds about $971 to stage 1.

Not needed yet: the second DM4310 (J4), the STS3215 servo (J6), the latch and the net. A tennis ball can’t hurt anyone; the arm can, so mark a 1 m circle around the base and stay outside it while the motors are enabled.

## The stand-in parts

Three new printed parts from [`cad/stage3_parts.py`](../cad/stage3_parts.py); STL and STEP are in [`cad/out/stage3/`](../cad/out/stage3). Each was checked against the parts it bolts to: zero overlap, and the J4 blank’s pins seat in the forearm flange’s dowel holes.

![Three renders. The J4 blank, an orange cylinder 57 mm across and 46 mm long, between the grey elbow-hub pad and forearm flange, with nut slots in its side. The fixed tool plate, orange, bolted to the blue J5 motor with the grey cup moved forward. The base drilling template, an orange 172 mm disc with six pilot holes, six viewing windows, a centre hole and a notch.](s3_parts.png)

*Orange: the new parts. Grey: the parts they bolt to, pulled apart. Blue: the J5 motor stand-in.*

| Part | Replaces | Print | Hardware |
|---|---|---|---|
| **J4 blank.** ≈140 g | The J4 DM4310 between the elbow hub and the forearm flange. Same 46 mm length and both bolt patterns, so the forearm is in its final place. | PETG-CF, 100% infill, standing on its back face, pins up. No supports. | 10 × M3 × 16 and 10 × M3 nuts. Slide each nut into its side slot and hold it with a small hex key while you tighten. Three printed pins replace the dowels. |
| **Fixed tool plate.** ≈50 g | The tool plate and the J6 servo. The servo pocket is printed solid and a boss sits where the horn was, so the cup bolts on in the same place. | PETG-CF, 20% gyroid, J5 flange face down, tree supports. | The J5 output bolts, as for the real plate. 4 × M2 × 10 self-tap into the boss for the cup. |
| **Base drilling template.** ≈55 g | Measuring. A 2 mm disc with the six M6 holes on their 150 mm circle. | PETG, flat. | None. Draw the board’s diagonals, put the centre hole on the crossing, point the notch at the front edge, and drill 3 mm pilots through it. |

## Assembly order

1. **Coupons first.** Print the RS03 output and mount coupons and bolt them to a motor you received. Seeed’s RS03 datasheet drawing shows a different bolt pattern from RobStride’s own CAD, which these parts follow, so check before printing the base housing, turret and cheek A. Then the DM4310, 6808 bearing, tube-socket and 30T pulley coupons.
2. **Print the arm:** base housing, turret, cheeks A and B, shoulder plates A and B, drive shaft, elbow plates A and B, elbow hub, mid spacer, idler roller, J4 blank, forearm flange, forearm socket, wrist yoke, fixed tool plate, cup and lip ring, about 2.1 kg in all. Use 100% infill for the drive shaft, forearm flange and J4 blank.
3. **Base board.** Cut the plywood to 450 mm square. Drill through the template, open the six holes from below to your T-nuts’ barrel size (usually 8 mm) and hammer the T-nuts in from below. Bolt the base housing down with 6 × M6 × 30. Clamp the board to a heavy bench.
4. **J1 and turret.** Hang J1 from the deck with 8 × M4 × 12 into its ears and route its cable out of the side slot. Bolt both cheeks to the turret (M5 × 25, nuts in the feet) *before* the turret goes on J1. Then bolt the turret to the J1 output with 6 × M4 × 22 and 3 dowels.
5. **J3 side.** Bolt the RS02 to cheek B with 9 × M3 × 12 from the inside. Bolt the drive shaft to its output from inside the hollow shaft (6 × M4 × 12, 3 dowels, the long ball-end key).
6. **Shoulder.** Press the 6808s into both shoulder plates. Slide plate B over the shaft journal and plate A over the shaft tip. Put plate A’s bolts through to the J2 output *before* pressing its bearing, which covers their heads. Bolt the RS03 (J2) to cheek A.
7. **Upper arm and belt.** Clamp the two 162 mm tubes, the mid spacer, then the elbow plates with their bearings. Fit the belt and set the idler so it deflects 3–4 mm under firm thumb pressure mid-span.
8. **Forearm.** Elbow hub into the elbow plates, J4 blank onto the hub pad, forearm flange onto the blank, then socket, 90 mm tube, wrist yoke, the J5 motor, fixed tool plate, cup and lip ring.
9. **Hand check, power off.** Swing every joint through its full range. Nothing should rub, and the J5 lead should never be pulled tight.

## Wiring changes

- **Two CAN buses at 1 Mbps.** Bus A: CANable A → J1 (ID 1) → J2 (ID 2) → J3 (ID 3). Bus B: CANable B → J5 (CAN ID 5, master ID 0x15). Each CANable sits behind its own USB isolator. With power off, measure 60 Ω between CAN_H and CAN_L on each bus: that means it’s terminated at both ends. 120 Ω means one terminator is missing; 40 Ω means there’s one too many.
- **Power.** PSU → 25 A main fuse → contactor → regen clamp → distribution block → one fused drop per motor: 15 A for each RS03, 10 A for the RS02 and the DM4310.
- **Strain relief.** Sleeve the J5 lead and tie it to the tubes. Leave a loop at J1 for ±170° of base turn and one at the shoulder.

## Bring-up tests

Twelve steps, in order, each with a pass target. Steps 2 and 3 reuse the stage 1 bench; the rest happen on the arm. Wear safety glasses; a second person holds the e-stop from step 7 on.

| # | Step | Pass target |
|---|---|---|
| 1 | **RS03 coupons.** Output and mount coupons on each new RS03. | Bolts and dowels go in by hand. If not, stop: the RS03 interface in the CAD needs changing before the big prints. |
| 2 | **IDs and firmware.** RS03s in Motor Studio: ID 1 and 2, latest firmware. DM4310 through its serial port and Damiao’s assistant: CAN ID 5, master ID 0x15, MIT mode, 1 Mbps. | Bus A finds IDs 1, 2 and 3; bus B finds 5. No fault flags. |
| 3 | **Each new motor on the stand.** Stage 1 steps 6–9 (zero, damp, step, speed) with the bar off. | The same behaviour as the RS02. Note each motor’s gains. |
| 4 | **Read only.** Arm built, motors powered but not enabled. Stream all four positions and move each joint by hand. J3’s motor turns q2 + 2·q3, so the elbow angle is (J3 reading − q2) ÷ 2. | Every joint moves the right way and agrees with a phone inclinometer within 2°. |
| 5 | **Zero.** Upper arm vertical, forearm level, cup pointing straight along the forearm, base facing the thrower. Zero each motor, power-cycle, read again. Then power up with the elbow folded 90°. | Within 1° after the power cycle. If J3 reads a whole motor turn out after the folded start, its encoder only counts one turn: always power up from the same parked pose. |
| 6 | **Soft limits.** Software limits 5° inside the hard ones: J2 ±110°, J3 +55° to −175°, J5 ±100°, and J3 at most +35° while J5 is past +85°. Jog each joint into them at low gain. | Stops at the limit every time. |
| 7 | **Stops.** Hold a pose, then pull the USB, then press the e-stop. | All four go limp at once, both times. The arm folds onto its stops slowly, not with a crash; if it crashes, add damping on timeout. |
| 8 | **Gravity compensation.** Kp 0, small Kd, the model’s gravity torque fed forward. | The arm floats and drifts slowly in any pose. If it sags, weigh the parts and correct the model’s masses. |
| 9 | **Dry runs.** Replay catch trajectories from the simulation, no ball, at 25%, 50% and 100% speed. | Under 2° tracking error when the cup arrives; under 80% of peak torque; no motor over 60 °C after 20 runs. |
| 10 | **Liner drop test.** Drop a tennis ball 1 m into the cup and film it with a phone’s slow-motion mode. Try each foam. | Rebound under 25 cm (restitution 0.5 or less). At 50 cm (0.7) the simulated catch rate falls to 39%. |
| 11 | **Vision hand-off.** Hang a ball on a string and send the cup to it. Then toss balls with the motors disabled and log predicted against actual catch points. | The cup reaches a hanging ball within 2 cm; predictions land within 5 cm with 250 ms to go. |
| 12 | **First catches.** Thrower 2 m away, gentle underarm tosses into a 30 cm window, then 3 m. Log every attempt. | 50% over 50 tosses, then 75%, which is what the simulation predicts. |
