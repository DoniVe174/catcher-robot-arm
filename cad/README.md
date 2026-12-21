# Catcher arm: CAD package

A parametric CadQuery model of the whole arm. Every printed part is built from
the actuator interface table in `catcher.py`, and changing a parameter
regenerates every affected part.

```bash
python -m venv cq && cq/bin/pip install cadquery
cq/bin/python catcher.py out --vendor-step "<path>/RobStride/Product_Information/Product Literature/CAN2.0"
cq/bin/python joint_limits.py out
```

`--vendor-step` is optional. It loads RobStride's own STEP models into the
assembly so the interference check runs against the real motor geometry. You
can get them from github.com/RobStride/Product_Information (folders `RS03` and
`RS02`). Without them, dimensioned stand-ins are used.

## Output (`out/`)

| File | What it is |
|---|---|
| `stl/*.stl` | 19 printed parts, each centred on the origin. Lay each one on the face given in `parts.json`. |
| `step/*.step` | The same parts in assembly position, for Onshape or Fusion 360 |
| `catcher_assembly.step` | Whole arm in the ready pose, colour‑coded, with stand‑in motors |
| `coupons/*.stl` | Fit‑test coupons. **Print these first** (see below). |
| `parts.json` | Every parameter, the actuator table, layout dimensions, and per‑part size, mass and print settings |
| `interference.txt` | Every printed part checked against every other part and every bought part |
| `joint_limits.json` | J2 and J3 swept in 5° steps until something collides |

## Key dimensions (ready pose: upper arm vertical, forearm horizontal)

| | mm |
|---|---|
| Shoulder axis (J2/J3) above plywood | 147.0 |
| Shoulder → elbow (solved from an HTD 850‑5M‑25 belt, 30T/60T) | 311.6 |
| Elbow axis above plywood | 458.6 |
| Elbow → wrist (J5) axis | 260.0 |
| Wrist axis → cup mouth | 150.5 |
| Maximum reach from J1 axis, arm stretched (cup centre) | ≈ 692 |
| Shoulder width (J3 motor end to J2 motor end) | 195.6 |
| Upper‑arm tube centres | 60 (y = ±30) |
| Carbon tubes, 25 × 21 mm: 2 × upper arm, 1 × forearm | 162.1, 90.3 (cut length) |
| Pulley pitch diameters, 30T / 60T | 47.75 / 95.49 |
| Base flange, housing deck (J1 mount face), turret top | Ø168; z 62–70; z 85 |
| Cup mouth / base / depth | Ø130 / Ø60 / 75 |

## Joint travel (from `joint_limits.py`)

| Joint | Travel | Limited by |
|---|---|---|
| J1 base | ±170° | printed hard stop (no slip ring; the cables need a service loop) |
| J2 shoulder | ±115° from vertical | upper arm meets the turret |
| J3 elbow | +60° (folding) to −180° from horizontal | J4 motor meets the upper‑arm tubes |
| J4 forearm roll | no mechanical limit | cables only: allow a service loop and limit it in software (about ±180°) |
| J5 wrist pitch | ±105° from straight | tool‑plate cradle meets the wrist‑yoke cross‑bar |
| J6 cup roll | no mechanical limit | servo range |
| J5 at +105° (cup mouth down) with the elbow folded | J3 only to +40° | the cup hits the shoulder; with J5 at −105° J3 still reaches +60° |

The sweep uses 5° steps and the stand‑in actuator bodies, so a true limit can be up to 5° further.

## Actuator interfaces

| Actuator | Output (spigot) | Stator mount | Source |
|---|---|---|---|
| RobStride RS03 (J1, J2) | Ø70 spigot, 2.5 proud. 6 × M4▼6 + 3 × Ø4 dowel on PCD 30.36, 9 holes at 40°. | **Front** ear face, 2.5 behind the spigot: 8 × M4▼11 on PCD 98 | manual §1.1 and STEP (measured) |
| RobStride RS02 (J3) | Ø43 spigot, 3.5 proud. 6 × M4▼7 + 3 × Ø4 dowel on PCD 24, 9 at 40°. | **Front** face: 9 × M3▼8 on PCD 73 | manual and STEP (measured) |
| Damiao DM‑J4310‑2EC (J4, J5) | Ø35 boss. 6 × M3▼5 on PCD 27; 3 × Ø4 dowel on PCD 24.3 (**phase inferred**) | **Rear** face: 4 × M3▼4 on PCD 38 | official V1.1 manual |
| Feetech STS3215 (J6) | horn 4 × M2 on PCD 14 | body 45.2 × 24.7 × 35 | community STEP; **measure your servo** |

Both RobStrides mount by the face *beside* the output, so the cheeks and the
base deck sit between the motor and the part it drives. The driven part
reaches through the mount plate with a boss and bolts to the spigot.

## Fit‑test coupons: print these before anything else

About 10 g each. Bolt each one to the real part.

1. `RS03_output`, `RS02_output`, `DM4310_output`: bolts and dowel pins must go
   in without force. **The DM4310 dowel ring is inferred from the drawing.** If
   the pins don't line up, change `dowel_phase` / `dowel_pcd` in `ACT` and
   rebuild.
2. `RS03_mount`, `RS02_mount`, `DM4310_mount`: the stator pattern.
3. `bearing_6808`: the bearing should press in by hand with firm pressure.
   Adjust `BRG_FIT` (default −0.10 mm) until it does.
4. `tube_socket`: a snug slide over your carbon tube. Adjust `FIT`.
5. `pulley_30T`: wrap the belt around it. The teeth are an R1.6 arc
   approximation of HTD‑5M. If it rides up or the belt skips, swap in a real
   HTD pulley generator.

## Print settings

PETG‑CF on the Bambu A1, with the hardened 0.4 mm hotend fitted. Dry the
spool first. The PETG‑CF parts weigh about 1.9 kg,
and all printed parts about 2.1 kg (`parts.json`, at 80% of solid). Use 0.2 mm
layers on a textured PEI plate at 70 °C with glue stick. Walls and infill for
each part are in `parts.json`. Use 100% infill for the drive shaft and forearm
flange. Every part fits inside 250 mm.

## Hardware

| Item | Qty | Where |
|---|---|---|
| 6808‑2RS bearing (40 × 52 × 7) | 4 | shoulder plates A/B, elbow plates A/B |
| 6800‑2RS bearing (10 × 19 × 5) | 2 | belt idler |
| HTD 850‑5M‑25 belt | 1 | elbow drive |
| Carbon tube 25 × 21 roll‑wrapped | 1 m | 2 × 162 mm + 1 × 90 mm, plus spares |
| Dowel pin 4 × 12 mm (h6) | 15 | 3 at each of the J1–J5 outputs |
| M3 × 6 / × 8 / × 10 / × 12 socket head | 6 / 10 / 4 / 9 | J4 output; J5 mount + J5 output; J4 mount; RS02 mount |
| M4 × 12 / × 16 / × 18 / × 22 socket head | 18 / 8 / 6 / 6 | J1 ears + J3 output + forearm flange joint; J2 ears; J2 output; J1 output |
| M4 × 40 + nyloc | 14 | tube pinch clamps (12) and mid spacer (2) |
| M5 × 25 + hex nut | 8 | cheek feet into the turret |
| M6 × 30 + T‑nut | 6 | base flange into the plywood |
| M10 × 40 + nyloc + 2 washers | 1 | idler axle |
| M2 × 6 | 4 | servo horn to cup |

Never let a screw go deeper into a motor than its thread (▼ in the table
above). The lengths listed keep at least 1 mm of margin.

## Assembly order

1. **Base.** Bolt the base housing to the plywood. Hang J1 from the deck: 8 ×
   M4 × 12 down from the deck top into the RS03 ears. Route J1's cable out of
   the side slot.
2. **Turret.** Bolt both cheeks to the turret (M5, nuts in the feet) **before**
   it goes on J1. Then bolt the turret to the J1 spigot (6 × M4 × 22 + 3
   dowels) through the deck hole.
3. **J3 side.** Bolt the RS02 to cheek B (9 × M3 × 12 from the inside). Bolt the
   drive shaft to the RS02 output from *inside* the hollow shaft (6 × M4 × 12 +
   3 dowels, with a long ball‑end key).
4. **Upper arm.** Press the 6808s into both shoulder plates. Slide plate B over
   the shaft journal and plate A over the shaft tip. Bolt plate A to the J2
   output through cheek A: insert the bolts **before** pressing that bearing,
   because it covers their heads. Bolt the RS03 (J2) to cheek A.
5. Clamp the two upper tubes, the mid spacer, then the elbow plates with their
   bearings. Fit the belt. Set the idler so the belt deflects 3–4 mm under
   firm thumb pressure mid‑span.
6. **Forearm.** Elbow hub into the elbow plates, J4 onto the hub pad,
   flange, socket, tube, wrist yoke, J5, tool plate, servo, cup, lip ring.
7. Check every joint by hand with the power off. Each should swing through
   its full range without rubbing.

## Stage 3 stand-ins (`stage3_parts.py`, `out/stage3/`)

Stage 3 runs J1, J2, J3 and J5. The simulation (`sim/stage3_sim.py`) found a cup fixed
to the forearm catches at most 54% of tosses, against 76% with J5, so J5 is bought at
stage 3 and two printed parts stand in for J4 and J6 until stage 4:

| Part | Replaces | Print | Hardware |
|---|---|---|---|
| `j4_blank` | J4 DM4310: same 46 mm length, hub and flange bolt patterns | PETG-CF, 6 walls, 100%, back face down | 10 × M3 × 16 + 10 M3 nuts in side slots; printed pins replace the dowels |
| `tool_plate_fixed` | tool plate + STS3215 (servo pocket solid, horn boss) | PETG-CF, 6 walls, 20% gyroid, J5 flange down, tree supports | J5 output bolts as before; 4 × M2 × 10 into the boss for the cup |
| `base_template` | tape measure: 6 × M6 on PCD 150 at 30°, centre hole, front notch | PETG, flat, 2 mm | none |

`stage3.json` records sizes, masses and the interference checks: zero overlap with the
elbow hub, forearm flange, wrist yoke, cup and J5 motor. With the fixed plate, J5 still
first touches the yoke at ±110°, the same as the real tool plate, so the ±105° travel is
unchanged.

## Approximations to know about

- HTD tooth profile: arc approximation (see coupon 5).
- The DM4310 dowel ring phase is inferred; the STS3215 dimensions are from
  community CAD.
- Belt span: the upper‑arm length is solved for the nominal belt pitch length.
  Real belts vary by ±0.5 mm, which the idler takes up.
- J1 relies on the RS03's own output bearing for tipping loads. That bearing
  sits in a humanoid‑leg actuator, which carries far more than this arm puts
  on it.
- Masses are 80% of the solid volume, which fits heavy walls with gyroid
  infill. Real prints vary by ±15%.
