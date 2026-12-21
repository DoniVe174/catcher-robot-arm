# Catcher

A 6-axis robot arm that catches a thrown tennis ball and throws it back. It is built from
quasi-direct-drive motors, carbon tube and parts printed on a Bambu Lab A1.

![Side view of the arm](docs/d_side.png)

**Status:** designed and simulated. No hardware has been tested yet. Stage 1, the
single-motor test bench, is next.

| | |
|---|---|
| Reach | 692 mm |
| Joints | 6 (RobStride RS03 ×2, RS02 ×1; Damiao DM4310 ×2; Feetech STS3215 ×1) |
| Supply | 48 V |
| Estimated cost | about $2,450, including 12% contingency |
| Simulated catch rate | 99.5% of gentle tosses, 92% of fast throws |

The catch rates come from simulation. Expect lower numbers on the real arm, especially at first.

## Where things are

| Folder | What's inside | Start with |
|---|---|---|
| [`cad/`](cad) | Parametric model of the arm, plus STL and STEP files | [cad/README.md](cad/README.md) |
| [`bench/`](bench) | Stage 1: test stand, motor test script, wiring, part links | [bench/README.md](bench/README.md) |
| [`vision/`](vision) | Stage 2: stereo cameras, ball tracker, calibration, mounts | [vision/README.md](vision/README.md) |
| [`sim/`](sim) | MuJoCo catching and throwing simulation, with results | [sim/README.md](sim/README.md) |
| [`docs/`](docs) | Design page with the 3D viewer, and the shopping checklist | see below |

Keep `cad`, `bench` and `sim` side by side: the bench and simulation scripts read files from `cad`.

## Build stages

| Stage | Goal | About |
|---|---|---|
| 1. Test bench | Prove one RS02 motor, the power system and the CAN link | $690 |
| 2. Vision | Track a ball and predict where it will land | $270 |
| 3. Catcher core | J1, J2, J3 and J5 with printed stand-ins for J4 and J6 | $970 |
| 4. Full arm | Add J4, J6, the release latch and the net | $330 |

Stage prices are approximate.

## What to print first

Stage 1 needs four files:

| File | Purpose |
|---|---|
| [coupon_RS02_output.stl](cad/out/coupons/coupon_RS02_output.stl) | Fit check for the motor's output face |
| [coupon_RS02_mount.stl](cad/out/coupons/coupon_RS02_mount.stl) | Fit check for the motor's mounting face |
| [stand.stl](bench/out/stand.stl) | Motor test stand |
| [hub.stl](bench/out/hub.stl) | Joins the motor to the test bar |

PLA is fine for fit checks and the early no-load tests. Use PETG-CF for the loaded, speed and heat
tests and for every arm part. It needs a hardened-steel nozzle.

The arm's own parts are in [`cad/out/stl`](cad/out/stl) and the stage 3 stand-ins are in
[`cad/out/stage3/stl`](cad/out/stage3/stl). Print the matching coupons and check them against your
real motors before printing any arm part.

## Run it

Each folder has its own `requirements.txt`. To watch the arm model in the simulator:

```bash
cd sim
python3 -m venv simv
simv/bin/pip install -r requirements.txt
simv/bin/python -m mujoco.viewer --mjcf catcher.xml
```

To rehearse a motor test without any hardware:

```bash
cd bench
python3 stage1_bench.py step --sim
```

To open the design page, start a local server and visit <http://localhost:8000>. The shopping
checklist is at <http://localhost:8000/shop/>.

```bash
python3 -m http.server 8000 --directory docs
```

## Still to do

- [ ] Build and run the stage 1 bench
- [ ] Catch controller that links the ball tracker to the motors
- [ ] Stage 3 bring-up script
- [ ] Electronics mounting board
- [ ] Release latch (stage 4)

## Safety

This arm uses mains power and moves fast enough to injure someone. Wire the e-stop, contactor, fuses
and regen clamp before powering a motor, wear eye protection, and stay out of reach while it is live.

## Vendor files

RobStride's motor models are not included. `catcher_assembly.step` uses simple stand-ins with the
right dimensions. See [cad/README.md](cad/README.md) for loading the real ones.
