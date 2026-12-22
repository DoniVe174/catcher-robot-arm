# Catcher

A 6-axis robot arm that catches a thrown tennis ball and throws it back. It is built from
quasi-direct-drive motors, carbon tube and parts printed on a Bambu Lab A1.

<p align="center"><img src="docs/catch.gif" width="720" alt="Simulated slow-motion catches: the arm swings its orange cup into the path of a tennis ball, meets it and slows down with the ball inside."></p>

**[Explore the arm in 3D](https://donive174.github.io/catcher-robot-arm/)** in your browser, or [tick off parts on the shopping list](https://donive174.github.io/catcher-robot-arm/shop/).

**Status:** designed and simulated, not built yet. The animation above is a physics simulation, not
footage. Next is stage 1, a test bench for a single motor.

| | |
|---|---|
| Reach | 692 mm |
| Joints | 6: RobStride RS03 ×2 and RS02 ×1, Damiao DM4310 ×2, Feetech STS3215 ×1 |
| Structure | 19 printed parts (PETG-CF, PETG and TPU) and 25 mm carbon tube |
| Vision | Two 100 fps global-shutter cameras |
| Supply | 48 V |
| Estimated cost | about $2,450, including 12% contingency |
| Simulated catches | 99.5% of gentle tosses and 92% of fast throws, with the recommended cup tilt |

Expect lower catch rates on the real arm, especially at first. The biggest unknown is how a real
foam-lined cup bounces. [sim/RESULTS.md](sim/RESULTS.md) has the assumptions and limits.

## Watch it catch and throw (Windows)

1. Install [Python](https://www.python.org/downloads/) 3.10 or newer, if you don't have it.
2. On this page, click the green **Code** button, then **Download ZIP**. Right-click the ZIP and choose **Extract All**.
3. Open the extracted folder and double-click **`WATCH_SIMULATION.bat`**.

The first run downloads the simulator, which takes a minute or so. Then the arm catches a ball and throws it back, over and
over. Drag to turn, scroll to zoom, **Space** to pause, **S** for slow motion, **N** for the next throw.
On a Mac or Linux, or for more views, see [Run it](#run-it).

## Start here

| I want to... | Go to |
|---|---|
| Buy the parts | [Shopping lists](docs/SHOPPING.md) |
| Print the first parts | [What to print first](#what-to-print-first) |
| Wire and test the first motor | [Stage 1 guide](bench/STAGE1.md), and [commands for Windows](bench/WINDOWS.md) |
| Build the arm | [Stage 3 guide](docs/STAGE3.md) and [CAD notes](cad/README.md) |
| Set up the cameras | [Vision guide](vision/README.md) |
| Watch the simulation | [Double-click launcher](#watch-it-catch-and-throw-windows), or [more ways to run it](#run-it) |

## How it works

1. Two cameras track the ball and fit its path, including air drag.
2. The tracker predicts where and when the ball will arrive, about 200 ms ahead.
3. The arm swings the cup to that point and matches part of the ball's speed.
4. The cup slows over 100 mm as the ball lands, so the ball doesn't bounce out.

<p align="center"><img src="docs/exploded.png" width="640" alt="Exploded view of the arm: plywood base, orange base housing, black motors, white shoulder cheeks, upper arm with its belt, forearm, wrist and catching cup."></p>

The heavy motors sit at the base and shoulder to keep the arm light. The elbow is driven by a belt from
the shoulder. The black cylinders are motors, orange and white parts are printed, and the blue rim is soft TPU.

![Side view with dimensions](docs/d_side.png)

## What's in each folder

| Folder | What's inside |
|---|---|
| [`cad/`](cad) | Parametric model of the arm, plus STL and STEP files |
| [`bench/`](bench) | Stage 1: test stand, motor test script, wiring and part links |
| [`vision/`](vision) | Stage 2: ball tracker, camera calibration and mounts |
| [`sim/`](sim) | MuJoCo catching and throwing simulation, with results |
| [`docs/`](docs) | Shopping lists, stage 3 guide, and the design page with its 3D viewer |

Keep `cad`, `bench` and `sim` side by side: the bench and simulation scripts read files from `cad`.

## Build stages

| Stage | Goal | About |
|---|---|---|
| 1. Test bench | Prove one RS02 motor, the power system and the CAN link | $690 |
| 2. Vision | Track a ball and predict where it will land | $270 |
| 3. Catcher core | J1, J2, J3 and J5 with printed stand-ins for J4 and J6 | $970 |
| 4. Full arm | Add J4, J6, the release latch and the net | $330 |

Stage prices are approximate. In simulation, the stage 3 arm already catches 76% of gentle tosses.

## What to print first

Stage 1 needs four files:

| File | Purpose |
|---|---|
| [coupon_RS02_output.stl](cad/out/coupons/coupon_RS02_output.stl) | Fit check for the motor's output face |
| [coupon_RS02_mount.stl](cad/out/coupons/coupon_RS02_mount.stl) | Fit check for the motor's mounting face |
| [stand.stl](bench/out/stand.stl) | Motor test stand |
| [hub.stl](bench/out/hub.stl) | Joins the motor to the test bar |

PLA is fine for fit checks and the early no-load tests. Use PETG-CF for the loaded, speed and heat
tests and for the arm's structural parts. It needs a hardened-steel nozzle.

The arm's own parts are in [`cad/out/stl`](cad/out/stl) and the stage 3 stand-ins are in
[`cad/out/stage3/stl`](cad/out/stage3/stl). Print the matching coupons and check them against your
real motors before printing any arm part.

## Run it

Each folder has its own `requirements.txt`. To watch the arm catch in the simulator:

```bash
cd sim
python3 -m venv simv
simv/bin/pip install -r requirements.txt
simv/bin/python watch.py
```

It plays simulated catches in a 3D window. Add `--speed 1` for real time, `--fast` for harder throws or
`--pose` to look at the arm standing still. On a Mac, use `simv/bin/mjpython watch.py`. On Windows, in a
Command Prompt:

```bat
cd sim
py -m venv simv
simv\Scripts\pip install -r requirements.txt
simv\Scripts\python watch.py
```

**With VS Code:** install Python 3.10 or newer, open this folder in VS Code and press Ctrl+Shift+B
(Cmd+Shift+B on a Mac). The first run also installs the simulator. For the other views, use
**Terminal > Run Task**.

To watch it catch *and* throw back, run `live/play.py` in place of `watch.py`. See [sim/live](sim/live/README.md).

To rehearse a motor test without any hardware (nothing to install). On Windows, type `py` instead of
`python3`, and see the [Windows guide](bench/WINDOWS.md):

```bash
cd bench
python3 stage1_bench.py step --sim
```

To open the design page, start a local server and visit <http://localhost:8000>. The shopping
checklist with tick boxes is at <http://localhost:8000/shop/>.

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

## License

[Apache 2.0](LICENSE)
