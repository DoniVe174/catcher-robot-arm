# Catcher arm: MuJoCo simulation

A MuJoCo model of the Catcher arm, built from the CAD numbers, and two experiments.
`catch_sim.py` runs Monte Carlo catches of a tennis ball tossed from about 3 m.
`throw_sim.py` throws the ball back 3 m. **`RESULTS.md` has the numbers, assumptions and recommendations.**

To watch the arm catch a ball and throw it back in one go, see [`live/`](live/README.md).

## Install

You need Python 3.10 or newer. Tested with MuJoCo 4.2 on Linux (x86-64, 4 cores).

```bash
cd sim
python3 -m venv simv
simv/bin/pip install mujoco numpy scipy matplotlib imageio
```

The filmstrip figures need offscreen OpenGL. On Linux the scripts set `MUJOCO_GL=egl` unless you set it yourself.
On Windows, use `simv\Scripts\python` in place of `simv/bin/python`, and `py` in place of `python3`.
On a headless Ubuntu machine, install `libegl1`, or install `libosmesa6` and run with `MUJOCO_GL=osmesa`. If neither works,
the scripts print "rendering unavailable", skip the filmstrips and still produce everything else.

## Run

```bash
cd sim
simv/bin/python gen_model.py --check        # rebuild catcher.xml from ../cad/out/*.json; prints link masses and COR checks (~2 s)
simv/bin/python throw_sim.py                # release-pose search, throw sweep, fig_throw*.png, results_throw.json (~30 s)
simv/bin/python catch_sim.py                # 200 toss + 200 fast throws, all sweeps, fig_catch_*.png, results_catch.json (~3.5 min)
simv/bin/python catch_sim.py --recommended  # recommended settings and liner-COR robustness, results_catch_recommended.json (~1 min)
```

Times are for 4 cores. The whole set takes about 5 minutes.

* Quick smoke test: `catch_sim.py --n 40 --quick` runs the baseline only (about 3 s) and writes `results_catch_quick.json`.
* Other flags: `--n` (throws per headline set, default 200), `--n-sens` (throws per sensitivity point, default 100),
  `--workers` (default: all cores), `--alpha` (cup-speed fraction), `--rel` (closing-speed target in m/s).
* Every setting lives in the `Cfg` dataclass at the top of `catch_sim.py`. The defaults are 100 fps, 20 ms latency, σ 6 mm, α 0.4,
  100 mm cushion, cup COR 0.5 and beta 0.
* To watch catches in a 3D window, run `simv/bin/python watch.py`. For the bare physics model, run `simv/bin/python -m mujoco.viewer --mjcf catcher.xml`.

Every throw has a fixed seed (`[seed, throw index]`), so reruns reproduce the same numbers on the same MuJoCo version.

## Files

| File | What it is |
|---|---|
| `gen_model.py` | Builds `catcher.xml` from `cad/out/parts.json` and `joint_limits.json`: link masses, actuator table, J3 belt tendon, contact calibration |
| `catcher.xml` | Generated MJCF: 6-DOF arm, RS02 driving the elbow through a 2:1 belt tendon (`q2 + 2·q3`), foam-lined cone cup with TPU lip, tennis ball, bench |
| `arm.py` | Shared code: analytic IK/FK, joint ↔ motor mapping through the belt, actuator torque–speed envelope, quintic trajectories, ball aerodynamics |
| `catch_sim.py` | Catch experiment: perception → prediction → intercept → trajectory → control → cushion |
| `throw_sim.py` | Throw experiment |
| `results_catch.json` | Baseline and fast sets (summary and every throw), sweeps, extras, predictor calibration |
| `results_catch_recommended.json` | Recommended settings (cup tilt) and liner-COR robustness, 200 throws each |
| `results_throw.json` | Release-pose candidates, every throw run, best and 3 m example |
| `fig_catch_outcomes.png` | Catch rate against throw speed (fast set), and actuator use |
| `fig_catch_sensitivity.png` | Catch rate against latency, noise, α, cushion and cup COR |
| `fig_catch_torques.png` | Motor torque and speed, and ball distance, for a typical catch |
| `fig_catch_filmstrip.png` | Rendered frames of that catch |
| `fig_throw.png`, `fig_throw_filmstrip.png` | The 3 m return throw |
| `stage3_sim.py`, `results_stage3_*.json`, `fig_stage3.png` | Fewer joints: the cup fixed to the forearm, against adding J5 |
| `make_media.py` | Renders `../docs/catch.gif` and `../docs/exploded.png` for the main README |
| `RESULTS.md` | Methods, assumptions, results, recommendations, limitations |

## Coordinate frame and conventions

The frame matches the CAD and `arm3d.js`, in metres. The origin is on the J1 axis at the top of the plywood
base plate, with z up. +x points toward the cup side, where the thrower and receiver stand.
Joint signs follow the CAD notes: J2+ leans the arm toward +x, J3+ folds the forearm down, and J5+ tilts
the cup mouth down.

Actuator 3 is the RS02 itself, not the elbow joint. Its command is the motor torque (±17 N·m). Through the belt it puts 2× that torque on the
elbow and 1× on J2, and its speed is `q2' + 2·q3'`. Use `arm.actuate()` to map the joint torques you want to motor commands.

`catcher.xml` is generated, so don't edit it by hand. Change `gen_model.py`, or the CAD JSON it reads, and
regenerate.
