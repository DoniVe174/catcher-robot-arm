# Catcher stage 2: stereo vision rig

Two global-shutter USB cameras on a 450 mm bar watch a thrown tennis ball. The tracker fits a
ballistic path with air drag and streams the predicted intercept (where and when the ball will
cross the catch plane in front of the arm) to the arm controller as UDP/JSON.

| File | What it is |
|---|---|
| `DESIGN.md` | Rig geometry, error analysis, lighting, USB, sync, latency, calibration, simulation results, sources |
| `SHOPPING.md` | Stage 2 parts list with prices and links (≈ $266 core, ≈ $517 recommended) |
| `tracker.py` | Capture → detect → triangulate/fit → predict → UDP. `--sim` synthesises everything. |
| `calibrate.py` | ChArUco board, capture, stereo calibration, camera-to-robot hand-eye, synthetic self-test |
| `vision_mount.py` | CadQuery model of the printed camera-bar parts → `out/stl`, `out/step`, `out/vision_mount.png` |
| `analysis.py` | Recomputes every number in DESIGN.md (geometry, error tables, blur, light, sync, Monte Carlo sweeps) |
| `out/` | Generated: STL/STEP, PNG figures, `design_numbers.json`, `sweeps/*.json`, `sim_run_log.txt` |
| `calib/` | Generated: `charuco_poster.png` (print this), `sim_calib.json`, `selftest_stereo.json`; your `stereo.json` goes here |

## 0. Set up

```bash
python3 -m venv visv && visv/bin/pip install opencv-contrib-python-headless numpy scipy matplotlib
# CAD only (separate venv is fine):
python3 -m venv cq && cq/bin/pip install cadquery matplotlib
```

Tested with Python 3.13, OpenCV 5.1.0 (contrib, for `cv2.aruco`), NumPy 2.5, CadQuery 2.8.
Any OpenCV ≥ 4.7 should work. Use `opencv-contrib-python` (not headless) on the vision PC if you
want the live preview windows.

## 1. Try it without hardware (simulation)

```bash
# Full image-level simulation: renders both cameras (blur, noise, MJPEG round trip), detects,
# fits, predicts, sends UDP, and reports error vs time before arrival
visv/bin/python tracker.py --sim --throws 40 --plot out/sim_prediction_error.png --udp -v

# Fast measurement-level Monte Carlo (skips rendering; centroid noise injected directly)
visv/bin/python tracker.py --sim --sim-level meas --throws 300

# In a second terminal: watch the datagrams the arm controller would receive
visv/bin/python tracker.py --listen
```

Useful sim switches: `--fps 120`, `--exposure-ms 0.5`, `--baseline 0.6`, `--sync` (hardware
trigger), `--fit tri` (triangulate-then-fit), `--detector mono` (OV9281), `--sig-a 0`
(no Magnus/drag-error term), `--model-cd 0.6`, `--no-calib-error`, `--meas-px 0.5`.

All design numbers and sweeps:

```bash
visv/bin/python analysis.py design     # -> out/design_numbers.json, out/design_analysis.png
visv/bin/python analysis.py sweep 150  # -> out/sweeps/*.json (about 10 min on 4 cores)
visv/bin/python analysis.py report
```

## 2. Print and build the rig

```bash
cq/bin/python vision_mount.py          # -> out/stl/*.stl, out/step/*.step, out/vision_mount.png
```

Print settings and orientation for each part are in `out/vision_parts.json`. Use PETG-CF for
the cradles, sliders, saddle and stand adapter, and PETG for the clips, caps and cup ball seat.
Assembly:

1. Push two M5 drop-in T-nuts into the extrusion's **top** slot near each end. Fit a
   `bar_slider` over each pair (its tongue sits in the slot) with M5×12 screws. Slide each one
   until the pivot holes are **450 mm apart**, then tighten.
2. Drop an M5 nut into each slider's side slot (pivot) and an M4 nut into the rear slot (lock).
3. Screw each camera board to a `cam_cradle` with 4 × M2×10 and nuts, lens forward and cable out
   through the window. Fit the cradle on its slider with an M5×30 and washer (pivot) and an
   M4×16 through the arc slot (lock).
4. Put two T-nuts in the **bottom** slot at the centre. Fit the `bar_saddle` with M5×10. Push a
   3/8"-16 nut into the `stand_adapter`, put the adapter between the saddle's knuckles, and add
   the M6×50 hinge bolt with a nyloc nut and the M5×45 pitch lock.
5. Screw the adapter onto the light stand's 3/8" stud. Set the bar's optical centre 1.20 m behind
   the J1 axis, centred on it, and 1.00 m above the plywood (about 1.77 m above the floor). Tilt
   it 6° nose-down and turn each camera ≈ 5° inward (tick marks every 4°). Clip the USB cables
   into the bottom slot.

None of these settings need to be exact: calibration measures what you actually built. After
calibrating, **don't touch the bar**. If it gets bumped, re-run the hand-eye step (5 minutes).

## 3. First contact with the cameras

```bash
v4l2-ctl --list-devices                    # find the two /dev/videoN
visv/bin/python tracker.py --probe --cams 0 2 --exposure-ms 1
```

`--probe` prints the formats each camera really offers, the measured fps, timestamp jitter, the
phase between the cameras and the frame-to-frame brightness flicker. Things to check:

* MJPEG 1280×800 delivers ≥ 95 fps on **both** cameras at once. If not, see DESIGN.md §5 (USB).
* Flicker std below 1%. If it's higher, your lights flicker (DESIGN.md §4).
* Set the exposure manually (`--exposure-ms 1`). Auto-exposure must be off.

## 4. Calibrate

```bash
visv/bin/python calibrate.py board                    # print calib/charuco_poster.png at 100%, matte, on foam board
visv/bin/python calibrate.py capture --cams 0 2       # hold the board STILL in ~40 poses, 0.8-2.5 m, all over both images
visv/bin/python calibrate.py stereo --square 0.0500   # your measured square size, metres -> calib/stereo.json
visv/bin/python calibrate.py handeye-live --cams 0 2  # ball in cup_ball_seat, >= 10 arm poses
visv/bin/python calibrate.py check
visv/bin/python calibrate.py selftest                 # optional: proves the pipeline on synthetic images
```

Good results look like: per-camera RMS < 0.3 px, stereo RMS < 0.5 px, baseline within a few mm
of 450, hand-eye RMS < 3 mm. DESIGN.md §8 gives the full procedure. It covers a touch-point
variant of the hand-eye step if the arm isn't built yet.

## 5. Track

```bash
visv/bin/python tracker.py --calib calib/stereo.json --cams 0 2 --exposure-ms 1 --latency-ms 12 -v
```

Every datagram (default `127.0.0.1:9870`) looks like this:

```json
{"type":"intercept","seq":57,"t_ref":1234.5678,"t_arrive":1234.8012,"t_to_go":0.2101,
 "p":[0.3,-0.112,0.473],"v":[-4.41,0.21,-3.02],"sigma_p":[0.0,0.004,0.005],"sigma_t":0.002,
 "n_obs":52,"chi2":1.1,"x_plane":0.3,"clock":"CLOCK_MONOTONIC"}
```

`p` is the predicted crossing of the catch plane x = 0.30 m, in the robot base frame (origin on
the J1 axis at the plywood top, +x toward the thrower, +z up), in metres. `t_arrive` is on the
PC's `CLOCK_MONOTONIC` (Python `time.monotonic()`). The controller should re-target on every
datagram; the estimate keeps improving until the catch.

## Simulated vs real

Everything here has been exercised in simulation only. No real camera was available. DESIGN.md
§11 lists what still has to be measured on hardware: the real fps, the MJPEG latency, the
timestamp source, flicker, centroid noise on a real ball, and the drag coefficient of your balls.
