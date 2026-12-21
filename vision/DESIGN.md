# Catcher stage 2: stereo vision rig design

The rig has one job: see a tennis ball thrown from about 3 m and, while it is still 0.2–0.4 s
away, say where and when it will cross the catch plane in front of the arm, accurate to a few
centimetres.

All numbers below come from `analysis.py` (`out/design_numbers.json`, `out/design_analysis.png`)
and from the simulator in `tracker.py` (`out/sweeps/*.json`, `out/sim_run_log.txt`). Rerun them
with the commands in README.md. **No real camera was used.** §11 lists what is unverified.

**Frames and conventions.** The robot base frame is the world: origin on the J1 axis at the top
face of the 450 mm plywood, +x toward the thrower, +z up. The catch plane is x = 0.30 m. The
floor is z = −0.77 m (0.75 m table plus 18 mm ply). A throw is released at x = 2.6–3.2 m,
z = 0.3–1.1 m, and aimed through a 60 × 40 cm window on the catch plane (y ±0.3, z 0.25–0.65,
inside the 692 mm reach), with flight times of 0.5–0.8 s. The ball travels at 4.9–6.2 m/s, and
its apex reaches up to 1.6 m above the ply.

---

## 0. Summary and changes from `index.html`

| | `index.html` | This design | Why |
|---|---|---|---|
| Camera | Arducam OV9281 (B0332), mono, "120 fps" | **Arducam OV9782 (B0385), colour**, same board, lens and price class (mono still supported) | Colour lets the detector use hue. Mono needs background subtraction, which also fires on the thrower, the arm and shadows. |
| Frame rate | 120 fps | **100 fps** MJPEG 1280×800 | Arducam's current B0332 *and* B0385 pages list 100 fps. Simulated: 100 vs 120 fps makes no practical difference (§9). |
| Baseline | 30 cm | **45 cm** on a 500 mm 2020 extrusion | Simulated: 1.1 vs 0.6 cm median error at 200 ms before arrival (§9). No cutting needed. 60 cm is better again but needs a cut 1 m rail. |
| Sync | software timestamps + interpolation | **Same.** Fit the trajectory straight to each camera's 2-D track at its own timestamps ("ray fit"); keep interpolation as a fallback. | Simulated: hardware triggering gives no measurable gain (§6, §9). The UVC trigger mode drops to 50–100 fps anyway. |
| Prediction | parabola, drag "later" | **Drag from day one**, plus a small constant-acceleration term with a tight prior | Drag moves the landing point by about 18 cm over a 0.7 s flight, so it can't wait. |
| Calibration | checkerboard | **ChArUco** (partial views are fine, so you can reach the image corners), plus a ball-in-cup hand-eye | §8 |

**Key numbers**

* **Rig:** cameras 1.20 m behind J1, 1.00 m above the plywood (≈ 1.77 m above the floor), 45 cm
  apart, tilted 6° down, each turned 4.95° inward (axes meet 2.6 m out). It stands on a floor
  light stand. Stock 2.8 mm lens: 68.9° × 46.4° field of view, f = 933 px. Every simulated
  throw stays in view of both cameras from release to the catch plane.
* **3-D noise per frame** at 0.25 px disparity noise: **1.5 mm depth at the catch point**
  (1.6 m range) and 10.6 mm at release (4.2 m). Lateral noise is under 0.6 mm everywhere.
  Systematic calibration error (synthetic self-test): about 1.2 mm in the catch zone, about 4 mm
  over the whole flight.
* **Latency**, photons to motor command: **≈ 20 ms** estimated (15–30 ms range), of which about
  12 ms is camera, USB and JPEG decode. Measure it with the LED test in §7.
* **Prediction error 200 ms before arrival:** **0.6 cm median, 1.3 cm 90th percentile**, all throws within 5 cm (image-level simulation, 60 throws,
  colour detector). 0.6 / 1.3 cm in the 150-throw measurement-level Monte Carlo. The ±5 cm target
  in `index.html` is reached about 400 ms (93% of throws within 5 cm at 400 ms, 97% at 350 ms, 100% from 250 ms) before arrival.
* **Cost:** ≈ $266 core, ≈ $517 with one light and a backdrop (SHOPPING.md).

---

## 1. Rig geometry, lens and field of view

**Sensor.** OV9281 and OV9782 are 1/4" sensors with a 1280 × 800 array of 3 µm pixels
(3.84 × 2.40 mm). The sensor can reach 120 fps at full resolution, 180 fps at VGA and 210 fps at
640 × 400 by subsampling [S5, S6]. The UVC boards' USB bridge limits it to **MJPEG 100 fps** in
1280×800, 800×600, 640×480 and 320×240, and YUY2 to 10 fps [S1, S2, S3]. The smaller MJPEG modes
are almost certainly crops or rescales of the full frame. Neither board lists a binned 640×400
mode, so the lower resolutions buy nothing: **use 1280 × 800**.

**Lens.** Both boards ship with a 2.8 mm f/2.8 M12 low-distortion lens (<1% distortion, Arducam
part M27280M07S, quoted as 70° horizontal) [S3, S4]. Pinhole field of view on the 1280 × 800 array:

| Focal length | Horizontal × vertical FOV | f (px) | Comment |
|---|---|---|---|
| 2.1 mm | 84.9° × 59.5° | 700 | Wider than needed; 25% worse depth |
| **2.8 mm (stock)** | **68.9° × 46.4°** | **933** | Covers all throws from the chosen position |
| 3.6 mm | 56.1° × 36.9° | 1200 | 22% better depth, but only 80% of throws fully in view (high lobs leave the top of the frame) |
| 6.0 mm | 35.5° × 22.6° | 2000 | Far too narrow |

Keep the stock lens. Arducam also says the lens on these boards is not interchangeable [S2].

**Placement.** The cameras sit behind the robot, looking toward the thrower over the arm. They
are closest to the ball where accuracy matters most, which is the end of the flight. The arm
can block one camera for the last few frames at most, and the two cameras are 45 cm apart. The
bar mounts on a **floor-standing light stand, not the table**, so the arm's reaction forces
don't shake the cameras. Placements compared (300 random throws; error is 1σ depth at 0.25 px
disparity noise):

| Placement | Throws fully visible | Depth σ at release / mid-flight / catch |
|---|---|---|
| `index.html`: B 0.30 m, 1.0 m behind, 0.95 m high, 10° down | 98% | 20.1 / 8.3 / 2.4 mm |
| **Chosen: B 0.45 m, 1.2 m behind, 1.0 m high, 6° down, 4.95° toe-in** | **100%** | **14.9 / 6.6 / 2.1 mm** |
| B 0.60 m, same position | 100% | 11.2 / 5.0 / 1.6 mm |
| 0.6 m behind, 0.9 m high, 12° down | 82% (gaps up to 200 ms) | 10.8 / 3.9 / 0.9 mm |
| 3.6 mm lens, chosen position | 80% | 11.6 / 5.1 / 1.6 mm |
| Parallel axes (no toe-in) | 100% | 14.9 / 6.5 / 2.1 mm |

Moving closer improves the numbers on paper, but the steep downward view then loses the catch
point and the apex of high lobs. Toe-in hardly changes accuracy; it centres the overlap on the
flight path. The middle panel of `out/design_analysis.png` shows the side view.

**Mount (`vision_mount.py`).** The long member is a bought 500 mm 2020 extrusion. Seven small
printed parts complete it, each under 100 mm, so all fit the A1's 256 mm bed with
room to spare. They are two camera cradles turning on an M5 pivot under the sensor (±12° toe-in
with an arc-slot lock and 4° tick marks), two sliders keyed into the top slot on drop-in
T-nuts, and a centre saddle with a hinged stand adapter. The adapter has a captive 3/8"-16 nut
for the stand stud and an arc-slot pitch lock (20° down to 8° up; interference checked across
the whole range). There are also cable clips, end caps, and a cup ball seat for the hand-eye
calibration (ball centre 96.9 mm above the cup floor). Preview: `out/vision_mount.png`.

---

## 2. Triangulation error

For a rectified pair, depth error is σ_Z = Z² σ_d / (f B), with f = 933 px and B = 0.45 m. The
table uses the full non-parallel geometry instead: first-order propagation through the actual
DLT triangulation along a typical 0.65 s throw. σ_d is the **disparity** error; each camera's
centroid σ is σ_d/√2. Lateral error (perpendicular to the viewing ray) is small: 0.2–0.6 mm at
0.25 px.

| Time (s) | x (m) | Range (m) | σ_depth at 0.1 px | 0.25 px | 1 px | 4 px | 8 px |
|---|---|---|---|---|---|---|---|
| 0.00 (release) | 3.00 | 4.21 | 4.2 mm | 10.6 mm | 42 mm | 169 mm | 338 mm |
| 0.10 | 2.57 | 3.78 | 3.4 | 8.5 | 34 | 136 | 271 |
| 0.20 | 2.15 | 3.35 | 2.7 | 6.7 | 27 | 107 | 213 |
| 0.30 | 1.73 | 2.94 | 2.0 | 5.1 | 21 | 82 | 164 |
| 0.40 | 1.32 | 2.52 | 1.5 | 3.8 | 15 | 61 | 121 |
| 0.50 | 0.91 | 2.11 | 1.1 | 2.7 | 11 | 43 | 86 |
| 0.60 | 0.50 | 1.75 | 0.7 | 1.8 | 7 | 29 | 59 |
| 0.65 (catch) | 0.30 | 1.60 | 0.6 | 1.5 | 6 | 24 | 48 |

**Which row is realistic?** The ball is 15 px across at release and 40 px at the catch. In the
image-level simulation (rendered ball, shading, motion blur, sensor noise, MJPEG q85), the
sub-pixel centroid has a random error of 0.17 (horizontal) / 0.35 (vertical) px plus a −0.46 px vertical bias. The bias
comes from top lighting and is common to both cameras, so it mostly cancels in disparity. So
**0.1–0.3 px is realistic** with good contrast. 1 px corresponds to a poor threshold or
compression artefacts. 4–8 px corresponds to gross errors (merged with a hand or a shadow,
picking the wrong blob) that the robust fit has to reject. For comparison, the OAK-D Lite
figure in `index.html` (7.5 cm baseline) is 6× worse than this rig at the same pixel error.

**Calibration error** is a systematic bias, not noise. The synthetic self-test
(`calibrate.py selftest`) renders 30 ChArUco pairs and runs the real calibration code. It
recovers focal length to 0.07–0.13%, the stereo rotation to 0.05° and the baseline vector to
0.8 mm. The resulting 3-D bias is **1.2 mm (median) in the catch zone** and 3.7 mm over the whole
flight (worst 9 mm, at 4 m). The hand-eye fit from 15 ball poses has 1.7 mm RMS residual. Every
simulation run applies a random calibration error of this size.

---

## 3. Motion blur and exposure

The ball moves 4.9–6.2 m/s. Its image speed is highest near the catch, where it is closest and
crossing the field of view: up to 3.1 px/ms. In mid-flight, when it mostly approaches the
cameras, it is about 0.5 px/ms.

| Exposure | Blur, typical | Blur, worst (near catch) |
|---|---|---|
| 0.25 ms | 0.1 px | 0.8 px |
| 0.5 ms | 0.2 px | 1.6 px |
| **1 ms** | **0.5 px** | **3.1 px** |
| 2 ms | 1.0 px | 6.2 px |
| 4 ms | 1.9 px | 12.4 px |
| 8.3 ms (auto-exposure at 120 fps) | 4.0 px | 25.8 px |

Blur alone doesn't bias the centroid of a symmetric streak. The intensity-weighted centroid
lands at mid-exposure, which is the timestamp the tracker uses. Blur does lower the peak
contrast and stretches the blob, though. **Use a fixed 1 ms exposure** (or 0.5 ms with ≥ 3,000
lux), with auto-exposure off and gain set by hand. The detector accepts capsule-shaped blobs.

---

## 4. Lighting

**Photon budget.** For a Lambertian scene, the image-plane illuminance is E·ρ·T/(4N²). This
uses f/2.8 (datasheet), about 10¹⁶ photons/(s·m²·lux) for a white LED and 9 µm² pixels.
OmniVision publishes no visible-light quantum efficiency for these sensors, only NIR
sensitivity [S5], so QE is assumed at 0.55 for mono and 0.35 for the green channel of the
colour sensor.

| Scene illuminance | 1 ms exposure: ball (ρ ≈ 0.6), mono | colour, G channel | Black backdrop (ρ ≈ 0.04) |
|---|---|---|---|
| 300 lux (ordinary room) | 256 e⁻ | 163 e⁻ | 17 e⁻ |
| 800 lux | 682 | 434 | 45 |
| **1,500 lux (minimum)** | 1,279 | 814 | 85 |
| **3,000 lux (target)** | 2,557 | 1,627 | 170 |
| 6,000 lux | 5,114 | 3,254 | 341 |

A photographic cross-check agrees. Mid-grey at ISO 100, f/2.8 and 1/1000 s needs about 19,600
lux. At ×8 gain (≈ ISO 800) that drops to 2,450 lux, and a ρ = 0.6 ball needs about a third of it.

* An ordinary room at 300 lux technically works at 1 ms with high gain. The result is noisy,
  though, and MJPEG compression smears the noise.
* **Aim for ≥ 1,500 lux, ideally 3,000 lux, over the flight volume.** One Neewer CB60B (34,000 lux
  at 1 m with its reflector [S12]) gives about 5,400 lux on-axis at 2.5 m. That is enough for
  1 ms, or 0.5 ms if blur near the catch matters.
* **Flicker.** Mains-driven LEDs and fluorescent tubes ripple at 100/120 Hz. Cheap LED floods
  often do too. At 1 ms exposure and 100 fps, that turns into frame-to-frame brightness changes
  and beat patterns. Use DC-driven video lights at 100% output (PWM dimming can flicker), or
  daylight. `tracker.py --probe` reports frame-to-frame brightness flicker; keep it under 1%.
* **Placement.** Put the lights to the side and slightly behind the cameras, about 1.5 m either
  side of the flight line and about 2.2 m high, aimed at mid-flight. They must not appear in
  either camera's view: glare blooms and MJPEG smears it. Lighting from above or the side
  gives the ball a bright top. The tracker's saturating centroid weights keep that shading bias
  under 0.5 px.

**Backdrop.** Hang a matte black 10 × 12 ft backdrop about 1 m behind the thrower. It covers the
far third of the flight, where the ball is smallest (15 px) and depth is weakest. Black gives
the best contrast for both colour and mono, and the thrower's skin and clothes don't match the
ball's hue. Don't use green screen, because the ball is yellow-green. Keep yellow, lime and
fluorescent objects out of view, and watch for beige floors and walls under warm light. Check
the HSV mask once with `--detector hsv` on an empty scene.

---

## 5. USB bandwidth and modes

| Stream | Data rate |
|---|---|
| Raw 8-bit 1280×800 at 100 fps (not offered over UVC) | 102 MB/s |
| YUY2 1280×800 at 100 fps (camera caps YUY2 at 10 fps) | 205 MB/s |
| **MJPEG 1280×800 at 100 fps, about 80 kB/frame (simulated q85 frames: 78 kB)** | **≈ 8 MB/s per camera** |
| USB 2.0 High-Speed: maximum isochronous rate per endpoint (3 × 1024 B per 125 µs microframe) | 24.6 MB/s |
| USB 2.0 periodic limit per bus (80% of microframes) | ≈ 48 MB/s |

* **Raw is impossible on USB 2.0.** MJPEG is the only usable mode, and it is what the camera
  offers at 100 fps.
* **Two cameras on one USB 2.0 bus may not start together**, even though their *actual* MJPEG
  traffic (2 × 8 MB/s) fits easily. UVC cameras pick an isochronous alternate setting from
  their declared maximum payload, often the full 3 KB per microframe. Two such reservations
  (2 × 24.6 MB/s) exceed the bus's periodic limit, and the second camera then fails to open
  (Linux reports "No space left on device"). A USB 3 hub doesn't help: USB 2.0 devices use the
  hub's single 480 Mb/s USB 2.0 half. **Plug each camera directly into its own root port.**
  Check with `lsusb -t` that they sit under different root ports or buses. Use an add-in PCIe
  USB card if the PC is short of ports. The `uvcvideo` `quirks=0x80` (FIX_BANDWIDTH) option
  only helps uncompressed formats.
* **CPU.** JPEG decode of a 1280×800 colour frame took **2.9 (p95 6.9) ms** here (libjpeg-turbo via
  OpenCV). Detection plus the trajectory fit took a further 2.8 ms per frame (decode plus pipeline 5.7 ms median, 10.6 ms p95). At 2 × 100 fps that is
  about one CPU core in total. In live mode the decode runs inside each camera's capture thread
  (OpenCV releases the GIL), leaving about 0.5 core of Python on the main thread. A modern
  4-core PC is fine. A Raspberry Pi 4 isn't.

---

## 6. Synchronisation

**Hardware trigger, as it exists.** The B0332 and B0385 boards have reserved trigger pads, F
(FSIN) and G. Arducam's UVC trigger mode is enabled with `v4l2-ctl -c exposure_dynamic_framerate=1`
(the "low-brightness compensation" control). A rising edge ≥ 2 µs then starts one exposure.
Arducam says this mode reaches 100 fps at minimum exposure [S7]. A forum user could get only
50 fps [S8]. The sensor datasheet explains the drop: in "external trigger snapshot" mode, each
FSIN edge wakes the sensor, and that takes 61,396 input-clock cycles (≈ 2.6 ms at 24 MHz)
before integration starts [S6]. Arducam's examples drive the pin from 3.3 V Raspberry Pi or
Arduino GPIO, but the sensor's own I/O is 1.8 V. The board's input level isn't documented, so
add a 1 kΩ series resistor or a level shifter.

**Free-running cameras.** Each camera runs on its own crystal at a nominal 100 fps. The phase
between them is arbitrary and drifts slowly. Pairing each frame with the other camera's nearest
frame leaves up to 5 ms of mismatch. With known timestamps:

| Pairing method | Triangulation error, median / 95th pct / max |
|---|---|
| Nearest frame (no correction) | 4.1 / 12.4 / 15.5 mm |
| Linear interpolation of the other camera's 2-D track | 0.06 / 0.15 / 0.23 mm |
| Quadratic interpolation (3 samples), used in `tracker.py --fit tri` | < 0.01 mm |
| **Ray fit (default): fit the 3-D trajectory directly to both cameras' 2-D observations, each at its own timestamp** | exact by construction |

The remaining error is timestamp error: about 6 mm per ms at 6 m/s. A constant offset common
to both cameras only shifts the predicted arrival time by the same amount. A constant offset
*between* the cameras acts like a triangulation error, so measure it once (§7, LED test) and
put it in `--latency-ms`. Random jitter of 0.3 ms (simulated) costs about 2 mm per point, which
the fit averages away.

**Simulation verdict** (§9): hardware sync gives the same error as free-running with the ray
fit. **Don't build the trigger for stage 2.** Keep the Pico in the parts box in case your
cameras' buffer timestamps turn out to be unusable (`--probe` will show it).

**Timestamps.** `tracker.py` uses the V4L2 buffer timestamp (OpenCV `CAP_PROP_POS_MSEC`).
`uvcvideo` sets it on `CLOCK_MONOTONIC` when the frame's first USB packet arrives, and Python's
`time.monotonic()` reads the same clock. The tracker subtracts a fixed latency (`--latency-ms`,
default 12 ms, measured as in §7) to estimate mid-exposure. If the backend returns no usable
timestamp, it falls back to host arrival time, which adds 1–2 ms of jitter.

---

## 7. Latency budget (photons to motor command)

| Stage | Estimate | Basis |
|---|---|---|
| Exposure, to mid-exposure (the time stamped) | 0.5 ms | 1 ms exposure |
| Sensor readout (global shutter, after exposure) | ≈ 7–8 ms | 1280×800 at 10 bits over 2-lane 800 Mb/s MIPI ≈ 6.4 ms; the sensor's 120 fps limit implies ≤ 8.3 ms [S6] |
| MJPEG encode in the UVC bridge, streamed with readout | ≈ 1–3 ms | unverified (bridge chip undocumented) |
| USB transfer of the last packets | ≈ 1–3 ms | 80 kB at ≤ 24.6 MB/s, mostly overlapped |
| `uvcvideo` completion, V4L2 dequeue | ≈ 0.5 ms | |
| JPEG decode | 2.9 (p95 6.9) ms | measured here |
| Detection (ROI) and trajectory fit/prediction | ≈ 2.8 (p95 ≈ 4) ms | measured here (median per frame) |
| UDP to the controller (localhost) | < 0.1 ms | |
| Controller pickup (1 kHz loop) | 0.5 ms average | |
| IK, Ruckig re-plan | ≈ 0.2 ms | estimate |
| CAN command frame (1 Mb/s, ≈ 130 µs per frame) | 0.1–0.4 ms | `index.html` electronics section |
| **Total** | **≈ 20 ms (15–30 ms)** | about 12 ms of it before the PC sees the frame |

This matches the 15–30 ms "grey sliver" in `index.html`. Latency affects catching only through
the time it removes from the arm's motion budget: the prediction itself is timestamped. In
simulation, adding 20 ms of extra latency changed the error at a given time-before-arrival by
less than 0.1 cm in the median (up to 0.4 cm at p90) (§9). The prediction simply becomes available 20 ms later.

**Measure it (LED test).** Use a Pico 2 to flash an LED in view of both cameras, and have it
print its own `time.monotonic`-synchronised timestamps over USB serial. Simpler still: let the
PC toggle the LED through the Pico and log the send time. The offset between the LED's on-time
and the frame timestamp in which it first appears, averaged over 200 flashes, is
`--latency-ms` for each camera. Their difference is the inter-camera offset. The resolution is
one frame (10 ms) per flash, but averaging random phases gets you well under 1 ms.

---

## 8. Calibration procedure

1. **Intrinsics and stereo extrinsics (ChArUco).** Print `calib/charuco_poster.png` (11 × 8
   squares, 50 mm, DICT_5X5_100, 550 × 400 mm) at 100% on matte foam board. Measure a square
   with calipers. Lock focus and exposure; changing focus changes the intrinsics. Then run
   `calibrate.py capture`. It saves a pair only when the board has been still for 4 frames in
   both cameras, because unsynchronised cameras see a moving board at different times. Collect
   about 40 poses at 0.8–2.5 m: tilted up to ±40°, filling the image corners (ChArUco's partial
   views help here), across the whole catch volume. Then run
   `calibrate.py stereo --square <measured>`. It calibrates each camera (5-parameter distortion;
   views with more than 3× the median error are dropped and the fit redone), then runs
   `stereoCalibrate` with the intrinsics fixed, then a joint refinement that is kept only if it
   lowers the error. Targets: RMS < 0.3 px per camera, < 0.5 px stereo, baseline within a few mm
   of 450 mm.
2. **Camera to robot (hand-eye), ball in the cup (preferred).** Drop `cup_ball_seat` into the
   cup with a ball on it. Its centre is 96.9 mm along the cup axis above the cup's inner floor;
   compute it in the robot frame from your forward kinematics. Jog the arm to **≥ 10
   well-spread poses** filling the catch volume. `calibrate.py handeye-live` detects the ball
   in both cameras (median of 30 frames), triangulates it in the camera-1 frame, and solves the
   rigid transform by Kabsch/SVD with outlier rejection. It writes `T_world_cam1` into
   `stereo.json`. Target: RMS residual < 3 mm (synthetic test: 1.7 mm). The tracker sees the
   same ball through the same detector during calibration, so detector biases largely cancel.
3. **Hand-eye before the arm exists (touch points).** Lay the ChArUco board flat on the table
   in a known spot, or touch ≥ 4 board corners with a pointer whose robot-frame position you
   know (a ruler square against the plywood edges is enough to start). Get the corners' camera
   positions from the stereo pair: triangulate the detected corners and write `cx,cy,cz` or
   `u1,v1,u2,v2` columns. Then run `calibrate.py handeye --points file.csv`.
4. **Drag coefficient.** Log 20–30 real throws and fit Cd offline as the value that minimises the
   ray-fit residual over whole trajectories. Pass it with `--model-cd`. The default is 0.55. Fuzzy
   tennis balls measure 0.5–0.6 depending on wear and speed. A wrong Cd (0.45 against a true
   0.50–0.62) costs about 1 mm at 200 ms in simulation, because the acceleration term absorbs it.
5. **Each session:** `calibrate.py check`, then throw three balls into a box at a measured spot
   and compare.

---

## 9. Tracker and simulated performance

**Pipeline** (`tracker.py`):

* **Capture.** One capture thread per camera, MJPEG 1280×800 at 100 fps, manual 1 ms exposure,
  V4L2 timestamps. Frames are processed in arrival order with no re-ordering delay, and stale
  frames (> 20 ms old) are dropped.
* **Detection.** HSV threshold (H 22–48, S ≥ 80, V ≥ 70 on OpenCV's 0–180 hue scale), a
  morphological open, contours, then filters on area and on circularity *or* fill ratio
  (blurred balls are capsules). The search is global at half resolution until the ball is found.
  After that it is a ±60 px region of interest around the predicted position, with a cost for
  distance from the prediction and size mismatch. Options: a running-average
  background-difference mask (`hsv+bg`, `bg`) and `mono` (brightness OR background difference)
  for the OV9281.
* **Sub-pixel centroid.** Moments of a soft "yellowness" map, (R+G)/2 − B, inside the dilated
  mask. The weights saturate at half the peak, so the edges carry the sub-pixel information and
  the shaded interior doesn't pull the centroid.
* **Fit (`ray`, default).** The state is position, velocity and a small extra acceleration at
  the newest frame's time. The model is gravity plus quadratic drag (k = ρ C_d A / 2m) plus that
  acceleration, which has a Gaussian prior σ_a = 0.1 m/s² and absorbs Magnus lift and Cd error.
  Gauss–Newton minimises the reprojection error of every observation in a 0.6 s window, each at
  its own timestamp, with Huber weights. Drag is integrated by vectorised Picard iteration
  (≈ 30 µs) and re-linearised each step. Wind-up and hand frames are dropped automatically: the
  oldest observations are discarded while their χ² > 25. The `tri` fit (interpolate, triangulate,
  weighted 3-D fit) is kept for comparison.
* **Prediction.** Integrate forward to the plane x = 0.30 m, propagate the covariance, and send
  a UDP datagram on every update.

**Simulator** (`--sim`). This is not the tracker's own model. The "truth" is RK4 with drag
(true Cd drawn from 0.50–0.62, model uses 0.55) and **Magnus lift** (C_L 0–0.15 about a random
axis). A 150 ms non-ballistic wind-up in the hand comes first, and the hand stays in view until
30 ms after release. The cameras free-run with random phase, 0.3 ms timestamp jitter and 1%
frame drops. A random calibration error is applied (focal length 0.2%, principal point 0.5 px,
stereo 0.03° and 0.5 mm, camera-to-robot 0.1° and 3 mm). The image level renders a cluttered room
(person, beige box, bright window, black robot, black backdrop) with motion blur (7 sub-samples),
top shading, sensor noise and an MJPEG q85 round trip, then runs the real detector. The
measurement level skips rendering and adds 0.3 px Gaussian centroid noise. "Time before
arrival" counts from when the prediction is *available*: frame timestamp + 12 ms camera latency
+ measured processing + 1 ms. It also always uses the latest prediction at that moment.

**Headline: image-level simulation, 60 throws, colour detector, 100 fps, 1 ms**
(`out/sim_run_log.txt`, `out/sim_prediction_error.png`):

| Time before arrival | Throws with a prediction | Median error | 90th pct | Within 5 cm | Arrival-time error, median / 90th pct |
|---|---|---|---|---|---|
| 450 ms | 100% | 2.6 cm | 8.3 cm | 78% | 6.6 / 20.7 ms |
| 400 ms | 100% | 1.9 | 4.7 | 93% | 4.2 / 11.0 |
| 350 ms | 100% | 1.4 | 3.3 | 97% | 3.4 / 8.6 |
| 300 ms | 100% | 1.1 | 2.9 | 98% | 3.0 / 6.9 |
| 250 ms | 100% | 0.8 | 2.1 | 100% | 2.7 / 5.3 |
| **200 ms** | **100%** | **0.6** | **1.3** | **100%** | **2.3 / 4.0** |
| 150 ms | 100% | 0.4 | 1.1 | 100% | 1.3 / 2.7 |
| 100 ms | 100% | 0.4 | 0.8 | 100% | 0.9 / 2.3 |
| 50 ms | 100% | 0.3 | 0.7 | 100% | 0.7 / 1.6 |

* Error is the 3-D distance between the predicted and true crossing points on x = 0.30 m.
* Centroid error over 10,096 detections, measured against the true mid-exposure projection:
  RMS 0.60 px, 90th percentile 1.08 px, bias (+0.01, −0.46) px, std (0.17, 0.35) px.
* Per frame: MJPEG 78 kB; decode 2.9 ms median (6.9 ms p95); decode + detect + fit 5.7 ms
  median (10.6 ms p95). Measured on this container's CPU, single-threaded Python.
* The fit's own uncertainty (`sigma_p` and `sigma_t` in the datagram) is now the covariance of
  the *crossing point*. This was fixed after the headline run and doesn't change the predictions.
  A 30-throw check run showed it tracking the actual error well (0.8 cm reported vs 0.5 cm
  median actual at 200 ms; 1.9 vs 1.6 cm at 350 ms), on the conservative side.

**Measurement-level Monte Carlo, 150 throws per configuration**: median / 90th-percentile
intercept error in cm (`out/sweeps/`):

| Configuration | 350 ms | 250 ms | **200 ms** | 150 ms | 100 ms |
|---|---|---|---|---|---|
| **Headline** (B 0.45 m, 100 fps free-run, ray fit, 0.3 px, σ_a 0.1) | 1.2/2.6 | 0.7/1.6 | **0.6/1.3** | 0.5/1.2 | 0.5/1.3 |
| Baseline 0.30 m (`index.html`) | 1.7/4.0 | 1.0/2.1 | 1.1/2.1 | 0.9/2.2 | 1.0/2.1 |
| Baseline 0.60 m | 1.0/2.2 | 0.6/1.3 | 0.5/1.2 | 0.5/1.2 | 0.5/1.1 |
| 120 fps | 1.1/3.0 | 0.8/1.5 | 0.6/1.4 | 0.6/1.3 | 0.7/1.3 |
| Hardware-synchronised cameras | 1.1/2.7 | 0.7/1.5 | 0.6/1.3 | 0.5/1.2 | 0.6/1.4 |
| `tri` fit (interpolate and triangulate) | 1.2/2.4 | 0.7/1.6 | 0.6/1.2 | 0.6/1.2 | 0.6/1.2 |
| No acceleration term (σ_a = 0) | 1.0/2.4 | 0.7/1.5 | 0.6/1.1 | 0.5/1.0 | 0.4/1.0 |
| Loose acceleration prior (σ_a = 0.6) | 3.4/7.8 | 1.5/3.4 | 0.9/2.2 | 0.7/1.6 | 0.6/1.5 |
| Wrong Cd in the model (0.45) | 1.3/3.1 | 0.9/1.7 | 0.7/1.4 | 0.6/1.3 | 0.6/1.2 |
| Centroid noise 0.15 px | 1.0/2.0 | 0.6/1.3 | 0.5/1.1 | 0.5/1.1 | 0.5/1.1 |
| Centroid noise 0.6 px | 1.9/4.2 | 1.1/2.7 | 0.9/1.8 | 0.7/1.6 | 0.7/1.5 |
| Centroid noise 1.0 px | 3.5/8.5 | 1.9/4.5 | 1.3/2.9 | 1.1/2.2 | 0.9/1.9 |
| Perfect calibration | 1.2/2.7 | 0.7/1.3 | 0.5/1.1 | 0.3/0.8 | 0.3/0.7 |
| +20 ms extra latency | 1.3/3.0 | 0.7/1.8 | 0.6/1.5 | 0.6/1.2 | 0.6/1.2 |
| *Image level, colour, 60 throws* | 1.4/3.3 | 0.8/2.1 | 0.6/1.3 | 0.4/1.1 | 0.4/0.8 |
| *Image level, mono `--detector mono`, 20 throws* | 0.6/3.1 | 0.7/1.9 | 0.5/1.6 | 0.6/1.1 | 0.6/0.9 |

Differences of about 0.1–0.2 cm between rows are within Monte Carlo noise: 150 throws, and
every configuration uses the same seed, so the same throws.

What the sweeps say:

* **Baseline.** 0.30 m is clearly worse than 0.45 m, and 0.60 m is only slightly better. 0.45 m
  on an uncut 500 mm rail is the sweet spot.
* **Frame rate and sync.** 120 fps and hardware sync are within noise of 100 fps free-running.
  The ray fit uses every frame at its true time, so neither is worth buying or building.
* **`ray` vs `tri` fit.** Equivalent here. `ray` is the default because it is exact for
  unsynchronised cameras and doesn't need interpolation.
* **Acceleration prior.** σ_a = 0.6 m/s² lets the fit chase noise early in the flight (3.4 cm
  at 350 ms). σ_a = 0 is about as good as 0.1 when the model is right. 0.1 is the default as
  insurance against Cd error and spin.
* **Centroid noise is the main lever.** Going from 0.3 to 1.0 px roughly triples the error at
  250 ms. Hence the lighting and backdrop.
* **The floor** at about 0.5 cm near the end of the flight is calibration bias and Magnus. A
  perfect calibration lowers it slightly.

**Mono (OV9281) result, image level, 20 throws.** The prediction error *when it works* is
similar to colour: 0.5/1.6 cm at 200 ms. The detector is much less reliable, though. The
brightness-or-background-difference mask keeps locking onto the window, the thrower and the
hand: centroid error RMS 95 px, 90th percentile 7.3 px. The fit's outlier rejection saves most
throws, but **1 of 20 throws never produced a prediction**, and the 450 ms 90th-percentile error
is 16.6 cm. This is the measured basis for preferring the colour B0385. Mono needs a
controlled scene (black backdrop, nothing bright in view) to be trusted.

---

## 10. Backdrop and room layout

* The **thrower** stands about 3 m in front of J1. Behind them, about 1 m, hangs the 10 × 12 ft
  black backdrop (keep it at least 0.5 m from the thrower, so shadows stay off it).
* The **camera stand** is 1.2 m behind J1 on the floor, bar 1.77 m above the floor. It sits
  behind the net cage if you have one: a missed ball flies straight at the cameras.
* **Lights:** one CB60B (two if you can) on stands about 1.5 m to the side of the flight line,
  level with or just behind the robot, 2.2 m high, aimed at mid-flight, outside both cameras'
  views.
* **Out of the cameras' view:** windows (sunlight changes and saturates), screens, yellow or
  green objects, and anything that moves except the thrower and the arm.

---

## 11. Unverified, to measure on real hardware

1. **Real fps with two cameras together** at MJPEG 1280×800. The spec says 100; the B0332
   datasheet also says 120. Run `--probe`.
2. **Timestamps.** Whether OpenCV's `CAP_PROP_POS_MSEC` returns the `uvcvideo` buffer time on
   your kernel, and the jitter. `--probe` reports both.
3. **Glass-to-buffer latency and the inter-camera offset.** The 12 ms default is an estimate.
   Use the LED test.
4. **Trigger mode** (if ever needed): achievable fps, and the input voltage on the F pad.
5. **Real centroid noise** on a real ball under your lights. The simulator's 0.1–0.3 px is an
   idealisation of MJPEG artefacts, lens softness and the ball's fuzz.
6. **Light flicker** of the specific lamps (`--probe`).
7. **Drag and spin of real tossed balls.** Fit Cd from logs. Heavy topspin could exceed the
   simulated C_L ≤ 0.15. If it does, increase `--sig-a`.
8. **The photon budget** uses assumed QE values. Trust the `--probe` image histogram over the
   table in §4.
9. **Board hole pattern.** The cradle has both the 34 × 34 and 28 × 28 M2 patterns that Arducam
   quotes. Check your board before printing, and check where its rear connector sits; the
   cradle has a 22 × 16 mm window for it.
10. **Robot occlusion in the last frames, and the arm's own motion** in the background. Neither is
    simulated. The black PETG-CF arm should fail the hue test.

---

## 12. Sources

* [S1] Arducam B0332 OV9281 USB camera product page (100 fps MJPEG; 70° H lens; trigger ports): https://www.arducam.com/arducam-100fps-global-shutter-usb-camera-board-1mp-720p-ov9281-uvc-webcam-module-with-low-distortion-m12-lens-without-microphones-for-computer-laptop-android-device-and-raspberry-pi.html
* [S2] RobotShop listing RB-Adu-256 / B0332 (URL says 120fps, page says 100 fps; "lens not interchangeable"): https://www.robotshop.com/products/arducam-120fps-global-shutter-usb-camera-board-1mp-ov9281-uvc-m12-lens
* [S3] Arducam B0385 OV9782 colour USB camera product page (100 fps MJPEG, IR-cut, trigger): https://www.arducam.com/100fps-global-shutter-color-usb-camera-board-1mp-ov9782-uvc-webcam-module-with-low-distortion-m12-lens-without-microphones-for-computer-laptop-android-device-and-raspberry-pi-arducam.html
* [S4] B0332 datasheet v1.0 (EFL 2.8 mm, f/2.8, <1% distortion, M12×0.5, both 120 and 100 fps listed): https://cdn.robotshop.com/media/A/Adu/RB-Adu-256/pdf/arducam-1mp-ov9281-usb-camera-120fps-global-shutter-uvc-low-distortion-m12-lens-datasheet.pdf ; B0385 datasheet (lens 2G2P+IR, F2.8, MOD 0.3 m): https://core-electronics.com.au/attachments/localcontent/B0385_OV9782_Global_Shutter_UVC_Camera_Datasheet_19190316e78.pdf
* [S5] OmniVision OV9281 product brief (1280×800 at 120 fps, VGA 180 fps, 3 µm pixels, frame sync; NIR sensitivity only): https://www.ovt.com/wp-content/uploads/2024/05/OV9281-PB-v1.4-WEB.pdf ; OV9782: https://www.ovt.com/wp-content/uploads/2025/03/OV9782-PB-v1.0-WEB.pdf
* [S6] OV9281/OV9282 datasheet (modes 120/130/180/210 fps; FSIN; external trigger snapshot timing, 61,396 XVCLK wake-up): https://www.v-visiontech.com/web/userfiles/download/OV9281_CSP5_DS_1.01.pdf
* [S7] Arducam docs, External Trigger Mode for the OV9281 UVC camera (F/G pads, ≥ 2 µs pulse, 100 fps max, `exposure_dynamic_framerate`): https://docs.arducam.com/UVC-Camera/Appilcation-Note/External-Trigger-Mode/OV9281-Global-Shutter/
* [S8] Arducam forum, "OV9281 UVC FPS drop with trigger" (50 fps achieved): https://forum.arducam.com/t/ov9281-uvc-fps-drop-with-trigger/2776
* [S9] Arducam docs, hardware trigger with external signal (OV9281 120 fps full-res = 983 Mb/s raw): https://docs.arducam.com/USB-Industrial-Camera/Connect-and-Sync-Multi-Stereo-Cameras/Hardware-Trigger-with-External-Signal/
* [S10] Arducam B0266 synchronised OV9281 stereo kit (MIPI only, 2560×800 at 60 fps; the hardware-synced alternative if USB ever fails): https://www.arducam.com/arducam-1mp2-stereoscopic-camera-bundle-kit-for-raspberry-pi-nvidia-jetson-nano-xavier-nx-two-ov9281-global-shutter-monochrome-camera-modules-and-camarray-stereo-camera-hat.html
* [S11] Arducam UB0232 (discontinued OV9281 UVC, 120 fps 1280×800 and 210 fps 640×400; lens option table): https://www.arducam.com/blog/product/arducam-1mp-ov9281-global-shutter-usb-camera-board-with-low-distortion-m12-lens-dual-microphones-uvc-usb2-0-webcam-module-for-computer-laptop-android-device-and-raspberry-pi-ub0232/
* [S12] Neewer CB60B (34,000 lux at 1 m with reflector), B&H: https://www.bhphotovideo.com/c/product/1770478-REG/neewer_66602613_cb60b_bi_color_70w_led.html
* [S13] OpenCV ChArUco / `cv2.aruco.CharucoDetector`, `calibrateCamera`, `stereoCalibrate` documentation: https://docs.opencv.org/4.x/df/d4a/tutorial_charuco_detection.html
* `index.html` (this project): Vision & software section, build-plan stage 2, BOM, risks.
