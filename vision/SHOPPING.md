# Stage 2 shopping list: stereo vision rig

Prices are in US dollars, as listed when checked on 15–16 December 2026. They exclude tax and
shipping. Every link below is a product page found in that check. Items marked "≈" are estimates
with no single product link (local hardware store or print shop). Stock changes quickly, and
Arducam boards in particular go in and out of stock at resellers.

## One change from the main plan: colour cameras, not mono

`index.html` picks the **Arducam OV9281 (B0332, monochrome)**. This list swaps it for the
**Arducam OV9782 (B0385, colour)**. It is the same 38 × 38 mm board, the same 1/4" 1280 × 800
global-shutter sensor family, the same 2.8 mm / 70° lens, the same UVC/MJPEG interface and the
same trigger pads, for $10 more per camera. There are two reasons:

1. **Colour makes the ball easy to find.** A yellow-green ball against people, the moving black
   arm and the room is a hue test (HSV). In monochrome, the ball is just "bright" or "moving".
   That means background subtraction, which also fires on the thrower's arm, on shadows and on
   the robot. `tracker.py --detector mono` supports the OV9281 as a fallback, and it was tested
   in simulation (see DESIGN.md §9).
2. **Neither board runs at 120 fps any more.** Arducam's current product pages for **both**
   B0332 and B0385 list **MJPEG 100 fps** at 1280 × 800. The RobotShop page in `index.html`
   still has "120fps" in its URL, but the listing itself now says 100 fps. The B0332 datasheet
   v1.0 lists both "120fps" and "100fps" for the same modes, so it is unclear which applies.
   The sensor itself can reach 120 fps; the USB bridge is the limit. Plan for 100 fps. The
   simulation shows 100 vs 120 fps makes almost no difference (DESIGN.md §9).

If you already own B0332s, keep them and run `--detector mono` with the black backdrop.

## A. Core: needed to track balls at all

| # | Item | Qty | Unit | Line | Link / note |
|---|---|---|---|---|---|
| 1 | Arducam **B0385** 1MP OV9782 colour global-shutter USB camera, 2.8 mm M12 low-distortion lens, 1 m cable | 2 | $59.99 | $119.98 | [arducam.com B0385](https://www.arducam.com/100fps-global-shutter-color-usb-camera-board-1mp-ov9782-uvc-webcam-module-with-low-distortion-m12-lens-without-microphones-for-computer-laptop-android-device-and-raspberry-pi-arducam.html) (in stock). Mono alternative: [B0332, $49.99](https://www.arducam.com/arducam-100fps-global-shutter-usb-camera-board-1mp-720p-ov9281-uvc-webcam-module-with-low-distortion-m12-lens-without-microphones-for-computer-laptop-android-device-and-raspberry-pi.html) |
| 2 | 2020 V-slot extrusion, 500 mm, 4-pack (the bar plus 3 spares) | 1 | $24.99 | $24.99 | [Iverntech 4 × 500 mm, Amazon B087PWGBM7](https://www.amazon.com/Iverntech-European-Standard-Anodized-Extrusion/dp/B087PWGBM7). The OpenBuilds 500 mm rail is marked unavailable right now. |
| 3 | M5 drop-in T-nuts, 10-pack (6 used) | 1 | $2.34 | $2.34 | [OpenBuilds drop-in tee nuts](https://us.openbuilds.com/drop-in-tee-nuts/) |
| 4 | Light stand for the camera bar, 9.5 ft, air-cushioned; 5/8" spigot with 3/8"-16 stud | 1 | $54.95 | $54.95 | [Impact LS-96HABI, B&H](https://www.bhphotovideo.com/c/product/1274797-REG/impact_ls_96habi_9_5_heavy_duty_air.html). Stands on the floor, not the table, so arm vibration doesn't shake the cameras. |
| 5 | USB 2.0 A-male to A-female extension, 6 ft, 2-pack | 1 | $7.99 | $7.99 | [Cable Matters, Amazon B00N9HRUJU](https://www.amazon.com/Cable-Matters-2-Pack-Extension-Extender/dp/B00N9HRUJU). The 1 m camera lead plus 1.8 m stays inside USB 2.0's 5 m limit. Plug each camera **straight into its own PC port, not a hub** (DESIGN.md §5). |
| 6 | Long screws not in the stage 1 kit: M5×30 (2), M5×45 (1), M6×50 + M6 nyloc (1), M4×16 + nuts (2), M2×10 + M2 nuts (8), one 3/8"-16 hex nut, M5 washers | 1 | ≈$8 | ≈$8 | ≈ any hardware store. M3–M5 short screws come from the stage 1 assortment. |
| 7 | ChArUco board: `calib/charuco_poster.png` printed at 100% on a 24 × 18 in foam board, **matte** | 1 | $25.99 | $25.99 | [Office Depot foamboard poster](https://www.officedepot.com/a/products/9629314/Custom-Foamboard-Posters/). Alternatives: [Staples foam board, from $19.99](https://www.staples.com/services/printing/custom-posters/) or [FedEx mounted poster, from $40.99](https://www.office.fedex.com/default/mounted-poster.html). Measure a square with calipers afterwards; print shops rescale. |
| 8 | Tennis balls, optic yellow, 4 cans (12 balls) | 1 | $21.99 | $21.99 | [Wilson Championship 4-can, Amazon B00JG92XW4](https://www.amazon.com/dp/B00JG92XW4) |
| 9 | PETG-CF for the 7 printed parts (≈200 g) | — | — | $0 | From the stage 1 spool (about $6 worth) |
| | **Core subtotal** | | | **≈ $266** | |

## B. Recommended: lighting and backdrop

Lighting and backdrop are the difference between a tracker that works in the evening and one
that works only on bright afternoons. DESIGN.md §4 explains the numbers: aim for ≥ 1,500 lux,
ideally 3,000 lux, across the flight volume at a 1 ms exposure, from flicker-free sources.
These items carry straight over to the catching stages.

| # | Item | Qty | Unit | Line | Link / note |
|---|---|---|---|---|---|
| 10 | Neewer **CB60B** 70 W bi-colour COB light with reflector: 34,000 lux at 1 m, about 5,400 lux at 2.5 m | 1 | $135.99 | $135.99 | [B&H](https://www.bhphotovideo.com/c/product/1770478-REG/neewer_66602613_cb60b_bi_color_70w_led.html). Run it at 100% output; PWM dimming can flicker. Test it with `tracker.py --probe`. |
| 11 | Light stand for it | 1 | $54.95 | $54.95 | [Impact LS-96HABI, B&H](https://www.bhphotovideo.com/c/product/1274797-REG/impact_ls_96habi_9_5_heavy_duty_air.html) |
| 12 | Black backdrop, 10 × 12 ft, with 8.5 × 10 ft stand, hung behind the thrower | 1 | $59.99 | $59.99 | [BEIYANG kit, Amazon B0D8PLVYH1](https://www.amazon.com/BEIYANG-Background-Black-Adjustable-Photography/dp/B0D8PLVYH1) |
| | **Recommended subtotal** | | | **$250.93** | |

## C. Nice to have

| # | Item | Qty | Unit | Line | Link / note |
|---|---|---|---|---|---|
| 13 | Second CB60B and stand, for even, shadow-free light from both sides | 1 | $190.94 | $190.94 | Same links as 10 and 11 |
| 14 | Raspberry Pi Pico 2, plus a 5 mm LED and a 330 Ω resistor | 1 | $5.00 | ≈$6 | [PiShop US](https://www.pishop.us/product/raspberry-pi-pico-2/). Used for the LED latency test and the optional hardware trigger (DESIGN.md §6). |
| 15 | Penn Championship, 12 cans (36 balls), for long logging sessions | 1 | $34.97 | $34.97 | [Walmart](https://www.walmart.com/ip/Penn-Championship-Extra-Duty-Tennis-Balls-12-cans-36-balls/20636276) |
| 16 | Rigid aluminium ChArUco target, 400 × 300 mm, only if the foam board warps | 1 | €134 (≈$157) | ≈$157 | [calib.io ChArUco](https://calib.io/products/charuco-targets). Choose DICT_5X5 and pass its geometry to `calibrate.py`. |

## Totals

| Tier | What you get | Total |
|---|---|---|
| A only | Tracks balls in good daylight or a brightly lit room | **≈ $266** |
| A + B (**recommended**) | One flicker-free key light, a black backdrop | **≈ $517** |
| A + B + C13 | Two lights | **≈ $708** |

**Compared with `index.html`:** the build plan budgets ≈ $165 for stage 2 ($120 cameras, $35 bar
and tripod, $10 balls). That covers tier A apart from the stand, print and cables, and assumed
120 fps mono cameras. Lighting and backdrop weren't in the budget. They are the main addition
here, and you can skip them at first if you test in daylight (sunlight doesn't flicker).

## Not needed

* **A USB 3 hub.** The cameras are USB 2.0 devices. Behind any hub, including a USB 3 hub, both
  share one 480 Mb/s USB 2.0 link, and two UVC cameras that each reserve their full isochronous
  bandwidth may fail to start together. Use two root ports, or a PCIe USB card if you run out.
* **A depth camera.** DESIGN.md §2 has the numbers.
* **Replacement lenses.** The stock 2.8 mm lens is the right choice (DESIGN.md §1). Arducam says
  the lens is not user-replaceable.
