# Shopping lists

The [checklist page](shop/index.html) has the same items with tick boxes. Open it from a local server (see the main [README](../README.md#run-it)).

## Stage 1 shopping list

Everything for the one-joint test bench: one RobStride 02 on a printed stand, with the 48 V supply, e-stop chain and CAN link that the whole arm reuses.

Prices and links were checked on 16 December 2026: single units, US stores, before shipping and tax. Stock changes daily, so check again at checkout. Buy the items marked **order first** straight away: they go out of stock.

### Motor and control

| Item | Qty | USD | Why, and what to check | Buy |
|---|---|---|---|---|
| **RobStride 02 actuator** (order first)<br>RS02 · becomes the arm’s J3 | 1 | $145 | The motor under test. Ships from China via Seeed and comes with one XT30(2+2) cable. Stock comes and goes. | [Seeed $145](https://www.seeedstudio.com/Robostride-02-Actuator-p-6665.html)<br>[OpenELAB, US warehouse $195](https://openelab.com/products/robstride02-qdd-joint-motor-module) |
| **RobStride USB-CAN debug adapter**<br>Seeed 100012096 | 1 | $15 | Needed by RobStride Motor Studio to set the CAN ID, zero, calibrate and update firmware. It only talks to RobStride’s own app; your code uses the CANable. | [Seeed $15](https://www.seeedstudio.com/Robostride-CAN-USB-Driver-Board-p-6708.html) |
| **CANable 2.0 USB-CAN adapter**<br>Makerbase CANable 2.0 | 1 | $19 | The real control link (CAN at 1 Mbps). Stock and candleLight firmware both work. Makerbase ships from China in about 2 weeks; Openlight’s is made in the US. The arm needs a second one at stage 3. | [Makerbase $19](https://makerbase3d.com/product/makerbase-canable-2-0-usb-to-can-adapter-analyzer-canfd-slcan-socketcan-candlelight-klipper)<br>[Openlight $35](https://openlightlabs.com/products/canable-2-0) |
| **USB isolator, full speed**<br>ADuM3160 module | 1 | $14 | The CANable isn’t isolated. This keeps motor current out of your PC if a 0 V lead comes loose. Reviews are mixed; test it before relying on it. | [HiLetgo, Amazon $14](https://www.amazon.com/HiLetgo-ADUM3160-Voltage-Isolator-Support/dp/B07235PR4V)<br>[Tindie $15](https://www.tindie.com/products/blinkingsilver/usb-isolator-adum316/) |
| **XT30(2+2) female-to-female cable, 300 mm**<br>Seeed BCCA4009 · cut in half for 2 pigtails | 1 | $8 | Power plus CAN_H and CAN_L in one plug, to match the motor. | [Seeed $8](https://www.seeedstudio.com/Power-Cable-XT30-2-2-Female-to-XT30-2-2-Female-300mm-p-6822.html)<br>[5 pigtails, Amazon $13](https://www.amazon.com/dp/B0H1W7D2KW) |

### Power

| Item | Qty | USD | Why, and what to check | Buy |
|---|---|---|---|---|
| **Mean Well LRS-600N2-48 power supply**<br>LRS-600N2-48 | 1 | $75 | 600 W; 960 W for 5 s on 120 V mains. Powers the whole arm later. In stock at ODrive’s shop. | [ODrive shop $75](https://shop.odriverobotics.com/products/mean-well-48v-600w-high-peak-power-supply)<br>[TRC $85](https://www.trcelectronics.com/products/mean-well-lrs-600n2-48) |
| **Fused, switched IEC inlet, fuses and mains cord**<br>Schurter 4304.6090 · Littelfuse 0218010.MXP (T10A) ×2 · Qualtek 312014-01 cord | 1 | $35 | Mains in a box, not on bare terminals. | [Inlet, Digi-Key $17](https://www.digikey.com/en/products/result?keywords=4304.6090)<br>[Fuses $2 each](https://www.digikey.com/en/products/result?keywords=0218010.MXP)<br>[Cord $13](https://www.digikey.com/en/products/result?keywords=312014-01) |
| **ODrive Regen Clamp** (order first)<br>PWR-CLMP1-ST · includes 2 Ω 50 W resistor | 1 | $89 | Sold out in December 2026: join the restock list now. Stops a hard stop pushing the bus past the motor’s 60 V limit; skip the fast-stop tests until it arrives. The in-stock Applied Motion RC880 works the same way but brakes through 10 Ω (about 5 A): fine for one RS02, too small for the whole arm. | [ODrive shop $89](https://shop.odriverobotics.com/products/odrive-regeneration-clamp)<br>[RC880 fallback $108](https://www.applied-motion.com/s/product/rc880amp1000333/01t5i000000xzJkAAI) |

### Safety

| Item | Qty | USD | Why, and what to check | Buy |
|---|---|---|---|---|
| **Latching mushroom e-stop in a box**<br>AutomationDirect GCX3131 (1 NC, twist release) + SA101SL enclosure | 1 | $22 | Its contact only switches the contactor coil, never motor current. Free shipping over $49. | [E-stop $12](https://www.automationdirect.com/adc/shopping/catalog/pushbuttons_-z-_switches_-z-_indicators/emergency_stop_pushbuttons/gcx3131)<br>[Enclosure $9.50](https://www.automationdirect.com/adc/shopping/catalog/enclosures_-a-_racks/pushbutton_enclosures/sa101sl) |
| **100 A DC contactor, 48 V coil, with diode and zener** (order first)<br>Altran ALEV100-EAH · Vishay 1N4007-E3/54 · onsemi 1N5359BG | 1 | $46 | Breaks the 48 V line when the e-stop drops its 122 mA coil. -EAH is the 48 V coil with an auxiliary contact and a 1,000 V rating; the plain -E is out of stock until March. Main contacts are polarised: +A1 to the supply. Terminal screws aren’t included: two M5 × 10. | [Contactor, Digi-Key $44](https://www.digikey.com/en/products/result?keywords=2040-ALEV100-EAH-ND)<br>[1N4007](https://www.digikey.com/en/products/result?keywords=1N4007-E3%2F54)<br>[1N5359BG](https://www.digikey.com/en/products/result?keywords=1N5359BG) |
| **58 V fuses and a MINI inline holder**<br>Littelfuse 0997025.WXN 25 A ×2 · 0997010.WXN 10 A ×2 · holder 0FHM0002SXJ | 1 | $13 | Ordinary blade fuses are rated 32 V DC and may not clear a 48 V fault. The TAC fuses first planned are discontinued; these are MINI size, so the holder must be MINI too. | [25 A, Digi-Key $1](https://www.digikey.com/en/products/result?keywords=0997025.WXN)<br>[10 A](https://www.digikey.com/en/products/result?keywords=0997010.WXN)<br>[Holder $8.50](https://www.digikey.com/en/products/result?keywords=0FHM0002SXJ) |

### Wiring

| Item | Qty | USD | Why, and what to check | Buy |
|---|---|---|---|---|
| **Wiring kit**<br>14 AWG silicone red/black, 22 AWG CAN twisted pair, XT30 and XT60 pairs, Wago 221, ring terminals, 120 Ω ×2, 6 mm aluminium plate | 1 | $100 | About $60 if you already have Wagos and some scrap aluminium. The plate heat-sinks the regen clamp: 24 A brake pulses exceed its 20 A free-air rating. | [14 AWG wire $12](https://www.amazon.com/dp/B017TFR6SM)<br>[CAN wire $15](https://andymark.com/products/can-bus-wire-25ft)<br>[Wago 221 $26](https://www.amazon.com/dp/B08W3QXN9B)<br>[XT60 $9](https://www.amazon.com/Amass-6Pairs-Connector-XT60E-F-Multicopter/dp/B0CFL3YSZS)<br>[XT30 $9](https://www.amazon.com/dp/B07CTRH86M)<br>[120 Ω](https://www.digikey.com/en/products/result?keywords=CF14JT120R)<br>[Ring terminals $12](https://www.amazon.com/CHANZON-QA5-Fully-Insulated2/dp/B0CP5QSP68)<br>[Plate $18](https://www.amazon.com/Uxney-Aluminum-Precision-Electrical-Industrial/dp/B0GYYZ2ZNG) |

### Printing and hardware

| Item | Qty | USD | Why, and what to check | Buy |
|---|---|---|---|---|
| **Bambu A1 hotend, hardened steel 0.4 mm**<br>Bambu FAH019 | 1 | $15 | Fit it before printing anything carbon-filled: PETG-CF wears out the A1’s stock stainless nozzle. | [Bambu store](https://us.store.bambulab.com/search?q=hotend%20a1%20hardened)<br>[3DJake $12](https://www.3djake.com/bambu-lab/hotend-a1-series) |
| **PETG-CF filament, 1 kg**<br>Elegoo or Bambu PETG-CF 1.75 mm · first of about 3 kg | 1 | $19 | Prints the coupons, the stand and the hub. Dry it first (60 °C, 8 h). | [Elegoo $19](https://us.elegoo.com/products/petg-cf-filament-1-75mm-colored-1kg)<br>[Bambu $32](https://us.store.bambulab.com/products/petg-cf) |
| **Bolts, nuts and dowel pins**<br>M3/M4/M5 socket-head kit · M5 × 45 ×30 · Ø4 × 12 mm dowels | 1 | $32 | The stand needs 9 × M3 × 12, 6 × M4 × 12, 3 dowels and 2 × M5 × 45 with nuts. General kits stop at 20 mm, so the M5 × 45s are a separate pack. | [Kit $16](https://www.amazon.com/dp/B07DDBWH1S)<br>[M5 × 45 $8](https://www.amazon.com/BNUOK-Socket-Head-Screws-Black/dp/B0F99L2J8H)<br>[Dowels $8](https://www.amazon.com/dp/B0F54CRD4J) |

### Test rig

| Item | Qty | USD | Why, and what to check | Buy |
|---|---|---|---|---|
| **Aluminium flat bar and a 5 lb weight plate**<br>1 × ⅛ in × 3 ft (25 × 3 mm) · CAP 5 lb cast iron (2.27 kg) | 1 | $20 | Weigh the plate and drill its hanging hole 600 ÷ mass(kg) mm from the axis: 265 mm for 2.27 kg. That keeps the load at 5.9 N·m, the RS02’s rating. | [Bar, Home Depot $12](https://www.homedepot.com/p/Everbilt-1-in-x-3-ft-1-8-in-Thick-Aluminum-Flat-Bar-6205/332735165)<br>[Plate, Walmart $8.50](https://www.walmart.com/ip/CAP-Barbell-Standard-Cast-Iron-Weight-Plate-5-Lbs-Black/20470508) |
| **Digital luggage scale**<br>10 g steps | 1 | $12 | Pull on the bar to measure held torque. | [Horizon, Amazon $12](https://www.amazon.com/dp/B0178BTGXU) |
| **Safety glasses**<br>ANSI Z87.1 · 3M SecureFit | 1 | $9 | Wear them whenever the motor is enabled. | [Home Depot $9](https://www.homedepot.com/p/3M-Secure-Fit-Clear-Anti-Fog-Eyewear-SF200P1-DC/326330293) |

**Total: $688**

Optional: a filament dryer such as the [Sunlu S2](https://store.sunlu.com/collections/sunlu-filament-dryer/products/new-version-sunlu-filadryer-s2) (about $46) if you have no other way to dry PETG-CF. Not on the list because you probably own them: your Bambu A1, a Windows or Linux PC and a multimeter (about $25 if not). The stand needs only the bolts listed here; the full arm's hardware list is in the CAD package.

### What you print

All in PETG-CF on the A1, with the hardened hotend fitted and the spool on the external holder. About 520 g of the first 1 kg spool. Print the coupons first: if a coupon fits badly, adjust the clearance in the CAD before printing the stand.

| Part | Settings | Grams |
|---|---|---|
| Coupon RS02_output | 6 walls, 50% gyroid | ≈10 |
| Coupon RS02_mount | 6 walls, 50% gyroid | ≈10 |
| Other 7 fit coupons (RS03, DM4310, 6808 bearing, tube socket, 30T pulley) | same; optional now, needed by stage 3 | ≈70 |
| Test stand | 6 walls, 50% gyroid, on its base | 268 |
| Hub | 6 walls, 50% gyroid, flange down | 159 |

### Before you power anything

- Wire to the [stage 1 wiring diagram](../bench/STAGE1.md#stage-1-wiring): 25 A 58 V fuse, then the contactor, then the regen clamp, then the motor.
- The RS02 has no CAN terminator inside: put one 120 Ω resistor across CAN_H and CAN_L in its lead, and switch on the CANable's.
- Bolt the regen clamp and its resistor to the aluminium plate.
- Keep the supply at 48 V. The contactor coil is rated 52 V and the motor 60 V.
- Wear the safety glasses whenever the motor is enabled.

## Stage 3 shopping list

Everything the arm adds to the stage 1 bench: two RobStride 03s, the J5 wrist motor, bearings, belt, carbon tube, fasteners and filament. J4 and J6 stay printed stand-ins until stage 4.

Prices and links were checked on 17 December 2026: single units, US stores, before shipping and tax. Stock changes daily, so check again at checkout. Buy the items marked **order first** straight away: they go out of stock.

### Motors and control

| Item | Qty | USD | Why, and what to check | Buy |
|---|---|---|---|---|
| **RobStride 03 actuator** (order first)<br>RS03 · J1 base and J2 shoulder | 2 | $450 | Each should come with an XT30(2+2) lead. Bolt the RS03 output and mount coupons to the first one that arrives before printing the base, turret and cheek A: Seeed’s datasheet drawing shows a different bolt pattern from RobStride’s own CAD, which the parts follow. | [Seeed $225 each](https://www.seeedstudio.com/Robostride-03-Actuator-p-6774.html) |
| **Damiao DM-J4310-2EC V1.1, 48 V version** (order first)<br>J5 wrist pitch | 1 | $150 | The motor the simulation says to buy now: it lifts simulated catches from 54% to 76% of tosses. Check it’s the 48 V version; the standard one is rated 24 V. Comes with its XT30(2+2) power/CAN lead and a 3-pin serial lead. | [Robotics Center $150, 48 V in stock](https://www.roboticscenter.ai/es/store/product/damiao-dm-j4310-2ec-v11)<br>[Foxtech from $116 (check voltage)](https://store.foxtech.com/dm-j4310-2ec-v1-1-mit-driven-brushless-servo-joint-motor-with-dual-encoders-gear-reduction-for-robotic-arms)<br>[Manual](https://raw.githubusercontent.com/dmBots/DM-J4310-2EC/master/manual/DM-J4310-2EC%20V1.1%20Geared%20Motor%20User%20Manual%20V1.3%202026-09-14.pdf) |
| **USB-to-serial adapter, 3.3 V**<br>CP2102 | 1 | $8 | Damiao motors are set up (CAN ID, mode, firmware) through their 3-pin serial port with Damiao’s Windows debugging assistant. | [Waveshare](https://www.waveshare.com/product/iot-communication/wired-comm-converter/cp2102-usb-uart-board-type-c.htm)<br>[Pololu](https://www.pololu.com/product/1317) |
| **Second CANable 2.0 and USB isolator**<br>Makerbase CANable 2.0 · ADuM3160 isolator | 1 | $33 | J5 gets its own CAN bus, so the three RobStrides keep bus A to themselves and the loop can run at 500 Hz–1 kHz. | [CANable $19](https://makerbase3d.com/product/makerbase-canable-2-0-usb-to-can-adapter-analyzer-canfd-slcan-socketcan-candlelight-klipper)<br>[Isolator $14](https://www.amazon.com/HiLetgo-ADUM3160-Voltage-Isolator-Support/dp/B07235PR4V) |

### Power and wiring

| Item | Qty | USD | Why, and what to check | Buy |
|---|---|---|---|---|
| **Fused motor drops**<br>Littelfuse 0997015.WXN 15 A ×2 · MINI holder 0FHM0002SXJ ×3 | 1 | $30 | One fused drop per motor after the contactor: 15 A for each RS03; the 10 A fuses from stage 1 go to the RS02 and the DM4310. | [15 A fuses](https://www.digikey.com/en/products/result?keywords=0997015.WXN)<br>[Holders $8.50](https://www.digikey.com/en/products/result?keywords=0FHM0002SXJ) |
| **XT30(2+2) cables, sleeve and zip ties**<br>Seeed BCCA4009 ×2 · 10 mm braided sleeve | 1 | $28 | Pigtails for the distribution block. The J5 lead must reach about 1 m from the base to the wrist: extend it with the stage 1 14 AWG wire and CAN pair, and leave a loop at J1 and the shoulder. | [Seeed $8 each](https://www.seeedstudio.com/Power-Cable-XT30-2-2-Female-to-XT30-2-2-Female-300mm-p-6822.html) |

### Mechanical

| Item | Qty | USD | Why, and what to check | Buy |
|---|---|---|---|---|
| **6808-2RS bearings, 40 × 52 × 7 mm**<br>Shoulder and elbow plates | 4 | $40 | Print the bearing coupon first: it should press in by hand with firm pressure. | [Uxcell, Walmart $9.99](https://www.walmart.com/ip/6808-2RS-Deep-Groove-Ball-Bearing-40x52x7mm-Double-Sealed-Chrome-Steel-Bearing/631340571)<br>[Zoro $10.95](https://www.zoro.com/tritan-radial-ball-bearing-ps-40mm-61808-2rs-61808-2rs-prx/i/G2098236/) |
| **6800 bearings, 10 × 19 × 5 mm, 10-pack**<br>Belt idler (2 used) | 1 | $10 | Shielded (ZZ) are fine for the idler. | [Newegg 6800ZZ $9.99](https://www.newegg.com/p/325-003X-00S59)<br>[VXB 6800-2RS](https://vxb.com/products/6800-2rs-10x19-sealed-10x19x5-bearing-pack-of-10) |
| **HTD timing belt, 850 mm, 5 mm pitch, 25 mm wide**<br>HTD 850-5M-25 | 1 | $29 | Elbow drive at 2:1. Check it meshes with the 30T pulley coupon. Gates through Zoro is about $59. | [V-Belt Supply $28.56](https://www.vbeltsupply.com/products/850-5m-25-synchronous-timing-belt) |
| **Carbon tube, 25 mm OD, 1 m**<br>25 × 21 or 25 × 22, roll-wrapped | 1 | $35 | Cut 2 × 162 mm and 1 × 90 mm with a fine saw through masking tape. Only the outside diameter matters; set FIT with the tube-socket coupon. | [eBay, 25 × 21 option](https://ebay.com/itm/154369605514)<br>[Easy Composites 25 × 22 (UK)](https://www.easycomposites.co.uk/25mm-roll-wrapped-carbon-fibre-tube-metric) |
| **¾ in birch plywood, 2 × 2 ft**<br>PureBond project panel | 1 | $16 | Cut to 450 mm square, drill with the printed template, and clamp it to a heavy bench. | [Home Depot $16.21](https://www.homedepot.com/p/311925829) |
| **Fasteners for the arm**<br>M4 × 40 + nylocs, M4 × 16/18/22, M5 × 25 + nuts, M6 × 30 + T-nuts, M3 × 16 + nuts, M2 × 10, M10 × 40 | 1 | $50 | Counts: M4 × 40 ×14 with nylocs; M4 × 16 ×8, × 18 ×6, × 22 ×6; M5 × 25 ×8 with nuts; M6 × 30 ×6 with T-nuts; M3 × 16 ×10 with nuts; M2 × 10 ×4; one M10 × 40 with nyloc and 2 washers; a long 3 mm ball-end hex key. Count your Ø4 dowels: the arm needs 12. | [M4 × 40](https://www.zoro.com/midwest-fastener-m4-070-socket-head-cap-screw-black-oxide-steel-40-mm-length-10-pk-71358/i/G602508604)<br>[M4 nylocs](https://www.zoro.com/midwest-fastener-nylon-insert-lock-nut-m4-070-steel-class-8-zinc-plated-50-pk-53662/i/G102526887)<br>[M6 × 30](https://www.zoro.com/8020-m6-100-socket-head-cap-screw-black-oxide-steel-30-mm-length-11-6530/i/G0817183/)<br>[M6 T-nuts](https://www.homedepot.com/p/310563969)<br>[M3 nuts](https://www.zoro.com/midwest-fastener-hex-nut-m3-05-stainless-steel-not-graded-100-pk-55117/i/G302519115/) |

### Printing

| Item | Qty | USD | Why, and what to check | Buy |
|---|---|---|---|---|
| **PETG-CF filament, 1 kg**<br>Elegoo or Bambu PETG-CF | 2 | $42 | With the spool left from stage 1, enough for the 2.1 kg of arm parts plus brims and supports. Dry it first. | [Elegoo $20.99](https://us.elegoo.com/products/petg-cf-filament-1-75mm-colored-1kg)<br>[Bambu $32](https://us.store.bambulab.com/products/petg-cf) |
| **PETG 1 kg and TPU 95A**<br>Cup, idler roller, template; lip ring | 1 | $35 | Any brand with an A1 profile. | [Elegoo filament](https://us.elegoo.com/collections/1kg-filament) |
| **Liner foams to test**<br>6 mm EVA sheet · slow-rebound memory foam offcut | 1 | $15 | Drop a tennis ball 1 m onto each: keep the one that rebounds under 25 cm, and glue it into the cup. | [6 mm EVA, Walmart](https://www.walmart.com/ip/6mm-EVA-Foam-Roll-White-Foam-Sheet-for-Cosplay-Armor-Costumes-High-Density-100-kg-m3-14x39-in/831251556)<br>[McMaster EVA sheet](https://www.mcmaster.com/products/eva-foam-sheet-stock/) |

**Total: $971**

Not needed until stage 4: the second DM4310 (J4), the STS3215 servo (J6), the release latch and the net. The full hardware list is in the CAD package README.

### What you print

PETG-CF on the A1 unless marked, about 2.3 kg in all including the coupons. Print and check the coupons before anything else. The three new parts come from `cad/stage3_parts.py`.

| Part | Settings | Grams |
|---|---|---|
| Fit coupons not printed yet (RS03, DM4310, 6808, tube socket, 30T pulley) | 6 walls, 50% gyroid. Print first | ≈60 |
| Base housing | 6 walls, 35% gyroid; deck face down; tree supports under the flange ring | 293 |
| Turret | 6 walls, 45% gyroid; top face down; no supports | 269 |
| Cheek A (J2) | 6 walls, 45% gyroid; standing on its foot; 3 mm brim; no supports | 130 |
| Cheek B (J3) | 6 walls, 45% gyroid; standing on its foot; 3 mm brim; no supports | 161 |
| Shoulder plate A | 6 walls, 50% gyroid; outer (boss) face down; tree supports | 167 |
| Shoulder plate B | 6 walls, 50% gyroid; outer face down; tree supports | 122 |
| Drive shaft, 30T | 4 walls, 100%; flange down, axis vertical; tree supports under the lower pulley flange | 54 |
| Elbow plate A | 6 walls, 50% gyroid; outer face down; tree supports | 93 |
| Elbow plate B | 6 walls, 50% gyroid; outer face down; tree supports | 93 |
| Elbow hub, 60T | 6 walls, 60% gyroid; pulley axis vertical; tree supports under the J4 pad | 304 |
| Mid spacer | 5 walls, 45% gyroid; tube bores vertical; no supports | 39 |
| Idler roller (PETG) | 4 walls, 100%; flat | 9 |
| Forearm flange | 5 walls, 100%; flat, nut-trap face up | 14 |
| J4 blank (new) | 6 walls, 100%; on its back face, pins up; no supports | 142 |
| Forearm socket | 6 walls, 50% gyroid; flange down; no supports | 35 |
| Wrist yoke | 6 walls, 50% gyroid; J5 arm outer face down; tree supports | 78 |
| Cup (PETG) | 4 walls, 20% gyroid; mouth down; no supports (the base bridges 54 mm) | 99 |
| Lip ring (TPU) | 3 walls, 30%; flat | 34 |
| Fixed tool plate (new) | 6 walls, 20% gyroid; J5 flange face down; tree supports | 52 |
| Base drilling template (new, PETG) | flat | 55 |

### Before you power the arm

- Bolt the RS03 coupons to a real RS03 before printing the base, turret and cheek A.
- Bus A: CANable A → J1 (ID 1) → J2 (ID 2) → J3 (ID 3). Bus B: CANable B → J5 (CAN ID 5, master ID 0x15). With power off, each bus should measure 60 Ω between CAN_H and CAN_L.
- One fused drop per motor: 15 A for each RS03, 10 A for the RS02 and the DM4310.
- Swing every joint through its range by hand, power off, before the first enable.
- Stay outside a 1 m circle around the base while the motors are enabled; a second person holds the e-stop.
