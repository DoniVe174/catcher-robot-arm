#!/usr/bin/env python3
"""
Catcher stage 2: printable stereo-camera bar for two Arducam 38 x 38 mm UVC boards
(B0385 OV9782 colour, or B0332 OV9281 mono: same board outline and 34 x 34 / 28 x 28 holes).

The long member is a 500 mm 20x20 V-slot (or T-slot) extrusion, bought, not printed. Every
printed part is < 100 mm, well inside the Centauri Carbon's 256 mm cube and the 250 mm rule.

Parts (assembly frame: y along the bar, x = forward/optical axis, z up, origin = bar centre on
its top face):
    cam_cradle  x2  holds one camera board; turns on a vertical M5 pivot for toe-in, locked by an
                    M4 through a +/-12 deg arc slot; pivot sits under the sensor
    bar_slider  x2  keyed into the top slot, 2 x M5 drop-in T-nuts; M5 and M4 nut traps
    bar_saddle  x1  keyed into the bottom slot at the centre, 2 x M5 T-nuts, two hinge knuckles
    stand_adapter x1 captive 3/8"-16 nut for a light-stand stud; hinge (M6) + pitch arc slot
                    locked by an M5: usable range 20 deg nose-down to ~8 deg nose-up (checked for
                    interference; the rig needs ~6 deg nose-down)
    cable_clip  x6  snaps into the V-slot, holds a 4-5 mm USB cable
    end_cap     x2  push-fit on the extrusion ends
    cup_ball_seat x1 hand-eye calibration: drops into the Catcher cup and holds a tennis ball with
                    its centre 96.9 mm above the cup floor along the cup axis

    cq/bin/python vision_mount.py            # -> out/stl/*.stl, out/step/*.step,
                                             #    out/vision_rig_assembly.step, out/vision_mount.png,
                                             #    out/vision_parts.json
"""
import json
import math
import os
import sys

import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))

P = dict(
    BASELINE=450.0,        # camera pivot spacing; must match tracker.py / calibration
    BAR_L=500.0,           # 20x20 extrusion length (OpenBuilds sells 500 mm, no cutting)
    BAR=20.0,
    SLOT_W=6.0,            # V-slot opening 6.2 mm: key tongue 6.0
    SLOT_KEY_H=1.6,
    BOARD=38.0, HOLE_PITCH=34.0, HOLE_PITCH_ALT=28.0,
    STANDOFF=4.0,          # clears parts on the back of the board
    PIVOT_TO_PLATE=6.0,    # plate front face 6 mm behind the pivot: sensor ~ over the pivot
    TOE_RANGE=12.0,        # deg each way
    PITCH_RANGE=20.0,
    FIT=0.25,              # radial clearance for printed sliding fits
)
CLR = {2: 2.4, 3: 3.4, 4: 4.5, 5: 5.5, 6: 6.6}
NUT_AF = {2: 4.0, 4: 7.0, 5: 8.0, 6: 10.0, '3/8': 14.29}
NUT_T = {2: 1.6, 4: 3.2, 5: 4.0, 6: 5.0, '3/8': 8.3}


# ----------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def zcyl(r, z0, z1, x=0.0, y=0.0):
    return cq.Workplane('XY').circle(r).extrude(z1 - z0).translate((x, y, z0))


def ycyl(r, y0, y1, x=0.0, z=0.0):
    return cq.Workplane('XZ').circle(r).extrude(-(y1 - y0)).translate((x, y0, z))


def xcyl(r, x0, x1, y=0.0, z=0.0):
    return cq.Workplane('YZ').circle(r).extrude(x1 - x0).translate((x0, y, z))


def hexprism_z(af, z0, z1, x=0.0, y=0.0, rot=0.0):
    d = (af + 0.3) / math.cos(math.pi / 6)
    return cq.Workplane('XY').polygon(6, d).extrude(z1 - z0).rotate((0, 0, 0), (0, 0, 1), rot).translate((x, y, z0))


def hexprism_y(af, y0, y1, x=0.0, z=0.0):
    d = (af + 0.3) / math.cos(math.pi / 6)
    return cq.Workplane('XZ').polygon(6, d).extrude(-(y1 - y0)).translate((x, y0, z))


def arc_slot_z(cx, cy, r, a0, a1, w, z0, z1, n=24):
    """Vertical-axis arc slot (kidney) of width w, centre radius r, angles a0..a1 (deg)."""
    s = None
    for i in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * i / n)
        c = zcyl(w / 2, z0, z1, cx + r * math.cos(a), cy + r * math.sin(a))
        s = c if s is None else s.union(c)
    # fill between the discs
    for i in range(n):
        a = math.radians(a0 + (a1 - a0) * (i + 0.5) / n)
        bx = cq.Workplane('XY').box(w, r * math.radians(abs(a1 - a0)) / n * 1.2, z1 - z0) \
            .rotate((0, 0, 0), (0, 0, 1), math.degrees(a)).translate(
            (cx + r * math.cos(a), cy + r * math.sin(a), (z0 + z1) / 2))
        s = s.union(bx)
    return s


def arc_slot_y(cx, cz, r, a0, a1, w, y0, y1, n=24):
    """Arc slot about a y-axis through (cx, cz): angles measured from +x toward +z."""
    s = None
    for i in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * i / n)
        c = ycyl(w / 2, y0, y1, cx + r * math.cos(a), cz + r * math.sin(a))
        s = c if s is None else s.union(c)
    return s


def key_tongue(x_len_along_y, z_top, down=True):
    """Tongue that sits in the extrusion slot (runs along y)."""
    w = P['SLOT_W']
    h = P['SLOT_KEY_H']
    return box(-w / 2, w / 2, -x_len_along_y / 2, x_len_along_y / 2, z_top - h, z_top) if down else \
        box(-w / 2, w / 2, -x_len_along_y / 2, x_len_along_y / 2, z_top, z_top + h)


# ----------------------------------------------------------------- parts
def bar_slider():
    """Sits on the extrusion top face (z=0). Pivot (M5, nut trap) at x=+10; M4 lock hole at
    x=-8 (18 mm behind the pivot); 2 x M5 to drop-in T-nuts at y=+/-13."""
    s = box(-18, 28, -20, 20, 0, 12).edges('|Z').fillet(2.0).union(key_tongue(40, 0))
    for y in (-13, 13):
        s = s.cut(zcyl(CLR[5] / 2, -2, 12, 0, y)).cut(zcyl(9.6 / 2, 5, 12, 0, y))   # counterbore
    # pivot M5 + side-entry nut slot from +x
    s = s.cut(zcyl(CLR[5] / 2, 0, 12, 10, 0))
    s = s.cut(hexprism_z(NUT_AF[5], 3, 3 + NUT_T[5] + 0.4, 10, 0, 30))
    s = s.cut(box(10, 28.5, -(NUT_AF[5] + 0.3) / 2, (NUT_AF[5] + 0.3) / 2, 3, 3 + NUT_T[5] + 0.4))
    # lock M4 + side-entry nut slot from -x
    s = s.cut(zcyl(CLR[4] / 2, 0, 12, -8, 0))
    s = s.cut(hexprism_z(NUT_AF[4], 4, 4 + NUT_T[4] + 0.4, -8, 0, 30))
    s = s.cut(box(-18.5, -8, -(NUT_AF[4] + 0.3) / 2, (NUT_AF[4] + 0.3) / 2, 4, 4 + NUT_T[4] + 0.4))
    return s


def cam_cradle():
    """Local frame: pivot axis = z axis through the origin, foot underside at z=0, camera
    looking along +x. Board centre 30 mm above the foot underside."""
    foot_t = 6.0
    pf = -P['PIVOT_TO_PLATE']           # plate front face x
    plate_t = 6.0
    zc = 30.0                           # board centre height
    c = box(-30, 16, -22, 22, 0, foot_t)
    c = c.union(box(pf - plate_t, pf, -22, 22, 0, zc + 21))
    # gussets behind the plate
    for y in (-22, 18):
        g = cq.Workplane('XZ').polyline([(pf - plate_t, foot_t), (-30, foot_t), (pf - plate_t, zc)]).close() \
            .extrude(-4).translate((0, y, 0))
        c = c.union(g)
    # standoffs + M2 holes (34 x 34) and alternate 28 x 28 pattern; nut pockets on the back
    for pitch in (P['HOLE_PITCH'], P['HOLE_PITCH_ALT']):
        for sy in (-1, 1):
            for sz in (-1, 1):
                y, z = sy * pitch / 2, zc + sz * pitch / 2
                if pitch == P['HOLE_PITCH']:
                    c = c.union(xcyl(2.8, pf, pf + P['STANDOFF'], y, z))
                c = c.cut(xcyl(CLR[2] / 2, pf - plate_t - 1, pf + P['STANDOFF'] + 1, y, z))
                c = c.cut(cq.Workplane('YZ').polygon(6, (NUT_AF[2] + 0.3) / math.cos(math.pi / 6))
                          .extrude(2.0).translate((pf - plate_t - 0.01, y, z)))
    # window for the board's rear connector / cable
    c = c.cut(box(pf - plate_t - 1, pf + 1, -11, 11, zc - 9, zc + 7))
    # pivot hole and toe-in arc slot (radius 18, behind the pivot)
    c = c.cut(zcyl(CLR[5] / 2, -1, foot_t + 1, 0, 0))
    c = c.cut(arc_slot_z(0, 0, 18, 180 - P['TOE_RANGE'], 180 + P['TOE_RANGE'], CLR[4], -1, foot_t + 1))
    # toe-in tick marks every 4 deg on the foot top around radius 26
    for a in range(-12, 13, 4):
        ar = math.radians(180 + a)
        t = cq.Workplane('XY').box(3.0 if a else 5.0, 0.6, 0.6).rotate((0, 0, 0), (0, 0, 1), 180 + a) \
            .translate((26.5 * math.cos(ar), 26.5 * math.sin(ar), foot_t - 0.3))
        c = c.cut(t)
    return c


def bar_saddle():
    """Under the extrusion (its bottom face at z=-20) at the bar centre. Hinge axis along y at
    (x=0, z=-44); lock hole at x=-22 (behind) on the same height."""
    zb = -P['BAR']
    s = box(-20, 20, -30, 30, zb - 10, zb).union(key_tongue(60, zb, down=False))
    for y in (-20, 20):
        s = s.cut(zcyl(CLR[5] / 2, zb - 11, zb + 2, 0, y)).cut(zcyl(9.6 / 2, zb - 11, zb - 4, 0, y))
    for (y0, y1) in ((-30, -22), (22, 30)):
        k = box(-12, 12, y0, y1, -44, zb - 10).union(ycyl(12, y0, y1, 0, -44)) \
            .union(box(-22, 0, y0, y1, -51, -37)).union(ycyl(7, y0, y1, -22, -44))
        s = s.union(k)
    s = s.cut(ycyl(CLR[6] / 2, -31, 31, 0, -44)).cut(ycyl(CLR[5] / 2, -31, 31, -22, -44))
    return s


def stand_adapter():
    """Between the saddle knuckles. Captive 3/8"-16 nut (light-stand spigot thread) entered from
    the side; hinge M6; pitch locked by an M5 through an arc slot (radius 22 about the hinge)."""
    g = 21.5 - 0.3
    a = box(-20, 20, -g, g, -86, -66)                       # base
    a = a.union(box(-12, 12, -g, g, -66, -44)).union(ycyl(12, -g, g, 0, -44))
    # sector arm carrying the slot
    pts = [(0, -44)]
    for i in range(13):                                     # arm points backward (-x)
        ang = math.radians(180 - P['PITCH_RANGE'] - 6 + (2 * P['PITCH_RANGE'] + 12) * i / 12)
        pts.append((29 * math.cos(ang), -44 + 29 * math.sin(ang)))
    arm = cq.Workplane('XZ').polyline(pts).close().extrude(-2 * g).translate((0, -g, 0))
    a = a.union(arm)
    a = a.cut(ycyl(CLR[6] / 2, -g - 1, g + 1, 0, -44))
    a = a.cut(arc_slot_y(0, -44, 22, 180 - P['PITCH_RANGE'], 180 + P['PITCH_RANGE'], CLR[5], -g - 1, g + 1))
    # 3/8"-16 nut trap + stud bore from below
    a = a.cut(zcyl(10.2 / 2, -87, -70, 0, 0))
    a = a.cut(hexprism_z(NUT_AF['3/8'], -78, -78 + NUT_T['3/8'] + 0.5, 0, 0, 30))
    a = a.cut(box(0, 21, -(NUT_AF['3/8'] + 0.3) / 2, (NUT_AF['3/8'] + 0.3) / 2, -78, -78 + NUT_T['3/8'] + 0.5))
    return a


def cable_clip():
    """Push into the V-slot opening (6.2 mm), barbed; ring for a 4-5 mm cable."""
    c = box(-2.9, 2.9, -4, 4, -5.5, 0)                       # tongue in the slot
    for s in (-1, 1):
        c = c.union(cq.Workplane('XZ').polyline([(s * 2.9, -5.5), (s * 3.7, -4.5), (s * 2.9, -3.2)]).close()
                    .extrude(-8).translate((0, -4, 0)))
    c = c.union(box(-6, 6, -4, 4, 0, 1.6))                   # flange on the extrusion face
    ring = ycyl(4.6, -4, 4, 0, 6.2).cut(ycyl(2.6, -5, 5, 0, 6.2)).cut(box(-1.9, 1.9, -5, 5, 8, 12))
    return c.union(ring)


def end_cap():
    c = box(-10, 10, -10, 10, 0, 3).edges('|Z').fillet(1.5)
    c = c.union(zcyl(2.25, -8, 0))                           # push-fit into the 4.2 mm centre bore
    return c.cut(box(-0.6, 0.6, -3, 3, -8.1, -3))            # slit so the pin can flex


def cup_ball_seat():
    """Frustum matched to the Catcher cup interior (inner 54 mm at the floor, 26.6 deg half-angle,
    see cad/catcher.py CUP_*), a post, and a ring seat. Ball centre = 96.9 mm above the cup floor
    on the cup axis for a 67.0 mm ball (shift +/-0.5 mm per 1 mm of ball diameter)."""
    d0 = 54.0 - 0.6
    h = 25.0
    s = cq.Workplane('XY').circle(d0 / 2).workplane(offset=h).circle(d0 / 2 + h * 0.5).loft()
    s = s.cut(zcyl(d0 / 2 - 3, 3, h + 0.1))                  # hollow frustum, 3 mm floor
    s = s.union(zcyl(10, 0, 62)).union(zcyl(20, 62, 70))
    ball_r = 67.0 / 2
    zc = 70 + math.sqrt(ball_r ** 2 - 20 ** 2)
    s = s.cut(cq.Workplane('XY').sphere(ball_r + 0.3).translate((0, 0, zc)))
    for a in (0, 120, 240):                                  # finger slots to lift it out
        s = s.cut(box(d0 / 2 - 6, d0 / 2 + 20, -3, 3, 10, h + 1).rotate((0, 0, 0), (0, 0, 1), a))
    return s, zc


# ----------------------------------------------------------------- assembly & export
def camera_board_dummy():
    """38x38 PCB + M12 holder + lens, for the preview/assembly only (approximate)."""
    pf = -P['PIVOT_TO_PLATE'] + P['STANDOFF']
    zc = 30.0
    b = box(pf, pf + 1.6, -19, 19, zc - 19, zc + 19)
    b = b.union(box(pf + 1.6, pf + 8.6, -8, 8, zc - 8, zc + 8)).union(xcyl(7, pf + 8.6, pf + 24, 0, zc))
    return b


def build():
    B = P['BASELINE']
    parts = {}
    parts['cam_cradle'] = (cam_cradle(), 2, 'PETG-CF', '40% gyroid', 4, 'foot down; no supports')
    parts['bar_slider'] = (bar_slider(), 2, 'PETG-CF', '40% gyroid', 4, 'top face down (tongue up); no supports')
    parts['bar_saddle'] = (bar_saddle(), 1, 'PETG-CF', '50% gyroid', 5,
                           'on its side (a y=+/-30 end face down: plate end and knuckle are flush); no supports')
    parts['stand_adapter'] = (stand_adapter(), 1, 'PETG-CF', '60% gyroid', 5, 'base down; supports only in the nut slot roof (or bridge it)')
    parts['cable_clip'] = (cable_clip(), 6, 'PETG', '100%', 3, 'on its side (ring axis vertical)')
    parts['end_cap'] = (end_cap(), 2, 'PETG', '100%', 3, 'plate down')
    seat, zc = cup_ball_seat()
    parts['cup_ball_seat'] = (seat, 1, 'PETG', '20% gyroid', 3, 'frustum down; no supports')
    return parts, zc


def assembly(parts):
    B = P['BASELINE']
    asm = cq.Assembly(name='vision_rig')
    bar = box(-10, 10, -P['BAR_L'] / 2, P['BAR_L'] / 2, -P['BAR'], 0)
    asm.add(bar, name='extrusion_2020_500', color=cq.Color(0.75, 0.75, 0.78))
    toe = math.degrees(math.atan2(B / 2, 2600.0))
    placed = [('extrusion_2020_500', bar, (0.75, 0.75, 0.78))]
    for side in (1, -1):
        y = side * B / 2
        sl = parts['bar_slider'][0].translate((0, y, 0))         # tongue/T-nuts on the bar axis
        cr = parts['cam_cradle'][0].rotate((0, 0, 0), (0, 0, 1), -side * toe).translate((10, y, 12))
        bd = camera_board_dummy().rotate((0, 0, 0), (0, 0, 1), -side * toe).translate((10, y, 12))
        nm = 'L' if side > 0 else 'R'
        asm.add(sl, name=f'bar_slider_{nm}', color=cq.Color(0.15, 0.15, 0.17))
        asm.add(cr, name=f'cam_cradle_{nm}', color=cq.Color(0.2, 0.2, 0.22))
        asm.add(bd, name=f'camera_{nm}', color=cq.Color(0.1, 0.45, 0.2))
        placed += [(f'bar_slider_{nm}', sl, (0.15, 0.15, 0.17)), (f'cam_cradle_{nm}', cr, (0.25, 0.25, 0.28)),
                   (f'camera_{nm}', bd, (0.1, 0.5, 0.25))]
    asm.add(parts['bar_saddle'][0], name='bar_saddle', color=cq.Color(0.2, 0.2, 0.22))
    asm.add(parts['stand_adapter'][0], name='stand_adapter', color=cq.Color(0.3, 0.3, 0.33))
    placed += [('bar_saddle', parts['bar_saddle'][0], (0.22, 0.22, 0.25)),
               ('stand_adapter', parts['stand_adapter'][0], (0.32, 0.32, 0.35))]
    for i, y in enumerate((-150, -80, 80, 150)):
        cc = parts['cable_clip'][0].rotate((0, 0, 0), (0, 0, 1), 90).rotate((0, 0, 0), (1, 0, 0), 180) \
            .translate((0, y, -P['BAR']))
        placed.append((f'cable_clip_{i}', cc, (0.9, 0.9, 0.9)))
        asm.add(cc, name=f'cable_clip_{i}', color=cq.Color(0.9, 0.9, 0.9))
    for side in (1, -1):
        ec = parts['end_cap'][0].rotate((0, 0, 0), (1, 0, 0), -90 * side).translate((0, side * P['BAR_L'] / 2, -10))
        placed.append((f'end_cap_{side}', ec, (0.9, 0.5, 0.1)))
        asm.add(ec, name=f'end_cap_{"L" if side > 0 else "R"}', color=cq.Color(0.9, 0.5, 0.1))
    return asm, placed, toe


def bbox_dims(shape):
    bb = shape.val().BoundingBox()
    return round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)


def render_png(placed, parts, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    import numpy as np

    def tris(shape, tol=0.4):
        vs, fs = shape.val().tessellate(tol, 0.3)
        V = np.array([(v.x, v.y, v.z) for v in vs])
        return V, np.array(fs)

    light = np.array([0.4, -0.5, 0.8]); light /= np.linalg.norm(light)

    def draw(ax, items, zoom=1.45):
        allv = []
        for name, shp, col in items:
            V, F = tris(shp)
            if len(F) == 0:
                continue
            T_ = V[F]
            n = np.cross(T_[:, 1] - T_[:, 0], T_[:, 2] - T_[:, 0])
            n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
            sh = 0.35 + 0.65 * np.clip(n @ light, 0, 1)
            cols = np.clip(np.array(col)[None, :] * sh[:, None] * 1.25, 0, 1)
            pc = Poly3DCollection(T_, facecolors=cols, edgecolors='none', linewidths=0)
            ax.add_collection3d(pc)
            allv.append(V)
        V = np.vstack(allv)
        c = (V.max(0) + V.min(0)) / 2; r = (V.max(0) - V.min(0)).max() / 2
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
        ax.set_box_aspect((1, 1, 1), zoom=zoom); ax.set_axis_off()

    fig = plt.figure(figsize=(18, 6.5))
    ax = fig.add_subplot(1, 3, 1, projection='3d')
    draw(ax, placed, zoom=1.9)
    ax.view_init(elev=18, azim=-28)
    ax.set_title(f"Stereo bar: B = {P['BASELINE']:.0f} mm on a {P['BAR_L']:.0f} mm 20x20 extrusion\n"
                 "cradles turn for toe-in; saddle + stand adapter set the pitch", fontsize=10)
    axc = fig.add_subplot(1, 3, 2, projection='3d')
    yL = P['BASELINE'] / 2
    close = []
    for nm, shp, col in placed:
        bb = shp.val().BoundingBox()
        if nm.endswith('_L') or nm.startswith('extrusion') or nm.startswith('end_cap_1'):
            if nm.startswith('extrusion'):
                shp = box(-10, 10, yL - 60, P['BAR_L'] / 2, -P['BAR'], 0)
            close.append((nm, shp, col))
    draw(axc, close, zoom=1.25)
    axc.view_init(elev=24, azim=-130)
    axc.set_title('Camera end: cradle on its M5 pivot (toe-in arc slot behind),\n'
                  'slider keyed into the slot with two M5 drop-in T-nuts', fontsize=10)
    ax2 = fig.add_subplot(1, 3, 3, projection='3d')
    items = []
    xoff = 0
    order = ['cam_cradle', 'bar_slider', 'bar_saddle', 'stand_adapter', 'cup_ball_seat', 'cable_clip', 'end_cap']
    for i, nm in enumerate(order):
        shp = parts[nm][0]
        bb = shp.val().BoundingBox()
        shp = shp.translate((-bb.xmin + (i % 4) * 110, -bb.ymin + (i // 4) * 120, -bb.zmin))
        items.append((nm, shp, (0.25, 0.25, 0.28) if 'cup' not in nm and 'clip' not in nm and 'cap' not in nm else (0.85, 0.6, 0.2)))
    draw(ax2, items, zoom=1.5)
    ax2.view_init(elev=35, azim=-60)
    ax2.set_title('Printed parts (all < 100 mm): cradle, slider, saddle, stand adapter /\n'
                  'cup ball seat, cable clip, end cap', fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=110, bbox_inches='tight')
    print('wrote', path)


def main(out=os.path.join(HERE, 'out')):
    os.makedirs(os.path.join(out, 'stl'), exist_ok=True)
    os.makedirs(os.path.join(out, 'step'), exist_ok=True)
    parts, zc = build()
    info = {}
    for nm, (shp, qty, mat, infill, walls, orient) in parts.items():
        dims = bbox_dims(shp)
        assert max(dims) <= 250, (nm, dims)
        vol = shp.val().Volume() / 1000.0
        dens = 1.30 if 'CF' in mat else 1.27
        cq.exporters.export(shp, os.path.join(out, 'stl', f'{nm}.stl'), tolerance=0.05, angularTolerance=0.2)
        cq.exporters.export(shp, os.path.join(out, 'step', f'{nm}.step'))
        info[nm] = dict(qty=qty, material=mat, infill=infill, walls=walls, orientation=orient,
                        bbox_mm=dims, solid_cm3=round(vol, 1), approx_mass_g=round(vol * dens * 0.6, 1))
        print(f'{nm:14s} x{qty}  {dims}  ~{info[nm]["approx_mass_g"]} g')
    asm, placed, toe = assembly(parts)
    asm.save(os.path.join(out, 'vision_rig_assembly.step'))
    meta = dict(params=P, toe_in_deg_for_2p6m_convergence=round(toe, 2), parts=info,
                cup_ball_seat_ball_centre_above_cup_floor_mm=round(zc, 1),
                hardware=dict(
                    extrusion='20x20 V-slot 500 mm (1)',
                    m5_drop_in_tnuts=6, m5x12_socket=4, m5x10_socket_saddle=2, m5x30_pivot=2, m5_nut=3,
                    m4x16_lock=2, m4_nut=2, m6x50_hinge=1, m6_nyloc=1, m5x45_pitch_lock=1, m5_washers=4,
                    m2x10_board=8, m2_nut=8, nut_3_8_16=1,
                    note='M5x30 pivot: through cradle foot (6) + slider (12) into the trapped nut; '
                         'use a washer under the head and tighten just enough to hold the angle'))
    with open(os.path.join(out, 'vision_parts.json'), 'w') as fh:
        json.dump(meta, fh, indent=1)
    render_png(placed, parts, os.path.join(out, 'vision_mount.png'))
    print(f'toe-in for convergence at 2.6 m: {toe:.2f} deg; ball centre in cup seat: {zc:.1f} mm')


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'out'))
