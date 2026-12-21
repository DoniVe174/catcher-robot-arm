"""Stage 1 test stand for one RobStride 02, using the same interface geometry as the arm CAD.

Two printed parts:
  stand  - upright plate holding the RS02 by its front face (9 x M3 x 12 from the front),
           on a base that clamps to the bench with its front face flush with the table edge
  hub    - bolts to the RS02 output (6 x M4 x 12 + 3 dowels) and clamps a 25 x 3 mm aluminium
           flat bar with 2 x M5 x 45 bolts through the bar (nuts captive on the hub's back face), 36 mm beyond the table edge so a
           hanging weight clears the table

Frame: motor axis along Y at (x=0, z=Z_AX); the plate front face is y = 0; the motor body
hangs behind it (-y); the bar swings in the X-Z plane at y = Y_BAR.

  cq/bin/python test_stand.py out_bench
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'cad'))
import cadquery as cq  # noqa: E402
from catcher import (ACT, CLR, CB, NUT, PIN, box, y_cyl, z_cyl, x_cyl, ring_pts,  # noqa: E402
                     mount_pattern, output_pattern, stand_in, place)

A = ACT['RS02']
PLATE_T = 12.0
Z_AX = 62.0                      # axis height: body radius 39.3 + 10 mm base + clearance
BASE_T = 10.0
Y_MNT = -PLATE_T                 # motor front (ear) face sits on the plate back face
Y_OUT = Y_MNT + A['mnt_at']      # output face, inside the plate hole
HUB_Y0, HUB_Y1 = 1.0, 46.0       # hub flange starts 1 mm in front of the plate
BAR_T, BAR_W = 3.0, 25.0         # aluminium flat bar 25 x 3
Y_BAR = 36.0                     # bar mid-plane
BAR_HOLES = (40.0, 65.0)         # M5 clamp bolts, x from the axis
BAR_LOAD_X = 300.0               # where the weight hangs
BAR_X0 = 10.0                    # bar end, x from the axis


def stand():
    s = box(-55, 55, Y_MNT, 0, 0, Z_AX + 55)                      # upright
    s = s.edges('|Y and >Z').fillet(20)
    s = s.union(box(-80, 80, -78, 0, 0, BASE_T))                   # base, flush at the front
    for xx in (-60, 60):                                           # rear gussets, clear of the motor
        g = (cq.Workplane('YZ').polyline([(Y_MNT, BASE_T), (-70, BASE_T), (Y_MNT, Z_AX + 20)]).close()
             .extrude(8).translate((xx - 4, 0, 0)))
        s = s.union(g)
    s = s.cut(y_cyl(A['spig_d'] / 2 + 2.0, Y_MNT, 0, 0, Z_AX))     # spigot / hub nose hole
    s = mount_pattern(s, A, 'y', (0, Z_AX), Y_MNT, 0, phase=90 / A['mnt_n'], cb_from=0.0, cb_depth=4.2)
    for xx in (-70, 70):                                           # clamp pads: M6 or F-clamps
        for yy in (-62, -22):
            s = s.cut(z_cyl(CLR[6] / 2, 0, BASE_T, xx, yy))
    s = s.cut(box(-30, 30, -78, -56, 0, BASE_T))                    # cable slot for the XT30 lead
    return s


def hub():
    nose_r = A['spig_d'] / 2 - 1.5                                 # enters the plate hole
    h = y_cyl(nose_r, Y_OUT, HUB_Y0, 0, Z_AX)
    h = h.union(y_cyl(28.0, HUB_Y0, 18.0, 0, Z_AX))
    arm = box(0, BAR_HOLES[1] + 14, HUB_Y0, HUB_Y1, Z_AX - 18, Z_AX + 18)
    h = h.union(arm).union(y_cyl(18.0, 18.0, HUB_Y1, 0, Z_AX))
    h = h.edges('|Y').fillet(4)
    # output bolts from the front, heads sitting 6 mm above the motor's output face
    h = output_pattern(h, A, 'y', (0, Z_AX), Y_OUT, HUB_Y1, cb_from=HUB_Y1, cb_depth=HUB_Y1 - (Y_OUT + 6.0))
    # bar slot along +x, and two M5 through-bolts with nut traps
    h = h.cut(box(BAR_X0 - 0.5, BAR_HOLES[1] + 20, Y_BAR - BAR_T / 2 - 0.2, Y_BAR + BAR_T / 2 + 0.2,
                  Z_AX - BAR_W / 2 - 0.3, Z_AX + BAR_W / 2 + 0.3))
    for xx in BAR_HOLES:
        h = h.cut(y_cyl(CLR[5] / 2, HUB_Y0, HUB_Y1, xx, Z_AX))
        h = h.cut(cq.Workplane('XZ', origin=(0, HUB_Y0 + 4.5, 0)).center(xx, Z_AX).polygon(6, NUT[5]).extrude(4.5))
    return h


def bar():
    return box(BAR_X0, BAR_X0 + 340, Y_BAR - BAR_T / 2, Y_BAR + BAR_T / 2, Z_AX - BAR_W / 2, Z_AX + BAR_W / 2)


def motor():
    return place(stand_in(A), 'y', (0, Y_OUT, Z_AX), -1)


def main(out):
    os.makedirs(out, exist_ok=True)
    parts = {'stand': stand(), 'hub': hub()}
    info = {}
    for n, p in parts.items():
        v = p.val()
        bb = v.BoundingBox()
        cq.exporters.export(p, os.path.join(out, f'{n}.stl'), tolerance=0.05, angularTolerance=0.1)
        cq.exporters.export(p, os.path.join(out, f'{n}.step'))
        info[n] = dict(size=[round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
                       solid_cm3=round(v.Volume() / 1000, 1), est_g=round(v.Volume() / 1000 * 1.29 * 0.8))
    # interference: printed parts vs the motor stand-in and each other (expect only bar-in-slot = 0)
    m, b = motor(), bar().val()
    pairs = {'stand~motor': (parts['stand'].val(), m), 'hub~motor': (parts['hub'].val(), m),
             'hub~stand': (parts['hub'].val(), parts['stand'].val()), 'hub~bar': (parts['hub'].val(), b),
             'stand~bar': (parts['stand'].val(), b)}
    info['interference_mm3'] = {k: round(a.intersect(c).Volume(), 2) for k, (a, c) in pairs.items()}
    # swing clearance: rotate hub + bar a full turn in 15 deg steps against the stand
    hits = []
    for deg in range(0, 360, 15):
        rot = lambda s: s.rotate(cq.Vector(0, 0, Z_AX), cq.Vector(0, 1, Z_AX), deg)
        if rot(parts['hub'].val()).intersect(parts['stand'].val()).Volume() > 1 or \
           rot(b).intersect(parts['stand'].val()).Volume() > 1:
            hits.append(deg)
    info['swing_collisions_deg'] = hits
    info['notes'] = dict(axis_height_mm=Z_AX, bar='25 x 3 mm aluminium flat bar, 340 mm',
                         bar_holes_from_bar_end_mm=[x - BAR_X0 for x in BAR_HOLES],
                         weight_hole_from_bar_end_mm=BAR_LOAD_X - BAR_X0,
                         bar_plane_beyond_table_edge_mm=Y_BAR,
                         bolts=dict(motor_mount='9 x M3 x 12 from the front', output='6 x M4 x 12 + 3 x dowel 4x12',
                                    bar='2 x M5 x 45; press the nuts into the traps on the back of the hub before bolting it on', bench='4 x M6 or two F-clamps'))
    json.dump(info, open(os.path.join(out, 'test_stand.json'), 'w'), indent=1)
    asm = cq.Assembly()
    asm.add(parts['stand'], name='stand', color=cq.Color(1, 0.42, 0.1))
    asm.add(parts['hub'], name='hub', color=cq.Color(0.95, 0.95, 0.93))
    asm.add(cq.Workplane().add(m), name='RS02', color=cq.Color(0.1, 0.1, 0.12))
    asm.add(cq.Workplane().add(b), name='bar', color=cq.Color(0.75, 0.77, 0.8))
    asm.save(os.path.join(out, 'test_stand_assembly.step'))
    print(json.dumps(info, indent=1))


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'out_bench')
