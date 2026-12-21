"""Stage 3 parts: build the arm before J4 and J6 arrive.

Stage 3 runs J1, J2, J3 and J5 (wrist pitch). The simulation showed that a cup fixed to
the forearm catches at most about half of tosses, while adding J5 alone gets to about
three quarters (sim/stage3_sim.py). Two printed stand-ins fill the gaps, so the arm has
the same geometry it will have at stage 4 and nothing else needs reprinting:

  j4_blank         replaces the Damiao J4 between the elbow hub and the forearm flange.
                   Same length and both bolt patterns; M3 nuts slide into side slots.
  tool_plate_fixed replaces the tool plate + STS3215 servo (J6). Bolts to the J5 output
                   like the real tool plate and carries the cup on the servo-horn pattern.
  base_template    a 2 mm drilling template for the 6 x M6 T-nut holes in the plywood.

Run with the CadQuery venv:  python stage3_parts.py [out_dir]
Writes STL + STEP per part and stage3.json (masses, interference checks).
"""
import os, sys, json, math
import cadquery as cq
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import catcher as C
from catcher import (P, A4, A5, STS3215, X_J4_PAD, X_J4_MNT, X_J4_SPIG, X_FS0, X_SERVO0, X_CUP0,
                     X_WR, Y_J5_SPIG, Z_EL, CLR, CB, PIN, x_cyl, y_cyl, z_cyl, box, ring_pts, holes)

M3_AF, M3_T = 5.5 + 0.35, 2.4 + 0.4          # M3 nut across flats, thickness, with print clearance
M2_PILOT = 1.8                                # M2 screws self-tap into PETG-CF


def nut_slot(r, ang_deg, x_mid, r_out):
    """Side-entry hex-nut slot for a screw on the x axis at radius r, angle ang (about the
    elbow axis line y=0, z=Z_EL), opening radially to the outside at r_out."""
    s = box(x_mid - M3_T / 2, x_mid + M3_T / 2, -M3_AF / 2, M3_AF / 2, r - M3_AF / 2 / math.cos(math.pi / 6), r_out + 1)
    # the box above points along +z (local); rotate it to the screw's angle, then lift to Z_EL
    s = s.rotate((0, 0, 0), (1, 0, 0), ang_deg - 90)
    return s.translate((0, 0, Z_EL))


def j4_blank():
    """Same length as the DM4310 and both of its bolt patterns. Screws pass through the hub
    and the forearm flange into M3 nuts slid into side slots; printed pins stand in for the
    three dowels (dowel holes would break into the nut slots: they are only 4.6 mm apart)."""
    r_body = A4['body_d'] / 2
    b = x_cyl(r_body, X_J4_MNT, X_J4_SPIG, 0, Z_EL)
    # back face: the hub's 4 x M3 (DM4310 stator pattern, phase 45). M3 x 16 from the hub side.
    for (u, v) in ring_pts(A4['mnt_pcd'], A4['mnt_n'], 45):
        b = b.cut(x_cyl(CLR[3] / 2, X_J4_MNT, X_J4_MNT + 12, u, Z_EL + v))
        b = b.cut(nut_slot(A4['mnt_pcd'] / 2, math.degrees(math.atan2(v, u)), X_J4_MNT + 6.4, r_body))
    # front face: the forearm flange's 6 x M3 (output pattern). M3 x 16 from the flange side.
    for (u, v) in ring_pts(A4['out_pcd'], 6):
        b = b.cut(x_cyl(CLR[3] / 2, X_J4_SPIG - 14, X_J4_SPIG, u, Z_EL + v))
        b = b.cut(nut_slot(A4['out_pcd'] / 2, math.degrees(math.atan2(v, u)), X_J4_SPIG - 8.0, r_body))
    # printed locating pins into the flange's dowel holes (4.1 holes, 3.9 pins, 4 tall)
    for (u, v) in ring_pts(A4['dowel_pcd'], 3, A4['dowel_phase']):
        b = b.union(x_cyl(1.95, X_J4_SPIG, X_J4_SPIG + 4.0, u, Z_EL + v))
    # 10 mm cable bore right through, same as the hub's
    b = b.cut(x_cyl(5.0, X_J4_MNT, X_J4_SPIG + 4.0, 0, Z_EL))
    return b


def tool_plate_fixed():
    """The tool plate with the servo cradle printed solid and a boss where the servo horn
    would be. The cup bolts on with the same 4 x M2 pattern, at the same place."""
    bx, by, bz = STS3215['body']
    t = C.tool_plate()
    y0, w = Y_J5_SPIG - 8, 4.0
    t = t.union(box(X_SERVO0, X_SERVO0 + bz, y0, by / 2 + w, Z_EL - bx / 2 - w, Z_EL + bx / 2 + w))
    t = t.union(x_cyl(STS3215['horn_d'] / 2, X_SERVO0 + bz, X_CUP0, 0, Z_EL))
    for (u, v) in ring_pts(STS3215['horn_pcd'], STS3215['horn_n'], 45):
        t = t.cut(x_cyl(M2_PILOT / 2, X_CUP0 - 10, X_CUP0, u, Z_EL + v))
    return t


def base_template():
    """2 mm disc: put its centre hole on the plywood's centre (draw the diagonals), point the
    notch at the board's front edge, drill the 6 pilots through it, then open them to the
    T-nut size from below. The hole pattern repeats every 60 deg, so the notch is only a guide."""
    r_in = C.A1['bump_r'] + 3.0
    r_out = r_in + 6.0
    R = r_out + 24 + 2
    t = z_cyl(R, 0, 2.0)
    t = holes(t, 'z', (0, 0), ring_pts(2 * (r_out + 15), 6, 30), 3.2, 0, 2.0)
    t = t.cut(z_cyl(1.6, 0, 2.0))                                     # centre punch hole
    t = t.cut(box(R - 8, R + 1, -3, 3, 0, 2.0))                       # front notch, +x
    for a in (90, 180, 270):                                           # sight lines to the board edges
        t = t.cut(box(R - 22, R - 10, -0.6, 0.6, 1.2, 2.0).rotate((0, 0, 0), (0, 0, 1), a))
    for a in (0, 60, 120, 180, 240, 300):                              # windows to see the pencil marks
        t = t.cut(z_cyl(9, 0, 2.0, 38 * math.cos(math.radians(a)), 38 * math.sin(math.radians(a))))
    return t


PARTS = [
    ('j4_blank', j4_blank, 'PETG-CF', '100%', '6 walls; standing on its back face (hub side down), pins up; no supports'),
    ('tool_plate_fixed', tool_plate_fixed, 'PETG-CF', '20% gyroid', '6 walls; J5 flange face down, like the tool plate; tree supports'),
    ('base_template', base_template, 'PETG', '100%', '2 walls; flat'),
]


def vol(s):
    return s.val().Volume() if hasattr(s, 'val') else s.Volume()


def main(out):
    os.makedirs(os.path.join(out, 'stl'), exist_ok=True)
    os.makedirs(os.path.join(out, 'step'), exist_ok=True)
    rep = {'parts': {}, 'interference_mm3': {}}
    built = {}
    for name, fn, mat, infill, how in PARTS:
        s = fn()
        built[name] = s
        bb = s.val().BoundingBox()
        dens = C.DENS.get(mat, 1.27)
        rep['parts'][name] = dict(material=mat, infill=infill, how=how,
                                  size=[round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
                                  est_g=round(vol(s) / 1000 * dens * (1.0 if infill == '100%' else 0.45)))
        cq.exporters.export(s, os.path.join(out, 'stl', name + '.stl'), tolerance=0.05, angularTolerance=0.2)
        cq.exporters.export(s, os.path.join(out, 'step', name + '.step'))
    # interference against the neighbours it bolts to (should be zero: faces only touch)
    hub, flange = C.elbow_hub(), C.forearm_flange()
    cup, yoke = C.cup(), C.wrist_yoke()
    dm5 = C.place(C.stand_in(A5), 'y', (X_WR, Y_J5_SPIG, Z_EL), +1)
    checks = {
        'j4_blank~elbow_hub': (built['j4_blank'], hub),
        'j4_blank~forearm_flange': (built['j4_blank'], flange),
        'tool_plate_fixed~cup': (built['tool_plate_fixed'], cup),
        'tool_plate_fixed~wrist_yoke': (built['tool_plate_fixed'], yoke),
        'tool_plate_fixed~J5_DM4310': (built['tool_plate_fixed'], cq.Workplane().add(dm5)),
    }
    for k, (a, b) in checks.items():
        try:
            rep['interference_mm3'][k] = round(a.intersect(b).val().Volume(), 2)
        except Exception:
            rep['interference_mm3'][k] = 0.0
    # same envelope as the real parts?
    rep['j4_blank_length_mm'] = round(X_J4_SPIG - X_J4_MNT, 2)
    rep['dm4310_length_mm'] = A4['L']
    rep['hardware'] = {
        'j4_blank': '10 x M3 x 16 socket head + 10 x M3 hex nuts (4 from the hub side, 6 from the forearm flange)',
        'tool_plate_fixed': '4 x M2 x 10 (cup to the horn boss, self-tapping); the J5 output bolts are the same as the tool plate',
        'base_template': 'none',
    }
    json.dump(rep, open(os.path.join(out, 'stage3.json'), 'w'), indent=1)
    print(json.dumps(rep, indent=1))


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out', 'stage3'))
