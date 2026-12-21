"""
Catcher robot arm: parametric CAD (CadQuery 2.x)

    python catcher.py OUT_DIR [--vendor-step DIR]

Writes, for every printed part, an STL centred on the origin (lay it on the
face that parts.json names) and a STEP in assembly position. It also writes catcher_assembly.step (whole arm, in
the "ready" pose), fit-test coupons for every actuator interface, parts.json
(sizes, masses, print settings, layout) and interference.txt (printed parts
checked against the actuators).

Units are mm. World frame: Z up, origin on the J1 axis at the plywood top
surface. Shoulder and elbow axes run along Y; the upper arm is vertical and
the forearm points to +X.

Actuator interfaces (ACT) come from the vendor drawings:
  RobStride RS03 / RS02: manuals and STEP files 2026-10-30,
    github.com/RobStride/Product_Information (CAN2.0 folder). Measured with CadQuery.
  Damiao DM-J4310-2EC V1.1: official manual (copy in github.com/enactic/openarm).
  Feetech STS3215: community STEP (TheRobotStudio/SO-ARM100). Not a Feetech drawing.
Print the coupons first: they check every bolt pattern against your actual motors
for a few grams of filament.
"""
import sys, os, math, json
import cadquery as cq

# ------------------------------------------------------------------ parameters
P = dict(
    PLY=18.0, PLATE_XY=450.0,          # plywood base
    BELT_TEETH=170,                    # HTD 850-5M-25. Upper-arm length is solved from it.
    L_FA=260.0,                        # elbow axis -> wrist (J5) axis
    TUBE=25.0, TUBE_ID=21.0,           # carbon tube, roll-wrapped 25 x 21
    FIT=0.30,                          # diametral clearance, printed bore over tube
    SOCK=42.0,                         # tube socket depth (>= 1.5 x OD)
    TUBE_Y=30.0,                       # upper-arm tubes at y = +/-30
    PLATE_T=14.0, CHEEK_T=12.0, DECK_T=8.0, TURRET_T=14.0,
    BRG=(40.0, 52.0, 7.0),             # 6808-2RS everywhere: bore, OD, width
    BRG_FIT=-0.10,                     # printed seat = OD - 0.10 (press). Tune with the coupon.
    Z_S=30, Z_E=60,                    # HTD-5M pulleys, 2:1
    BELT_W=25.0, PUL_W=28.0, FLANGE_T=2.5,
    GAP=1.0,                           # running gap between parts that move relative to each other
    CUP_MOUTH=130.0, CUP_BASE=60.0, CUP_DEPTH=75.0, CUP_WALL=3.0,
)

# Actuator interfaces. 'mnt_at' = distance from the output (spigot) face back to the
# stator mounting face. Output patterns: 9 positions at 40 deg; every third is a dowel.
ACT = {
    'RS03': dict(src='RobStride RS03 manual 1.1 + STEP (measured)',
                 L=56.6, body_d=89.6, ear_d=99.0, rear_d=79.5, bump_r=51.0,
                 spig_d=70.0, spig_h=2.5,
                 out_pcd=30.36, out_m=4, out_depth=6, dowel_d=4.0, dowel_pcd=30.36, dowel_phase=0,
                 mount='front', mnt_n=8, mnt_m=4, mnt_pcd=98.0, mnt_depth=11, mnt_at=2.5, mass=880),
    'RS02': dict(src='RobStride RS02 manual + STEP (measured)',
                 L=45.0, body_d=78.5, ear_d=78.5, rear_d=65.0, bump_r=40.5,
                 spig_d=43.0, spig_h=3.5,
                 out_pcd=24.0, out_m=4, out_depth=7, dowel_d=4.0, dowel_pcd=24.0, dowel_phase=0,
                 mount='front', mnt_n=9, mnt_m=3, mnt_pcd=73.0, mnt_depth=8, mnt_at=3.5, mass=380),
    'DM4310': dict(src='Damiao DM-J4310-2EC V1.1 manual (dowel PCD/phase inferred: check with coupon)',
                   L=46.0, body_d=57.0, ear_d=57.0, rear_d=57.0, bump_r=31.0,
                   spig_d=35.0, spig_h=1.0,
                   out_pcd=27.0, out_m=3, out_depth=5, dowel_d=4.0, dowel_pcd=24.3, dowel_phase=20,
                   mount='back', mnt_n=4, mnt_m=3, mnt_pcd=38.0, mnt_depth=4, mnt_at=46.0, mass=300),
}
STS3215 = dict(body=(45.2, 24.7, 35.0), horn_d=20.0, horn_pcd=14.0, horn_n=4, horn_m=2,
               src='community STEP; measure your servo')

CLR = {2: 2.4, 3: 3.4, 4: 4.5, 5: 5.5, 6: 6.6}       # clearance holes
CB = {2: 4.5, 3: 6.5, 4: 8.0, 5: 9.5, 6: 11.0}       # socket-head counterbores
NUT = {3: 6.6, 4: 8.1, 5: 9.2, 6: 11.4}              # hex nut trap, across corners + clearance
PIN = 4.1                                            # printed hole for a 4 mm dowel pin

# ------------------------------------------------------------------ belt maths
def pulley_pd(z): return 5.0 * z / math.pi
def pulley_od(z): return pulley_pd(z) - 1.144

def belt_length(c, z1, z2):
    d1, d2 = pulley_pd(z1), pulley_pd(z2)
    return 2 * c + math.pi * (d1 + d2) / 2 + (d2 - d1) ** 2 / (4 * c)

def centre_for_belt(teeth, z1, z2):
    lo, hi = 100.0, 800.0
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if belt_length(mid, z1, z2) < teeth * 5.0 else (lo, mid)
    return round((lo + hi) / 2, 2)

P['L_UA'] = centre_for_belt(P['BELT_TEETH'], P['Z_S'], P['Z_E'])

# ------------------------------------------------------------------ geometry helpers
def wp(plane='XY', origin=(0, 0, 0)):
    return cq.Workplane(plane, origin=origin)

def y_cyl(r, y0, y1, x=0.0, z=0.0):
    lo, hi = min(y0, y1), max(y0, y1)
    return wp('XZ', origin=(0, lo, 0)).center(x, z).circle(r).extrude(-(hi - lo))

def z_cyl(r, z0, z1, x=0.0, y=0.0):
    lo, hi = min(z0, z1), max(z0, z1)
    return wp('XY', origin=(0, 0, lo)).center(x, y).circle(r).extrude(hi - lo)

def x_cyl(r, x0, x1, y=0.0, z=0.0):
    lo, hi = min(x0, x1), max(x0, x1)
    return wp('YZ', origin=(lo, 0, 0)).center(y, z).circle(r).extrude(hi - lo)

def box(x0, x1, y0, y1, z0, z1):
    return wp().box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0), centered=False).translate((min(x0, x1), min(y0, y1), min(z0, z1)))

CYL = {'x': x_cyl, 'y': y_cyl, 'z': z_cyl}

def ring_pts(pcd, n, phase=0.0):
    return [(pcd / 2 * math.cos(math.radians(phase + i * 360 / n)), pcd / 2 * math.sin(math.radians(phase + i * 360 / n))) for i in range(n)]

def holes(part, axis, c, pts, d, a0, a1):
    """Cut holes of diameter d along `axis` from a0 to a1. c = centre in the other two coords."""
    f = CYL[axis]
    for (u, v) in pts:
        if axis == 'x': part = part.cut(f(d / 2, a0, a1, c[0] + u, c[1] + v))
        if axis == 'y': part = part.cut(f(d / 2, a0, a1, c[0] + u, c[1] + v))
        if axis == 'z': part = part.cut(f(d / 2, a0, a1, c[0] + u, c[1] + v))
    return part

def output_pattern(part, a, axis, c, a0, a1, cb_from=None, cb_depth=0.0):
    """Holes matching an actuator output: bolt clearance + dowel holes. Optional
    counterbores of cb_depth starting at coordinate cb_from, going toward a0."""
    if a['out_pcd'] == a['dowel_pcd']:
        bolts = [p for i, p in enumerate(ring_pts(a['out_pcd'], 9)) if i % 3]
        dows = [p for i, p in enumerate(ring_pts(a['out_pcd'], 9)) if not i % 3]
    else:
        bolts = ring_pts(a['out_pcd'], 6)
        dows = ring_pts(a['dowel_pcd'], 3, a['dowel_phase'])
    part = holes(part, axis, c, bolts, CLR[a['out_m']], a0, a1)
    part = holes(part, axis, c, dows, PIN, a0, a1)
    if cb_from is not None:
        s = 1 if a0 > cb_from else -1
        part = holes(part, axis, c, bolts, CB[a['out_m']], cb_from, cb_from + s * cb_depth)
    return part

def mount_pattern(part, a, axis, c, a0, a1, phase=0.0, cb_from=None, cb_depth=0.0):
    pts = ring_pts(a['mnt_pcd'], a['mnt_n'], phase)
    part = holes(part, axis, c, pts, CLR[a['mnt_m']], a0, a1)
    if cb_from is not None:
        s = 1 if a0 > cb_from else -1
        part = holes(part, axis, c, pts, CB[a['mnt_m']], cb_from, cb_from + s * cb_depth)
    return part

def htd_pulley_y(z_teeth, y0, y1, x=0.0, zc=0.0):
    """HTD-5M pulley, axis Y. The groove is an R1.6 arc approximating the HTD
    profile: print the coupon pulley first and check it meshes with your belt."""
    r = pulley_od(z_teeth) / 2
    body = y_cyl(r, y0, y1, x, zc)
    for i in range(z_teeth):
        a = 2 * math.pi * i / z_teeth
        body = body.cut(y_cyl(1.6, y0, y1, x + (r - 0.46) * math.cos(a), zc + (r - 0.46) * math.sin(a)))
    ft = P['FLANGE_T']
    return body.union(y_cyl(r + 3.0, y0 - ft, y0, x, zc)).union(y_cyl(r + 3.0, y1, y1 + ft, x, zc))

def clamp_slit(part, axis_pt, along, lo, hi, slit_dir):
    """Split a tube socket so its pinch bolts can close it."""
    x, y, z = axis_pt
    if along == 'z':
        s = box(x - 0.75, x + 0.75, y - 30, y + 30, lo, hi) if slit_dir == 'x' else box(x - 30, x + 30, y - 0.75, y + 0.75, lo, hi)
    else:
        s = box(lo, hi, y - 0.75, y + 0.75, z - 30, z + 30)
    return part.cut(s)

# ------------------------------------------------------------------ layout (all derived)
A1, A2, A3, A4, A5 = ACT['RS03'], ACT['RS03'], ACT['RS02'], ACT['DM4310'], ACT['DM4310']
T, G, BRG = P['TUBE'], P['GAP'], P['BRG']
TB = (T + P['FIT']) / 2                      # tube bore radius
# J1 hangs from the housing deck by its front ears; output points up through the deck.
Z_DECK0 = round(A1['L'] - A1['mnt_at'] + 8.0)          # deck underside = J1 ear face
Z_DECK1 = Z_DECK0 + P['DECK_T']
Z_J1S = Z_DECK0 + A1['mnt_at']                         # J1 spigot face, inside the deck hole
Z_TUR0 = Z_DECK1 + G
Z_TUR1 = Z_TUR0 + P['TURRET_T']
FOOT_H = 8.0
H_S = Z_TUR1 + FOOT_H + max(A2['bump_r'], A3['bump_r']) + 3.0   # shoulder axis height
# Along the shoulder axis: plate | cheek | motor (motors hang outboard).
YP_IN, YP_OUT = P['TUBE_Y'] - P['PLATE_T'] / 2, P['TUBE_Y'] + P['PLATE_T'] / 2   # 23, 37
Y_CHK = (YP_OUT + G, YP_OUT + G + P['CHEEK_T'])                                   # 38, 50
Y_J2_MNT = Y_CHK[1]
Y_J2_SPIG = Y_J2_MNT - A2['mnt_at']
Y_J2_END = Y_J2_MNT + A2['L'] - A2['mnt_at']
Y_J3_MNT = -Y_CHK[1]
Y_J3_SPIG = Y_J3_MNT + A3['mnt_at']
Y_J3_END = Y_J3_MNT - (A3['L'] - A3['mnt_at'])
R_PS, R_PE = pulley_od(P['Z_S']) / 2, pulley_od(P['Z_E']) / 2
R_CHEEK = max(A2['ear_d'], A3['ear_d']) / 2 + 12.0
Z_SOCK0 = H_S + R_CHEEK + 6.0                # upper-arm sockets start above the cheeks
Z_EL = H_S + P['L_UA']
X_PAD_SWEEP = math.hypot(R_PE + 24.0, 32.0)    # J4 pad corner radius about the elbow
Z_SOCK1 = Z_EL - X_PAD_SWEEP - 4.0
X_J4_PAD = R_PE + 14.0
X_J4_MNT = X_J4_PAD + 10.0                    # DM4310 back face
X_J4_SPIG = X_J4_MNT + A4['L']
FL_D, FL_PCD = 58.0, 47.0                     # forearm flange <-> socket joint
X_FS0 = X_J4_SPIG + 6.0                       # flange plate is 6 thick
X_FS1 = X_FS0 + 6.0                           # socket flange 6 thick; tube starts here
X_WR = P['L_FA']
X_YS1 = X_WR - A5['body_d'] / 2 - 8.0         # wrist-yoke socket end
Y_J5_MNT = A5['body_d'] / 2 + 4.0             # J5 back face on the yoke's +Y arm
Y_J5_SPIG = Y_J5_MNT - A5['L']
X_SERVO0 = X_WR + A5['body_d'] / 2 + 4.0
X_CUP0 = X_SERVO0 + STS3215['body'][2] + 8.0

# ------------------------------------------------------------------ printed parts
def base_housing():
    r_in = A1['bump_r'] + 3.0
    r_out = r_in + 6.0
    deck_hole = A1['spig_d'] / 2 + 2.0
    h = z_cyl(r_out, 0, Z_DECK1).cut(z_cyl(r_in, 0, Z_DECK0))
    h = h.cut(z_cyl(deck_hole, Z_DECK0, Z_DECK1))
    h = mount_pattern(h, A1, 'z', (0, 0), Z_DECK0, Z_DECK1, phase=22.5, cb_from=Z_DECK1, cb_depth=4.2)
    # bolt-down flange and ribs
    h = h.union(z_cyl(r_out + 24, 0, 8).cut(z_cyl(r_in, 0, 8)))
    h = holes(h, 'z', (0, 0), ring_pts(2 * (r_out + 15), 6, 30), CLR[6], 0, 8)
    for i in range(6):
        h = h.union(box(r_out - 1, r_out + 20, -2.5, 2.5, 8, 34).rotate((0, 0, 0), (0, 0, 1), i * 60))
    h = h.cut(box(r_in - 3, r_out + 30, -15, 15, 8, 30))                   # cable exit (J1 + bus)
    h = h.union(box(-r_out - 8, -r_out + 1, -7, 7, Z_DECK1 - 16, Z_DECK1))  # J1 hard-stop lug
    return h

def turret():
    """Disc bolted to the J1 output, carrying both cheeks."""
    r = 76.0
    d = z_cyl(r, Z_TUR0, Z_TUR1)
    for sgn in (1, -1):                                   # run out under both cheeks and feet
        d = d.union(box(-50, 50, sgn * (Y_CHK[0] - 18), sgn * (Y_CHK[1] + 18), Z_TUR0, Z_TUR1))
    d = d.union(z_cyl(A1['spig_d'] / 2 - 2, Z_J1S, Z_TUR0))   # boss down into the deck hole
    d = output_pattern(d, A1, 'z', (0, 0), Z_J1S, Z_TUR1, cb_from=Z_TUR1, cb_depth=4.2)
    d = d.cut(z_cyl(8, Z_J1S, Z_TUR1))                        # centre
    d = d.cut(box(-12, 12, -34, -20, Z_TUR0, Z_TUR1))         # cable pass to J2/J3
    d = d.cut(box(-12, 12, 20, 34, Z_TUR0, Z_TUR1))
    for (xx, yy) in FOOT_BOLTS():
        d = d.cut(z_cyl(CLR[5] / 2, Z_TUR0, Z_TUR1, xx, yy))
        d = d.cut(z_cyl(CB[5] / 2, Z_TUR0, Z_TUR0 + 5.5, xx, yy))   # heads from below
    d = d.union(box(-r - 6, -r + 3, -6, 6, Z_TUR0 - 14, Z_TUR0))    # J1 stop tooth
    return d

def FOOT_BOLTS():
    pts = []
    for sgn in (1, -1):
        for yy in (sgn * (Y_CHK[0] - 9), sgn * (Y_CHK[1] + 9)):
            pts += [(-40, yy), (40, yy)]
    return pts

def cheek(side):
    a = A2 if side == 'A' else A3
    sgn = 1 if side == 'A' else -1
    y0, y1 = sorted((sgn * Y_CHK[0], sgn * Y_CHK[1]))
    inner = sgn * Y_CHK[0]
    c = box(-46, 46, y0, y1, Z_TUR1, H_S).union(y_cyl(R_CHEEK, y0, y1, 0, H_S))
    c = c.cut(y_cyl(a['spig_d'] / 2 + 2.0, y0, y1, 0, H_S))
    c = mount_pattern(c, a, 'y', (0, H_S), y0, y1, phase=90 / a['mnt_n'], cb_from=inner, cb_depth=4.2)
    # foot along the turret, both sides of the cheek
    c = c.union(box(-50, 50, sgn * (Y_CHK[0] - 18), sgn * (Y_CHK[1] + 18), Z_TUR1, Z_TUR1 + FOOT_H))
    for (xx, yy) in FOOT_BOLTS():
        if yy * sgn > 0:
            c = c.cut(z_cyl(CLR[5] / 2, Z_TUR1, Z_TUR1 + FOOT_H, xx, yy))
            c = c.cut(wp('XY', origin=(0, 0, Z_TUR1 + FOOT_H - 4.2)).center(xx, yy).polygon(6, NUT[5]).extrude(4.2))
    # gussets on the inboard face, clear of the shoulder plate's sweep
    for xx in (-44, 38):
        c = c.union(box(xx, xx + 6, sgn * (Y_CHK[0] - 12), inner, Z_TUR1 + FOOT_H, H_S - 58))
    return c

def shoulder_plate(side):
    """A: bolted to the J2 output through the cheek. B: rides on a 6808 around the drive shaft."""
    sgn = 1 if side == 'A' else -1
    y0, y1 = sorted((sgn * YP_IN, sgn * YP_OUT))
    inner = sgn * YP_IN
    yb0, yb1 = sorted((inner, inner + sgn * BRG[2]))
    p = y_cyl(48.0, y0, y1, 0, H_S)
    p = p.union(box(-24, 24, y0, y1, H_S, Z_SOCK0 + P['SOCK']))
    p = p.union(z_cyl(TB + 5.0, Z_SOCK0, Z_SOCK0 + P['SOCK'], 0, sgn * P['TUBE_Y']))
    p = p.cut(z_cyl(TB, Z_SOCK0, Z_SOCK0 + P['SOCK'], 0, sgn * P['TUBE_Y']))
    p = clamp_slit(p, (0, sgn * P['TUBE_Y'], 0), 'z', Z_SOCK0 + 6, Z_SOCK0 + P['SOCK'], 'x')
    for zz in (Z_SOCK0 + 12, Z_SOCK0 + P['SOCK'] - 10):           # 2x M4 pinch bolts
        p = p.cut(x_cyl(CLR[4] / 2, -30, 30, sgn * P['TUBE_Y'], zz))
    p = p.cut(y_cyl((BRG[1] + P['BRG_FIT']) / 2, yb0, yb1, 0, H_S))
    if side == 'A':
        yb = sgn * Y_J2_SPIG
        p = p.union(y_cyl(A2['spig_d'] / 2 - 2, YP_OUT, Y_J2_SPIG, 0, H_S))   # boss through the cheek
        p = output_pattern(p, A2, 'y', (0, H_S), yb1, Y_J2_SPIG, cb_from=yb1, cb_depth=4.2)
    else:
        p = p.cut(y_cyl(BRG[0] / 2 + 1.0, y0, y1, 0, H_S))
    return p

def drive_shaft():
    """J3 output -> 30T pulley. Hollow 40/32 so the flange bolts go in from inside;
    it runs in a 6808 in each shoulder plate."""
    f0, f1 = Y_J3_SPIG, -(YP_OUT + G)
    s = y_cyl(A3['spig_d'] / 2, f0, f1, 0, H_S)
    s = s.union(y_cyl(BRG[0] / 2, f1, YP_IN + BRG[2] - 0.5, 0, H_S))
    s = s.union(htd_pulley_y(P['Z_S'], -P['PUL_W'] / 2, P['PUL_W'] / 2, 0, H_S))
    s = s.cut(y_cyl(16.0, f0 + 7.0, YP_IN + BRG[2], 0, H_S))            # bore, 7 mm flange floor left
    s = output_pattern(s, A3, 'y', (0, H_S), f0, f0 + 7.0)
    s = s.cut(y_cyl(6.0, f0, f0 + 7.0, 0, H_S))
    return s

def elbow_plate(side):
    sgn = 1 if side == 'A' else -1
    y0, y1 = sorted((sgn * YP_IN, sgn * YP_OUT))
    yb0, yb1 = sorted((sgn * YP_OUT, sgn * (YP_OUT - BRG[2])))
    p = y_cyl(36.0, y0, y1, 0, Z_EL).union(box(-22, 22, y0, y1, Z_SOCK1 - P["SOCK"], Z_EL))
    p = p.union(z_cyl(TB + 5.0, Z_SOCK1 - P['SOCK'], Z_SOCK1, 0, sgn * P['TUBE_Y']))
    p = p.cut(z_cyl(TB, Z_SOCK1 - P['SOCK'], Z_SOCK1, 0, sgn * P['TUBE_Y']))
    p = clamp_slit(p, (0, sgn * P['TUBE_Y'], 0), 'z', Z_SOCK1 - P['SOCK'], Z_SOCK1 - 6, 'x')
    for zz in (Z_SOCK1 - P['SOCK'] + 10, Z_SOCK1 - 12):
        p = p.cut(x_cyl(CLR[4] / 2, -30, 30, sgn * P['TUBE_Y'], zz))
    p = p.cut(y_cyl((BRG[1] + P['BRG_FIT']) / 2, yb0, yb1, 0, Z_EL)).cut(y_cyl(BRG[0] / 2 + 1, y0, y1, 0, Z_EL))
    p = p.union(box(-36 - 10, -36 + 4, y0, y1, Z_EL - 12, Z_EL + 12))   # rear hard stop (TPU bumper)
    return p

def mid_spacer():
    zc = H_S + P['L_UA'] / 2
    h, w = 36.0, 16.0
    s = box(-w, w, -P['TUBE_Y'] - TB - 6, P['TUBE_Y'] + TB + 6, zc - h / 2, zc + h / 2)
    s = s.cut(box(-w, w, -P['BELT_W'] / 2 - 2.5, P['BELT_W'] / 2 + 2.5, zc - h / 2, zc + h / 2))
    for sg in (1, -1):
        s = s.cut(z_cyl(TB, zc - h / 2, zc + h / 2, 0, sg * P['TUBE_Y']))
        s = s.cut(box(-w, w, sg * P['TUBE_Y'] - 0.75, sg * P['TUBE_Y'] + 0.75, zc - h / 2, zc + h / 2))
        s = s.cut(x_cyl(CLR[4] / 2, -w, w, sg * (P['TUBE_Y'] + TB + 2.5), zc))
    s = s.cut(box(-10.2, 10.2, -P['TUBE_Y'], P['TUBE_Y'], zc - 5.2, zc + 5.2))   # M10 idler axle slot +/-5
    return s

def idler():
    zc = H_S + P['L_UA'] / 2
    r = y_cyl(14, -P['BELT_W'] / 2 - 0.5, P['BELT_W'] / 2 + 0.5, 0, zc)
    r = r.cut(y_cyl(19.0 / 2 - 0.05, -P['BELT_W'] / 2 - 0.5, P['BELT_W'] / 2 + 0.5, 0, zc))
    return r.union(y_cyl(14, -1, 1, 0, zc).cut(y_cyl(7, -1, 1, 0, zc)))

def elbow_hub():
    """60T pulley + journals into both elbow plates + J4 pad."""
    h = htd_pulley_y(P['Z_E'], -P['PUL_W'] / 2, P['PUL_W'] / 2, 0, Z_EL)
    h = h.union(y_cyl(BRG[0] / 2 + 3, -(YP_IN - G), YP_IN - G, 0, Z_EL))
    h = h.union(y_cyl(BRG[0] / 2, -YP_OUT, YP_OUT, 0, Z_EL))
    h = h.cut(y_cyl(14, -YP_OUT, YP_OUT, 0, Z_EL))
    yw = P['PUL_W'] / 2 + P['FLANGE_T']
    for sg in (1, -1):
        h = h.union(box(0, X_J4_MNT, sg * yw, sg * (YP_IN - G), Z_EL - 28, Z_EL + 28))
    h = h.union(box(X_J4_PAD, X_J4_MNT, -(YP_IN - G), YP_IN - G, Z_EL - 32, Z_EL + 32))
    h = mount_pattern(h, A4, 'x', (0, Z_EL), X_J4_PAD, X_J4_MNT, phase=45, cb_from=X_J4_PAD, cb_depth=3.2)
    h = h.cut(x_cyl(8, X_J4_PAD, X_J4_MNT, 0, Z_EL))
    return h

def forearm_flange():
    f = x_cyl(FL_D / 2, X_J4_SPIG, X_FS0, 0, Z_EL)
    f = output_pattern(f, A4, 'x', (0, Z_EL), X_J4_SPIG, X_FS0, cb_from=X_FS0, cb_depth=3.2)
    f = holes(f, 'x', (0, Z_EL), ring_pts(FL_PCD, 4, 45), CLR[4], X_J4_SPIG, X_FS0)
    for (u, v) in ring_pts(FL_PCD, 4, 45):                     # nut traps on the motor side
        f = f.cut(wp('YZ', origin=(X_J4_SPIG, 0, 0)).center(u, Z_EL + v).polygon(6, NUT[4]).extrude(3.4))
    return f.cut(x_cyl(5, X_J4_SPIG, X_FS0, 0, Z_EL))

def forearm_socket():
    s = x_cyl(FL_D / 2, X_FS0, X_FS1, 0, Z_EL).union(x_cyl(TB + 5, X_FS1, X_FS1 + P['SOCK'], 0, Z_EL))
    s = s.cut(x_cyl(TB, X_FS1, X_FS1 + P['SOCK'], 0, Z_EL))
    s = holes(s, 'x', (0, Z_EL), ring_pts(FL_PCD, 4, 45), CLR[4], X_FS0, X_FS1)
    s = clamp_slit(s, (0, 0, Z_EL), 'x', X_FS1 + 4, X_FS1 + P['SOCK'], None)
    for xx in (X_FS1 + 12, X_FS1 + P['SOCK'] - 10):
        s = s.cut(y_cyl(CLR[4] / 2, -30, 30, xx, Z_EL + TB + 2.5))
    return s.cut(x_cyl(5, X_FS0, X_FS1, 0, Z_EL))

def wrist_yoke():
    xs0 = X_YS1 - P['SOCK']
    yk = x_cyl(TB + 5, xs0, X_YS1, 0, Z_EL).cut(x_cyl(TB, xs0, X_YS1 - 4, 0, Z_EL))
    yk = clamp_slit(yk, (0, 0, Z_EL), 'x', xs0, X_YS1 - 8, None)
    for xx in (xs0 + 10, X_YS1 - 14):
        yk = yk.cut(y_cyl(CLR[4] / 2, -30, 30, xx, Z_EL + TB + 2.5))
    yk = yk.union(box(X_YS1 - 4, X_YS1 + 6, -Y_J5_MNT - 4, Y_J5_MNT + 8, Z_EL - 22, Z_EL + 22))
    arm = box(X_YS1, X_WR + 8, Y_J5_MNT, Y_J5_MNT + 8, Z_EL - 22, Z_EL + 22).union(
        y_cyl(A5['body_d'] / 2 + 4, Y_J5_MNT, Y_J5_MNT + 8, X_WR, Z_EL))
    arm = mount_pattern(arm, A5, 'y', (X_WR, Z_EL), Y_J5_MNT, Y_J5_MNT + 8, phase=45, cb_from=Y_J5_MNT + 8, cb_depth=3.2)
    arm = arm.cut(y_cyl(8, Y_J5_MNT, Y_J5_MNT + 8, X_WR, Z_EL))
    return yk.union(arm)

def tool_plate():
    y0, y1 = Y_J5_SPIG - 8, Y_J5_SPIG
    p = y_cyl(A5['spig_d'] / 2 + 6, y0, y1, X_WR, Z_EL)
    p = output_pattern(p, A5, 'y', (X_WR, Z_EL), y0, y1, cb_from=y0, cb_depth=3.2)
    bx, by, bz = STS3215['body']
    p = p.union(box(X_WR, X_SERVO0, y0, y0 + 8, Z_EL - 20, Z_EL + 20))
    w = 4.0
    cr = box(X_SERVO0, X_SERVO0 + bz, y0, by / 2 + w, Z_EL - bx / 2 - w, Z_EL + bx / 2 + w)
    cr = cr.cut(box(X_SERVO0 + w, X_SERVO0 + bz + 0.1, -by / 2 - 0.3, by / 2 + 0.3, Z_EL - bx / 2 - 0.3, Z_EL + bx / 2 + 0.3))
    cr = cr.cut(box(X_SERVO0 + w, X_SERVO0 + bz + 0.1, y0, -by / 2, Z_EL - 14, Z_EL + 14))
    return p.union(cr)

def cup():
    x0 = X_CUP0
    d1, d2, h, w = P['CUP_BASE'], P['CUP_MOUTH'], P['CUP_DEPTH'], P['CUP_WALL']
    outer = wp('YZ', origin=(x0, 0, 0)).center(0, Z_EL).circle(d1 / 2).workplane(offset=h).circle(d2 / 2).loft()
    inner = wp('YZ', origin=(x0 + 5, 0, 0)).center(0, Z_EL).circle(d1 / 2 - w).workplane(offset=h - 5 + 0.01).circle(d2 / 2 - w).loft()
    c = outer.cut(inner)
    c = holes(c, 'x', (0, Z_EL), ring_pts(STS3215['horn_pcd'], STS3215['horn_n'], 45), CLR[2], x0, x0 + 5)
    c = c.cut(x_cyl(3.5, x0, x0 + 5, 0, Z_EL))                       # horn screw access
    c = c.cut(box(x0 + 30, x0 + 52, d2 / 2 - 16, d2 / 2 + 6, Z_EL - 6, Z_EL + 6))   # latch finger slot
    return c

def cup_outer(grow=0.0):
    d1, d2, h = P['CUP_BASE'], P['CUP_MOUTH'], P['CUP_DEPTH']
    return wp('YZ', origin=(X_CUP0, 0, 0)).center(0, Z_EL).circle(d1 / 2 + grow).workplane(offset=h).circle(d2 / 2 + grow).loft()

def lip_ring():
    """TPU collar: grips the outside of the rim and folds 6 mm inward over it."""
    x1 = X_CUP0 + P['CUP_DEPTH']
    r = P['CUP_MOUTH'] / 2
    ring = x_cyl(r + 3, x1 - 10, x1 + 3, 0, Z_EL).cut(x_cyl(r - 9, x1 - 10, x1 + 3, 0, Z_EL))
    return ring.cut(cup_outer(0.15)).cut(x_cyl(r - 9.01, x1 - 10, x1, 0, Z_EL))

def camera_clamp():
    """One OV9281 board (38x38, holes 34x34 per Arducam; check yours) on a 20x20 extrusion."""
    c = box(0, 44, 0, 44, 0, 6)
    c = holes(c, 'z', (22, 22), [(-17, -17), (17, -17), (-17, 17), (17, 17)], CLR[2], 0, 6)
    c = c.union(box(2, 42, 44, 70, 0, 26)).cut(box(12, 32, 44, 64.2, 3, 23.2))
    c = c.cut(x_cyl(CLR[4] / 2, 2, 42, 57, 13)).cut(z_cyl(9, 0, 6, 22, 22))
    return c

# ------------------------------------------------------------------ fit-test coupons
def coupon(name):
    """Thin plates that test one interface each, about 10 g apiece."""
    if name in ('RS03_output', 'RS02_output', 'DM4310_output'):
        a = ACT[name.split('_')[0]]
        c = z_cyl(a['out_pcd'] / 2 + 9, 0, 4)
        c = output_pattern(c, a, 'z', (0, 0), 0, 4)
        return c.union(z_cyl(a['out_pcd'] / 2 + 9, 0, 1).cut(z_cyl(a['out_pcd'] / 2 + 7, 0, 1)))
    if name in ('RS03_mount', 'RS02_mount', 'DM4310_mount'):
        a = ACT[name.split('_')[0]]
        c = z_cyl(a['mnt_pcd'] / 2 + 7, 0, 4)
        c = c.cut(z_cyl((a['spig_d'] / 2 + 2) if a['mount'] == 'front' else 8, 0, 4))
        return mount_pattern(c, a, 'z', (0, 0), 0, 4)
    if name == 'bearing_6808':
        c = z_cyl(BRG[1] / 2 + 5, 0, BRG[2] + 2).cut(z_cyl((BRG[1] + P['BRG_FIT']) / 2, 2, BRG[2] + 2))
        return c.cut(z_cyl(BRG[0] / 2 + 1, 0, 2))
    if name == 'tube_socket':
        c = z_cyl(TB + 5, 0, 20).cut(z_cyl(TB, 0, 20))
        return c.cut(box(-0.75, 0.75, 0, 30, 4, 20))
    if name == 'pulley_30T':
        return htd_pulley_y(P['Z_S'], -5, 5).rotate((0, 0, 0), (1, 0, 0), 90).cut(z_cyl(10, -10, 10))

COUPONS = ['RS03_output', 'RS03_mount', 'RS02_output', 'RS02_mount', 'DM4310_output', 'DM4310_mount',
           'bearing_6808', 'tube_socket', 'pulley_30T']

# ------------------------------------------------------------------ bought parts (assembly)
def vendor(path, spig_axis_d):
    """Load a RobStride STEP, centre it on its output axis, output face at z = 0, body toward +z."""
    sh = cq.importers.importStep(path).val()
    for f in sh.Faces():
        if f.geomType() == 'CYLINDER':
            s = f._geomAdaptor().Cylinder()
            if abs(2 * s.Radius() - spig_axis_d) < 0.01:
                cx, cy = s.Location().X(), s.Location().Y()
                break
    bb = sh.BoundingBox()
    zf = bb.zmin
    return sh.translate(cq.Vector(-cx, -cy, -zf))

def stand_in(a):
    """Dimensioned stand-in: output face at z = 0, body toward +z."""
    s = z_cyl(a['spig_d'] / 2, 0, a['spig_h'])
    s = s.union(z_cyl(a['body_d'] / 2, a['spig_h'], a['L']))
    if a['ear_d'] > a['body_d']:
        s = s.union(z_cyl(a['ear_d'] / 2, a['mnt_at'], a['mnt_at'] + 6))
    return s.val()

def place(shape, axis, origin, toward):
    """Move a z-up actuator (output face at z=0, body +z) so its output face is at
    `origin` and its body extends toward +/-axis."""
    s = shape
    if axis == 'z' and toward < 0:
        s = s.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)
    if axis == 'y':
        s = s.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), -90 if toward > 0 else 90)
    if axis == 'x':
        s = s.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 90 if toward > 0 else -90)
    return s.translate(cq.Vector(*origin))

def bought(vdir=None):
    rs03 = rs02 = None
    if vdir:
        p3 = os.path.join(vdir, 'RS03', 'RS03-20261030.stp')
        p2 = os.path.join(vdir, 'RS02', 'RS02-20261030.stp')
        if os.path.exists(p3): rs03 = vendor(p3, 70.0)
        if os.path.exists(p2): rs02 = vendor(p2, 43.0)
    rs03 = rs03 or stand_in(A1)
    rs02 = rs02 or stand_in(A3)
    dm = stand_in(A4)
    out = {
        'plywood': box(-P['PLATE_XY'] / 2, P['PLATE_XY'] / 2, -P['PLATE_XY'] / 2, P['PLATE_XY'] / 2, -P['PLY'], 0).val(),
        'J1_RS03': place(rs03, 'z', (0, 0, Z_J1S), -1),
        'J2_RS03': place(rs03, 'y', (0, Y_J2_SPIG, H_S), +1),
        'J3_RS02': place(rs02, 'y', (0, Y_J3_SPIG, H_S), -1),
        'J4_DM4310': place(dm, 'x', (X_J4_SPIG, 0, Z_EL), -1),
        'J5_DM4310': place(dm, 'y', (X_WR, Y_J5_SPIG, Z_EL), +1),
    }
    bx, by, bz = STS3215['body']
    out['J6_STS3215'] = box(X_SERVO0 + 4, X_SERVO0 + bz + 4, -by / 2, by / 2, Z_EL - bx / 2, Z_EL + bx / 2).val()
    for sg, n in ((1, 'A'), (-1, 'B')):
        out[f'tube_upper_{n}'] = z_cyl(T / 2, Z_SOCK0, Z_SOCK1, 0, sg * P['TUBE_Y']).cut(
            z_cyl(P['TUBE_ID'] / 2, Z_SOCK0, Z_SOCK1, 0, sg * P['TUBE_Y'])).val()
    out['tube_forearm'] = x_cyl(T / 2, X_FS1, X_YS1 - 4, 0, Z_EL).cut(x_cyl(P['TUBE_ID'] / 2, X_FS1, X_YS1 - 4, 0, Z_EL)).val()
    for nm, yy, zz in (('brg_shoulder_A', YP_IN, H_S), ('brg_shoulder_B', -YP_IN - BRG[2], H_S), ('brg_elbow_A', YP_OUT - BRG[2], Z_EL), ('brg_elbow_B', -YP_OUT, Z_EL)):
        out[nm] = y_cyl(BRG[1] / 2, yy, yy + BRG[2], 0, zz).cut(y_cyl(BRG[0] / 2, yy, yy + BRG[2], 0, zz)).val()
    return out

# ------------------------------------------------------------------ catalogue
PRINTED = [
    # name, builder, material, infill, walls, how to print, qty
    ('base_housing', base_housing, 'PETG-CF', '35% gyroid', 6, 'deck face down; tree supports under the flange ring', 1),
    ('turret', turret, 'PETG-CF', '45% gyroid', 6, 'top face down; no supports', 1),
    ('cheek_A_J2', lambda: cheek('A'), 'PETG-CF', '45% gyroid', 6, 'standing on its foot; 3 mm brim; no supports', 1),
    ('cheek_B_J3', lambda: cheek('B'), 'PETG-CF', '45% gyroid', 6, 'standing on its foot; 3 mm brim; no supports', 1),
    ('shoulder_plate_A', lambda: shoulder_plate('A'), 'PETG-CF', '50% gyroid', 6, 'outer (boss) face down; tree supports', 1),
    ('shoulder_plate_B', lambda: shoulder_plate('B'), 'PETG-CF', '50% gyroid', 6, 'outer face down; tree supports', 1),
    ('drive_shaft_30T', drive_shaft, 'PETG-CF', '100%', 4, 'flange down, axis vertical; tree supports under the lower pulley flange', 1),
    ('elbow_plate_A', lambda: elbow_plate('A'), 'PETG-CF', '50% gyroid', 6, 'outer face down; tree supports', 1),
    ('elbow_plate_B', lambda: elbow_plate('B'), 'PETG-CF', '50% gyroid', 6, 'outer face down; tree supports', 1),
    ('elbow_hub_60T', elbow_hub, 'PETG-CF', '60% gyroid', 6, 'pulley axis vertical; tree supports under the J4 pad', 1),
    ('mid_spacer', mid_spacer, 'PETG-CF', '45% gyroid', 5, 'tube bores vertical; no supports', 1),
    ('idler_roller', idler, 'PETG', '100%', 4, 'flat', 1),
    ('forearm_flange', forearm_flange, 'PETG-CF', '100%', 5, 'flat, nut-trap face up', 1),
    ('forearm_socket', forearm_socket, 'PETG-CF', '50% gyroid', 6, 'flange down; no supports', 1),
    ('wrist_yoke', wrist_yoke, 'PETG-CF', '50% gyroid', 6, 'J5 arm outer face down; tree supports', 1),
    ('tool_plate', tool_plate, 'PETG-CF', '50% gyroid', 6, 'J5 flange face down; tree supports under the cradle', 1),
    ('cup', cup, 'PETG', '20% gyroid', 4, 'mouth down; no supports (the base bridges 54 mm)', 1),
    ('lip_ring', lip_ring, 'TPU 95A', '30%', 3, 'flat', 1),
    ('camera_clamp', camera_clamp, 'PETG', '30%', 4, 'plate down; supports in the bar channel', 2),
]
DENS = {'PETG-CF': 1.29, 'PETG': 1.27, 'TPU 95A': 1.21}

def main(out, vdir=None):
    for d in ('stl', 'step', 'coupons'):
        os.makedirs(os.path.join(out, d), exist_ok=True)
    assy = cq.Assembly(name='catcher')
    colors = {'PETG-CF': cq.Color(1.0, 0.42, 0.1), 'PETG': cq.Color(0.95, 0.95, 0.93), 'TPU 95A': cq.Color(0.18, 0.49, 0.88)}
    meta, solids = [], {}
    for name, fn, mat, infill, walls, orient, qty in PRINTED:
        w = fn()
        sh = w.val()
        if not sh.isValid():
            raise SystemExit(f'{name}: invalid solid')
        bb = sh.BoundingBox()
        vol = sh.Volume() / 1000.0
        solids[name] = sh
        meta.append(dict(name=name, qty=qty, material=mat, infill=infill, walls=walls, orientation=orient,
                         size=[round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
                         solid_cm3=round(vol, 1), est_g=round(vol * DENS[mat] * 0.8 * qty),
                         fits_a1=max(bb.xlen, bb.ylen, bb.zlen) <= 250))
        cq.exporters.export(w.translate((-bb.center.x, -bb.center.y, -bb.zmin)), os.path.join(out, 'stl', name + '.stl'),
                            tolerance=0.03, angularTolerance=0.1)
        cq.exporters.export(w, os.path.join(out, 'step', name + '.step'))
        if name != 'camera_clamp':
            assy.add(w, name=name, color=colors[mat])
    solids.pop('camera_clamp')                     # not placed on the arm; mounts on the camera bar
    for name in COUPONS:
        cq.exporters.export(coupon(name), os.path.join(out, 'coupons', f'coupon_{name}.stl'), tolerance=0.02, angularTolerance=0.1)
    parts = bought(vdir)
    for name, sh in parts.items():
        col = cq.Color(0.72, 0.6, 0.4) if name == 'plywood' else cq.Color(0.12, 0.12, 0.14)
        assy.add(cq.Workplane().add(sh), name=name, color=col)
    assy.export(os.path.join(out, 'catcher_assembly.step'))
    # interference: every printed part against every bought part and against each other
    report = []
    allp = list(solids.items()) + [(k, v) for k, v in parts.items() if not k.startswith('plywood')]
    for i, (na, a) in enumerate(allp):
        for nb, b in allp[i + 1:]:
            ba, bb_ = a.BoundingBox(), b.BoundingBox()
            if (ba.xmax < bb_.xmin or bb_.xmax < ba.xmin or ba.ymax < bb_.ymin or bb_.ymax < ba.ymin
                    or ba.zmax < bb_.zmin or bb_.zmax < ba.zmin):
                continue
            try:
                v = a.intersect(b).Volume()
            except Exception:
                v = -1
            if abs(v) > 1.0:
                report.append(f'{na} x {nb}: {v:.1f} mm3')
    with open(os.path.join(out, 'interference.txt'), 'w') as fh:
        fh.write('\n'.join(report) if report else 'No interferences over 1 mm3.\n')
    lay = dict(L_UA=P['L_UA'], L_FA=P['L_FA'], H_S=round(H_S, 1), Z_EL=round(Z_EL, 1),
               reach_J1_to_cup_centre=round(P['L_UA'] + X_CUP0 + P['CUP_DEPTH'] * 0.6),
               shoulder_width=round(Y_J2_END - Y_J3_END, 1),
               belt=f"HTD {P['BELT_TEETH'] * 5}-5M-{int(P['BELT_W'])}",
               pulley_pd=[round(pulley_pd(P['Z_S']), 2), round(pulley_pd(P['Z_E']), 2)],
               upper_tube_len=round(Z_SOCK1 - Z_SOCK0, 1), forearm_tube_len=round(X_YS1 - 4 - X_FS1, 1),
               deck=[Z_DECK0, Z_DECK1], turret=[Z_TUR0, Z_TUR1], J4_spigot_x=X_J4_SPIG, cup_base_x=X_CUP0)
    json.dump(dict(params=P, actuators=ACT, layout=lay, parts=meta), open(os.path.join(out, 'parts.json'), 'w'), indent=1)
    print(json.dumps(lay, indent=1))
    for m in meta:
        print(f"{m['name']:18s} {str(m['size']):24s} {m['est_g']:>5.0f} g  fits={m['fits_a1']}")
    print(open(os.path.join(out, 'interference.txt')).read())

if __name__ == '__main__':
    args = sys.argv[1:]
    vd = None
    if '--vendor-step' in args:
        i = args.index('--vendor-step'); vd = args[i + 1]; del args[i:i + 2]
    main(args[0] if args else 'out', vd)
