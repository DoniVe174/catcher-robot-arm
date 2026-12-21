"""Generate catcher.xml (MuJoCo MJCF) for the Catcher arm.

All geometry comes from cad/catcher.py + cad/out/parts.json (mm -> m). Masses are
the CAD part masses (est_g) plus bought parts (actuators, bearings, tubes, belt,
cables) and an explicit fastener allowance. Every estimated number is marked EST.

Run:  python gen_model.py            (writes catcher.xml next to this file)
      python gen_model.py --check    (also prints link masses and runs a COR drop test)
"""
import json, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PARTS = json.load(open(os.path.join(HERE, '..', 'cad', 'out', 'parts.json')))
G = {p['name']: p['est_g'] / 1000.0 for p in PARTS['parts']}
LAY = PARTS['layout']

# ------------------------------------------------------------------ layout (m)
H_S = LAY['H_S'] / 1000             # 0.147 shoulder axis above plywood top (z = 0)
L_UA = LAY['L_UA'] / 1000           # 0.3116 shoulder -> elbow
L_FA = LAY['L_FA'] / 1000           # 0.260 elbow -> wrist (J5)
X_CUP0 = LAY['cup_base_x'] / 1000 - L_FA   # 0.0755 wrist axis -> cup base (outside)
PLY = 0.018

# ------------------------------------------------------------------ cup geometry (m)
CUP_MOUTH_R_IN = 0.062      # 130 mm OD, 3 mm wall
CUP_BASE_R_IN = 0.027       # 60 mm OD, 3 mm wall
CUP_FLOOR = 0.005           # inner loft starts 5 mm above the outside of the base
CUP_DEPTH = 0.075
FOAM_T = 0.003              # EST: 3 mm EVA liner (not in the CAD)
TAN_A = (CUP_MOUTH_R_IN - CUP_BASE_R_IN) / (CUP_DEPTH - CUP_FLOOR)   # 0.5
ALPHA = math.atan(TAN_A)                                              # 26.6 deg half angle
R_BALL = 0.0335
M_BALL = 0.057


def r_foam(x):
    """Radius of the foam surface at axial position x (from cup base outside)."""
    return CUP_BASE_R_IN + TAN_A * (x - CUP_FLOOR) - FOAM_T / math.cos(ALPHA)


X_FOAM0 = CUP_FLOOR + FOAM_T
# ball resting in the cone: perpendicular distance from axis point to wall = r * cos(alpha) = R
X_REST = CUP_BASE_R_IN - FOAM_T / math.cos(ALPHA) - TAN_A * CUP_FLOOR
X_REST = (R_BALL / math.cos(ALPHA) - X_REST) / TAN_A           # wedged against the cone walls ...
X_REST = max(X_REST, X_FOAM0 + R_BALL)                            # ... unless the ball reaches the floor first (it does)
LIP_R_IN = 0.056            # lip folds 6 mm inward over the 62 mm rim (catcher.py lip_ring)
LIP_TUBE = 0.004

# ------------------------------------------------------------------ actuators
# peak / rated torque (N m) and no-load speed (rad/s) at the JOINT
ACT = {
    # RS03: 60 peak / 20 rated, 195 rpm no-load (20.4 rad/s), 9:1; page lists 20 rad/s
    'J1': dict(motor='RobStride RS03', peak=60.0, rated=20.0, w_nl=20.0, armature=0.006, damping=0.15, friction=0.4),
    'J2': dict(motor='RobStride RS03', peak=60.0, rated=20.0, w_nl=20.0, armature=0.006, damping=0.15, friction=0.4),
    # RS02: 17 peak / 6 rated, 410 rpm (43 rad/s), 7.75:1, mounted on the turret (cheek B) and driving the elbow
    # through the 2:1 belt. Joint-equivalent numbers here (x2 torque, /2 speed) are for planners and tables only:
    # the MJCF actuates the belt tendon (see J3_BELT below) with the MOTOR-side limits, so the J2/J3 coupling is real.
    'J3': dict(motor='RobStride RS02 + 2:1 belt', peak=34.0, rated=12.0, w_nl=21.5, armature=0.0, damping=0.03, friction=0.1),
    # DM-J4310-2EC V1.1: 7 peak / 3 rated (12.5 peak claimed for the V4/48 V driver), 21 rad/s per the design page
    'J4': dict(motor='Damiao DM-J4310-2EC', peak=7.0, rated=3.0, w_nl=21.0, armature=0.0005, damping=0.03, friction=0.1),
    'J5': dict(motor='Damiao DM-J4310-2EC', peak=7.0, rated=3.0, w_nl=21.0, armature=0.0005, damping=0.03, friction=0.1),
    # STS3215 12 V: 30 kg.cm stall = 2.94 N m, 0.222 s/60 deg = 4.7 rad/s, 345:1 (rated ~1 N m)
    'J6': dict(motor='Feetech STS3215', peak=2.94, rated=1.0, w_nl=4.7, armature=0.002, damping=0.05, friction=0.15),
}
# J3 belt drive. The RS02 stator is fixed to the turret and its 30T pulley sits on the shoulder axis; the 60T pulley
# is fixed to the elbow hub. With the motor held still, swinging the upper arm by dq2 walks the belt round the
# stationary 30T pulley and turns the elbow by -dq2/2 relative to the upper arm. So the motor angle is
#     theta_m = q2 + 2*q3        (q3 = elbow angle relative to the upper arm)
# and by virtual work a motor torque u applies 2u to J3 AND u to J2. In MuJoCo this is a fixed tendon with
# coefficients (J2: 1, J3: 2) driven by a motor with the RS02's own torque limit. Motor-side rotor/gear losses sit
# on the tendon (EST: armature 0.0015 kg m2 = 0.006 reflected through 2:1, as before).
J3_BELT = dict(ratio=2.0, peak=17.0, rated=6.0, w_nl=43.0, armature=0.0015, damping=0.0375, friction=0.2)

# joint limits (deg) from cad/out/joint_limits.json + cad/README.md (J1 printed stop, J4 software)
LIM = json.load(open(os.path.join(HERE, '..', 'cad', 'out', 'joint_limits.json')))
RANGE = {
    'J1': (-170, 170),
    'J2': (-LIM['J2_deg_from_vertical']['neg'], LIM['J2_deg_from_vertical']['pos']),
    'J3': (-LIM['J3_deg_from_ready']['neg'], LIM['J3_deg_from_ready']['pos']),
    'J4': (-180, 180),
    'J5': (-LIM['J5_deg_from_straight']['neg'], LIM['J5_deg_from_straight']['pos']),
    'J6': None,
}

HW = 1.08   # EST: +8 % fasteners, inserts, dowels on every printed/bought link
CF_G_PER_MM = math.pi / 4 * (25 ** 2 - 21 ** 2) * 1.55e-3   # 25x21 carbon tube, 1.55 g/cm3 -> 0.224 g/mm
TUBE_UA = 162.1 * CF_G_PER_MM / 1000
TUBE_FA = 90.3 * CF_G_PER_MM / 1000
BRG_6808 = 0.025            # EST
BELT = 0.055                # EST: HTD 850-5M-25
CABLE = 0.020               # EST per link (CAN + 48 V pair)


def f(v):
    return ' '.join(f'{x:.5g}' for x in v)


def geom_cyl(name, pos, axis, r, hl, mass, rgba, extra=''):
    return (f'<geom name="{name}" type="cylinder" pos="{f(pos)}" zaxis="{f(axis)}" size="{r:.5g} {hl:.5g}" '
            f'mass="{mass * HW:.5g}" rgba="{rgba}" class="arm"{extra}/>')


def geom_box(name, pos, half, mass, rgba, extra=''):
    return (f'<geom name="{name}" type="box" pos="{f(pos)}" size="{f(half)}" mass="{mass * HW:.5g}" '
            f'rgba="{rgba}" class="arm"{extra}/>')


ORANGE, WHITE, BLACK, CARBON, BLUE = '1 0.42 0.1 1', '0.93 0.93 0.9 1', '0.11 0.11 0.13 1', '0.17 0.18 0.21 1', '0.18 0.49 0.88 1'


def cup_geoms():
    """Open cone of foam-lined slats + floor disc + TPU lip torus, in the cup (J6) body frame (+x = mouth)."""
    out = []
    n = 24
    x0, x1 = X_FOAM0, CUP_DEPTH
    xm = 0.5 * (x0 + x1)
    rm = r_foam(xm)
    slant = (x1 - x0) / math.cos(ALPHA)
    t = 0.004
    w = 2 * math.pi * r_foam(x1) / n * 1.05      # wide enough to close the gaps at the mouth
    m_slat = (G['cup'] * 0.8 + 0.015) / n          # PETG cone wall + EST 15 g EVA liner
    for i in range(n):
        th = 2 * math.pi * i / n
        er = np.array([0, math.cos(th), math.sin(th)])       # radial unit vector
        ex = np.array([1.0, 0, 0])
        slope = math.cos(ALPHA) * ex + math.sin(ALPHA) * er  # along the wall, base -> mouth
        nrm = -math.sin(ALPHA) * ex + math.cos(ALPHA) * er   # outward wall normal
        surf = xm * ex + rm * er
        c = surf + nrm * t / 2
        yax = np.cross(nrm, slope)
        out.append(f'<geom name="cup_slat{i}" type="box" pos="{f(c)}" xyaxes="{f(slope)} {f(yax)}" '
                   f'size="{slant / 2:.5g} {w / 2:.5g} {t / 2:.5g}" mass="{m_slat:.5g}" rgba="1 0.42 0.1 0.55" class="cup"/>')
    r_floor = r_foam(X_FOAM0) + 0.002
    out.append(f'<geom name="cup_floor" type="cylinder" pos="{X_FOAM0 / 2:.5g} 0 0" zaxis="1 0 0" '
               f'size="{r_floor:.5g} {X_FOAM0 / 2:.5g}" mass="{G["cup"] * 0.2 + 0.005:.5g}" rgba="1 0.42 0.1 1" class="cup"/>')
    # TPU lip: torus of capsules at the mouth plane
    nl = 24
    rl = LIP_R_IN + LIP_TUBE
    xl = CUP_DEPTH + 0.0015
    for i in range(nl):
        a0, a1 = 2 * math.pi * i / nl, 2 * math.pi * (i + 1) / nl
        p0 = np.array([xl, rl * math.cos(a0), rl * math.sin(a0)])
        p1 = np.array([xl, rl * math.cos(a1), rl * math.sin(a1)])
        out.append(f'<geom name="lip{i}" type="capsule" fromto="{f(p0)} {f(p1)}" size="{LIP_TUBE:.4g}" '
                   f'mass="{G["lip_ring"] / nl:.5g}" rgba="{BLUE}" class="lip"/>')
    return out


CUP_TC, LIP_TC, BENCH_TC = 0.008, 0.008, 0.005     # contact time constants (s): foam, TPU, wood
CUP_SOLIMP, LIP_SOLIMP, BENCH_SOLIMP = '0.85 0.97 0.003', '0.85 0.97 0.003', '0.9 0.95 0.001'


def plane_cor(tc, dr, solimp, v=5.0):
    """COR of the ball fired at a rigid plane with MuJoCo solref (tc, dr)."""
    import mujoco
    xml = (f'<mujoco><option timestep="0.0005" gravity="0 0 0" integrator="implicitfast"/><worldbody>'
           f'<geom type="plane" size="1 1 .1" solref="{tc} {dr}" solimp="{solimp}" priority="1"/>'
           f'<body pos="0 0 0.1"><freejoint/><inertial pos="0 0 0" mass="{M_BALL}" diaginertia="4e-5 4e-5 4e-5"/>'
           f'<geom type="sphere" size="{R_BALL}"/></body></worldbody></mujoco>')
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    d.qvel[2] = -v
    touched = False
    for _ in range(20000):
        mujoco.mj_step(m, d)
        if d.ncon:
            touched = True
        elif touched:
            return d.qvel[2] / v
    return 0.0


def dampratio_for_cor(e, tc, solimp):
    """Bisect the MuJoCo damping ratio that gives restitution e (5 m/s normal impact on a rigid plane)."""
    lo, hi = 0.02, 1.5
    for _ in range(22):
        mid = 0.5 * (lo + hi)
        if plane_cor(tc, mid, solimp) > e:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def build(cup_cor=0.5, lip_cor=0.6, bench_cor=0.7):
    """cup_cor: EST ball on EVA-foam-lined PETG; lip_cor: EST ball on TPU 95A; bench_cor: tennis ball on wood (~0.7)."""
    cup_cor_dampratio = dampratio_for_cor(cup_cor, CUP_TC, CUP_SOLIMP)
    lip_dampratio = dampratio_for_cor(lip_cor, LIP_TC, LIP_SOLIMP)
    table_dampratio = dampratio_for_cor(bench_cor, BENCH_TC, BENCH_SOLIMP)
    L = []
    a = L.append
    a('<mujoco model="catcher">')
    a('  <!-- generated by gen_model.py from cad/out/parts.json; do not hand-edit -->')
    a(f'  <!-- contact COR targets: cup foam {cup_cor}, TPU lip {lip_cor}, bench {bench_cor} -->')
    a('  <compiler angle="degree" autolimits="true" inertiafromgeom="auto"/>')
    a('  <option timestep="0.0005" integrator="implicitfast" gravity="0 0 -9.81"/>')
    a('  <size memory="20M"/>')
    a('  <visual><global offwidth="1280" offheight="960"/><quality shadowsize="4096"/></visual>')
    a('  <default>')
    a('    <joint limited="false"/>')
    # arm links: collide with the ball only (contype 0, conaffinity 1); never with each other
    a('    <default class="arm"><geom contype="0" conaffinity="1" condim="3" friction="0.6 0.005 0.0001" '
      'solref="0.004 1" priority="1"/></default>')
    # foam-lined cup: soft and lossy. solref = (timeconst, dampratio); dampratio tuned for the target COR
    a(f'    <default class="cup"><geom contype="0" conaffinity="1" condim="4" friction="0.9 0.01 0.0005" '
      f'solref="{CUP_TC} {cup_cor_dampratio:.4f}" solimp="{CUP_SOLIMP}" priority="2"/></default>')
    a(f'    <default class="lip"><geom contype="0" conaffinity="1" condim="4" friction="1.0 0.01 0.0005" '
      f'solref="{LIP_TC} {lip_dampratio:.4f}" solimp="{LIP_SOLIMP}" priority="2"/></default>')
    a('    <default class="vis"><geom contype="0" conaffinity="0" mass="0"/></default>')
    a('  </default>')
    a('  <asset>')
    a('    <texture name="grid" type="2d" builtin="checker" rgb1="0.75 0.76 0.78" rgb2="0.68 0.69 0.71" width="512" height="512"/>')
    a('    <material name="grid" texture="grid" texrepeat="8 8" reflectance="0.05"/>')
    a('    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.95 0.96 0.98" rgb2="0.8 0.84 0.9" width="256" height="256"/>')
    a('  </asset>')
    a('  <worldbody>')
    a('    <light pos="0.5 -1.5 3" dir="-0.2 0.5 -1" diffuse="0.8 0.8 0.8" castshadow="true"/>')
    a('    <light pos="2 2 2" dir="-1 -1 -1" diffuse="0.3 0.3 0.3" castshadow="false"/>')
    a('    <camera name="side" pos="1.0 -2.6 0.75" xyaxes="1 0.33 0 -0.06 0.18 1" fovy="40"/>')
    a('    <camera name="close" pos="0.75 -1.25 0.6" xyaxes="0.9 0.44 0 -0.12 0.25 1" fovy="40"/>')
    # bench (tennis ball on wood: COR ~0.7) and plywood base plate
    a(f'    <geom name="bench" type="box" pos="1.3 0 {-PLY - 0.02}" size="2.2 1.0 0.02" material="grid" '
      f'contype="0" conaffinity="1" condim="3" friction="0.7 0.01 0.001" solref="{BENCH_TC} {table_dampratio:.4f}" solimp="{BENCH_SOLIMP}" priority="1"/>')
    a(f'    <geom name="plywood" type="box" pos="0 0 {-PLY / 2}" size="0.225 0.225 {PLY / 2}" rgba="0.79 0.64 0.42 1" '
      f'contype="0" conaffinity="1" condim="3" solref="{BENCH_TC} {table_dampratio:.4f}" solimp="{BENCH_SOLIMP}" priority="1"/>')
    # fixed base: housing + J1 stator (visual; mass irrelevant)
    a('    <geom name="housing" type="cylinder" pos="0 0 0.035" size="0.084 0.035" rgba="1 0.42 0.1 1" class="vis"/>')
    a('    <geom name="J1_RS03" type="cylinder" pos="0 0 0.034" size="0.0495 0.028" rgba="0.11 0.11 0.13 1" class="vis"/>')

    # ---- link 1: turret (J1 yaw)
    a('    <body name="turret" pos="0 0 0">')
    a(jnt('J1', '0 0 1'))
    a('      ' + geom_cyl('turret', (0, 0, 0.078), (0, 0, 1), 0.076, 0.007, G['turret'], ORANGE))
    a('      ' + geom_box('cheek_A', (0, 0.044, 0.125), (0.060, 0.006, 0.050), G['cheek_A_J2'], WHITE))
    a('      ' + geom_box('cheek_B', (0, -0.044, 0.125), (0.060, 0.006, 0.050), G['cheek_B_J3'], WHITE))
    a('      ' + geom_cyl('J2_RS03', (0, 0.0775, H_S), (0, 1, 0), 0.0448, 0.0283, 0.880, BLACK))
    a('      ' + geom_cyl('J3_RS02', (0, -0.0725, H_S), (0, 1, 0), 0.0393, 0.0225, 0.380, BLACK))

    # ---- link 2: upper arm (J2 pitch at the shoulder)
    a(f'      <body name="upper_arm" pos="0 0 {H_S}">')
    a(jnt('J2', '0 1 0'))
    a('        ' + geom_box('shoulder_plate_A', (0, 0.030, 0.03), (0.048, 0.007, 0.078), G['shoulder_plate_A'], ORANGE))
    a('        ' + geom_box('shoulder_plate_B', (0, -0.030, 0.03), (0.048, 0.007, 0.078), G['shoulder_plate_B'], ORANGE))
    a('        ' + geom_cyl('drive_shaft', (0, 0, 0), (0, 1, 0), 0.026, 0.038, G['drive_shaft_30T'] + 2 * BRG_6808, WHITE))
    zt = (0.0675 + 0.0675 + 0.1621) / 2
    a('        ' + geom_cyl('tube_upper_A', (0, 0.030, zt), (0, 0, 1), 0.0125, 0.081, TUBE_UA, CARBON))
    a('        ' + geom_cyl('tube_upper_B', (0, -0.030, zt), (0, 0, 1), 0.0125, 0.081, TUBE_UA, CARBON))
    a('        ' + geom_box('mid_spacer', (-0.03, 0, 0.155), (0.018, 0.045, 0.018), G['mid_spacer'] + G['idler_roller'], WHITE))
    a('        ' + geom_box('belt', (0, 0, 0.156), (0.048, 0.0125, 0.18), BELT + CABLE, '0.07 0.07 0.08 1'))
    a('        ' + geom_box('elbow_plate_A', (0, 0.030, L_UA - 0.03), (0.041, 0.007, 0.06), G['elbow_plate_A'], ORANGE))
    a('        ' + geom_box('elbow_plate_B', (0, -0.030, L_UA - 0.03), (0.041, 0.007, 0.06), G['elbow_plate_B'] + 2 * BRG_6808, ORANGE))

    # ---- link 3: elbow hub (J3 pitch at the elbow; driven from the shoulder RS02 by the belt)
    a(f'        <body name="elbow" pos="0 0 {L_UA}">')
    a(jnt('J3', '0 1 0'))
    a('          ' + geom_cyl('elbow_hub', (0, 0, 0), (0, 1, 0), 0.048, 0.037, G['elbow_hub_60T'] * 0.65, WHITE))
    a('          ' + geom_box('elbow_pad', (0.058, 0, 0), (0.012, 0.03, 0.03), G['elbow_hub_60T'] * 0.35, WHITE))
    a('          ' + geom_cyl('J4_DM4310', (0.0947, 0, 0), (1, 0, 0), 0.0285, 0.023, 0.300, BLACK))

    # ---- link 4: forearm (J4 roll about the forearm axis)
    a('          <body name="forearm" pos="0 0 0">')
    a(jnt('J4', '1 0 0'))
    a('            ' + geom_cyl('forearm_flange', (0.1207, 0, 0), (1, 0, 0), 0.029, 0.003, G['forearm_flange'], ORANGE))
    a('            ' + geom_cyl('forearm_socket', (0.148, 0, 0), (1, 0, 0), 0.029, 0.024, G['forearm_socket'], ORANGE))
    a('            ' + geom_cyl('tube_forearm', (0.175, 0, 0), (1, 0, 0), 0.0125, 0.045, TUBE_FA + CABLE, CARBON))
    a('            ' + geom_box('wrist_yoke', (0.232, 0.016, 0), (0.028, 0.02, 0.022), G['wrist_yoke'], WHITE))
    a('            ' + geom_cyl('J5_DM4310', (L_FA, 0.0095, 0), (0, 1, 0), 0.0285, 0.023, 0.300, BLACK))

    # ---- link 5: tool plate (J5 pitch at the wrist)
    a(f'            <body name="wrist" pos="{L_FA} 0 0">')
    a(jnt('J5', '0 1 0'))
    a('              ' + geom_box('tool_plate', (0.016, -0.02, 0), (0.016, 0.004, 0.02), G['tool_plate'], ORANGE))
    a('              ' + geom_box('J6_STS3215', (0.0500, 0, 0), (0.0175, 0.0124, 0.0226), 0.060, BLACK))

    # ---- link 6: cup (J6 roll about the tool axis)
    a(f'              <body name="cup" pos="{X_CUP0:.5g} 0 0">')
    a(jnt('J6', '1 0 0'))
    for gg in cup_geoms():
        a('                ' + gg)
    a(f'                <site name="catch" pos="{X_REST:.5g} 0 0" size="0.004" rgba="0 1 0 1"/>')
    a(f'                <site name="mouth" pos="{CUP_DEPTH:.5g} 0 0" size="0.003" rgba="0 0 1 1"/>')
    a('              </body>')
    a('            </body>')
    a('          </body>')
    a('        </body>')
    a('      </body>')
    a('    </body>')
    # ---- tennis ball: 57 g, 67 mm, hollow shell inertia 2/3 m r^2
    ib = 2.0 / 3.0 * M_BALL * R_BALL ** 2
    a('    <body name="ball" pos="3 0 0.5">')
    a('      <freejoint name="ball"/>')
    a(f'      <inertial pos="0 0 0" mass="{M_BALL}" diaginertia="{ib:.4g} {ib:.4g} {ib:.4g}"/>')
    a(f'      <geom name="ball" type="sphere" size="{R_BALL}" rgba="0.85 1 0.15 1" contype="1" conaffinity="1" '
      f'condim="4" friction="0.9 0.01 0.0005" priority="0"/>')
    a('    </body>')
    a('  </worldbody>')
    b = J3_BELT
    a('  <tendon>')
    a(f'    <!-- RS02 on the turret drives the elbow through the 2:1 belt: motor angle = q2 + 2 q3 (see gen_model.py) -->')
    a(f'    <fixed name="J3_belt" armature="{b["armature"]}" damping="{b["damping"]}" frictionloss="{b["friction"]}">'
      f'<joint joint="J2" coef="1"/><joint joint="J3" coef="{b["ratio"]:g}"/></fixed>')
    a('  </tendon>')
    a('  <actuator>')
    for j in ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']:
        if j == 'J3':
            p = b['peak']
            a(f'    <motor name="J3" tendon="J3_belt" gear="1" ctrlrange="{-p} {p}"/>  <!-- RobStride RS02: peak {p} N m at the motor; '
              f'gives {b["ratio"] * p:g} N m at the elbow and {p:g} N m on J2 -->')
            continue
        p = ACT[j]['peak']
        a(f'    <motor name="{j}" joint="{j}" gear="1" ctrlrange="{-p} {p}"/>  <!-- {ACT[j]["motor"]}: peak {p} N m at the joint -->')
    a('  </actuator>')
    a('</mujoco>')
    return '\n'.join(L) + '\n'


def jnt(name, axis):
    p = ACT[name]
    rng = RANGE[name]
    r = f' range="{rng[0]} {rng[1]}"' if rng else ''
    return (f'<joint name="{name}" type="hinge" axis="{axis}"{r} armature="{p["armature"]}" '
            f'damping="{p["damping"]}" frictionloss="{p["friction"]}"/>')


def drop_cor(xml, target_geom, v_in=5.0):
    """Fire the ball at a geom at v_in and return the coefficient of restitution."""
    import mujoco
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    m.opt.gravity[:] = 0
    gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, target_geom)
    mujoco.mj_forward(m, d)
    # aim along the geom's surface normal: for the cup floor that is the cup axis (+x of the cup body)
    bid = m.body('cup').id
    axis = d.xmat[bid].reshape(3, 3)[:, 0]
    p0 = d.site('catch').xpos + axis * 0.3 if target_geom == 'cup_floor' else d.geom_xpos[gid] + np.array([0, 0, 0.3])
    vdir = -axis if target_geom == 'cup_floor' else np.array([0, 0, -1.0])
    # freeze the arm
    m.jnt_range[:] = m.jnt_range
    adr = m.jnt_qposadr[m.joint('ball').id]
    d.qpos[adr:adr + 3] = p0
    d.qvel[m.jnt_dofadr[m.joint('ball').id]:][:3] = vdir * v_in
    m.dof_armature[:6] = 1e4          # lock the arm (scaling body masses without their inertias gave meaningless CORs)
    vout = None
    touched = False
    for _ in range(4000):
        mujoco.mj_step(m, d)
        dv = m.jnt_dofadr[m.joint('ball').id]
        if d.ncon:
            touched = True
        elif touched:
            vout = d.qvel[dv:dv + 3].copy()
            break
    return None if vout is None else float(-np.dot(vout, vdir) / v_in)


if __name__ == '__main__':
    xml = build()
    path = os.path.join(HERE, 'catcher.xml')
    open(path, 'w').write(xml)
    print('wrote', path)
    print(f'cup: half-angle {math.degrees(ALPHA):.1f} deg, foam r at mouth {r_foam(CUP_DEPTH) * 1000:.1f} mm, '
          f'ball rest centre {X_REST * 1000:.1f} mm above cup base, wrist->catch point {(X_CUP0 + X_REST) * 1000:.1f} mm')
    if '--check' in sys.argv:
        import mujoco
        m = mujoco.MjModel.from_xml_string(xml)
        tot = 0
        for b in range(1, m.nbody):
            print(f'  {m.body(b).name:12s} {m.body_mass[b] * 1000:7.1f} g')
            if m.body(b).name not in ('turret', 'ball'):
                tot += m.body_mass[b]
        print(f'  moving arm beyond the shoulder: {tot * 1000:.0f} g')
        for g, dr in [('cup_floor', None), ('bench', None)]:
            for v in (3.0, 5.0, 7.0):
                print(f'  COR ball->{g} at {v} m/s: {drop_cor(xml, g, v):.2f}')
