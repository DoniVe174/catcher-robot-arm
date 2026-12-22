"""Builds the MuJoCo model of the Catcher arm from the project's own CAD meshes (docs/m/meshes.json).

Units: metres, kg, N.m. Same frame as the CAD: Z up, X toward the thrower, table top at z = 0.
Part masses are the ones listed in docs/index.html. Values marked ASSUMED are not from a datasheet.
"""
import base64, json, math, os, struct
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ASSETS = os.path.join(HERE, "assets")
HS, ZE, XW = 0.147, 0.45859, 0.260                 # shoulder height, elbow height, elbow -> wrist
PIV = [(0, 0, 0), (0, 0, HS), (0, 0, ZE), (0, 0, ZE), (XW, 0, ZE), (XW, 0, ZE)]
AXIS = ["0 0 1", "0 1 0", "0 1 0", "1 0 0", "0 1 0", "1 0 0"]
RANGE = [(-170, 170), (-115, 115), (-180, 60), (-180, 180), (-105, 105), (-180, 180)]   # from the CAD sweep
CUP = 0.1204                                       # wrist axis -> cup centre

# motor: peak N.m, rated N.m, no-load rad/s, reflected rotor inertia (ASSUMED), friction N.m (ASSUMED)
MOTORS = [("J1", 60, 20, 20.4, 0.020, 0.4), ("J2", 60, 20, 20.4, 0.020, 0.4),
          ("J3", 17, 6, 42.9, 0.0042, 0.2), ("J4", 7, 3, 21, 0.0018, 0.1),
          ("J5", 7, 3, 21, 0.0018, 0.1), ("J6", 2.9, 1, 4.7, 0.010, 0.1)]
PEAK = np.array([m[1] for m in MOTORS], float)
RATED = np.array([m[2] for m in MOTORS], float)
NOLOAD = np.array([m[3] for m in MOTORS], float)

OR, WH, BK, GR, CF = "1 .42 .1 1", ".95 .95 .93 1", ".11 .12 .14 1", ".6 .63 .66 1", ".17 .18 .21 1"
# mesh, link (0 = fixed), mass kg, colour
PARTS = [
    ("base_housing", 0, .293, OR), ("J1_RS03", 0, .880, BK),
    ("turret", 1, .269, OR), ("cheek_A_J2", 1, .130, WH), ("cheek_B_J3", 1, .161, WH),
    ("J2_RS03", 1, .880, BK), ("J3_RS02", 1, .380, BK), ("drive_shaft_30T", 1, .054, WH),
    ("shoulder_plate_A", 2, .167, OR), ("shoulder_plate_B", 2, .122, OR),
    ("brg_shoulder_A", 2, .026, GR), ("brg_shoulder_B", 2, .026, GR),
    ("tube_upper_A", 2, .037, CF), ("tube_upper_B", 2, .037, CF),
    ("mid_spacer", 2, .039, WH), ("idler_roller", 2, .009, WH),
    ("elbow_plate_A", 2, .093, OR), ("elbow_plate_B", 2, .093, OR),
    ("brg_elbow_A", 2, .026, GR), ("brg_elbow_B", 2, .026, GR),
    ("elbow_hub_60T", 3, .304, WH), ("J4_DM4310", 3, .300, BK),
    ("forearm_flange", 4, .014, OR), ("forearm_socket", 4, .035, OR), ("tube_forearm", 4, .021, CF),
    ("wrist_yoke", 4, .078, WH), ("J5_DM4310", 4, .300, BK),
    ("tool_plate", 5, .046, OR), ("J6_STS3215", 5, .060, BK),
    ("cup", 6, .099, OR), ("lip_ring", 6, .034, ".18 .49 .88 1"),
]
BELT_MASS = 0.10                                   # ASSUMED: belt and bolts, spread along the upper arm
WIRE_MASS = 0.06                                   # ASSUMED: wiring and bolts at the forearm


def export_meshes():
    os.makedirs(ASSETS, exist_ok=True)
    lib = json.load(open(os.path.join(HERE, "..", "..", "docs", "m", "meshes.json")))
    for name, *_ in PARTS:
        out = os.path.join(ASSETS, name + ".stl")
        if os.path.exists(out):
            continue
        m = lib[name]
        v = np.frombuffer(base64.b64decode(m["p"]), "<u2").reshape(-1, 3) * np.array(m["sc"]) + np.array(m["lo"])
        f = np.frombuffer(base64.b64decode(m["i"]), "<u2" if m["w"] == 2 else "<u4").reshape(-1, 3)
        t = v[f].astype("<f4")
        rec = np.zeros(len(t), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
        rec["v"] = t
        with open(out, "wb") as fh:
            fh.write(b"\0" * 80 + struct.pack("<I", len(t)) + rec.tobytes())


def cup_geoms(foam):
    """Collision shape of the foam-lined cone: 16 wall panels and a base, in wrist-body coordinates."""
    x0, x1, r0, r1, n, th = 0.0785, 0.154, 0.027, 0.063, 16, 0.006
    sl, L = math.atan2(r1 - r0, x1 - x0), math.hypot(x1 - x0, r1 - r0)
    att = f'class="foam" solref="{foam[0]} {foam[1]}"'
    g = [f'<geom {att} type="cylinder" size="0.034 0.008" pos="{x0-.008} 0 0" zaxis="1 0 0"/>']
    for k in range(n):
        a = 2 * math.pi * k / n
        rad, tan = np.array([0, math.cos(a), math.sin(a)]), np.array([0, -math.sin(a), math.cos(a)])
        along = math.cos(sl) * np.array([1., 0, 0]) + math.sin(sl) * rad
        nrm = np.cross(along, tan); nrm *= np.sign(nrm @ rad)
        c = np.array([(x0 + x1) / 2, 0, 0]) + (r0 + r1) / 2 * rad + th * nrm
        fmt = lambda v: " ".join(f"{q:.6f}" for q in v)
        g.append(f'<geom {att} type="box" size="{L/2:.5f} {r1*math.tan(math.pi/n)+.001:.5f} {th}" '
                 f'pos="{fmt(c)}" xyaxes="{fmt(along)} {fmt(tan)}"/>')
    return "\n".join(g)


def build_xml(ball=True, mass_scale=1.0, foam=(0.006, 1.0), friction_scale=1.0):
    export_meshes()
    links = {k: [] for k in range(7)}
    for name, l, m, c in PARTS:
        o = PIV[l - 1] if l else (0, 0, 0)
        links[l].append(f'<geom class="vis" mesh="{name}" mass="{m*(mass_scale if l else 1):.5f}" rgba="{c}" '
                        f'pos="{-o[0]} {-o[1]} {-o[2]}"/>')
    links[2].append(f'<geom type="box" size=".03 .013 .19" pos="0 0 .156" mass="{BELT_MASS*mass_scale}" '
                    'contype="0" conaffinity="0" rgba=".07 .07 .08 1"/>')
    links[4].append(f'<geom type="box" size=".07 .01 .01" pos=".17 0 0" mass="{WIRE_MASS*mass_scale}" '
                    'contype="0" conaffinity="0" rgba="0 0 0 0"/>')
    if ball:
        links[6].append(cup_geoms(foam))
    links[6].append(f'<site name="cup" pos="{CUP} 0 0" size=".004" rgba="0 0 0 0"/>')
    body, tail, prev = "", "", (0, 0, 0)
    for k in range(6):
        p = PIV[k]; m = MOTORS[k]
        arm = 0 if k == 2 else m[4]                # J3's rotor turns with the belt, so it sits on the tendon
        fr = m[5] * (2 if k == 2 else 1) * friction_scale
        body += (f'<body name="L{k+1}" pos="{p[0]-prev[0]} {p[1]-prev[1]} {p[2]-prev[2]}">'
                 f'<joint name="J{k+1}" axis="{AXIS[k]}" range="{RANGE[k][0]} {RANGE[k][1]}" armature="{arm}" '
                 f'frictionloss="{fr}" damping="0.02"/>' + "\n".join(links[k + 1]))
        tail += "</body>"; prev = p
    ballx = ('<body name="ball" pos="3 0 .4"><freejoint name="ball"/><geom name="ball" type="sphere" size=".033" '
             'mass=".058" rgba=".8 .95 .15 1" friction=".6 .005 .0001" solref=".004 .35" condim="4"/></body>') if ball else ""
    act = "".join(f'<motor name="{m[0]}" {"tendon=" if k==2 else "joint="}"{"j3belt" if k==2 else m[0]}" '
                  f'ctrlrange="{-m[1]} {m[1]}" ctrllimited="true"/>' for k, m in enumerate(MOTORS))
    return f"""<mujoco model="catcher">
<compiler angle="degree" meshdir="{ASSETS.replace(os.sep, '/')}" autolimits="true"/>
<option timestep="0.0005" integrator="implicitfast" cone="elliptic"/>
<visual><global offwidth="1280" offheight="720" azimuth="140" elevation="-15"/><headlight ambient=".45 .45 .45"/>
<map znear=".01"/></visual>
<statistic center=".7 0 .3" extent="1.8"/>
<default><default class="vis"><geom type="mesh" contype="0" conaffinity="0" group="2"/></default>
<default class="foam"><geom contype="1" conaffinity="1" mass="0" group="3" priority="2" friction=".9 .01 .001" condim="4"/></default></default>
<asset>{''.join(f'<mesh name="{p[0]}" file="{p[0]}.stl" scale=".001 .001 .001"/>' for p in PARTS)}
<texture name="g" type="2d" builtin="checker" rgb1=".23 .26 .3" rgb2=".28 .31 .36" width="256" height="256"/>
<material name="g" texture="g" texrepeat="8 8"/>
<texture type="skybox" builtin="gradient" rgb1=".55 .65 .8" rgb2=".1 .12 .2" width="64" height="64"/></asset>
<worldbody><light pos="1 -1.5 3" dir="-.2 .4 -1" directional="true"/>
<geom name="floor" type="plane" size="5 5 .1" pos="0 0 -.75" material="g"/>
<geom name="table" type="box" size=".45 .45 .02" pos="0 0 -.038" rgba=".55 .42 .28 1"/>
<geom name="plywood" type="box" size=".225 .225 .009" pos="0 0 -.009" rgba=".85 .7 .47 1"/>
{''.join(links[0])}
{body}{tail}{ballx}</worldbody>
<tendon><fixed name="j3belt" armature="{MOTORS[2][4]}"><joint joint="J2" coef="1"/><joint joint="J3" coef="2"/></fixed></tendon>
<actuator>{act}</actuator>
</mujoco>"""
