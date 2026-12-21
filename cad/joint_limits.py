"""Sweep J2 (shoulder), J3 (elbow), J4/J5/J6 (wrist) and report where parts first collide.
    python joint_limits.py OUT_DIR"""
import sys, json, importlib.util, os
import cadquery as cq
here = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('c', os.path.join(here, 'catcher.py')); c = importlib.util.module_from_spec(spec); spec.loader.exec_module(c)
b = c.bought(None)
S = {n: fn().val() for n, fn, *_ in c.PRINTED if n != 'camera_clamp'}
comp = lambda names, extra=(): cq.Compound.makeCompound([S[n] for n in names] + [b[e] for e in extra])
base = comp(['base_housing', 'turret', 'cheek_A_J2', 'cheek_B_J3'], ['plywood', 'J1_RS03', 'J2_RS03', 'J3_RS02'])
upper = ['shoulder_plate_A', 'shoulder_plate_B', 'mid_spacer', 'idler_roller', 'elbow_plate_A', 'elbow_plate_B']
fore = ['elbow_hub_60T', 'forearm_flange', 'forearm_socket', 'wrist_yoke', 'tool_plate', 'cup', 'lip_ring']
upper_c = comp(upper, ['tube_upper_A', 'tube_upper_B'])
fore_c = comp(fore, ['J4_DM4310', 'J5_DM4310', 'J6_STS3215', 'tube_forearm'])
def hit(a, bb):
    try: return a.intersect(bb).Volume() > 5.0
    except Exception: return True
def sweep(moving, fixed, centre, step=5, lim=180):
    res = {}
    for sgn, key in ((1, 'pos'), (-1, 'neg')):
        last = 0
        for d in range(step, lim + 1, step):
            m = moving.rotate(cq.Vector(*centre), cq.Vector(centre[0], centre[1] + 1, centre[2]), sgn * d)
            if hit(m, fixed): break
            last = d
        res[key] = last
    return res
# J2: whole arm (forearm straight out) rotating about the shoulder axis
arm = cq.Compound.makeCompound([upper_c, fore_c])
j2 = sweep(arm, base, (0, 0, c.H_S))
# J3: forearm about the elbow axis against the upper arm and the shoulder
j3 = sweep(fore_c, cq.Compound.makeCompound([upper_c, base]), (0, 0, c.Z_EL))
out = dict(J2_deg_from_vertical=j2, J3_deg_from_ready=j3,
           note='Rotation about +Y (right-hand rule): positive J2 leans the arm toward +X (the cup side); positive J3 folds the forearm down toward the upper arm. Ready pose = upper arm vertical, forearm horizontal. 5 degree steps; collision = over 5 mm3 overlap.')
# ---------------------------------------------------------------- J4 / J5 / J6 (wrist) sweeps
import time
t0 = time.time()
P_ = {**S, **b}                                    # every part by name, ready pose
def cmp(names): return cq.Compound.makeCompound([P_[n] for n in names])
def rot(shape, centre, axis, deg):
    return shape.rotate(cq.Vector(*centre), cq.Vector(*[p + a for p, a in zip(centre, axis)]), deg)
def who(moving, fixed, xform):
    """Name the colliding pairs (moving part x fixed part: overlap mm3) for one pose.
    xform(name) returns that moving part in the pose."""
    out = []
    for nm in moving:
        m = xform(nm); bm = m.BoundingBox()
        for nf in fixed:
            f = P_[nf]; bf = f.BoundingBox()
            if (bm.xmax < bf.xmin or bf.xmax < bm.xmin or bm.ymax < bf.ymin or bf.ymax < bm.ymin
                    or bm.zmax < bf.zmin or bf.zmax < bm.zmin):
                continue
            try: v = m.intersect(f).Volume()
            except Exception: v = None
            if v is None or v > 5.0:
                out.append(f'{nm} x {nf}: ' + ('boolean error' if v is None else f'{v:.0f} mm3'))
    return out
def sweep_ax(moving, fixed, centre, axis, step=5, lim=180, pre=lambda s: s):
    """Like sweep(), about any axis, on named part lists. Also names the parts that hit
    at the first colliding step. pre = transform applied before the joint rotation."""
    mc, fc = pre(cmp(moving)), cmp(fixed)
    res = dict(at_0=who(moving, fixed, lambda nm: pre(P_[nm])))
    for sgn, key in ((1, 'pos'), (-1, 'neg')):
        last, hits = 0, []
        for d in range(step, lim + 1, step):
            if hit(rot(mc, centre, axis, sgn * d), fc):
                hits = who(moving, fixed, lambda nm: rot(pre(P_[nm]), centre, axis, sgn * d))
                break
            last = d
        res[key] = last
        res[key + '_hit'] = hits
    return res
def spin(moving, fixed, centre, axis, step=5):
    """Full-turn check: 'unlimited' if nothing hits from step to 360 deg (360 = the start pose)."""
    r = sweep_ax(moving, fixed, centre, axis, step, 360)
    if r['pos'] >= 360 - step and not r['pos_hit']:
        return dict(unlimited=True, at_0=r['at_0'])
    return dict(unlimited=False, **r)
J4_GRP = ['forearm_flange', 'forearm_socket', 'tube_forearm', 'wrist_yoke', 'J5_DM4310']
J5_GRP = ['tool_plate', 'J6_STS3215', 'cup', 'lip_ring']
J6_GRP = ['cup', 'lip_ring']
UPPER = upper + ['tube_upper_A', 'tube_upper_B']
J4_AX, J5_C, J6_AX = ((0, 0, c.Z_EL), (1, 0, 0)), (c.X_WR, 0, c.Z_EL), ((0, 0, c.Z_EL), (1, 0, 0))
# J5: tool plate + servo + cup about the wrist axis, against the forearm, J4 motor and elbow hub
j5 = sweep_ax(J5_GRP, J4_GRP + ['elbow_hub_60T', 'J4_DM4310'], J5_C, (0, 1, 0))
# J6: cup about its own axis against the tool plate, both wrist motors' bodies and the yoke
j6 = spin(J6_GRP, ['tool_plate', 'J6_STS3215', 'J5_DM4310', 'wrist_yoke'], *J6_AX)
# J4: everything distal of the J4 output about the forearm axis, against the elbow and upper arm
j4 = spin(J4_GRP + J5_GRP, ['elbow_hub_60T', 'J4_DM4310'] + UPPER, *J4_AX)
# J5 at each limit with the elbow folded to J3 = +60 (the J3 limit with the wrist straight)
BASE = ['base_housing', 'turret', 'cheek_A_J2', 'cheek_B_J3', 'plywood', 'J1_RS03', 'J2_RS03', 'J3_RS02']
FORE = ['elbow_hub_60T', 'J4_DM4310'] + J4_GRP + J5_GRP
combo = {}
for key, j5d in (('J5_pos', j5['pos']), ('J5_neg', -j5['neg'])):
    # rotate only the J5 group by j5d first, then the whole forearm by J3
    def xf(j3, j5d=j5d):
        return lambda nm: rot(rot(P_[nm], J5_C, (0, 1, 0), j5d) if nm in J5_GRP else P_[nm], (0, 0, c.Z_EL), (0, 1, 0), j3)
    hits = who(FORE, UPPER + BASE, xf(60))
    # how far J3 can fold with the wrist held at this J5 limit
    j3max = 0
    fixed_c = cmp(UPPER + BASE)
    for d in range(5, 181, 5):
        if hit(cq.Compound.makeCompound([xf(d)(nm) for nm in FORE]), fixed_c): break
        j3max = d
    combo[key] = dict(J5_deg=j5d, hits_at_J3_plus60=hits, J3_pos_limit_with_this_J5=j3max)
print(f'wrist sweeps: {time.time() - t0:.0f} s')
out.update(
    J5_deg_from_straight=j5, J6_deg=j6, J4_deg=j4, J5_limits_with_J3_plus60=combo,
    note_wrist='J4 and J6 rotate about +X through (y=0, z=Z_EL); J5 about +Y through (X_WR, 0, Z_EL). '
               'Right-hand rule: positive J5 maps +X toward -Z (cup mouth tilts DOWN); positive J4/J6 map +Y toward +Z. '
               'Straight = cup axis along +X. pos/neg = last clear angle in 5 degree steps (180 = no hit up to 180); '
               '*_hit names the parts overlapping at the first colliding step; at_0 = overlaps in the start pose. '
               'unlimited = no overlap at any 5 degree step over 360 (mechanical only; cables not modelled). '
               'Stand-in actuator bodies (cylinders; the J5/J6 rotors are part of the motor solid). '
               'J5 fixed set includes the J4 motor and elbow hub; J4 moving set carries the whole wrist and cup at J5 = J6 = 0.')
print(json.dumps(out, indent=1))
json.dump(out, open(os.path.join(sys.argv[1], 'joint_limits.json'), 'w'), indent=1)
