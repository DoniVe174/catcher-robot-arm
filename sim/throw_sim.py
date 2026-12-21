"""Throw simulation for the Catcher arm: ball in the cup at the "wind" pose, swing to "release".

First we check the design page's wind/release poses (arm3d.js): at that release pose every forward swing
moves the cup forward and DOWN, so it cannot launch a lob. We therefore search planar release poses
(J2, J3, with J5 turning the cup mouth along the launch line) for the one with the most joint-speed headroom,
back off along the release joint rates to get a wind-up pose, and swing with a quintic from rest that
arrives at the release pose with the commanded joint rates, then a follow-through that brakes to rest. The ball is not attached: it sits in the cup and leaves on its own
when the cup decelerates. Control is the same as catch_sim.py (driver PD at 2 kHz + inverse-dynamics
feed-forward refreshed at 500 Hz, joint torques mapped to motor torques through the J3 belt and clipped to each
actuator's torque-speed envelope at its own motor speed).

We sweep swing time T and commanded release speed V, keep the runs that stay inside the actuator limits,
and report the fastest achievable release, the throw distance, and the 3 m return to a person.

Usage: python throw_sim.py            (~1 min)
"""
import json, math, os, sys, time
if sys.platform.startswith('linux'):
    os.environ.setdefault('MUJOCO_GL', 'egl')
from multiprocessing import Pool
import numpy as np
import mujoco

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm
import gen_model as GM

HERE = os.path.dirname(os.path.abspath(__file__))
Q_WIND_PAGE = np.array(arm.POSES['wind']) * arm.D2R
Q_REL_PAGE = np.array(arm.POSES['release']) * arm.D2R
RECEIVER = np.array([3.0, 0.0, 0.45])     # person 3 m from the J1 axis, hands ~1.2 m above the floor (bench 0.75 m)
TARGET_DIST = 3.0
PLANAR = [1, 2, 4]                          # J2, J3, J5 do the throwing; J1, J4, J6 stay at 0


class Thrower:
    def __init__(self, model_err=0.9):
        self.m = arm.load()
        self.d = mujoco.MjData(self.m)
        self.mc = arm.load()
        for b in range(1, self.mc.nbody):
            if self.mc.body(b).name != 'ball':
                self.mc.body_mass[b] *= model_err
                self.mc.body_inertia[b] *= model_err
        self.kin = arm.Kin(self.mc)
        Md, _ = self.kin.mass_diag(np.array(arm.POSES['catch']) * arm.D2R)
        Md = Md / model_err
        w = 2 * np.pi * np.array([10, 10, 12, 15, 15, 8.0])
        self.Kp, self.Kd = Md * w ** 2, 2 * 0.8 * Md * w
        self.bq = self.m.jnt_qposadr[self.m.joint('ball').id]
        self.bv = self.m.jnt_dofadr[self.m.joint('ball').id]
        self.ball_gid = self.m.geom('ball').id
        self.ball_bid = self.m.body('ball').id
        names = [self.m.geom(i).name for i in range(self.m.ngeom)]
        self.cup_g = {i for i, n in enumerate(names) if n.startswith('cup_') or n.startswith('lip')}
        self.env_g = {self.m.geom('bench').id, self.m.geom('plywood').id}

    def plan(self, spec, V, T=None, Tf=0.15):
        """spec: release pose q_r, unit-speed joint rates u (catch point moves at 1 m/s along the launch line) and wind-up
        budget k. Wind pose = q_r - u*k; swing time T = 2k/V (quintic from rest arriving with rates u*V); follow-through to rest."""
        q_r, u = spec['q_r'], spec['u']
        qd = u * V
        q_w = q_r - u * spec['k']
        C1 = arm.quintic(q_w, np.zeros(6), np.zeros(6), q_r, qd, np.zeros(6), T)
        q_end = np.clip(q_r + qd * Tf / 2, arm.LO + 0.02, arm.HI - 0.02)
        C2 = arm.quintic(q_r, qd, np.zeros(6), q_end, np.zeros(6), np.zeros(6), Tf)
        return C1, C2, qd, q_w

    def setpoint(self, plan, t, T, Tf):
        C1, C2, _, q_w = plan
        if t < 0:
            return q_w, np.zeros(6), np.zeros(6)
        if t <= T:
            return arm.quintic_eval(C1, t)
        if t <= T + Tf:
            return arm.quintic_eval(C2, t - T)
        q, _, _ = arm.quintic_eval(C2, Tf)
        return q, np.zeros(6), np.zeros(6)

    def run(self, spec, V, T=None, Tf=0.15, record=False):
        m, d = self.m, self.d
        T = 2 * spec['k'] / V
        plan = self.plan(spec, V, T, Tf)
        C1, C2, qd_rel, q_w = plan
        # commanded-trajectory check against the speed envelope
        ts = np.linspace(0, T, 60)[:, None]
        _, vv, aa = arm.quintic_eval(C1, ts)
        ts2 = np.linspace(0, Tf, 30)[:, None]
        p2, vv2, _ = arm.quintic_eval(C2, ts2)
        cmd_w = np.maximum(np.abs(vv @ arm.B_ACT).max(0), np.abs(vv2 @ arm.B_ACT).max(0)) / arm.WNL_M   # motor speeds
        p1, _, _ = arm.quintic_eval(C1, ts)
        allq = np.vstack([p1, p2])
        in_limits = bool(np.all(allq[:, :5] >= arm.LO[:5]) and np.all(allq[:, :5] <= arm.HI[:5]))
        cp, ca = arm.fk_np(q_w)
        in_limits &= bool(ca[2] > 0.3 and cp[2] > 0.12)          # ball must sit in the cup at the wind pose, cup clear of the bench
        mujoco.mj_resetData(m, d)
        d.qpos[:6] = q_w
        d.qpos[self.bq:self.bq + 3] = cp + ca * 0.001
        d.qpos[self.bq + 3:self.bq + 7] = [1, 0, 0, 0]
        mujoco.mj_forward(m, d)
        dt = m.opt.timestep
        t0 = 0.5                      # settle the ball in the cup first
        sp = None
        peak_tau = np.zeros(6)
        peak_w = np.zeros(6)
        sat = np.zeros(6)
        nsteps = 0
        last_contact, rel_state = None, None
        hit_after = False
        rec = [] if record else None
        step = 0
        while d.time < t0 + T + Tf + 0.25:
            t = d.time - t0
            if step % 4 == 0:
                q_d, v_d, a_d = self.setpoint(plan, t, T, Tf)
                p_lead, _, _ = self.setpoint(plan, t + 0.001, T, Tf)       # mid-period p_des (see catch_sim.py)
                sp = (p_lead, v_d, self.kin.inverse(q_d, v_d, a_d))
            q, w = d.qpos[:6], d.qvel[:6]
            tau = self.Kp * (sp[0] - q) + self.Kd * (sp[1] - w) + sp[2]
            tau_c, s, w_m = arm.actuate(tau, w)          # motor torques; J3 = RS02 behind the 2:1 belt
            d.ctrl[:6] = tau_c
            bvel = d.qvel[self.bv:self.bv + 3]
            d.xfrc_applied[self.ball_bid, :3] = -arm.K_DRAG * GM.M_BALL * np.linalg.norm(bvel) * bvel
            mujoco.mj_step(m, d)
            step += 1
            if t > 0:
                peak_tau = np.maximum(peak_tau, np.abs(tau_c))
                peak_w = np.maximum(peak_w, np.abs(w_m))
                sat += s
                nsteps += 1
            touching = False
            for c in d.contact[:d.ncon]:
                if self.ball_gid in (c.geom1, c.geom2):
                    o = c.geom2 if c.geom1 == self.ball_gid else c.geom1
                    if o in self.cup_g:
                        touching = True
                    elif rel_state is not None and o not in self.env_g:
                        hit_after = True
            if touching:
                last_contact = d.time
                rel_state = None
            elif last_contact is not None and rel_state is None and t > 0.05:
                rel_state = (d.time - t0, d.qpos[self.bq:self.bq + 3].copy(), d.qvel[self.bv:self.bv + 3].copy())
            if record:     # every physics step, so short contact transients show up in the figure
                rec.append(dict(t=t, q=d.qpos[:6].copy(), qd=d.qvel[:6].copy(), tau=tau_c.copy(), qpos=d.qpos.copy()))
        res = dict(spec=spec['name'], V_cmd=V, T=T, Tf=Tf, q_wind_deg=(q_w / arm.D2R).tolist(), cmd_w=cmd_w.tolist(), in_limits=in_limits,
                   peak_tau=(peak_tau / arm.PEAK_M).tolist(), peak_w=(peak_w / arm.WNL_M).tolist(),
                   sat_frac=(sat / max(nsteps, 1)).tolist(), hit_arm_after_release=hit_after)
        if rel_state is not None and rel_state[0] > 0.05:
            tr, p, v = rel_state
            res.update(released=True, t_release=tr, p_release=p.tolist(), v_release=v.tolist(), speed=float(np.linalg.norm(v)),
                       elev_deg=float(math.degrees(math.atan2(v[2], math.hypot(v[0], v[1])))),
                       azim_deg=float(math.degrees(math.atan2(v[1], v[0]))))
            res.update(flight(p, v))
        else:
            res.update(released=False)
        if record:
            res['rec'] = rec
        return res


def flight(p, v):
    """Drag flight from the release state: horizontal distance from the J1 axis when the ball comes down
    through the receiver's hand height and through the bench level."""
    _, P, V = arm.ballistic(p, v, 2.5, dt=0.002)
    out = {}
    for name, zc in (('dist_at_hands', RECEIVER[2]), ('dist_at_bench', 0.0)):
        idx = np.where((P[1:, 2] < zc) & (V[1:, 2] < 0))[0]
        if len(idx):
            i = idx[0] + 1
            f = (P[i - 1, 2] - zc) / (P[i - 1, 2] - P[i, 2])
            x = P[i - 1] + f * (P[i] - P[i - 1])
            out[name] = float(math.hypot(x[0], x[1]))
            out[name + '_y'] = float(x[1])
        else:
            out[name] = None
    out['apex_z'] = float(P[:, 2].max())
    return out


def required_speed(p0, elev_deg, target=RECEIVER):
    """Release speed (m/s) needed at a given elevation to reach `target` horizontal range at hand height (with drag)."""
    lo, hi = 1.0, 15.0
    e = math.radians(elev_deg)
    dx = np.array([target[0] - p0[0], target[1] - p0[1]])
    dirh = dx / np.linalg.norm(dx)
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        v = mid * np.array([math.cos(e) * dirh[0], math.cos(e) * dirh[1], math.sin(e)])
        r = flight(np.array(p0, float), v).get('dist_at_hands')
        if r is None or r < math.hypot(*target[:2]):
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def wind_budget(q_r, u, margin=4 * arm.D2R):
    """Largest back-off k (rad per unit rate) so that the wind pose q_r - u*k stays inside the joint limits, keeps the
    cup above the bench and keeps the mouth pointing up enough to hold the ball (axis elevation >= 25 deg)."""
    best = 0.0
    for k in np.linspace(0.02, 1.2, 60):
        q = q_r - u * k
        if np.any(q[:5] < arm.LO[:5] + margin) or np.any(q[:5] > arm.HI[:5] - margin) or (q[4] > 90 * arm.D2R and q[2] > 40 * arm.D2R):
            break
        cp, ca = arm.fk_np(q)
        if cp[2] < 0.15 or ca[2] < math.sin(25 * arm.D2R):
            break
        best = k
    return best


def orient(q1, q2, q3, a, q4_ref=0.0):
    """J4, J5 that point the cup axis along a (same maths as arm.ik)."""
    phi = q2 + q3
    Rz = np.array([[math.cos(q1), -math.sin(q1), 0], [math.sin(q1), math.cos(q1), 0], [0, 0, 1]])
    Ry = np.array([[math.cos(phi), 0, math.sin(phi)], [0, 1, 0], [-math.sin(phi), 0, math.cos(phi)]])
    al = (Rz @ Ry).T @ a
    sols = []
    for s5 in (1, -1):
        q5 = s5 * math.acos(max(-1.0, min(1.0, al[0])))
        sn = math.sin(q5)
        q4 = q4_ref if abs(sn) < 0.05 else math.atan2(al[1] / sn, -al[2] / sn)
        sols.append((q4, q5))
    return sols


def make_spec(kin, q123, elev_cmd, azim_cmd=0.0, name=''):
    """Build a throw spec at arm pose (J1, J2, J3) for a commanded launch direction: J4/J5 point the cup along it,
    J1/J2/J3/J5 rates give the catch point 1 m/s along it (min worst-joint speed ratio), wind-up from the limits."""
    vlim = 0.9 * arm.W_KNEE_M          # motor-side speed limits (J3: RS02 speed = q2' + 2 q3')
    cols = [0, 1, 2, 4]
    e, az = math.radians(elev_cmd), math.radians(azim_cmd)
    dvec = np.array([math.cos(e) * math.cos(az), math.cos(e) * math.sin(az), math.sin(e)])
    q1, q2, q3 = q123
    best = None
    for q4, q5 in orient(q1, q2, q3, dvec):
        q = np.array([q1, q2, q3, q4, q5, 0])
        if np.any(q[:5] < arm.LO[:5]) or np.any(q[:5] > arm.HI[:5]) or (q5 > 90 * arm.D2R and q3 > 40 * arm.D2R):
            continue
        cp, _ = arm.fk_np(q)
        if cp[2] < 0.2:
            continue
        J, _ = kin.jac(q)
        A = J[:, cols]
        if np.linalg.matrix_rank(A) < 3:
            continue
        Md, _ = kin.mass_diag(q)
        g = np.abs(kin.inverse(q, np.zeros(6), np.zeros(6)))
        amax = np.maximum(0.6 * arm.PEAK - g, 0.1) / Md
        up = np.linalg.lstsq(A, dvec, rcond=None)[0]
        n = np.linalg.svd(A)[2][-1]
        for lam in np.linspace(-2.0, 2.0, 21):
            u = np.zeros(6)
            u[cols] = up + lam * n
            au = np.abs(u[cols]) + 1e-9
            vw = float(np.min(vlim[cols] / (np.abs(arm.B_ACT.T @ u)[cols] + 1e-9)))
            if best is not None and vw < best['v_est']:
                continue
            k = wind_budget(q, u)
            if k <= 0:
                continue
            vt = float(np.min(np.sqrt(2 * k * amax[cols] / 1.5) / au))
            v = min(vw, vt)
            if best is None or v > best['v_est']:
                best = dict(name=name, q_r=q, u=u, k=k, elev=elev_cmd, azim=azim_cmd, v_est=v, v_speed_limit=vw,
                            v_torque_limit=vt, release_point=cp)
    return best


def calibrate(th, spec, V=6.0, iters=3):
    """Closed-loop aim correction (as the real arm would do with its cameras): the ball leaves the cup a few ms into
    the follow-through while the cup is still rotating, so its direction lags the command. Re-aim by the error."""
    q123 = spec['q_r'][:3]
    e_cmd, a_cmd = spec['elev'], 0.0
    target_e = spec['elev']
    for _ in range(iters):
        r = th.run(spec, V)
        if not r['released']:
            return None
        e_cmd += target_e - r['elev_deg']
        a_cmd += -r['azim_deg']
        new = make_spec(th.kin, q123, e_cmd, a_cmd, spec['name'].replace('_cal', '') + '_cal')
        if new is None:
            return None
        spec = new
    spec['elev_target'] = target_e
    return spec


def release_specs(kin, top=4):
    """Search release poses over J1 (yaw: sidearm), J2, J3, with J4/J5 turning the cup mouth onto the launch line
    (toward the receiver at +x, elevation e), and the J1/J2/J3/J5 rate mix. For each candidate:
    speed-limited release V_w = min_j vlim_j/|u_j|; wind-up budget k from the joint limits; torque-limited
    V_t = min_j sqrt(2 k a_j / 1.5)/|u_j| (quintic swing, a_j = joint acceleration capability)."""
    found = []
    vlim = 0.9 * arm.W_KNEE_M          # motor-side speed limits
    cols = [0, 1, 2, 4]
    for elev in (35, 45, 55):
        e = math.radians(elev)
        dvec = np.array([math.cos(e), 0, math.sin(e)])
        for q1 in np.array([0, 45, 90, 135, 170]) * arm.D2R:
            for q2 in np.arange(-110, 111, 10) * arm.D2R:
                for q3 in np.arange(-170, 56, 10) * arm.D2R:
                    for q4, q5 in orient(q1, q2, q3, dvec):
                        q = np.array([q1, q2, q3, q4, q5, 0])
                        if np.any(q[:5] < arm.LO[:5]) or np.any(q[:5] > arm.HI[:5]) or (q5 > 90 * arm.D2R and q3 > 40 * arm.D2R):
                            continue
                        cp, _ = arm.fk_np(q)
                        if cp[2] < 0.2:
                            continue
                        J, _ = kin.jac(q)
                        A = J[:, cols]
                        if np.linalg.matrix_rank(A) < 3:
                            continue
                        Md, _ = kin.mass_diag(q)
                        g = np.abs(kin.inverse(q, np.zeros(6), np.zeros(6)))
                        amax = np.maximum(0.6 * arm.PEAK - g, 0.1) / Md
                        up = np.linalg.lstsq(A, dvec, rcond=None)[0]
                        n = np.linalg.svd(A)[2][-1]
                        best = None
                        for lam in np.linspace(-2.0, 2.0, 21):
                            u = np.zeros(6)
                            u[cols] = up + lam * n
                            au = np.abs(u[cols]) + 1e-9
                            vw = float(np.min(vlim[cols] / (np.abs(arm.B_ACT.T @ u)[cols] + 1e-9)))
                            if best is not None and vw < best[0]:
                                continue
                            k = wind_budget(q, u)
                            if k <= 0:
                                continue
                            vt = float(np.min(np.sqrt(2 * k * amax[cols] / 1.5) / au))
                            v = min(vw, vt)
                            if best is None or v > best[0]:
                                best = (v, u, k, vw, vt)
                        if best is None:
                            continue
                        v, u, k, vw, vt = best
                        found.append(dict(name=f'e{elev}_J1{q1 / arm.D2R:+.0f}_J2{q2 / arm.D2R:+.0f}_J3{q3 / arm.D2R:+.0f}', q_r=q, u=u, k=k,
                                          elev=elev, v_est=v, v_speed_limit=vw, v_torque_limit=vt, release_point=cp))
    found.sort(key=lambda f: -f['v_est'])
    out = []
    for f in found:
        if all(np.max(np.abs(f['q_r'][:3] - g['q_r'][:3])) > 20 * arm.D2R or f['elev'] != g['elev'] for g in out):
            out.append(f)
        if len(out) >= top:
            break
    return out


def page_pose_check(kin):
    """Can the design page's wind -> release swing launch the ball upward at all?"""
    J, _ = kin.jac(Q_REL_PAGE)
    out = {}
    for name, qd in [('path direction (release - wind)', Q_REL_PAGE - Q_WIND_PAGE), ('J2 +', np.eye(6)[1]), ('J3 -', -np.eye(6)[2]), ('J5 +', np.eye(6)[4])]:
        v = J @ qd
        out[name] = float(math.degrees(math.atan2(v[2], math.hypot(v[0], v[1]) * np.sign(v[0] or 1))))
    return out


def _cal(spec):
    return calibrate(Thrower(), spec)


def _job(args):
    th = Thrower()
    return [th.run(spec, V, T) for spec, V, T in args]


def main():
    t_start = time.time()
    th = Thrower()
    chk = page_pose_check(th.kin)
    print('design-page release pose: launch elevation of the catch point for each swing direction (deg, + = up & forward):',
          {k: round(v) for k, v in chk.items()})
    specs = release_specs(th.kin, top=6)
    for s_ in specs:
        print(f"candidate {s_['name']}: release point {np.round(s_['release_point'], 3)}, estimated max release "
              f"{s_['v_est']:.1f} m/s (speed limit {s_['v_speed_limit']:.1f}, torque limit {s_['v_torque_limit']:.1f}), "
              f"rates per m/s {np.round(s_['u'][[0, 1, 2, 4]], 2)} rad/s (J1, J2, J3, J5), wind-up {np.round(s_['u'][[0, 1, 2, 4]] * s_['k'] / arm.D2R)} deg")
    with Pool(os.cpu_count() or 1) as p:
        cal = p.map(_cal, specs)
    specs = [c for c in cal if c is not None]
    for s_ in specs:
        print(f"calibrated {s_['name']}: command elev {s_['elev']:.0f} deg, azim {s_['azim']:.0f} deg for a {s_['elev_target']} deg throw "
              f"at +x; est. max release {s_['v_est']:.1f} m/s (speed limit {s_['v_speed_limit']:.1f}, torque limit {s_['v_torque_limit']:.1f})")
    p_rel = np.array([0.0, 0.0, 0.5])
    v_need = {e: required_speed(p_rel, e) for e in (30, 35, 40, 45, 50)}
    print('speed needed from a release point 0.5 m above the J1 axis to land at the receiver (3 m, hand height):', {k: round(v, 2) for k, v in v_need.items()})
    Vs = np.arange(3.0, 12.01, 0.25)
    jobs = [(sp, float(V), None) for sp in specs for V in Vs if V <= max(sp['v_est'] * 1.8, 8.0)]
    nw = os.cpu_count() or 1
    with Pool(nw) as p:
        parts = p.map(_job, [jobs[k::nw] for k in range(nw)])
    runs = [r for part in parts for r in part]

    def good(r):
        return (r['released'] and r['in_limits'] and max(r['cmd_w'][:5]) <= 1.0 and max(r['sat_frac'][:5]) < 0.05
                and abs(r['azim_deg']) < 6 and 20 < r['elev_deg'] < 60 and r.get('dist_at_hands') and not r['hit_arm_after_release'])
    ok = [r for r in runs if good(r)]
    print(f'{len(runs)} runs, {len(ok)} inside limits with a clean release')
    for r in sorted(ok, key=lambda r: -r['dist_at_hands'])[:12]:
        print(f"  {r['spec']:24s} T={r['T']:.2f} V_cmd={r['V_cmd']:.1f} -> release {r['speed']:.2f} m/s @ {r['elev_deg']:.0f} deg, "
              f"{r['dist_at_hands']:.2f} m at hand height; torque/peak {np.round(r['peak_tau'][:5], 2)}, sat {max(r['sat_frac'][:5]):.3f}")
    best = max(ok, key=lambda r: r['dist_at_hands']) if ok else None
    reach = [r for r in ok if (r.get('dist_at_hands') or 0) >= TARGET_DIST]
    easy = min(reach, key=lambda r: max(r['peak_tau'][:5])) if reach else None
    # which joint limits the fastest throw: re-run the best spec just past its limit
    limiter = None
    if best:
        over = [r for r in runs if r['spec'] == best['spec'] and r['V_cmd'] > best['V_cmd']]
        if over:
            r = min(over, key=lambda r: r['V_cmd'])
            why = []
            if max(r['cmd_w'][:5]) > 1.0:
                why.append(f"speed: {arm.JN[int(np.argmax(r['cmd_w'][:5]))]} commanded at {max(r['cmd_w'][:5]):.2f} x no-load")
            if max(r['sat_frac'][:5]) >= 0.05:
                why.append(f"torque: {arm.JN[int(np.argmax(r['sat_frac'][:5]))]} saturated {100 * max(r['sat_frac'][:5]):.0f}% of the swing")
            if not r['released']:
                why.append('ball did not leave the cup cleanly')
            elif not (abs(r['azim_deg']) < 6 and 20 < r['elev_deg'] < 60):
                why.append(f"ball left at {r['elev_deg']:.0f} deg elevation, {r['azim_deg']:.0f} deg azimuth")
            if not r['in_limits']:
                why.append('wind-up or follow-through outside the joint limits')
            limiter = dict(V_cmd=r['V_cmd'], reasons=why)
    out = dict(page_pose_check=chk, specs=[{k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in s_.items()} for s_ in specs],
               v_needed_by_elev=v_need, runs=runs, best=best, easiest_3m=easy, limiter=limiter)
    if best:
        print(f"\nLongest clean throw inside limits: {best['speed']:.2f} m/s at {best['elev_deg']:.0f} deg ({best['spec']}, "
              f"T={best['T']}, V_cmd={best['V_cmd']}) -> {best['dist_at_hands']:.2f} m at hand height, {best['dist_at_bench']:.2f} m at bench level; "
              f"torque/peak {np.round(best['peak_tau'][:5], 2)}, speed/no-load {np.round(best['peak_w'][:5], 2)}")
        print('  next step up fails because:', limiter)
    if easy:
        print(f"Gentlest 3 m return: {easy['spec']}, T={easy['T']}, V_cmd={easy['V_cmd']}: release {easy['speed']:.2f} m/s @ {easy['elev_deg']:.0f} deg -> "
              f"{easy['dist_at_hands']:.2f} m; torque/peak {np.round(easy['peak_tau'][:5], 2)}, speed/no-load {np.round(easy['peak_w'][:5], 2)}")
        spec = next(s_ for s_ in specs if s_['name'] == easy['spec'])
        out['example_spec'] = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in spec.items()}
        ex = th.run(spec, easy['V_cmd'], easy['T'], record=True)
        fig_throw(ex, os.path.join(HERE, 'fig_throw.png'))
        try:
            import catch_sim as CS
            tr = ex['t_release']
            marks = [-0.05, 0.35 * easy['T'], 0.7 * easy['T'], tr, tr + 0.06, tr + 0.14]
            p = os.path.join(HERE, 'fig_throw_filmstrip.png')
            if CS.filmstrip(th.m, ex['rec'], p, marks, cam='side'):
                CS.label_strip(p, [f't = {m:+.2f} s' + (' release' if m == tr else '') for m in marks])
        except Exception as e:
            print('filmstrip skipped:', e)
        out['example'] = {k: v for k, v in ex.items() if k != 'rec'}
    json.dump(out, open(os.path.join(HERE, 'results_throw.json'), 'w'), indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else float(o))
    print(f'done in {time.time() - t_start:.0f} s')


def fig_throw(ex, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from catch_sim import COL, INK, INK2, style
    rec = ex['rec']
    t = np.array([r['t'] for r in rec])
    tau = np.array([r['tau'] for r in rec]) / arm.PEAK_M
    qd = np.array([arm.B_ACT.T @ r['qd'] for r in rec]) / arm.WNL_M     # motor speeds
    fig, axs = plt.subplots(2, 1, figsize=(7.5, 5.2), sharex=True)
    for j in range(5):
        lab = 'J3 (RS02 motor)' if j == 2 else arm.JN[j]
        axs[0].plot(t, 100 * tau[:, j], color=COL[j], lw=1.6, label=lab)
        axs[1].plot(t, 100 * qd[:, j], color=COL[j], lw=1.6, label=lab)
    for ax in axs:
        ax.axvline(ex['t_release'], color=INK2, lw=1, ls='--')
        style(ax)
    axs[0].annotate('ball leaves cup', (ex['t_release'], 0), xytext=(4, 30), textcoords='offset points', fontsize=9, color=INK2)
    axs[0].set_ylabel('Motor torque (% of peak)')
    axs[1].set_ylabel('Motor speed (% of no-load)')
    axs[1].set_xlabel('Time from start of swing (s)')
    axs[0].legend(ncol=5, fontsize=8, frameon=False, loc='upper left')
    axs[0].set_xlim(-0.05, t.max())
    fig.suptitle(f'3 m return throw: release {ex["speed"]:.2f} m/s at {ex["elev_deg"]:.0f}°, lands {ex["dist_at_hands"]:.2f} m out at hand height',
                 color=INK, fontsize=11, x=0.01, ha='left')
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    main()
