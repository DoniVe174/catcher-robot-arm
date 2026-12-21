"""Monte Carlo catch simulation for the Catcher arm (MuJoCo).

Pipeline per throw (all inside the physics loop, nothing peeks at the truth except the cameras):
  ball launched ~3 m away -> 100 fps noisy position measurements, delivered after a latency ->
  least-squares ballistic fit with drag -> predicted trajectory -> intercept selector (analytic IK +
  time-feasibility under speed/acceleration limits) -> quintic joint trajectory to the intercept, arriving
  with the cup already moving along the ball path ("cushion") -> decelerate along the path -> tilt the
  mouth up. Control: MIT-mode style PD (inside the driver, 2 kHz) + inverse-dynamics feed-forward
  (incl. gravity) from the planned trajectory, set-points refreshed at 500 Hz. The wanted joint torques are mapped
  to motor torques (the J3 RS02 drives the elbow through a 2:1 belt from the turret, so it also pushes on J2) and
  clipped to each actuator's torque-speed envelope at its own motor speed.

Perception defaults follow the vision design (index.html, "Stage 2 vision rig"): 100 fps stereo, ~20 ms light-to-
command latency. The per-axis noise sigma = 6 mm is calibrated so that this predictor's catch-point error 200 ms
before arrival matches the vision simulation (0.6 cm median, 1.3 cm p90); see prediction_check().

Usage:
  python catch_sim.py                 # baseline 200 + fast 200 throws + all sensitivity sweeps + figures (~8 min, 4 cores)
  python catch_sim.py --n 50 --quick  # fast smoke test (baseline only)
"""
import argparse, json, math, os, sys, time
if sys.platform.startswith('linux'):        # offscreen rendering for the filmstrip (must precede import mujoco)
    os.environ.setdefault('MUJOCO_GL', 'egl')
from dataclasses import dataclass, asdict, replace
from multiprocessing import Pool
import numpy as np
import mujoco

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm
import gen_model as GM

HERE = os.path.dirname(os.path.abspath(__file__))


@dataclass
class Cfg:
    latency: float = 0.020      # s, capture -> estimate available to the planner (vision design: ~20 ms, 15-30)
    sigma: float = 0.006        # m, per-axis noise of a triangulated ball (calibrated, see prediction_check)
    fps: float = 100.0          # OV9782 stereo pair, free-running
    first_det: float = 0.03     # s after release before the ball is first detected (hand occlusion)
    ctrl_hz: float = 500.0      # set-point refresh (CAN), PD runs at the physics rate inside the drivers
    alpha: float = 0.4          # cup speed at contact as a fraction of ball speed (used when rel_target = 0)
    rel_target: float = 0.0     # m/s: aim for this ball-to-cup closing speed (cup speed = |v| - rel_target), 0 = use alpha
    alpha_max: float = 0.75     # cap on the cup/ball speed ratio
    cushion: float = 0.10       # m of deceleration travel after contact
    ff: str = 'invdyn'          # 'invdyn' (M qdd + c + g) or 'gravity' (PD + gravity compensation only)
    bw_scale: float = 1.0       # PD bandwidth multiplier
    cup_cor: float = 0.5        # EST restitution of the foam-lined cup
    model_err: float = 0.9      # controller's model mass scale (it under-estimates link masses by 10 %)
    tilt_up: bool = True        # after the cushion, rotate the mouth toward vertical
    beta: float = 0.0           # tilt the cup axis from -v_ball toward vertical by this blend
    lock: float = 0.12          # s before contact after which the intercept time is frozen
    torque_scale: float = 1.0   # scale all actuator peak torques (design what-if)
    seed: int = 1
    throw_set: str = 'toss'     # 'toss' or 'fast' (see make_throw)


# ------------------------------------------------------------------ throws
def make_throw(rng, mode='toss', fps=100.0):
    """A human toss from ~3 m toward the arm. Coordinates: plywood top z = 0, J1 axis at the origin, +x to the thrower.

    mode 'toss': arc picked by the time to reach the arm, T ~ U(0.42, 0.8) s (ball speed ~4.5-8 m/s).
    mode 'fast': launch speed picked uniformly in 5-9 m/s (flatter, faster throws; T solved to match)."""
    p0 = np.array([rng.uniform(2.6, 3.5), rng.uniform(-0.4, 0.4), rng.uniform(0.1, 0.9)])
    aim = np.array([0.33, 0.0, 0.45]) + rng.normal(0, 1, 3) * np.array([0.08, 0.18, 0.15])
    T = rng.uniform(0.42, 0.8)
    if mode == 'fast':
        s_target = rng.uniform(5.0, 9.0)
        spd = lambda T_: np.linalg.norm((aim - p0 - 0.5 * arm.GVEC * T_ * T_) / T_)
        Ts = np.linspace(0.2, 1.0, 400)
        sp = np.array([spd(x) for x in Ts])
        i_min = int(np.argmin(sp))
        if s_target <= sp[i_min]:
            T = Ts[i_min]
        else:     # decreasing branch: shorter flights are faster
            T = float(np.interp(s_target, sp[:i_min + 1][::-1], Ts[:i_min + 1][::-1]))
    k_true = arm.K_DRAG * rng.uniform(0.85, 1.15)       # drag-coefficient spread the predictor does not know
    v0 = (aim - p0 - 0.5 * arm.GVEC * T * T) / T
    for _ in range(6):                                  # shoot with drag so the toss really reaches `aim` at T
        _, P, _ = arm.ballistic(p0, v0, T, dt=0.002, k=k_true)
        v0 = v0 + (aim - P[-1]) / T
    return dict(p0=p0, v0=v0, T=T, aim=aim, k=k_true, phase=rng.uniform(0, 1 / fps))


# ------------------------------------------------------------------ perception / prediction
def integrate_signed(p0, v0, t_end, dt, k):
    """Drag+gravity integration from t=0 to t_end (may be negative). Returns t grid, positions, velocities."""
    n = max(1, int(math.ceil(abs(t_end) / dt)))
    h = t_end / n
    P = np.zeros((n + 1, 3))
    V = np.zeros((n + 1, 3))
    p, v = p0.copy(), v0.copy()
    P[0], V[0] = p, v
    for i in range(1, n + 1):
        a1 = arm.GVEC - k * math.sqrt(v @ v) * v
        vm = v + a1 * h / 2
        a2 = arm.GVEC - k * math.sqrt(vm @ vm) * vm
        p = p + vm * h
        v = v + a2 * h
        P[i], V[i] = p, v
    return np.arange(n + 1) * h, P, V


def fit_ballistic(ts, ys, t_ref, k=arm.K_DRAG, iters=2):
    """LS fit of (p, v) at t_ref to measurements with gravity + quadratic drag (drag handled by iterated correction)."""
    tau = ts - t_ref
    A = np.stack([np.ones_like(tau), tau], 1)
    base = ys - 0.5 * arm.GVEC[None, :] * tau[:, None] ** 2
    corr = np.zeros_like(ys)
    for it in range(iters + 1):
        sol, *_ = np.linalg.lstsq(A, base - corr, rcond=None)
        p, v = sol[0], sol[1]
        if it == iters:
            break
        tg, P, _ = integrate_signed(p, v, tau.min() - 1e-3, 0.01, k)        # backwards in time
        nod = p[None, :] + v[None, :] * tg[:, None] + 0.5 * arm.GVEC[None, :] * tg[:, None] ** 2
        dd = P - nod
        order = np.argsort(tg)
        corr = np.stack([np.interp(tau, tg[order], dd[order, j]) for j in range(3)], 1)
    return p, v


# ------------------------------------------------------------------ simulation
class Sim:
    def __init__(self, cfg):
        self.cfg = cfg
        self.m = arm.load(cup_cor=cfg.cup_cor) if cfg.cup_cor != 0.5 else arm.load()
        self.d = mujoco.MjData(self.m)
        # controller model: same structure, link masses/inertias scaled (model error)
        self.mc = arm.load()
        for b in range(1, self.mc.nbody):
            if self.mc.body(b).name != 'ball':
                self.mc.body_mass[b] *= cfg.model_err
                self.mc.body_inertia[b] *= cfg.model_err
        self.kin = arm.Kin(self.mc)
        self.peak = arm.PEAK * cfg.torque_scale          # joint-equivalent (planner budget)
        self.peak_m = arm.PEAK_M * cfg.torque_scale      # motor side (what is clipped and reported)
        self.q_ready = np.array(arm.POSES['ready']) * arm.D2R
        Md, _ = self.kin.mass_diag(np.array(arm.POSES['catch']) * arm.D2R)
        Md = Md / cfg.model_err
        f = np.array([10, 10, 12, 15, 15, 8.0]) * cfg.bw_scale
        w = 2 * np.pi * f
        self.Kp = Md * w ** 2
        self.Kd = 2 * 0.8 * Md * w
        # time-feasibility limits for the planner (quintic profile)
        g_c = np.abs(self.kin.inverse(np.array(arm.POSES['catch']) * arm.D2R, np.zeros(6), np.zeros(6)))
        self.amax = (0.6 * self.peak - g_c) / (Md * 1.15)
        self.vmax = 0.9 * arm.W_KNEE
        self.ball_gid = self.m.geom('ball').id
        names = [self.m.geom(i).name for i in range(self.m.ngeom)]
        self.cup_g = {i for i, n in enumerate(names) if n.startswith('cup_')}
        self.lip_g = {i for i, n in enumerate(names) if n.startswith('lip')}
        self.env_g = {self.m.geom('bench').id, self.m.geom('plywood').id}
        self.cup_bid = self.m.body('cup').id
        self.ball_bid = self.m.body('ball').id
        self.bq = self.m.jnt_qposadr[self.m.joint('ball').id]
        self.bv = self.m.jnt_dofadr[self.m.joint('ball').id]

    # --- helpers
    def ball_in_cup(self):
        R = self.d.xmat[self.cup_bid].reshape(3, 3)
        rel = R.T @ (self.d.xpos[self.ball_bid] - self.d.xpos[self.cup_bid])
        x, r = rel[0], math.hypot(rel[1], rel[2])
        return (0.0 < x < GM.CUP_DEPTH + 0.01) and r < GM.r_foam(min(max(x, 0.0), GM.CUP_DEPTH)) + 0.006

    def feasible_time(self, dq):
        dq = np.abs(dq[:5])
        return float(np.max(np.maximum(1.875 * dq / self.vmax[:5], np.sqrt(5.77 * dq / self.amax[:5]))))

    def cushion_q(self, P, tau):
        """Cartesian cushion: catch point decelerates uniformly along the ball path, cup attitude fixed."""
        tau = min(max(tau, 0.0), P['Td'])
        s = P['u'] * tau - 0.5 * P['u'] / P['Td'] * tau * tau
        q = arm.ik(P['C'] + P['vhat'] * s, P['a'], P['q'])
        return P['q'] if q is None else q

    def tilt_target(self, C, a, q_ref):
        if not self.cfg.tilt_up:
            return q_ref
        for blend in (1.0, 0.75, 0.5, 0.3):
            an = (1 - blend) * a + blend * np.array([0, 0, 1.0])
            if an[2] <= 0:
                continue
            q = arm.ik(C, an / np.linalg.norm(an), q_ref)
            if q is not None and np.max(np.abs(q[:5] - q_ref[:5])) < 0.8:     # no branch flips while holding the ball
                return q
        return q_ref

    # --- planner
    def plan(self, t, meas, st):
        cfg = self.cfg
        ts = np.array([mm[0] for mm in meas])
        ys = np.array([mm[1] for mm in meas])
        t_ref = ts[-1]
        p, v = fit_ballistic(ts, ys, t_ref)
        if st['tc'] is not None and st['tc'] - t < cfg.lock:
            # locked: predict exactly at the frozen contact time
            _, P1, V1 = integrate_signed(p, v, st['tc'] - t_ref, 0.005, arm.K_DRAG)
            tg, P, V = np.array([st['tc']]), P1[-1:], V1[-1:]
        else:
            tg, P, V = integrate_signed(p, v, 1.0, 0.008, arm.K_DRAG)
            tg = tg + t_ref
        q_now, qd_now, qdd_now = self.setpoint(t, st)
        best = None
        any_reach = False
        locked = st['tc'] is not None and st['tc'] - t < cfg.lock
        if st['tc'] is not None and st['tc'] - t < 0.015:
            return                                                  # too close to contact to re-plan
        idx = range(0, len(tg), 2) if not locked else range(len(tg))
        up = np.array([0, 0, 1.0])
        for i in idx:
            tc = tg[i]
            if not locked and (tc < t + 0.06 or P[i, 2] < 0.06):
                continue
            if P[i, 2] < -0.05 or P[i, 0] < -0.3:
                break
            C = P[i]
            if not locked and np.linalg.norm(C - np.array([0, 0, arm.H_S])) > arm.L1 + arm.L2 + arm.LC + 0.01:
                continue
            vhat = V[i] / np.linalg.norm(V[i])
            a = -vhat + cfg.beta * up
            a /= np.linalg.norm(a)
            q = arm.ik(C, a, st['q_goal'] if st['q_goal'] is not None else self.q_ready)
            if q is None:
                continue
            qd_c = self.contact_rate(q, V[i])
            Ce = C + vhat * cfg.cushion if self.alpha_eff(V[i]) > 0 else C
            qe = arm.ik(Ce, a, q)
            if qe is None or np.max(np.abs(qe[:5] - q[:5])) > 0.8:
                continue
            any_reach = True
            T = max(tc - t, 1e-3)
            Cq = arm.quintic(q_now, qd_now, qdd_now, q, qd_c, np.zeros(6), T)
            s_ = np.linspace(0, T, 12)[:, None]
            _, vv, aa = arm.quintic_eval(Cq, s_)
            vpk = np.abs(vv[:, :5]).max(0)
            apk = np.abs(aa[:, :5]).max(0)
            ratio = float(np.min(np.minimum(self.vmax[:5] / np.maximum(vpk, 1e-6), np.sqrt(self.amax[:5] / np.maximum(apk, 1e-6)))))
            # prefer comfortable margin (ratio >= 1.3) and, among those, intercepts near the cup's ready spot
            dist = np.linalg.norm(C - np.array([0.33, 0.0, 0.45]))
            score = min(ratio, 1.3) * 10 - dist
            if st['tc'] is not None and abs(tc - st['tc']) < 0.008:
                score += 0.3                                       # hysteresis: keep the current intercept
            if best is None or score > best[0]:
                best = (score, tc, C, V[i], a, q, Ce, qe, ratio, qd_c, Cq)
        st['n_plans'] += 1
        st['ever_reach'] |= any_reach
        if best is None:
            if not locked:
                st['last_status'] = 'unreachable'
            return
        _, tc, C, vb, a, q, Ce, qe, ratio, qd_c, Cq = best
        if not locked:
            st['last_status'] = 'ok' if ratio >= 1.0 else 'late'
            st['ratio'] = ratio
        st.update(tc=tc, C=C, vb=vb, a=a, q_goal=q, qd_goal=qd_c, Ce=Ce, qe=qe)
        st['seg'] = ('approach', t, Cq, tc)

    def alpha_eff(self, vb):
        c = self.cfg
        if c.rel_target > 0:
            return float(np.clip(1 - c.rel_target / np.linalg.norm(vb), 0.0, c.alpha_max))
        return c.alpha

    def contact_rate(self, q, vb):
        """Joint rates that move the catch point at alpha * ball velocity without turning the cup."""
        J, Jr = self.kin.jac(q)
        Jf = np.vstack([J[:, :5], 0.05 * Jr[:, :5]])
        qd = np.zeros(6)
        qd[:5] = np.linalg.lstsq(Jf, np.concatenate([self.alpha_eff(vb) * vb, np.zeros(3)]), rcond=None)[0]
        return qd

    def setpoint(self, t, st):
        kind, t0, Cq, t1 = st['seg']
        if kind == 'hold':
            return Cq, np.zeros(6), np.zeros(6)
        if kind == 'cushion':
            h = 0.002
            tau = t - t0
            q0, qp, qm = self.cushion_q(Cq, tau), self.cushion_q(Cq, tau + h), self.cushion_q(Cq, tau - h)
            if tau < h:          # at contact: one-sided difference
                return q0, (qp - q0) / h, np.zeros(6)
            return q0, (qp - qm) / (2 * h), (qp - 2 * q0 + qm) / (h * h)
        tt = min(max(t - t0, 0.0), t1 - t0)
        qd_, v_, a_ = arm.quintic_eval(Cq, tt)
        if t > t1:      # past the end of a moving segment: extrapolate at the end velocity (handled by advance())
            qd_ = qd_ + v_ * (t - t1)
            a_ = np.zeros(6)
        return qd_, v_, a_

    def advance(self, t, st):
        """Segment transitions: approach -> cushion -> tilt -> hold."""
        kind, t0, Cq, t1 = st['seg']
        if t < t1 or kind == 'hold':
            return
        if kind == 'cushion':
            q, v = self.cushion_q(Cq, Cq['Td']), np.zeros(6)
        else:
            q, v, _ = arm.quintic_eval(Cq, t1 - t0)
        if kind == 'approach':
            st['phase'] = 'cushion'
            u = self.alpha_eff(st['vb']) * np.linalg.norm(st['vb'])
            if u > 0.3:
                Td = 2 * self.cfg.cushion / u
                P = dict(C=st['C'], vhat=st['vb'] / np.linalg.norm(st['vb']), a=st['a'], u=u, Td=Td, q=q.copy(), qd=v.copy())
                st['seg'] = ('cushion', t1, P, t1 + Td)
            else:
                st['seg'] = ('stop', t1, arm.quintic(q, v, np.zeros(6), q, np.zeros(6), np.zeros(6), 0.02), t1 + 0.02)
        elif kind in ('cushion', 'stop'):
            st['phase'] = 'tilt'
            qt = self.tilt_target(st['Ce'], st['a'], q)
            st['seg'] = ('tilt', t1, arm.quintic(q, np.zeros(6), np.zeros(6), qt, np.zeros(6), np.zeros(6), 0.35), t1 + 0.35)
        elif kind == 'tilt':
            st['seg'] = ('hold', t1, q, t1)

    # --- one throw
    def run(self, throw, rng, record=False):
        cfg, m, d = self.cfg, self.m, self.d
        mujoco.mj_resetData(m, d)
        d.qpos[:6] = self.q_ready
        d.qpos[self.bq:self.bq + 3] = throw['p0']
        d.qpos[self.bq + 3:self.bq + 7] = [1, 0, 0, 0]
        d.qvel[self.bv:self.bv + 3] = throw['v0']
        mujoco.mj_forward(m, d)
        dt = m.opt.timestep
        n_sub = int(round(1.0 / cfg.ctrl_hz / dt))
        st = dict(seg=('hold', 0.0, self.q_ready.copy(), 0.0), tc=None, q_goal=None, phase='wait', n_plans=0,
                  ever_reach=False, last_status='none', ratio=0.0)
        tau_ff = self.kin.inverse(self.q_ready, np.zeros(6), np.zeros(6))
        sp = (self.q_ready.copy(), np.zeros(6), tau_ff)
        meas, pending = [], []
        t_frame = throw['first_det'] if 'first_det' in throw else cfg.first_det + throw['phase']
        frame_dt = 1.0 / cfg.fps
        t_contact, first_contact, contact_kinds = None, None, set()
        sat_steps = np.zeros(6)
        sat_any = np.zeros(6, bool)
        move_steps = 0
        peak_tau = np.zeros(6)
        peak_w = np.zeros(6)
        peak_tau_pre = np.zeros(6)
        peak_w_pre = np.zeros(6)
        tau_sq = np.zeros(6)
        n_tau = 0
        min_err = 1e9
        rel_speed = None
        cup_speed = None
        rec = [] if record else None
        T_max = 2.0
        step = 0
        t_end = T_max
        prev_cup = None
        while d.time < t_end:
            t = d.time
            if step % n_sub == 0:
                # cameras
                while t_frame <= t:
                    noisy = d.qpos[self.bq:self.bq + 3] + rng.normal(0, cfg.sigma, 3)
                    pending.append((t_frame + cfg.latency, t_frame, noisy))
                    t_frame += frame_dt
                new = False
                while pending and pending[0][0] <= t:
                    _, tcap, y = pending.pop(0)
                    meas.append((tcap, y))
                    new = True
                near = st['tc'] is not None and st['tc'] - t < cfg.lock + 0.05
                if new and len(meas) >= 8 and st['phase'] in ('wait', 'approach') and (near or len(meas) % 2 == 0):
                    self.plan(t, meas, st)
                    if st['tc'] is not None:
                        st['phase'] = 'approach'
                self.advance(t, st)
                qd_, vd_, ad_ = self.setpoint(t, st)
                # the driver holds p_des for a whole CAN period while the arm moves: send the position for the
                # middle of the period so the PD error saw-tooth is centred on zero (halves the torque ripple)
                p_lead, _, _ = self.setpoint(t + 0.5 / cfg.ctrl_hz, st) if st['seg'][0] != 'hold' else (qd_, 0, 0)
                if cfg.ff == 'invdyn':
                    tau_ff = self.kin.inverse(qd_, vd_, ad_)
                else:
                    tau_ff = self.kin.inverse(qd_, np.zeros(6), np.zeros(6))
                sp = (p_lead, vd_, tau_ff)
            # driver-side PD at the physics rate
            q = d.qpos[:6]
            w = d.qvel[:6]
            tau = self.Kp * (sp[0] - q) + self.Kd * (sp[1] - w) + sp[2]
            tau_c, sat, w_m = arm.actuate(tau, w, self.peak_m)     # motor torques (J3 = RS02 on the belt)
            d.ctrl[:6] = tau_c
            # ball drag (true coefficient)
            bv = d.qvel[self.bv:self.bv + 3]
            d.xfrc_applied[self.ball_bid, :3] = -throw['k'] * GM.M_BALL * np.linalg.norm(bv) * bv
            mujoco.mj_step(m, d)
            step += 1
            # bookkeeping
            if st['phase'] in ('approach', 'cushion'):
                move_steps += 1
                sat_steps += sat
            sat_any |= sat
            peak_tau = np.maximum(peak_tau, np.abs(tau_c))
            if t_contact is None:
                peak_tau_pre = np.maximum(peak_tau_pre, np.abs(tau_c))
                peak_w_pre = np.maximum(peak_w_pre, np.abs(w_m))
            peak_w = np.maximum(peak_w, np.abs(w_m))
            if st['phase'] != 'wait':
                tau_sq += tau_c ** 2
                n_tau += 1
            if t_contact is None:
                cp = d.site('catch').xpos
                err = np.linalg.norm(d.qpos[self.bq:self.bq + 3] - cp)
                min_err = min(min_err, err)
            if d.ncon:
                for c in d.contact[:d.ncon]:
                    g1, g2 = c.geom1, c.geom2
                    if self.ball_gid not in (g1, g2):
                        continue
                    o = g2 if g1 == self.ball_gid else g1
                    kind = 'cup' if o in self.cup_g else 'lip' if o in self.lip_g else 'env' if o in self.env_g else 'arm'
                    contact_kinds.add(kind)
                    if first_contact is None:
                        first_contact = kind
                    if kind in ('cup', 'lip', 'arm') and t_contact is None:
                        t_contact = d.time
                        cv = np.zeros(6)
                        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_SITE, m.site('catch').id, cv, 0)
                        cup_speed = float(np.linalg.norm(cv[3:]))
                        rel_speed = float(np.linalg.norm(bv - cv[3:]))
                        t_end = min(T_max + 0.5, t_contact + 0.5)
                    if kind == 'env' and t_contact is None:
                        t_end = min(t_end, d.time + 0.05)
            if t_contact is None and d.qpos[self.bq] < -0.6:
                t_end = min(t_end, d.time + 0.02)
            if record and step % 4 == 0:
                rec.append(dict(t=d.time, q=d.qpos[:6].copy(), qd=d.qvel[:6].copy(), tau=tau_c.copy(), qdes=sp[0].copy(),
                                ball=d.qpos[self.bq:self.bq + 3].copy(), cp=d.site('catch').xpos.copy(),
                                qpos=d.qpos.copy(), phase=st['phase']))
        caught = t_contact is not None and self.ball_in_cup() and d.qpos[self.bq + 2] > 0.05
        sat_frac = sat_steps / max(move_steps, 1)
        if caught:
            outcome = 'caught'
        elif not st['ever_reach'] or st['tc'] is None:
            outcome = 'unreachable'
        elif ('cup' in contact_kinds or 'lip' in contact_kinds) and (st['ratio'] < 1.0 or sat_frac.max() > 0.05):
            outcome = 'bounced out, arm over budget'      # the move needed more speed/accel than the planner budget, or saturated
        elif 'cup' in contact_kinds or 'lip' in contact_kinds:
            outcome = 'bounced out'
        elif st['ratio'] < 1.0:
            outcome = 'too late'
        elif sat_frac.max() > 0.10:
            outcome = 'torque saturated'
        elif 'arm' in contact_kinds:
            outcome = 'hit arm/wrist'
        else:
            outcome = 'missed (estimate/tracking error)'
        res = dict(outcome=outcome, caught=bool(caught), speed=float(np.linalg.norm(throw['v0'])), T=throw['T'],
                   t_contact=t_contact, first_contact=first_contact, contacts=sorted(contact_kinds),
                   peak_tau=(peak_tau / self.peak_m).tolist(), peak_tau_rated=(peak_tau / arm.RATED_M).tolist(),
                   peak_w=(peak_w / arm.WNL_M).tolist(), peak_tau_pre=(peak_tau_pre / self.peak_m).tolist(),
                   peak_w_pre=(peak_w_pre / arm.WNL_M).tolist(), rms_tau=(np.sqrt(tau_sq / max(n_tau, 1)) / arm.RATED_M).tolist(),
                   sat_frac=sat_frac.tolist(), sat_any=sat_any.tolist(), min_err=float(min_err), ratio=float(st['ratio']),
                   rel_speed=rel_speed, cup_speed=cup_speed, n_plans=st['n_plans'])
        if record:
            res['rec'] = rec
        return res


# ------------------------------------------------------------------ batch running
def _worker(args):
    cfg, ids = args
    sim = Sim(cfg)
    out = []
    for i in ids:
        rng = np.random.default_rng([cfg.seed, i])
        throw = make_throw(rng, cfg.throw_set, cfg.fps)
        r = sim.run(throw, np.random.default_rng([cfg.seed, i, 7]))
        r['id'] = i
        out.append(r)
    return out


def run_batch(cfg, n, workers):
    chunks = [(cfg, list(range(k, n, workers))) for k in range(workers)]
    if workers > 1:
        with Pool(workers) as p:
            parts = p.map(_worker, chunks)
    else:
        parts = [_worker(c) for c in chunks]
    res = sorted([r for part in parts for r in part], key=lambda r: r['id'])
    return res


def summarize(res):
    n = len(res)
    oc = {}
    for r in res:
        oc[r['outcome']] = oc.get(r['outcome'], 0) + 1
    caught = [r for r in res if r['caught']]
    pt = np.array([r['peak_tau'] for r in res])
    pw = np.array([r['peak_w'] for r in res])
    reachable = [r for r in res if r['outcome'] != 'unreachable']
    bins = [(0, 5.5), (5.5, 6.5), (6.5, 7.5), (7.5, 99)]
    by_speed = []
    for lo, hi in bins:
        sub = [r for r in res if lo <= r['speed'] < hi]
        by_speed.append(dict(lo=lo, hi=hi, n=len(sub), catch_rate=(sum(r['caught'] for r in sub) / len(sub)) if sub else None))
    by_fine = []
    for lo in range(4, 9):
        sub = [r for r in res if lo <= r['speed'] < lo + 1]
        by_fine.append(dict(lo=lo, hi=lo + 1, n=len(sub), catch_rate=(sum(r['caught'] for r in sub) / len(sub)) if sub else None,
                            outcomes={k: sum(r['outcome'] == k for r in sub) for k in set(r['outcome'] for r in sub)}))
    s = dict(n=n, catch_rate=len(caught) / n, by_speed=by_speed, by_speed_fine=by_fine,
             catch_rate_reachable=len([r for r in reachable if r['caught']]) / max(len(reachable), 1),
             outcomes=dict(sorted(oc.items(), key=lambda kv: -kv[1])),
             peak_tau_frac_max=pt.max(0).tolist(), peak_tau_frac_p95=np.percentile(pt, 95, 0).tolist(),
             peak_tau_frac_median=np.median(pt, 0).tolist(),
             peak_tau_over_rated_p95=np.percentile(np.array([r['peak_tau_rated'] for r in res]), 95, 0).tolist(),
             rms_tau_over_rated_p95=np.percentile(np.array([r['rms_tau'] for r in res]), 95, 0).tolist(),
             peak_tau_pre_p95=np.percentile(np.array([r['peak_tau_pre'] for r in res]), 95, 0).tolist(),
             peak_tau_pre_max=np.array([r['peak_tau_pre'] for r in res]).max(0).tolist(),
             peak_w_pre_p95=np.percentile(np.array([r['peak_w_pre'] for r in res]), 95, 0).tolist(),
             peak_w_frac_max=pw.max(0).tolist(), peak_w_frac_p95=np.percentile(pw, 95, 0).tolist(),
             peak_w_frac_median=np.median(pw, 0).tolist(),
             sat_any_frac=float(np.mean([max(r['sat_frac']) > 0.0 for r in res])),
             sat_any_per_joint=np.mean(np.array([r['sat_any'] for r in res]), 0).tolist(),
             rms_tau_over_rated_median=np.median(np.array([r['rms_tau'] for r in res]), 0).tolist(),
             peak_tau_over_rated_median=np.median(np.array([r['peak_tau_rated'] for r in res]), 0).tolist(),
             by_speed_outcomes=[dict(lo=lo, hi=hi, outcomes={k: sum(r['outcome'] == k for r in res if lo <= r['speed'] < hi)
                                                              for k in set(r['outcome'] for r in res)}) for lo, hi in bins],
             sat_frac_mean=np.mean(np.array([r['sat_frac'] for r in res]), 0).tolist(),
             speed_range=[float(min(r['speed'] for r in res)), float(max(r['speed'] for r in res))],
             speed_median=float(np.median([r['speed'] for r in res])),
             min_err_median_mm=float(np.median([r['min_err'] for r in res if r['outcome'] != 'unreachable']) * 1000),
             rel_speed_median=float(np.median([r['rel_speed'] for r in res if r['rel_speed'] is not None] or [0])),
             cup_speed_median=float(np.median([r['cup_speed'] for r in res if r['cup_speed'] is not None] or [0])),
             cup_speed_max=float(max([r['cup_speed'] for r in res if r['cup_speed'] is not None] or [0])))
    return s


def fmt_summary(name, s):
    o = ', '.join(f'{k} {v}' for k, v in s['outcomes'].items())
    return f'{name:34s} catch {100 * s["catch_rate"]:5.1f} %  (reachable {100 * s["catch_rate_reachable"]:5.1f} %)  [{o}]'


# ------------------------------------------------------------------ figures
COL = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17']
INK, INK2, GRID = '#191919', '#666666', '#e6e6e6'


def style(ax):
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color('#bbbbbb')
    ax.tick_params(colors=INK2, labelsize=9)
    ax.yaxis.label.set_color(INK2)
    ax.xaxis.label.set_color(INK2)
    ax.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def fig_sensitivity(sweeps, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    keys = [('latency', 'Vision latency (ms)', 1000), ('sigma', 'Position noise σ (mm)', 1000),
            ('alpha', 'Cup speed / ball speed at contact', 1), ('cushion', 'Cushion travel (mm)', 1000),
            ('cup_cor', 'Cup restitution (COR)', 1)]
    keys = [k for k in keys if k[0] in sweeps]
    fig, axs = plt.subplots(1, len(keys), figsize=(2.9 * len(keys), 3.3), sharey=True)
    for ax, (k, lab, sc) in zip(np.atleast_1d(axs), keys):
        xs = [x * sc for x, _ in sweeps[k]]
        ys = [100 * s['catch_rate'] for _, s in sweeps[k]]
        lo, hi = zip(*[wilson(s['catch_rate'], s['n']) for _, s in sweeps[k]])
        ax.fill_between(xs, [100 * v for v in lo], [100 * v for v in hi], color=COL[0], alpha=0.15, lw=0)
        ax.plot(xs, ys, '-o', color=COL[0], lw=2, ms=7, mec='white', mew=1.5)
        for x, y in zip(xs, ys):
            ax.annotate(f'{y:.0f}%', (x, y), textcoords='offset points', xytext=(0, 8), ha='center', fontsize=9, color=INK)
        ax.set_xlabel(lab)
        ax.set_ylim(0, 105)
        style(ax)
    np.atleast_1d(axs)[0].set_ylabel('Catch rate (%)')
    fig.suptitle('Catch rate sensitivity (band: 95 % Wilson interval)', color=INK, fontsize=11, x=0.01, ha='left')
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def wilson(p, n, z=1.96):
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return max(0, c - h), min(1, c + h)


def fig_traces(res, path, peak):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rec = res['rec']
    t = np.array([r['t'] for r in rec])
    tau = np.array([r['tau'] for r in rec]) / peak
    qd = np.array([arm.B_ACT.T @ r['qd'] for r in rec]) / arm.WNL_M      # motor speeds (J3: the RS02 behind the belt)
    err = np.array([np.linalg.norm(r['ball'] - r['cp']) for r in rec]) * 1000
    fig, axs = plt.subplots(3, 1, figsize=(7.5, 7), sharex=True)
    for j in range(5):
        lab = 'J3 (RS02 motor)' if j == 2 else arm.JN[j]
        axs[0].plot(t, 100 * tau[:, j], color=COL[j], lw=1.6, label=lab)
        axs[1].plot(t, 100 * qd[:, j], color=COL[j], lw=1.6, label=lab)
    axs[0].set_ylabel('Motor torque (% of peak)')
    axs[1].set_ylabel('Motor speed (% of no-load)')
    axs[2].plot(t, err, color=INK, lw=1.6)
    axs[2].set_ylabel('Ball to catch point (mm)')
    axs[2].set_yscale('log')
    axs[2].set_xlabel('Time since release (s)')
    if res['t_contact']:
        for ax in axs:
            ax.axvline(res['t_contact'], color=INK2, lw=1, ls='--')
        axs[0].annotate('contact', (res['t_contact'], axs[0].get_ylim()[1]), xytext=(4, -12), textcoords='offset points', fontsize=9, color=INK2)
    for ax in axs:
        style(ax)
    axs[0].legend(ncol=5, fontsize=8, frameon=False, loc='upper left')
    fig.suptitle(f'Typical catch: {res["speed"]:.1f} m/s toss, {res["T"]:.2f} s flight', color=INK, fontsize=11, x=0.01, ha='left')
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def filmstrip(model, rec, path, t_marks, cam='close'):
    if sys.platform.startswith('linux'):
        os.environ.setdefault('MUJOCO_GL', 'egl')
    try:
        r = mujoco.Renderer(model, 360, 480)
    except Exception as e:     # no GL: skip
        print('rendering unavailable:', e)
        return False
    d = mujoco.MjData(model)
    import imageio.v2 as iio
    frames = []
    ts = np.array([x['t'] for x in rec])
    for tm in t_marks:
        i = int(np.argmin(np.abs(ts - tm)))
        d.qpos[:] = rec[i]['qpos']
        mujoco.mj_forward(model, d)
        r.update_scene(d, camera=cam)
        img = r.render().copy()
        frames.append(img)
    strip = np.concatenate(frames, 1)
    iio.imwrite(path, strip)
    r.close()
    return True


def label_strip(path, labels):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import imageio.v2 as iio
    img = iio.imread(path)
    n = len(labels)
    fig = plt.figure(figsize=(img.shape[1] / 150, img.shape[0] / 150 + 0.3), dpi=150)
    ax = fig.add_axes([0, 0, 1, img.shape[0] / (img.shape[0] + 45)])
    ax.imshow(img)
    ax.axis('off')
    w = img.shape[1] / n
    for i, l in enumerate(labels):
        fig.text((i + 0.5) / n, 0.985, l, ha='center', va='top', fontsize=9, color=INK)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def prediction_check(sigma, fps=100.0, lead=0.2, n=300):
    """Perception-only check (no arm): fit the frames captured up to `lead` s before arrival and report the 3-D error
    (cm) of the predicted ball position at arrival, median / p90 / max, for the toss and fast sets. Used to calibrate
    sigma against the vision design's 0.6 cm median / 1.3 cm p90 at 200 ms."""
    out = {}
    for mode in ('toss', 'fast'):
        errs = []
        for i in range(n):
            th = make_throw(np.random.default_rng([1, i]), mode, fps)
            nr = np.random.default_rng([1, i, 9])
            dt = 0.0005
            _, P, _ = arm.ballistic(th['p0'], th['v0'], th['T'], dt=dt, k=th['k'])
            tf = np.arange(0.03 + th['phase'], th['T'] - lead, 1 / fps)
            ys = P[np.round(tf / dt).astype(int)] + nr.normal(0, sigma, (len(tf), 3))
            p, v = fit_ballistic(tf, ys, tf[-1])
            _, Pp, _ = integrate_signed(p, v, th['T'] - tf[-1], 0.002, arm.K_DRAG)
            errs.append(np.linalg.norm(Pp[-1] - P[-1]) * 100)
        out[mode] = [float(np.median(errs)), float(np.percentile(errs, 90)), float(np.max(errs))]
    return out


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=200)
    ap.add_argument('--n-sens', type=int, default=100, help='throws per sensitivity point')
    ap.add_argument('--workers', type=int, default=os.cpu_count() or 1)
    ap.add_argument('--quick', action='store_true', help='baseline only, no sweeps or figures')
    ap.add_argument('--alpha', type=float, default=None)
    ap.add_argument('--rel', type=float, default=None)
    ap.add_argument('--recommended', action='store_true',
                    help='only run the candidate recommended settings (cup tilt, liner-COR robustness); writes results_catch_recommended.json')
    args = ap.parse_args()
    t0 = time.time()
    if args.recommended:
        b = Cfg()
        rec = {}
        for name, cfg in [('toss, alpha 0.4, beta 0.3 (recommended)', replace(b, beta=0.3)),
                          ('fast, alpha 0.4, beta 0.3 (recommended)', replace(b, beta=0.3, throw_set='fast')),
                          ('fast, alpha 0.4, beta 0.3, latency 30 ms, sigma 10 mm (poor vision)',
                           replace(b, beta=0.3, throw_set='fast', latency=0.030, sigma=0.010)),
                          ('toss, alpha 0.4, beta 0.3, cup COR 0.7', replace(b, beta=0.3, cup_cor=0.7)),
                          ('toss, alpha 0.5, beta 0, cup COR 0.7', replace(b, alpha=0.5, cup_cor=0.7)),
                          ('fast, alpha 0.5, beta 0.3', replace(b, alpha=0.5, beta=0.3, throw_set='fast'))]:
            s_ = summarize(run_batch(cfg, args.n, args.workers))
            rec[name] = dict(config=asdict(cfg), summary=s_)
            print(fmt_summary(name, s_))
            print('  by ball speed:', ', '.join(f'{x["lo"]}-{x["hi"]} m/s: {100 * x["catch_rate"]:.0f}% (n={x["n"]})' for x in s_['by_speed_fine'] if x['n']))
            print('  motor torque / peak (p95):', np.round(s_['peak_tau_frac_p95'], 2), ' throws hitting the envelope:',
                  np.round(s_['sat_any_per_joint'], 2), f' cup speed at contact max {s_["cup_speed_max"]:.2f} m/s')
        json.dump(rec, open(os.path.join(HERE, 'results_catch_recommended.json'), 'w'), indent=1, default=float)
        print(f'done in {time.time() - t0:.0f} s')
        return
    base = Cfg()
    if args.alpha is not None:
        base = replace(base, alpha=args.alpha, rel_target=0.0)
    if args.rel is not None:
        base = replace(base, rel_target=args.rel)
    res = run_batch(base, args.n, args.workers)
    S = summarize(res)
    print(fmt_summary('baseline', S))
    print('  peak torque / peak  (p95):', np.round(S['peak_tau_frac_p95'], 2), ' max:', np.round(S['peak_tau_frac_max'], 2))
    print('  peak speed / no-load (p95):', np.round(S['peak_w_frac_p95'], 2), ' max:', np.round(S['peak_w_frac_max'], 2))
    print('  throws in which each motor hit its torque envelope:', np.round(S['sat_any_per_joint'], 2),
          ' RMS torque / rated (p95):', np.round(S['rms_tau_over_rated_p95'], 2))
    print('  by ball speed:', ', '.join(f'{b["lo"]}-{b["hi"]} m/s: {100 * b["catch_rate"]:.0f}% (n={b["n"]})' for b in S['by_speed'] if b['n']))
    print(f'  ball speed {S["speed_range"][0]:.1f}-{S["speed_range"][1]:.1f} m/s, median {S["speed_median"]:.1f}; '
          f'cup speed at contact median {S["cup_speed_median"]:.2f}, max {S["cup_speed_max"]:.2f} m/s; '
          f'closest approach median {S["min_err_median_mm"]:.1f} mm  ({time.time() - t0:.0f} s)')
    out = dict(config=asdict(base), baseline=S, per_throw=[{k: v for k, v in r.items()} for r in res])
    if not args.quick:
        out['prediction_check'] = {f'sigma {1000 * sg:.0f} mm': prediction_check(sg, base.fps) for sg in (0.003, 0.006, 0.010, 0.015)}
        for k, v in out['prediction_check'].items():
            print(f'  predictor, {k}: catch-point error 200 ms out: toss median {v["toss"][0]:.2f} cm, p90 {v["toss"][1]:.2f} cm; '
                  f'fast median {v["fast"][0]:.2f} cm, p90 {v["fast"][1]:.2f} cm')
    if args.quick:
        json.dump(out, open(os.path.join(HERE, 'results_catch_quick.json'), 'w'), indent=1)
        return
    # fast-throw set: launch speed uniform 5-9 m/s
    fast_cfg = replace(base, throw_set='fast')
    res_fast = run_batch(fast_cfg, args.n, args.workers)
    SF = summarize(res_fast)
    print(fmt_summary('fast set (5-9 m/s)', SF))
    print('  by ball speed:', ', '.join(f'{b["lo"]}-{b["hi"]} m/s: {100 * b["catch_rate"]:.0f}% (n={b["n"]})' for b in SF['by_speed_fine'] if b['n']))
    print('  peak torque / peak  (p95):', np.round(SF['peak_tau_frac_p95'], 2), ' pre-contact p95:', np.round(SF['peak_tau_pre_p95'], 2))
    out['fast'] = SF
    out['fast_per_throw'] = res_fast
    out['fast_whatif'] = {'fast set, same first throws (reference)': summarize(res_fast[:args.n_sens])}
    print(fmt_summary('  fast set, first %d throws' % args.n_sens, out['fast_whatif']['fast set, same first throws (reference)']))
    for name, cfg in [('fast set, all actuator torques x1.5', replace(fast_cfg, torque_scale=1.5)),
                      ('fast set, all actuator torques x0.5', replace(fast_cfg, torque_scale=0.5)),
                      ('fast set, alpha 0.5', replace(fast_cfg, alpha=0.5)),
                      ('fast set, cushion 150 mm', replace(fast_cfg, cushion=0.15))]:
        s_ = summarize(run_batch(cfg, args.n_sens, args.workers))
        out['fast_whatif'][name] = s_
        print(fmt_summary('  ' + name, s_))
    sweeps = {}
    ns = args.n_sens
    plan = [('latency', [0.015, 0.020, 0.030, 0.050, 0.080]), ('sigma', [0.003, 0.006, 0.010, 0.015]),
            ('alpha', [0.0, 0.3, 0.4, 0.5, 0.6]), ('cushion', [0.05, 0.10, 0.15]), ('cup_cor', [0.3, 0.5, 0.7])]
    for key, vals in plan:
        sweeps[key] = []
        for v in vals:
            cfg = replace(base, **{key: v})
            # the base value reuses the first ns baseline throws (same seeds -> identical runs)
            s = summarize(res[:ns]) if getattr(base, key) == v and ns <= args.n else summarize(run_batch(cfg, ns, args.workers))
            sweeps[key].append((v, s))
            print(fmt_summary(f'  {key} = {v}', s))
    extras = {}
    for name, cfg in [('PD + gravity comp only (no inertial feed-forward)', replace(base, ff='gravity')),
                      ('PD bandwidth x0.5', replace(base, bw_scale=0.5)),
                      ('all actuator torques x0.5', replace(base, torque_scale=0.5)),
                      ('closing-speed target 2.5 m/s instead of alpha', replace(base, rel_target=2.5)),
                      ('cup axis tilted 30% toward vertical (beta 0.3)', replace(base, beta=0.3))]:
        s = summarize(run_batch(cfg, ns, args.workers))
        extras[name] = s
        print(fmt_summary('  ' + name, s))
    out['sweeps'] = {k: [(v, s) for v, s in lst] for k, lst in sweeps.items()}
    out['extras'] = extras
    # typical catch for the figures: the caught throw closest to the median speed
    caught = [(i, r) for i, r in enumerate(res) if r['caught']]
    if caught:
        med = np.median([r['speed'] for _, r in caught])
        i_ex = min(caught, key=lambda ir: abs(ir[1]['speed'] - med))[0]
        sim = Sim(base)
        rng = np.random.default_rng([base.seed, i_ex])
        thr = make_throw(rng, base.throw_set, base.fps)
        ex = sim.run(thr, np.random.default_rng([base.seed, i_ex, 7]), record=True)
        fig_traces(ex, os.path.join(HERE, 'fig_catch_torques.png'), sim.peak_m)
        tc = ex['t_contact'] or thr['T']
        marks = [tc - 0.30, tc - 0.15, tc - 0.05, tc, tc + 0.10, tc + 0.45]
        p = os.path.join(HERE, 'fig_catch_filmstrip.png')
        if filmstrip(sim.m, ex['rec'], p, marks):
            label_strip(p, [f't = {m - tc:+.2f} s' for m in marks])
        out['example'] = {k: v for k, v in ex.items() if k != 'rec'}
        out['example']['index'] = i_ex
    fig_sensitivity(sweeps, os.path.join(HERE, 'fig_catch_sensitivity.png'))
    fig_outcomes(S, SF, os.path.join(HERE, 'fig_catch_outcomes.png'))
    json.dump(out, open(os.path.join(HERE, 'results_catch.json'), 'w'), indent=1, default=float)
    print(f'done in {time.time() - t0:.0f} s')


def fig_outcomes(S, SF, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.6))
    bins = [b for b in SF['by_speed_fine'] if b['n']]
    x = np.arange(len(bins))
    vals = [100 * b['catch_rate'] for b in bins]
    axs[0].bar(x, vals, 0.6, color=COL[0])
    for xi, b, v in zip(x, bins, vals):
        axs[0].text(xi, v + 2, f'{v:.0f}%', ha='center', fontsize=9, color=INK)
        axs[0].text(xi, 4, f'n={b["n"]}', ha='center', fontsize=8, color='white')
    axs[0].set_xticks(x, [f'{b["lo"]}-{b["hi"]}' for b in bins])
    axs[0].set_xlabel('Ball launch speed (m/s), fast-throw set')
    axs[0].set_ylabel('Catch rate (%)')
    axs[0].set_ylim(0, 110)
    style(axs[0])
    axs[0].grid(False, axis='x')
    j = np.arange(6)
    p95 = 100 * np.array(S['peak_tau_frac_p95'])
    pre = 100 * np.array(S['peak_tau_pre_p95'])
    w95 = 100 * np.array(S['peak_w_frac_p95'])
    axs[1].bar(j - 0.27, pre, 0.26, color=COL[2], label='torque before contact, p95')
    axs[1].bar(j, p95, 0.26, color=COL[0], label='torque incl. cushion, p95')
    axs[1].bar(j + 0.27, w95, 0.26, color=COL[1], label='speed, p95 (% of no-load)')
    axs[1].set_xticks(j, ['J1', 'J2', 'J3\n(RS02)', 'J4', 'J5', 'J6'])
    axs[1].axhline(100, color=INK2, lw=1, ls='--')
    axs[1].set_ylabel('% of actuator peak / no-load')
    axs[1].set_ylim(0, 110)
    axs[1].legend(fontsize=8, frameon=False, loc='upper right')
    style(axs[1])
    axs[1].grid(False, axis='x')
    axs[1].set_title('Actuator use, baseline tosses', fontsize=10, color=INK, loc='left')
    axs[0].set_title('Catch rate vs throw speed', fontsize=10, color=INK, loc='left')
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    main()
