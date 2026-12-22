"""Catch simulation: noisy cameras -> trajectory fit -> intercept planner -> motor-limited torque control."""
import math
import numpy as np
import mujoco
from model import build_xml, PEAK, RATED, NOLOAD

D = math.pi / 180
G = 9.81
DRAG = 0.5 * 1.2 * 0.55 * math.pi * 0.033**2 / 0.058      # tennis ball, Cd 0.55
CAM = np.array([-0.3, 0, 0.6])
SEED = np.array([0, -35, 45, 0, -45, 0]) * D
LO = np.array([-165, -110, -175, -170, -100, -170]) * D
HI = np.array([165, 110, 55, 170, 100, 170]) * D


def min_jerk(a, va, aa, b, vb, T):
    """Quintic from (pos, vel, acc) to (pos, vel, 0) in T seconds; returns coefficient rows."""
    T = max(T, 1e-3); d = b - a - va*T - aa*T*T/2; e = vb - va - aa*T; f = -aa
    return np.array([a, va, aa/2, (10*d - 4*e*T + f*T*T/2)/T**3, (-15*d + 7*e*T - f*T*T)/T**4,
                     (6*d - 3*e*T + f*T*T/2)/T**5])


def poly(c, t):
    p = np.array([1, t, t**2, t**3, t**4, t**5]); v = np.array([0, 1, 2*t, 3*t**2, 4*t**3, 5*t**4])
    a = np.array([0, 0, 2, 6*t, 12*t**2, 20*t**3])
    return p @ c, v @ c, a @ c


class Kin:
    """The controller's own model of the arm (nominal masses, no ball)."""
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_string(build_xml(ball=False)); self.d = mujoco.MjData(self.m)
        self.m.dof_frictionloss[:] = 0
        self.m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
        self.s = self.m.site("cup").id; self.jp = np.zeros((3, 6)); self.jr = np.zeros((3, 6))

    def fk(self, q, jac=False):
        self.d.qpos[:] = q; mujoco.mj_kinematics(self.m, self.d)
        if jac:
            mujoco.mj_comPos(self.m, self.d); mujoco.mj_jacSite(self.m, self.d, self.jp, self.jr, self.s)
        return self.d.site_xpos[self.s].copy(), self.d.site_xmat[self.s].reshape(3, 3)[:, 0].copy()

    def ik(self, q, p, axis, n=25, wdir=0.12):
        """Cup centre to p (hard), mouth toward axis (soft)."""
        q = q.copy()
        for _ in range(n):
            x, a = self.fk(q, True)
            e = np.r_[p - x, wdir*np.cross(a, axis)]
            J = np.r_[self.jp, wdir*self.jr]; J[:, 5] = 0
            W = np.diag([1, 1, 1, .5, 1, 1.])
            step = W @ J.T @ np.linalg.solve(J @ W @ J.T + 2e-4*np.eye(6), e)
            q = np.clip(q + np.clip(step, -.35, .35), LO, HI)
            if np.abs(step).max() < 1e-3: break
        x, a = self.fk(q)
        return q, np.linalg.norm(p - x), math.acos(np.clip(a @ axis, -1, 1))

    def qvel_for(self, q, v):
        self.fk(q, True); J = np.r_[self.jp, .12*self.jr]; J[:, 5] = 0
        return J.T @ np.linalg.solve(J @ J.T + 1e-3*np.eye(6), np.r_[v, 0, 0, 0])

    def motor_torque(self, q, v, a):
        self.d.qpos[:] = q; self.d.qvel[:] = v; self.d.qacc[:] = a
        mujoco.mj_inverse(self.m, self.d); t = self.d.qfrc_inverse.copy()
        t[2] /= 2; t[1] -= t[2]                     # belt coupling: J3's motor also pushes on J2
        return t


def fly(p, v, dt, n):
    P = np.empty((n+1, 3)); V = np.empty((n+1, 3)); P[0], V[0] = p, v; g = np.array([0, 0, -G])
    for i in range(n):
        a = g - DRAG*np.linalg.norm(V[i])*V[i]
        V[i+1] = V[i] + a*dt; P[i+1] = P[i] + V[i]*dt + a*dt*dt/2
    return P, V


class Tracker:
    """120 fps stereo pair. Least-squares parabola, gravity fixed, drag corrected."""
    def __init__(self, rng, noise=1.0, latency=0.025):
        self.rng, self.k, self.lat = rng, noise, latency; self.z = []; self.T = []
        self.bias = rng.normal(0, .004, 3)*noise     # leftover calibration error, constant over a throw

    def see(self, t, p):
        r = np.linalg.norm(p - CAM)
        s = np.array([max(.002, .008*(r/3)**2), max(.0015, .003*r/3), max(.0015, .003*r/3)])*self.k
        self.T.append(t); self.z.append((p + self.bias + self.rng.normal(0, 1, 3)*s, s))

    def fit(self, now):
        n = sum(t <= now - self.lat for t in self.T)
        if n < 8: return None
        T = np.array(self.T[:n]); t0 = T[0]; t = T - t0
        Z = np.array([z[0] for z in self.z[:n]]); S = np.maximum(np.array([z[1] for z in self.z[:n]]), 1e-4)
        corr = np.zeros_like(Z); corr[:, 2] = -G*t*t/2; est = None
        for it in range(3):
            A = np.c_[np.ones(n), t]; x = np.empty((2, 3))
            for k in range(3):
                w = 1/S[:, k]; x[:, k] = np.linalg.lstsq(A*w[:, None], (Z[:, k]-corr[:, k])*w, rcond=None)[0]
            est = x
            if it < 2:
                m = int(round(t[-1]*240)) + 2; P, _ = fly(x[0], x[1], 1/240, m); tt = np.arange(m+1)/240
                dev = P - x[0] - x[1]*tt[:, None]
                corr = np.stack([np.interp(t, tt, dev[:, k]) for k in range(3)], 1)
        return t0, est[0], est[1]


class CatchSim:
    GIVE = 0.25            # cup speed at contact, as a fraction of ball speed (moves with the ball)

    def __init__(self, seed=0, noise=1.0, latency=0.025, mass_scale=1.0, foam=(.006, 1.0), friction_scale=1.0,
                 window=(.15, .15), torque_scale=1.0):
        self.m = mujoco.MjModel.from_xml_string(build_xml(True, mass_scale, foam, friction_scale))
        self.d = mujoco.MjData(self.m); self.kin = Kin(); self.noise, self.lat = noise, latency
        self.win, self.ts = window, torque_scale; self.cup = self.m.site("cup").id
        self.L = [self.m.body(f'L{k+1}').id for k in range(6)]
        self.home = self.kin.ik(SEED, np.array([.42, 0, .48]), np.array([.8, 0, .6]))[0]
        self.reset(seed)

    def reset(self, seed, target=None):
        self.seed = seed; rng = self.rng = np.random.default_rng(seed)
        mujoco.mj_resetData(self.m, self.d); self.d.qpos[:6] = self.home
        self.p0 = np.array([3.0, rng.uniform(-.15, .15), .4 + rng.uniform(-.1, .1)])
        self.target = np.array([.42, rng.uniform(-1, 1)*self.win[0], .48 + rng.uniform(-1, 1)*self.win[1]]) \
            if target is None else np.array(target, float)
        T = rng.uniform(.68, .78); self.v0 = (self.target-self.p0)/T + np.array([0, 0, G*T/2])
        for _ in range(4):                           # the thrower's aim allows for drag
            self.v0 += (self.target - fly(self.p0, self.v0, T/100, 100)[0][-1])/T
        self.d.qpos[6:9] = self.p0; self.d.qpos[9:13] = [1, 0, 0, 0]
        self.released = False; self.clear = 1.;  self.hold = .3                               # ball waits in the thrower's hand
        self.trk = Tracker(rng, self.noise, self.lat); self.nextframe = self.hold + .03
        self.c = min_jerk(self.home, np.zeros(6), np.zeros(6), self.home, np.zeros(6), 1.); self.ct = 0.; self.cT = 1.
        self.phase = "wait"; self.tc = None; self.qt = None; self.touch = None; self.pred = None; self.gap = None
        self.peak = np.zeros(6); self.speed = np.zeros(6); self.sat = np.zeros(6); self.steps = 0; self.sq = np.zeros(6)
        mujoco.mj_forward(self.m, self.d)

    def ref(self, t):
        q, v, a = poly(self.c, min(t - self.ct, self.cT))
        return (q, v, a) if t - self.ct < self.cT else (q, v*0, a*0)

    def plan(self, t):
        f = self.trk.fit(t)
        if f is None: return
        t0, p, v = f; dt = .005; P, V = fly(p, v, dt, 200); q, qd, qdd = self.ref(t)
        def option(i, seed, n):
            ax = -V[i]/np.linalg.norm(V[i]); qt, e, ang = self.kin.ik(seed, P[i], ax, n)
            if e > .006 or ang > .6: return None
            vt = self.kin.qvel_for(qt, self.GIVE*V[i]); c = min_jerk(q, qd, qdd, qt, vt, t0+i*dt-t)
            mv = max(np.abs(self.mspeed(poly(c, s*(t0+i*dt-t))[1])/NOLOAD).max() for s in (.3, .5, .7, 1))
            return mv + .3*ang + .4*abs(np.linalg.norm(P[i]-[0, 0, .147])-.52), i, qt, vt, c
        best = None
        if self.tc is not None:                      # refine: same instant, better ball estimate
            best = option(int(round((self.tc - t0)/dt)), self.qt, 6)
        if best is None or best[0] > 1.0:            # first plan, or the old catch point went bad: search again
            for i in range(0, 200, 3):
                if t0+i*dt < t+.15 or not (.1 < P[i, 2] < .85 and .2 < P[i, 0] < .65): continue
                o = option(i, self.home, 25)
                if o and (best is None or o[0] < best[0]): best = o
        if best is None or best[0] > 2.5: return
        _, i, self.qt, self.vt, self.c = best
        self.tc = t0+i*dt; self.ct = t; self.cT = self.tc-t; self.pred = P[i]; self.phase = "move"; self.path = P

    @staticmethod
    def mspeed(v):
        r = np.array(v, float); r[2] = v[1] + 2*v[2]; return r

    def step(self):
        d, m, t = self.d, self.m, self.d.time
        if t < self.hold:
            d.qpos[6:9] = self.p0; d.qvel[6:12] = 0
        elif not self.released:
            self.released = True; d.qpos[6:9] = self.p0; d.qvel[6:9] = self.v0; d.qvel[9:12] = 0
        if self.steps % 2 == 0:                      # 1 kHz control loop
            if t >= self.nextframe and self.phase in ("wait", "move"):
                self.trk.see(t, d.qpos[6:9]); self.nextframe += 1/120
                if self.tc is None or t < self.tc - .05: self.plan(t)
            if self.phase == "move" and t >= self.tc:
                self.phase = "secure"; q, v, _ = self.ref(self.tc-1e-9)
                self.gap = float(np.linalg.norm(d.site_xpos[self.cup] - d.qpos[6:9]))
                qh = self.qt.copy() + v*.05; qh[3] = 0; qh[4] = -80*D - qh[1] - qh[2]
                qh = np.clip(qh, LO, HI)
                T = max(.25, np.abs(self.mspeed(qh-q)/NOLOAD).max()*1.875/.6)
                self.c = min_jerk(q, v, np.zeros(6), qh, np.zeros(6), T); self.ct = self.tc; self.cT = T
            if self.phase == "throw" and t >= self.ct + self.cT: self.next_seg(t)
            if self.steps % 10 == 0: self.clear = min(self.clear, self.clearance())
            q, v, a = self.ref(t)
            acc = a + 3600*(q - d.qpos[:6]) + 120*(v - d.qvel[:6])
            u = self.kin.motor_torque(d.qpos[:6], d.qvel[:6], acc)
            w = self.mspeed(d.qvel[:6])
            # motoring torque falls in a straight line to zero at no-load speed; braking gets full peak
            lim = np.where(u*w > 0, PEAK*np.clip(1 - np.abs(w)/NOLOAD, 0, 1), PEAK)*self.ts
            self.sat += np.abs(u) > lim; d.ctrl[:] = np.clip(u, -lim, lim)
            self.peak = np.maximum(self.peak, np.abs(d.ctrl)); self.speed = np.maximum(self.speed, np.abs(w)); self.sq += d.ctrl**2
        vb = d.qvel[6:9]; d.qfrc_applied[6:9] = -.058*DRAG*np.linalg.norm(vb)*vb
        mujoco.mj_step(m, d); self.steps += 1

    def clearance(self):
        """Smallest gap (m) between the cup/wrist and the upper arm, shoulder motors or plywood. Simple round shapes."""
        d = self.d; R = d.xmat[self.L[5]].reshape(3, 3); w = d.xpos[self.L[5]]
        pts = [(w + R[:, 0]*.154, .068), (w + R[:, 0]*.080, .036), (w, .045)]
        a, b = d.xpos[self.L[1]], d.xpos[self.L[2]]; y = d.xmat[self.L[0]].reshape(3, 3)[:, 1]
        segs = [(a, b, .055), (a - .092*y, a + .104*y, .050)]
        out = min(p[2] - r for p, r in pts)
        for p, r in pts:
            for u, v, rr in segs:
                k = np.clip((p-u) @ (v-u) / ((v-u) @ (v-u)), 0, 1); out = min(out, np.linalg.norm(p-u-k*(v-u)) - r - rr)
        return out

    def start_throw(self, th, t):
        """th = wind-up J2 J3 J5, release J2 J3 J5 (deg), release speeds J2 J3 J5 (rad/s), swing time (s)."""
        q, _, _ = self.ref(t); yaw = math.atan2(self.p0[1], self.p0[0]); z = np.zeros(6)
        qa, qb, vb = z.copy(), z.copy(), z.copy(); ix = [1, 2, 4]
        qa[0] = qb[0] = yaw; qa[ix] = np.array(th[:3])*D; qb[ix] = np.array(th[3:6])*D; vb[ix] = th[6:9]
        T, Tc = th[9], .22
        self.segs = [(min_jerk(q, z, z, qa, z, .9), .9), (min_jerk(qa, z, z, qa, z, .15), .15), (min_jerk(qa, z, z, qb, vb, T), T),
                     (min_jerk(qb, vb, z, np.clip(qb + vb*Tc/2, LO, HI), z, Tc), Tc), None]
        self.phase = "throw"; self.land = None; self.vrel = None; self.next_seg(t)

    def next_seg(self, t):
        s = self.segs.pop(0)
        if s is None:
            q = self.ref(1e9)[0]; s = (min_jerk(q, np.zeros(6), np.zeros(6), self.home, np.zeros(6), .8), .8); self.phase = "done"
        self.c, self.cT = s; self.ct = t
        if len(self.segs) == 2: self.pk0 = self.peak.copy(); self.peak[:] = 0; self.speed[:] = 0; self.sat[:] = 0

    def in_cup(self):
        r = self.d.site_xmat[self.cup].reshape(3, 3).T @ (self.d.qpos[6:9] - self.d.site_xpos[self.cup])
        return -.06 < r[0] < .045 and math.hypot(r[1], r[2]) < .05

    def throw(self, th):
        """Throw the held ball back; returns where it crosses the thrower's position."""
        self.start_throw(th, self.d.time); t0 = self.d.time; x0 = self.p0[0]; prev = None; lost = False
        while self.d.time < t0 + 3.2:
            self.step(); p = self.d.qpos[6:9]
            if len(self.segs) > 2 and not self.in_cup(): lost = True; break
            if self.vrel is None and len(self.segs) <= 2 and not self.in_cup(): self.vrel = self.d.qvel[6:9].copy()
            if p[2] < -.7 or p[0] >= x0: break
        p = self.d.qpos[6:9]
        return dict(lost=lost, x=float(p[0]), y=float(p[1]-self.p0[1]), z=float(p[2]), vrel=self.vrel,
                    peak=self.peak.copy(), speed=self.speed.copy(), sat=self.sat*.001, clear=self.clear)

    def run(self, T=2.2, throw=None):
        while self.d.time < T: self.step()
        if throw is not None and self.in_cup():
            pk, sp, sa = self.peak.copy(), self.speed.copy(), self.sat.copy(); ok = True
            thrown = self.throw(throw); self.peak, self.speed, self.sat = pk, sp, sa
        else: ok, thrown = bool(self.in_cup()), None
        return dict(seed=self.seed, caught=ok, thrown=thrown, clear=self.clear, planned=self.tc is not None, gap=self.gap,
                    peak=self.peak.copy(), speed=self.speed.copy(), sat=self.sat*.001, rms=np.sqrt(self.sq/(self.steps/2)))


import json, os
_f = os.path.join(os.path.dirname(os.path.abspath(__file__)), "throw.json")
HERE_THROW = json.load(open(_f))["th"] if os.path.exists(_f) else None
