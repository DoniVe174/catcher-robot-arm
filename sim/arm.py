"""Shared model, kinematics, actuator limits and controller for the Catcher simulations."""
import math, os
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
import gen_model as GM

D2R = math.pi / 180
JN = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']
H_S, L1, L2 = GM.H_S, GM.L_UA, GM.L_FA
LC = GM.X_CUP0 + GM.X_REST          # wrist (J5) axis -> catch point (ball rest centre) along the tool axis
POSES = {  # arm3d.js, degrees
    'home': [0, 0, 0, 0, 0, 0], 'ready': [0, -10, 15, 0, -35, 0], 'catch': [22, 22, -32, 0, -28, 0],
    'wind': [-20, -45, 58, 0, -100, 0], 'release': [0, 35, -58, 0, -22, 0],
}
# Joint-equivalent limits (J3 = RS02 through the 2:1 belt: 34 N m, 21.5 rad/s). Used by the planners only.
PEAK = np.array([GM.ACT[j]['peak'] for j in JN])
RATED = np.array([GM.ACT[j]['rated'] for j in JN])
WNL = np.array([GM.ACT[j]['w_nl'] for j in JN])
# Motor-side limits: what each actuator actually sees (J3 = the RS02 itself: 17 N m peak, 6 rated, 43 rad/s).
PEAK_M, RATED_M, WNL_M = PEAK.copy(), RATED.copy(), WNL.copy()
PEAK_M[2], RATED_M[2], WNL_M[2] = GM.J3_BELT['peak'], GM.J3_BELT['rated'], GM.J3_BELT['w_nl']
# Actuator -> joint map. Generalised joint torque Q = B @ u for motor commands u; motor speed = B.T @ qd.
# Column 3 is the belt: the RS02 torque u3 gives 2*u3 at the elbow and u3 at the shoulder (motor angle = q2 + 2 q3).
B_ACT = np.eye(6)
B_ACT[1, 2], B_ACT[2, 2] = 1.0, GM.J3_BELT['ratio']
B_INV = np.linalg.inv(B_ACT)
# Torque-speed envelope (EST shape): full peak torque up to W_KNEE, then falling linearly to zero at the
# no-load speed when motoring (back-EMF limit at 48 V). The knee at 0.77 * no-load comes from the RS03 data
# (rated 20 N m at 180 rpm, 195 rpm no-load -> the voltage line crosses 60 N m at ~0.77 of no-load).
W_KNEE = 0.77 * WNL
W_KNEE_M = 0.77 * WNL_M
LO = np.array([-170, -115, -180, -180, -105, -1e9]) * D2R
HI = np.array([170, 115, 60, 180, 105, 1e9]) * D2R


def load(xml_path=None, **build_kw):
    if build_kw:
        m = mujoco.MjModel.from_xml_string(GM.build(**build_kw))
    else:
        m = mujoco.MjModel.from_xml_path(xml_path or os.path.join(HERE, 'catcher.xml'))
    return m


def torque_limit(tau, w, peak=None):
    """Clip MOTOR torques u to each actuator's envelope at MOTOR speed w. Returns (u, saturated_mask)."""
    peak = PEAK_M if peak is None else peak
    motoring = tau * w > 0
    aw = np.abs(w)
    env = np.where(motoring, peak * np.clip((WNL_M - aw) / (WNL_M - W_KNEE_M), 0.0, 1.0), peak)
    out = np.clip(tau, -env, env)
    return out, np.abs(out) < np.abs(tau) - 1e-9


def actuate(Q, qd, peak=None):
    """Joint torques Q wanted by the controller -> motor commands, clipped to the envelopes.

    Returns (u, sat, w_m): motor torques to send (the MJCF actuators are motor-side), saturation mask, motor speeds."""
    w_m = B_ACT.T @ qd
    u, sat = torque_limit(B_INV @ Q, w_m, peak)
    return u, sat, w_m


# ------------------------------------------------------------------ kinematics
def fk_np(q):
    """Catch point position and tool axis for joint vector q (6,) -- analytic, matches MuJoCo."""
    q1, q2, q3, q4, q5 = q[:5]
    phi = q2 + q3
    Rz = np.array([[math.cos(q1), -math.sin(q1), 0], [math.sin(q1), math.cos(q1), 0], [0, 0, 1]])
    Ry = np.array([[math.cos(phi), 0, math.sin(phi)], [0, 1, 0], [-math.sin(phi), 0, math.cos(phi)]])
    R = Rz @ Ry
    elbow = Rz @ np.array([L1 * math.sin(q2), 0, H_S + L1 * math.cos(q2)])
    wrist = elbow + R @ np.array([L2, 0, 0])
    a_loc = np.array([math.cos(q5), math.sin(q5) * math.sin(q4), -math.sin(q5) * math.cos(q4)])
    a = R @ a_loc
    return wrist + LC * a, a


def ik(C, a, q_ref, lo=LO, hi=HI):
    """Analytic IK for catch point C (3,) and tool axis a (3,) -> best q (6,) near q_ref, or None.

    J1 yaw, J2/J3 planar 2-link to the wrist centre W = C - LC*a, J4/J5 orient the tool axis.
    Tries both J1 branches (facing / reaching over the back), both elbow branches and both J5 signs."""
    a = a / np.linalg.norm(a)
    W = C - LC * a
    best, bcost = None, 1e9
    rxy = math.hypot(W[0], W[1])
    z = W[2] - H_S
    for side in (1, -1):
        q1 = math.atan2(W[1], W[0]) if side > 0 else math.atan2(-W[1], -W[0])
        r = side * rxy
        c2 = (r * r + z * z - L1 * L1 - L2 * L2) / (2 * L1 * L2)
        if abs(c2) > 1:
            continue
        for s in (1, -1):
            th2 = s * math.acos(c2)
            th1 = math.atan2(z, r) - math.atan2(L2 * math.sin(th2), L1 + L2 * math.cos(th2))
            q2 = math.pi / 2 - th1
            q3 = -th2 - math.pi / 2
            q2 = (q2 + math.pi) % (2 * math.pi) - math.pi
            q3 = (q3 + math.pi) % (2 * math.pi) - math.pi
            if q3 > hi[2] and q3 - 2 * math.pi >= lo[2]:
                q3 -= 2 * math.pi
            phi = q2 + q3
            Rz = np.array([[math.cos(q1), -math.sin(q1), 0], [math.sin(q1), math.cos(q1), 0], [0, 0, 1]])
            Ry = np.array([[math.cos(phi), 0, math.sin(phi)], [0, 1, 0], [-math.sin(phi), 0, math.cos(phi)]])
            al = (Rz @ Ry).T @ a
            c5 = max(-1.0, min(1.0, al[0]))
            for s5 in (1, -1):
                q5 = s5 * math.acos(c5)
                sn = math.sin(q5)
                if abs(sn) < 0.05:          # wrist singularity: J4 is free, keep it where it is
                    q4 = q_ref[3]
                else:
                    q4 = math.atan2(al[1] / sn, -al[2] / sn)
                q4 = q_ref[3] + ((q4 - q_ref[3] + math.pi) % (2 * math.pi) - math.pi)
                q = np.array([q1, q2, q3, q4, q5, q_ref[5]])
                if np.any(q[:5] < lo[:5]) or np.any(q[:5] > hi[:5]):
                    continue
                if q5 > 90 * D2R and q3 > 40 * D2R:      # cup hits the shoulder (joint_limits.json)
                    continue
                # weight big joints more: they are the slow ones
                cost = np.sum(np.array([1.5, 2.0, 1.5, 0.3, 0.3]) * (q[:5] - q_ref[:5]) ** 2)
                if cost < bcost:
                    best, bcost = q, cost
    return best


class Kin:
    """MuJoCo-side helpers on a scratch MjData (arm only)."""

    def __init__(self, m):
        self.m = m
        self.d = mujoco.MjData(m)
        self.sid = m.site('catch').id
        self.jp = np.zeros((3, m.nv))
        self.jr = np.zeros((3, m.nv))
        self.nb = 6   # arm dofs come first

    def site(self, q):
        self.d.qpos[:6] = q
        mujoco.mj_kinematics(self.m, self.d)
        return self.d.site_xpos[self.sid].copy(), self.d.site_xmat[self.sid].reshape(3, 3)[:, 0].copy()

    def jac(self, q):
        self.d.qpos[:6] = q
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        mujoco.mj_jacSite(self.m, self.d, self.jp, self.jr, self.sid)
        return self.jp[:, :6].copy(), self.jr[:, :6].copy()

    def inverse(self, q, qd, qdd):
        """Inverse dynamics torque (arm only, ball ignored): M qdd + c(q, qd) + g(q) + armature, damping."""
        self.d.qpos[:6] = q
        self.d.qvel[:6] = qd
        self.d.qacc[:] = 0
        self.d.qacc[:6] = qdd
        self.d.qvel[6:] = 0
        mujoco.mj_inverse(self.m, self.d)
        return self.d.qfrc_inverse[:6].copy()

    def mass_diag(self, q):
        self.d.qpos[:6] = q
        mujoco.mj_forward(self.m, self.d)
        M = np.zeros((self.m.nv, self.m.nv))
        mujoco.mj_fullM(self.m, self.d, M)
        return np.diag(M)[:6].copy(), M[:6, :6].copy()


# ------------------------------------------------------------------ trajectories
def quintic(q0, v0, a0, q1, v1, a1, T):
    """Coefficients (6, n) of a per-joint quintic from (q0,v0,a0) to (q1,v1,a1) over T."""
    T = max(T, 1e-3)
    c0, c1, c2 = q0, v0, a0 / 2
    h = q1 - q0 - v0 * T - a0 * T * T / 2
    hv = v1 - v0 - a0 * T
    ha = a1 - a0
    c3 = (10 * h - 4 * hv * T + ha * T * T / 2) / T ** 3
    c4 = (-15 * h + 7 * hv * T - ha * T * T) / T ** 4
    c5 = (6 * h - 3 * hv * T + ha * T * T / 2) / T ** 5
    return np.array([c0, c1, c2, c3, c4, c5])


def quintic_eval(C, t):
    p = C[0] + t * (C[1] + t * (C[2] + t * (C[3] + t * (C[4] + t * C[5]))))
    v = C[1] + t * (2 * C[2] + t * (3 * C[3] + t * (4 * C[4] + t * 5 * C[5])))
    a = 2 * C[2] + t * (6 * C[3] + t * (12 * C[4] + t * 20 * C[5]))
    return p, v, a


# ------------------------------------------------------------------ ball aerodynamics
RHO, CD = 1.2, 0.55                      # air density, tennis-ball drag coefficient (EST, Re ~ 1e5)
K_DRAG = RHO * CD * math.pi * GM.R_BALL ** 2 / (2 * GM.M_BALL)    # 1/m: a_drag = -K |v| v
GVEC = np.array([0, 0, -9.81])


def ballistic(p0, v0, T, dt=0.002, k=K_DRAG):
    """Integrate a drag + gravity trajectory (RK2). Returns times, positions, velocities."""
    n = int(round(T / dt)) + 1
    P = np.zeros((n, 3))
    V = np.zeros((n, 3))
    P[0], V[0] = p0, v0
    p, v = np.array(p0, float), np.array(v0, float)
    for i in range(1, n):
        a1 = GVEC - k * np.linalg.norm(v) * v
        vm = v + a1 * dt / 2
        a2 = GVEC - k * np.linalg.norm(vm) * vm
        p = p + vm * dt
        v = v + a2 * dt
        P[i], V[i] = p, v
    return np.arange(n) * dt, P, V
