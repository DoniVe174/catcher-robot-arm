"""Stage 3 what-if: the 3-axis catcher (J1-J3 only, cup fixed to the forearm).

In stage 3 there is no wrist: J4 is a printed blank (roll = 0) and the cup sits on a
printed mount at a fixed pitch. This script reuses the full catch simulation but swaps
the IK for a position-only solver with J4 = 0 and J5 frozen at the mount angle, so the
cup's attitude simply follows the forearm. It sweeps the mount angle and reports the
catch rate for each, which sets the angle of the printed stage 3 cup mount.

Caveat: the MuJoCo model still contains the wrist motors' mass (about 0.7 kg at the
end of the forearm); stage 3 is lighter, so torque use here is conservative.

Run:  python stage3_sim.py [--n 100] [--angles 0,15,30,45,60]
Writes results_stage3.json and fig_stage3.png.
"""
import argparse, json, math, os, time
import numpy as np
import arm
import catch_sim as CS
from dataclasses import replace

HERE = os.path.dirname(os.path.abspath(__file__))
Q5_FIXED = [0.0]   # radians; set per run before the worker pool forks


def ik3(C, a, q_ref, lo=arm.LO, hi=arm.HI):
    """Position-only IK: catch point C with J4 = 0 and J5 = Q5_FIXED[0]. `a` is ignored."""
    q5 = Q5_FIXED[0]
    dx, dz = arm.L2 + arm.LC * math.cos(q5), -arm.LC * math.sin(q5)
    Le, dl = math.hypot(dx, dz), math.atan2(dz, dx)
    best, bcost = None, 1e9
    rxy, z = math.hypot(C[0], C[1]), C[2] - arm.H_S
    L1 = arm.L1
    for side in (1, -1):
        q1 = math.atan2(C[1], C[0]) if side > 0 else math.atan2(-C[1], -C[0])
        r = side * rxy
        c2 = (r * r + z * z - L1 * L1 - Le * Le) / (2 * L1 * Le)
        if abs(c2) > 1:
            continue
        for s in (1, -1):
            th2 = s * math.acos(c2)
            th1 = math.atan2(z, r) - math.atan2(Le * math.sin(th2), L1 + Le * math.cos(th2))
            q2 = math.pi / 2 - th1
            q3 = -th2 - math.pi / 2 + dl
            q2 = (q2 + math.pi) % (2 * math.pi) - math.pi
            q3 = (q3 + math.pi) % (2 * math.pi) - math.pi
            if q3 > hi[2] and q3 - 2 * math.pi >= lo[2]:
                q3 -= 2 * math.pi
            q = np.array([q1, q2, q3, 0.0, q5, q_ref[5]])
            if np.any(q[:5] < lo[:5]) or np.any(q[:5] > hi[:5]):
                continue
            if q5 > 90 * arm.D2R and q3 > 40 * arm.D2R:
                continue
            cost = np.sum(np.array([1.5, 2.0, 1.5]) * (q[:3] - q_ref[:3]) ** 2)
            if cost < bcost:
                best, bcost = q, cost
    return best


_IK_FULL = arm.ik


def ik4(C, a, q_ref, lo=arm.LO, hi=arm.HI):
    """J1-J3 plus J5 pitch, J4 held at 0: the tool axis can only tilt inside the arm's vertical
    plane, so aim it along the projection of the wanted axis `a` onto that plane."""
    yaw = math.atan2(C[1], C[0])
    n = np.array([-math.sin(yaw), math.cos(yaw), 0.0])       # normal of the arm's vertical plane
    ap = a - np.dot(a, n) * n
    if np.linalg.norm(ap) < 1e-6:
        return None
    lo4, hi4 = lo.copy(), hi.copy()
    lo4[3], hi4[3] = -0.02, 0.02
    qr = np.array(q_ref, float).copy()
    qr[3] = 0.0
    for k in range(3):     # the wrist offset moves C off the plane through J1 slightly: re-project
        q = _IK_FULL(C, ap / np.linalg.norm(ap), qr, lo4, hi4)
        if q is None:
            return None
        yaw = q[0]
        n = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
        ap = a - np.dot(a, n) * n
    return q


def self_test():
    rng = np.random.default_rng(0)
    worst = 0.0
    for q5d in (0, -30, -60):
        Q5_FIXED[0] = q5d * arm.D2R
        for _ in range(200):
            q = np.array([rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-2.5, 0.8), 0, Q5_FIXED[0], 0])
            C, _a = arm.fk_np(q)
            qs = ik3(C, None, q)
            if qs is None:
                continue
            worst = max(worst, float(np.linalg.norm(arm.fk_np(qs)[0] - C)))
    assert worst < 1e-6, worst
    return worst


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=100)
    ap.add_argument('--angles', default='0,15,30,45,60', help='cup mount pitch, degrees mouth-up from the forearm axis')
    ap.add_argument('--mode', default='fixed', choices=['fixed', 'pitch'],
                    help="fixed: J1-J3 and a fixed cup mount; pitch: J1-J3 plus J5 (wrist pitch), J4 held at 0")
    ap.add_argument('--betas', default='0', help='pitch mode only: cup tilt toward vertical, comma list')
    ap.add_argument('--alphas', default='0.4', help='cup speed / ball speed at contact, comma list')
    ap.add_argument('--plot-only', action='store_true')
    ap.add_argument('--workers', type=int, default=os.cpu_count() or 1)
    args = ap.parse_args()
    if args.plot_only:
        return plot()
    print('ik3 self-test, worst FK error:', self_test())
    solver = ik3 if args.mode == 'fixed' else ik4
    arm.ik = solver                    # every planner call now uses the reduced solver
    CS.arm.ik = solver
    if args.mode == 'pitch':
        args.angles = '35'             # only sets the ready pose; J5 then moves
    betas = [float(x) for x in args.betas.split(',')] if args.mode == 'pitch' else [0.0]
    t0 = time.time()
    out = {}
    for ang in [float(x) for x in args.angles.split(',')]:
        q5 = -ang * arm.D2R            # J5 negative = mouth up (arm.fk_np)
        Q5_FIXED[0] = q5
        arm.POSES['ready'] = [0, -10, 15, 0, -ang, 0]
        for tset in ('toss', 'fast'):
          for al in [float(x) for x in args.alphas.split(',')]:
           for be in betas:
            cfg = replace(CS.Cfg(), tilt_up=(args.mode == 'pitch'), beta=be, throw_set=tset, alpha=al)
            s = CS.summarize(CS.run_batch(cfg, args.n, args.workers))
            key = (f'{tset}, mount {ang:.0f} deg, alpha {al}' if args.mode == 'fixed'
                   else f'{tset}, J1-J3 + J5, alpha {al}, beta {be}')
            out[key] = dict(mode=args.mode, angle=ang, set=tset, alpha=al, beta=be, catch_rate=s['catch_rate'], outcomes=s['outcomes'],
                            peak_tau_frac_p95=s['peak_tau_frac_p95'], by_speed_fine=s['by_speed_fine'])
            print(f'{key}: {100 * s["catch_rate"]:.0f}%  {s["outcomes"]}  torque p95/peak {np.round(s["peak_tau_frac_p95"][:3], 2)}', flush=True)
    json.dump(out, open(os.path.join(HERE, f'results_stage3_{args.mode}.json'), 'w'), indent=1, default=float)
    print(f'done in {time.time() - t0:.0f} s')
    plot()


FULL_ARM = dict(toss=0.995, fast=0.92)      # sim/RESULTS.md, recommended settings (beta 0.3), all six joints


def plot():
    """Left: best catch rate at each fixed-cup angle (over the alphas tried).
    Right: the three ways to build stage 3/4, best setting of each."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fx = json.load(open(os.path.join(HERE, 'results_stage3_fixed.json')))
    pp = os.path.join(HERE, 'results_stage3_pitch.json')
    pt = json.load(open(pp)) if os.path.exists(pp) else {}
    INK, MUTED, COL = '#1b1f2a', '#5b6170', dict(toss='#2878e0', fast='#ff6a1a')
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.8), dpi=150, gridspec_kw=dict(width_ratios=[1.15, 1]))
    best_fixed = {}
    for tset, mk, ls in (('toss', 'o', '-'), ('fast', 's', '--')):
        angs = sorted({v['angle'] for v in fx.values()})
        ys = [100 * max(v['catch_rate'] for v in fx.values() if v['set'] == tset and v['angle'] == a) for a in angs]
        best_fixed[tset] = max(ys)
        a1.plot(angs, ys, ls, marker=mk, ms=6, lw=2, color=COL[tset], label=f'{tset} throws')
        k = int(np.argmax(ys))
        a1.annotate(f'{ys[k]:.0f}%', (angs[k], ys[k]), xytext=(0, 7), textcoords='offset points', ha='center', fontsize=9, color=INK)
        a1.annotate(tset, (angs[-1], ys[-1]), xytext=(6, 0), textcoords='offset points', va='center', fontsize=9, color=INK)
    a1.set_xlabel('Fixed cup angle, mouth up from the forearm (deg)', color=INK)
    a1.set_ylabel('Catch rate (%)', color=INK)
    a1.set_title('Cup fixed to the forearm: best of each angle', fontsize=10, color=INK)
    a1.set_xlim(-5, 103)
    groups = [('Fixed cup\n(best angle)', best_fixed)]
    if pt:
        groups.append(('+ J5 wrist\npitch', {t: 100 * max(v['catch_rate'] for v in pt.values() if v['set'] == t) for t in ('toss', 'fast')}))
    groups.append(('Full arm\n(stage 4)', {t: 100 * FULL_ARM[t] for t in ('toss', 'fast')}))
    w = 0.36
    for gi, (name, vals) in enumerate(groups):
        for ti, tset in enumerate(('toss', 'fast')):
            x = gi + (ti - 0.5) * (w + 0.03)
            a2.bar(x, vals[tset], w, color=COL[tset], edgecolor='white', linewidth=2, label=f'{tset} throws' if gi == 0 else None)
            a2.annotate((f'{vals[tset]:.1f}%' if vals[tset] > 99 else f'{vals[tset]:.0f}%'), (x, vals[tset]), xytext=(0, 3), textcoords='offset points', ha='center', fontsize=9, color=INK)
    a2.set_xticks(range(len(groups)), [g[0] for g in groups], color=INK, fontsize=9)
    a2.set_title('Three ways to build it', fontsize=10, color=INK)
    a2.legend(frameon=False, fontsize=9, loc='upper left')
    for a in (a1, a2):
        a.set_ylim(0, 108)
        a.grid(axis='y', alpha=.25)
        a.tick_params(colors=MUTED)
        for s_ in ('top', 'right'):
            a.spines[s_].set_visible(False)
        for s_ in ('left', 'bottom'):
            a.spines[s_].set_color('#c9ccd3')
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, 'fig_stage3.png'))


if __name__ == '__main__':
    main()
