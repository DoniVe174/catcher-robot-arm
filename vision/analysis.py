#!/usr/bin/env python3
"""
Numbers behind DESIGN.md. Everything is computed from the same camera/ballistics code that
tracker.py uses, so the design document and the software agree.

    python analysis.py design      # geometry, triangulation error, blur, light, USB, sync -> out/
    python analysis.py sweep       # Monte Carlo prediction-error sweeps (runs tracker.py --sim)
    python analysis.py report      # merge everything into out/analysis.json and print tables
"""
import json
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tracker as T  # noqa: E402

OUT = os.path.join(HERE, 'out')
SENSOR_W_MM, SENSOR_H_MM = 1280 * 0.003, 800 * 0.003     # OV9281/OV9782 active 1280x800, 3 um


def fov(f_mm):
    return (2 * math.degrees(math.atan(SENSOR_W_MM / 2 / f_mm)),
            2 * math.degrees(math.atan(SENSOR_H_MM / 2 / f_mm)))


def nominal_throws():
    """Three representative paths: flat/fast (0.5 s), typical (0.65 s), high lob (0.8 s)."""
    out = []
    for (rel, tgt, Tf) in [((3.0, 0.0, 0.9), (T.X_CATCH, 0.0, 0.45), 0.50),
                           ((3.0, 0.1, 0.7), (T.X_CATCH, -0.1, 0.45), 0.65),
                           ((3.0, 0.0, 1.0), (T.X_CATCH, 0.0, 0.55), 0.80)]:
        rel = np.array(rel); tgt = np.array(tgt)
        v0 = (tgt - rel) / Tf - 0.5 * T.G * Tf
        for _ in range(8):
            ts, X, V = T.simulate_truth(rel, v0, T.CD_NOM, 0, (1, 0, 0), Tf, h=0.001)
            v0 = v0 + (tgt - X[-1]) / Tf
        ts, X, V = T.simulate_truth(rel, v0, T.CD_NOM, 0, (1, 0, 0), Tf, h=0.001)
        out.append(dict(T=Tf, ts=ts, X=X, V=V, v0=v0, speed0=float(np.linalg.norm(v0))))
    return out


def tri_sigma(cams, P, sig_px):
    """1-sigma 3-D error ellipsoid (sqrt eigenvalues, m) and depth-direction sigma at P for
    isotropic centroid noise sig_px in both cameras."""
    n = []
    for c in cams:
        Pc = c.to_cam(P)[0]
        n.append(Pc[:2] / Pc[2])
    X, C = T.triangulate_cov(cams, n, [sig_px, sig_px])
    ev = np.sqrt(np.maximum(np.linalg.eigvalsh(C), 0))
    mid = 0.5 * (cams[0].center + cams[1].center)
    ray = (P - mid) / np.linalg.norm(P - mid)
    return ev, float(math.sqrt(ray @ C @ ray)), float(math.sqrt(np.trace(C)))


def coverage(cams, throws, fps=100):
    res = []
    for th in throws:
        ts = np.arange(0, th['T'], 1 / fps)
        P = np.array([[np.interp(t, th['ts'], th['X'][:, i]) for i in range(3)] for t in ts])
        vis = np.ones(len(ts), bool)
        for c in cams:
            uv, z = c.project(P)
            vis &= c.in_view(uv, z, margin=15)
        res.append(dict(T=th['T'], frac=float(vis.mean()),
                        first=float(ts[vis][0]) if vis.any() else None,
                        last_before_arrival=float(th['T'] - ts[vis][-1]) if vis.any() else None))
    return res


def mc_coverage(cams, n=300, seed=3, fps=100):
    rng = np.random.default_rng(seed)
    fr, gap, first = [], [], []
    for _ in range(n):
        rel = np.array([rng.uniform(2.6, 3.2), rng.uniform(-0.3, 0.3), rng.uniform(0.3, 1.1)])
        tgt = np.array([T.X_CATCH, rng.uniform(-0.3, 0.3), rng.uniform(0.25, 0.65)])
        Tf = rng.uniform(0.5, 0.8)
        v0 = (tgt - rel) / Tf - 0.5 * T.G * Tf
        ts = np.arange(0, Tf, 1 / fps)
        P = rel + np.outer(ts, v0) + 0.5 * np.outer(ts ** 2, T.G)   # drag irrelevant for FOV
        vis = np.ones(len(ts), bool)
        for c in cams:
            uv, z = c.project(P)
            vis &= c.in_view(uv, z, margin=15)
        fr.append(vis.mean())
        if vis.any():
            first.append(ts[vis][0])
            # longest invisible stretch in the middle of the flight
            inv = ~vis
            run = best = 0
            for v in inv:
                run = run + 1 if v else 0
                best = max(best, run)
            gap.append(best / fps)
    return dict(frac_median=float(np.median(fr)), frac_p10=float(np.percentile(fr, 10)),
                first_seen_median_ms=float(np.median(first) * 1000),
                longest_gap_p90_ms=float(np.percentile(gap, 90) * 1000),
                frac_fully_visible=float(np.mean(np.array(fr) > 0.99)))


def design():
    os.makedirs(OUT, exist_ok=True)
    R = {}
    # ---------------------------------------------------------------- lens / FOV
    R['lens'] = {f'{f} mm': dict(hfov_deg=round(fov(f)[0], 1), vfov_deg=round(fov(f)[1], 1),
                                 f_px=round(f / 0.003, 1)) for f in (2.1, 2.8, 3.6, 4.0, 6.0)}
    throws = nominal_throws()
    R['nominal_throws'] = [dict(T=t['T'], speed0=round(t['speed0'], 2),
                                apex_z=round(float(t['X'][:, 2].max()), 2),
                                arrival_speed=round(float(np.linalg.norm(t['V'][-1])), 2)) for t in throws]
    # ---------------------------------------------------------------- placement study
    place = {}
    for name, kw in {
        'index.html (B=0.30, 1.0 m behind, 0.95 m high, pitch -10)': dict(center=(-1.0, 0, 0.95), baseline=0.30, pitch=-10, converge=2.5),
        'chosen (B=0.45, 1.2 m behind, 1.0 m high, pitch -6)': dict(center=(-1.2, 0, 1.0), baseline=0.45, pitch=-6, converge=2.6),
        'B=0.60, same place': dict(center=(-1.2, 0, 1.0), baseline=0.60, pitch=-6, converge=2.6),
        '0.6 m behind, 0.9 m high, pitch -12': dict(center=(-0.6, 0, 0.9), baseline=0.45, pitch=-12, converge=2.4),
        '3.6 mm lens, chosen place': dict(center=(-1.2, 0, 1.0), baseline=0.45, pitch=-6, converge=2.6, f_px=3.6e-3 / 3e-6),
        'parallel axes (no toe-in)': dict(center=(-1.2, 0, 1.0), baseline=0.45, pitch=-6, converge=0),
    }.items():
        cams, rig = T.make_rig(**kw)
        cov = mc_coverage(cams)
        # error at release (3 m from J1), mid-flight and the catch point
        pts = {'release (x=3.0,z=0.8)': np.array([3.0, 0, 0.8]), 'mid (x=1.6,z=1.2)': np.array([1.6, 0, 1.2]),
               'catch (x=0.3,z=0.45)': np.array([T.X_CATCH, 0, 0.45])}
        err = {k: round(tri_sigma(cams, p, 0.25)[1] * 1000, 1) for k, p in pts.items()}
        place[name] = dict(coverage=cov, depth_sigma_mm_at_0p25px=err, toe_in_deg=round(rig['toe_in_deg'], 2))
    R['placement'] = place
    # ---------------------------------------------------------------- triangulation error table
    cams, rig = T.make_rig()
    R['rig'] = {k: (list(v) if isinstance(v, tuple) else v) for k, v in rig.items()}
    R['rig']['cam_centres'] = [c.center.round(3).tolist() for c in cams]
    th = throws[1]
    dist = []
    tab = []
    mid = 0.5 * (cams[0].center + cams[1].center)
    for t in np.linspace(0, th['T'], 14):
        P = np.array([np.interp(t, th['ts'], th['X'][:, i]) for i in range(3)])
        Z = float(np.linalg.norm(P - mid))
        row = dict(t=round(float(t), 3), x=round(float(P[0]), 2), z=round(float(P[2]), 2), range_m=round(Z, 2))
        for s in (0.1, 0.25, 1, 4, 8):
            row[f'depth_mm_{s}px'] = round(tri_sigma(cams, P, s / math.sqrt(2))[1] * 1000, 1)
            # NB: s is the *disparity* error; per-camera centroid sigma = s/sqrt(2)
        row['lateral_mm_0.25px'] = round(float(tri_sigma(cams, P, 0.25 / math.sqrt(2))[0][0] * 1000), 2)
        tab.append(row)
        dist.append(Z)
    R['triangulation_vs_flight'] = tab
    R['triangulation_formula'] = 'sigma_Z = Z^2 / (f_px * B) * sigma_d  (f_px=933, B=0.45 m)'
    # ---------------------------------------------------------------- motion blur
    blur = {}
    for th in throws:
        ts = np.arange(0, th['T'], 0.002)
        P = np.array([[np.interp(t, th['ts'], th['X'][:, i]) for i in range(3)] for t in ts])
        uv, z = cams[0].project(P)
        sp = np.linalg.norm(np.diff(uv, axis=0), axis=1) / 0.002 / 1000   # px per ms
        r_px = cams[0].f * T.BALL_D / 2 / z
        ok = cams[0].in_view(uv, z)[1:]
        blur[f"T={th['T']}s"] = dict(img_speed_px_per_ms_median=round(float(np.median(sp[ok])), 2),
                                    img_speed_px_per_ms_max=round(float(np.max(sp[ok])), 2),
                                    ball_diam_px_min=round(float(2 * r_px.min()), 1),
                                    ball_diam_px_max=round(float(2 * r_px[1:][ok].max()), 1),
                                    world_speed_max=round(float(np.linalg.norm(th['V'], axis=1).max()), 2))
    vmax = max(b['img_speed_px_per_ms_max'] for b in blur.values())
    vmed = np.median([b['img_speed_px_per_ms_median'] for b in blur.values()])
    R['motion_blur'] = dict(per_throw=blur, blur_px_by_exposure={
        f'{e} ms': dict(typical=round(vmed * e, 1), worst=round(vmax * e, 1)) for e in (0.25, 0.5, 1, 2, 4, 8.3)})
    # ---------------------------------------------------------------- light
    # Photon budget. Lambertian scene, image-plane illuminance E_i = E rho T / (4 N^2).
    # ~1.0e16 photons/(s m^2 lux) for a white LED (400-700 nm); 3 um pixel.
    def electrons(E, t, rho, qe, N=2.8, Tl=0.9):
        return E * rho * Tl / (4 * N * N) * 1.0e16 * 9e-12 * t * qe
    light = {}
    for E in (300, 800, 1500, 3000, 6000):
        light[f'{E} lux'] = {f'{t * 1000:g} ms': dict(
            ball_e_mono=round(electrons(E, t, 0.6, 0.55)), ball_e_colour_G=round(electrons(E, t, 0.6, 0.35)),
            black_backdrop_e=round(electrons(E, t, 0.04, 0.55))) for t in (0.0005, 0.001, 0.002)}
    R['light'] = dict(model='E_img = E*rho*T/(4N^2); 1e16 photons/(s m^2 lux); N=2.8 (datasheet); '
                            'QE assumed 0.55 mono / 0.35 colour-G (not published by OmniVision for visible)',
                      table=light,
                      photographic_check='ISO100, f/2.8, 1/1000 s needs ~19,600 lux for mid-grey; at '
                                         'gain x8 (~ISO800) ~2,450 lux; a rho=0.6 ball needs ~1/3 of that')
    # ---------------------------------------------------------------- USB bandwidth
    R['usb'] = {
        'raw_8bit_1280x800@100': round(1280 * 800 * 100 / 1e6, 1),
        'raw_8bit_1280x800@120': round(1280 * 800 * 120 / 1e6, 1),
        'yuy2_1280x800@100': round(1280 * 800 * 2 * 100 / 1e6, 1),
        'mjpeg_1280x800@100_at_80kB': round(80e3 * 100 / 1e6, 1),
        'mjpeg_640x480@100_at_25kB': round(25e3 * 100 / 1e6, 1),
        'usb2_hs_iso_max_per_endpoint_MBps': round(3 * 1024 * 8000 / 1e6, 2),
        'usb2_hs_periodic_limit_MBps': round(0.8 * 60, 1),
        'units': 'MB/s',
    }
    # ---------------------------------------------------------------- synchronisation
    R['sync'] = sync_study(cams, throws)
    with open(os.path.join(OUT, 'design_numbers.json'), 'w') as fh:
        json.dump(R, fh, indent=1)
    plots(R, cams, throws)
    print(json.dumps({k: R[k] for k in ('lens', 'rig', 'placement', 'motion_blur', 'usb', 'sync')}, indent=1))
    return R


def sync_study(cams, throws, fps=100):
    """Error from pairing unsynchronised frames, and what interpolation leaves."""
    rng = np.random.default_rng(5)
    period = 1 / fps
    res = {}
    for method in ('nearest', 'linear', 'quadratic'):
        errs = []
        for th in throws:
            def pos(t):
                return np.array([np.interp(t, th['ts'], th['X'][:, i]) for i in range(3)])
            for _ in range(60):
                off = rng.uniform(0, period)
                tA = rng.uniform(0.05, th['T'] - 0.05)
                # camera B frames around tA (B lags by off)
                tb = np.array([tA - 2 * period + off, tA - period + off, tA + off, tA + period + off])
                nB = []
                for t in tb:
                    Pc = cams[1].to_cam(pos(t))[0]; nB.append(Pc[:2] / Pc[2])
                nB = np.array(nB)
                if method == 'nearest':
                    j = np.argmin(np.abs(tb - tA)); ni = nB[j]
                elif method == 'linear':
                    j = np.searchsorted(tb, tA); a = (tA - tb[j - 1]) / (tb[j] - tb[j - 1])
                    ni = nB[j - 1] + a * (nB[j] - nB[j - 1])
                else:
                    c = np.polyfit(tb[1:4] - tA, nB[1:4], 2); ni = c[-1]
                PcA = cams[0].to_cam(pos(tA))[0]
                X = T.triangulate(cams, [PcA[:2] / PcA[2], ni])
                errs.append(np.linalg.norm(X - pos(tA)))
        e = np.array(errs) * 1000
        res[method] = dict(median_mm=round(float(np.median(e)), 2), p95_mm=round(float(np.percentile(e, 95)), 2),
                           max_mm=round(float(e.max()), 2))
    # timestamp jitter sensitivity: v * sigma_t
    vmax = max(float(np.linalg.norm(t['V'], axis=1).max()) for t in throws)
    res['timestamp_jitter'] = {f'{j} ms': round(vmax * j, 1) for j in (0.1, 0.3, 1.0)}
    res['timestamp_jitter_units'] = 'mm of along-track error at the fastest ball speed'
    return res


def plots(R, cams, throws):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    tab = R['triangulation_vs_flight']
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.3))
    rng_ = [r['range_m'] for r in tab]
    for s, c in zip((0.1, 0.25, 1, 4, 8), ('#1a9e5c', '#1240e0', '#ff6a1a', '#b0306a', '#3a3f52')):
        ax[0].semilogy(rng_, [r[f'depth_mm_{s}px'] for r in tab], 'o-', color=c, ms=3, label=f'{s} px disparity error')
    ax[0].axhline(10, color='grey', ls=':', lw=0.8)
    ax[0].set_xlabel('range from rig [m] (typical 0.65 s throw, release -> catch)')
    ax[0].set_ylabel('1-sigma depth error [mm]'); ax[0].grid(alpha=0.3, which='both'); ax[0].legend(fontsize=8, frameon=False)
    ax[0].set_title('Triangulation error, B=0.45 m, f=2.8 mm (933 px)', fontsize=10)
    # side view of the scene
    for th in throws:
        ax[1].plot(th['X'][:, 0], th['X'][:, 2], lw=1.5, label=f"T={th['T']} s")
    for c in cams:
        C = c.center
        for (u, v) in ((640, 0), (640, 799)):
            n = np.linalg.inv(c.K) @ np.array([u, v, 1.0])
            d = c.R.T @ n
            d = d / np.linalg.norm(d)
            ax[1].plot([C[0], C[0] + 5.5 * d[0]], [C[2], C[2] + 5.5 * d[2]], color='#9aa', lw=0.8)
        ax[1].plot(C[0], C[2], 's', color='k')
    ax[1].add_patch(plt.Rectangle((-0.225, -0.018), 0.45, 0.018, color='#c8a060'))
    ax[1].add_patch(plt.Circle((0, 0.147), 0.692, fill=False, ls='--', color='#ff6a1a', lw=0.8))
    ax[1].axvline(T.X_CATCH, color='#ff6a1a', lw=0.8); ax[1].text(T.X_CATCH + 0.03, -0.6, 'catch plane', fontsize=8, color='#ff6a1a')
    ax[1].axhline(T.FLOOR_Z, color='k', lw=1); ax[1].text(2.4, T.FLOOR_Z + 0.04, 'floor', fontsize=8)
    ax[1].set_xlim(-1.6, 3.6); ax[1].set_ylim(-0.85, 2.0); ax[1].set_aspect('equal')
    ax[1].set_xlabel('x [m] (toward thrower)'); ax[1].set_ylabel('z above plywood [m]')
    ax[1].set_title('Side view: rig, vertical FOV, robot reach, throws', fontsize=10); ax[1].legend(fontsize=8, frameon=False)
    # blur
    ex = [0.25, 0.5, 1, 2, 4]
    b = R['motion_blur']['blur_px_by_exposure']
    ax[2].plot(ex, [b[f'{e} ms']['typical'] for e in ex], 'o-', color='#1240e0', label='typical')
    ax[2].plot(ex, [b[f'{e} ms']['worst'] for e in ex], 's-', color='#ff6a1a', label='worst (near the catch)')
    ax[2].axhline(2, color='grey', ls=':', lw=0.8); ax[2].text(0.3, 2.3, '2 px', fontsize=8)
    ax[2].set_xlabel('exposure [ms]'); ax[2].set_ylabel('motion blur [px]'); ax[2].grid(alpha=0.3)
    ax[2].set_title('Motion blur of the ball in the image', fontsize=10); ax[2].legend(frameon=False, fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, 'design_analysis.png'), dpi=130)
    print('wrote out/design_analysis.png')


SWEEPS = {
    'headline_meas': [],
    'baseline_0.30': ['--baseline', '0.30'],
    'baseline_0.60': ['--baseline', '0.60'],
    'fps_120': ['--fps', '120'],
    'hw_sync': ['--sync'],
    'fit_tri': ['--fit', 'tri'],
    'no_accel_term': ['--sig-a', '0'],
    'accel_prior_0.6': ['--sig-a', '0.6'],
    'cd_wrong_0.45': ['--model-cd', '0.45'],
    'noise_0.15px': ['--meas-px', '0.15'],
    'noise_0.6px': ['--meas-px', '0.6'],
    'noise_1.0px': ['--meas-px', '1.0'],
    'perfect_calib': ['--no-calib-error'],
    'latency_+20ms': ['--extra-latency-ms', '21'],
}


def sweep(n=150, jobs=4, only=None):
    os.makedirs(os.path.join(OUT, 'sweeps'), exist_ok=True)
    procs = []
    names = [k for k in SWEEPS if not only or k in only]
    py = sys.executable
    for name in names:
        out = os.path.join(OUT, 'sweeps', f'{name}.json')
        cmd = [py, os.path.join(HERE, 'tracker.py'), '--sim', '--sim-level', 'meas', '--throws', str(n),
               '--seed', '11', '--out', out] + SWEEPS[name]
        while len([p for p in procs if p.poll() is None]) >= jobs:
            import time; time.sleep(1)
        print('start', name)
        procs.append(subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT))
    for p in procs:
        p.wait()
    report()


def report():
    rows = {}
    d = os.path.join(OUT, 'sweeps')
    for name in list(SWEEPS) + ['image_level_headline', 'image_level_mono']:
        f = os.path.join(d, f'{name}.json')
        if not os.path.exists(f):
            continue
        s = json.load(open(f))['summary']
        by = {r['tba_s']: r for r in s['by_time_before_arrival']}
        rows[name] = {f'{int(b * 1000)}ms': (round(by[b]['err_median_cm'], 1), round(by[b]['err_p90_cm'], 1))
                      for b in (0.35, 0.25, 0.20, 0.15, 0.10) if by.get(b, {}).get('n')}
    print('\nMonte Carlo sweeps (measurement-level): median / p90 intercept error [cm]')
    print(f"{'config':18s}" + ''.join(f'{k:>14s}' for k in ('350ms', '250ms', '200ms', '150ms', '100ms')))
    for name, r in rows.items():
        print(f'{name:18s}' + ''.join(f"{r.get(k, ('-', '-'))[0]:>7}/{r.get(k, ('-', '-'))[1]:<6}"
                                      for k in ('350ms', '250ms', '200ms', '150ms', '100ms')))
    with open(os.path.join(OUT, 'sweeps_summary.json'), 'w') as fh:
        json.dump(rows, fh, indent=1)


if __name__ == '__main__':
    cmd = sys.argv[1] if len(sys.argv) > 1 else 'design'
    if cmd == 'design':
        design()
    elif cmd == 'sweep':
        sweep(n=int(sys.argv[2]) if len(sys.argv) > 2 else 150)
    elif cmd == 'report':
        report()
