#!/usr/bin/env python3
"""
Stereo + hand-eye calibration for the Catcher vision rig (ChArUco, OpenCV >= 4.7).

    python calibrate.py board   [--paper poster|a2|a3|letter]   # print-ready PNG of the ChArUco board
    python calibrate.py capture --cams 0 2          # save still image pairs to calib/pairs/
    python calibrate.py stereo  [--pairs calib/pairs] # intrinsics + extrinsics -> calib/stereo.json
    python calibrate.py handeye --points calib/handeye.csv   # camera -> robot, updates stereo.json
    python calibrate.py handeye-live --cams 0 2     # step the arm through poses, ball in the cup seat
    python calibrate.py check                       # residuals of an existing calibration
    python calibrate.py selftest                    # synthetic end-to-end test, no hardware

The output JSON is what tracker.py --calib reads:
    image_size, K1, D1, K2, D2, R, T (X2 = R X1 + T, metres), T_world_cam1 (4x4, camera-1 -> robot),
    rms_*, board, n_views, date.
"""
import argparse
import csv
import datetime
import glob
import json
import math
import os
import sys
import time

import numpy as np
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

# Default board: 11 x 8 squares of 50 mm, 37 mm 5x5 markers -> 550 x 400 mm (fits a 24 x 18 in
# foam-board poster or A2).
# At 2.5 m a square is ~19 px and a marker cell ~2 px on the 2.8 mm lens: still decodable.
BOARDS = {
    'poster': dict(squares=(11, 8), square=0.050, marker=0.037, dict='DICT_5X5_100', paper_mm=(610, 457)),  # 24x18 in
    'a2': dict(squares=(11, 8), square=0.050, marker=0.037, dict='DICT_5X5_100', paper_mm=(594, 420)),
    'a3': dict(squares=(9, 6), square=0.042, marker=0.031, dict='DICT_5X5_100', paper_mm=(420, 297)),
    'letter': dict(squares=(8, 6), square=0.030, marker=0.022, dict='DICT_5X5_100', paper_mm=(279, 216)),
}


def make_board(spec):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, spec['dict']))
    b = cv2.aruco.CharucoBoard(tuple(spec['squares']), spec['square'], spec['marker'], d)
    b.setLegacyPattern(False)
    return b


def detector(board):
    params = cv2.aruco.CharucoParameters()
    dp = cv2.aruco.DetectorParameters()
    dp.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.CharucoDetector(board, params, dp)


def detect(det, img):
    g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    cc, ci, mc, mi = det.detectBoard(g)
    if ci is None or len(ci) < 6:
        return None, None
    return cc.reshape(-1, 2), ci.ravel()


# ----------------------------------------------------------------------------- board
def cmd_board(a):
    spec = BOARDS[a.paper]
    b = make_board(spec)
    dpi = a.dpi
    px_per_m = dpi / 0.0254
    W = int(round(spec['squares'][0] * spec['square'] * px_per_m))
    H = int(round(spec['squares'][1] * spec['square'] * px_per_m))
    img = b.generateImage((W, H), marginSize=0, borderBits=1)
    pw, ph = [int(round(x / 25.4 * dpi)) for x in spec['paper_mm']]
    page = np.full((ph, pw), 255, np.uint8)
    y0, x0 = (ph - H) // 2, (pw - W) // 2
    page[y0:y0 + H, x0:x0 + W] = img
    label = (f"Catcher ChArUco {spec['squares'][0]}x{spec['squares'][1]}  square {spec['square'] * 1000:.0f} mm  "
             f"marker {spec['marker'] * 1000:.0f} mm  {spec['dict']}  print at 100% ({dpi} dpi), "
             f"then MEASURE the square size and pass --square")
    cv2.putText(page, label, (x0, min(ph - 10, y0 + H + int(0.25 * dpi))), cv2.FONT_HERSHEY_SIMPLEX,
                dpi / 300 * 0.9, 0, max(1, dpi // 150), cv2.LINE_AA)
    os.makedirs(os.path.join(HERE, 'calib'), exist_ok=True)
    out = a.out or os.path.join(HERE, 'calib', f'charuco_{a.paper}.png')
    cv2.imwrite(out, page)
    json.dump(spec, open(out.replace('.png', '.json'), 'w'), indent=1)
    print(f'wrote {out} ({pw}x{ph} px = {spec["paper_mm"][0]}x{spec["paper_mm"][1]} mm at {dpi} dpi)')


# ----------------------------------------------------------------------------- capture
def cmd_capture(a):
    """Free-running cameras are not synchronised, so a pair is saved only when the board has
    been still (corner motion < 0.3 px over 4 consecutive frames in both cameras)."""
    spec = dict(BOARDS[a.paper]); b = make_board(spec); det = detector(b)
    os.makedirs(a.pairs, exist_ok=True)
    caps = []
    for idx in a.cams:
        c = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        c.set(cv2.CAP_PROP_FRAME_WIDTH, 1280); c.set(cv2.CAP_PROP_FRAME_HEIGHT, 800)
        c.set(cv2.CAP_PROP_FPS, 30)
        c.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1); c.set(cv2.CAP_PROP_EXPOSURE, a.exposure_100us)
        caps.append(c)
    hist = [[], []]
    saved = len(glob.glob(os.path.join(a.pairs, 'cam0_*.png')))
    last_centres = []
    gui = not a.headless
    print(f'hold the board still in view of both cameras; target {a.count} pairs; q to quit')
    while saved < a.count:
        imgs = []
        for c in caps:
            ok, im = c.read()
            imgs.append(im if ok else None)
        if any(i is None for i in imgs):
            continue
        res = [detect(det, im) for im in imgs]
        still = True
        for k in range(2):
            cc, ci = res[k]
            hist[k] = (hist[k] + [(cc, ci)])[-4:]
            if cc is None or len(hist[k]) < 4 or any(h[0] is None or len(h[1]) != len(ci) or
                                                     np.any(h[1] != ci) for h in hist[k]):
                still = False
            elif max(np.abs(h[0] - cc).max() for h in hist[k]) > 0.3:
                still = False
        if still and min(len(res[0][1]), len(res[1][1])) >= 12:
            cen = np.concatenate([res[0][0].mean(0), res[1][0].mean(0)])
            if all(np.linalg.norm(cen - c0) > 60 for c0 in last_centres[-50:]):
                for k in range(2):
                    cv2.imwrite(os.path.join(a.pairs, f'cam{k}_{saved:03d}.png'), imgs[k])
                last_centres.append(cen); saved += 1
                print(f'saved pair {saved}/{a.count}: {len(res[0][1])} + {len(res[1][1])} corners')
        if gui:
            try:
                vis = []
                for k in range(2):
                    v = imgs[k].copy()
                    if res[k][0] is not None:
                        for p in res[k][0]:
                            cv2.circle(v, (int(p[0]), int(p[1])), 3, (0, 255, 0), -1)
                    vis.append(cv2.resize(v, (640, 400)))
                cv2.imshow('calib (q quits)', np.hstack(vis))
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
            except cv2.error:
                gui = False
    for c in caps:
        c.release()


# ----------------------------------------------------------------------------- stereo
def calibrate_pairs(files0, files1, spec, image_size=None, verbose=True):
    b = make_board(spec); det = detector(b)
    obj_all = b.getChessboardCorners()                   # (N,3) by corner id
    per = [[], []]
    pairs = []
    for f0, f1 in zip(files0, files1):
        im = [cv2.imread(f, cv2.IMREAD_GRAYSCALE) for f in (f0, f1)]
        if image_size is None:
            image_size = (im[0].shape[1], im[0].shape[0])
        r = [detect(det, x) for x in im]
        for k in range(2):
            if r[k][0] is not None and len(r[k][1]) >= 8:
                per[k].append((obj_all[r[k][1]].astype(np.float32), r[k][0].astype(np.float32)))
        if r[0][0] is not None and r[1][0] is not None:
            common = np.intersect1d(r[0][1], r[1][1])
            if len(common) >= 8:
                i0 = [int(np.nonzero(r[0][1] == c)[0][0]) for c in common]
                i1 = [int(np.nonzero(r[1][1] == c)[0][0]) for c in common]
                pairs.append((obj_all[common].astype(np.float32), r[0][0][i0].astype(np.float32),
                              r[1][0][i1].astype(np.float32), f0))
    if verbose:
        print(f'views with board: cam0 {len(per[0])}, cam1 {len(per[1])}, common {len(pairs)}')
    flags = cv2.CALIB_RATIONAL_MODEL * 0                  # 5-parameter model is enough for <1% lens
    Ks, Ds, rms = [], [], []
    for k in range(2):
        obj = [p[0] for p in per[k]]; img = [p[1] for p in per[k]]
        r_, K, D, rv, tv = cv2.calibrateCamera(obj, img, image_size, None, None, flags=flags)
        # drop views with reprojection error > 3x median and refit once
        errs = []
        for o, i, r1, t1 in zip(obj, img, rv, tv):
            pr, _ = cv2.projectPoints(o, r1, t1, K, D)
            errs.append(np.sqrt(np.mean(np.sum((pr.reshape(-1, 2) - i) ** 2, 1))))
        keep = [j for j, e in enumerate(errs) if e < 3 * np.median(errs)]
        if len(keep) < len(obj):
            r_, K, D, rv, tv = cv2.calibrateCamera([obj[j] for j in keep], [img[j] for j in keep],
                                                   image_size, K, D, flags=flags | cv2.CALIB_USE_INTRINSIC_GUESS)
        Ks.append(K); Ds.append(D); rms.append(r_)
        if verbose:
            print(f'cam{k}: rms {r_:.3f} px, fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f} '
                  f'D {np.round(D.ravel(), 4).tolist()}')
    obj = [p[0] for p in pairs]; i0 = [p[1] for p in pairs]; i1 = [p[2] for p in pairs]
    crit = (cv2.TERM_CRITERIA_MAX_ITER + cv2.TERM_CRITERIA_EPS, 200, 1e-9)
    rs, K1, D1, K2, D2, R, T, E, F = cv2.stereoCalibrate(obj, i0, i1, Ks[0], Ds[0], Ks[1], Ds[1], image_size,
                                                         flags=cv2.CALIB_FIX_INTRINSIC, criteria=crit)
    # optional joint refinement of everything
    rs2, K1b, D1b, K2b, D2b, Rb, Tb, _, _ = cv2.stereoCalibrate(
        obj, i0, i1, K1, D1, K2, D2, image_size, flags=cv2.CALIB_USE_INTRINSIC_GUESS, criteria=crit)
    if rs2 < rs:
        rs, K1, D1, K2, D2, R, T = rs2, K1b, D1b, K2b, D2b, Rb, Tb
    if verbose:
        ang = np.degrees(np.linalg.norm(cv2.Rodrigues(R)[0]))
        print(f'stereo: rms {rs:.3f} px, baseline {np.linalg.norm(T) * 1000:.1f} mm, relative rotation {ang:.2f} deg')
    return dict(image_size=list(image_size), K1=K1.tolist(), D1=D1.ravel().tolist(), K2=K2.tolist(),
                D2=D2.ravel().tolist(), R=R.tolist(), T=T.ravel().tolist(), rms_cam1=rms[0], rms_cam2=rms[1],
                rms_stereo=rs, n_views=len(pairs), board=spec,
                date=datetime.datetime.now().isoformat(timespec='seconds'))


def cmd_stereo(a):
    spec = dict(BOARDS[a.paper])
    if a.square:
        scale = a.square / spec['square']
        spec['square'] = a.square; spec['marker'] *= scale
    f0 = sorted(glob.glob(os.path.join(a.pairs, 'cam0_*.png')))
    f1 = [f.replace('cam0_', 'cam1_') for f in f0]
    if len(f0) < 10:
        sys.exit(f'need >= 10 pairs in {a.pairs}, found {len(f0)}')
    c = calibrate_pairs(f0, f1, spec)
    if os.path.exists(a.out):                              # keep an existing hand-eye result
        old = json.load(open(a.out))
        if 'T_world_cam1' in old:
            c['T_world_cam1'] = old['T_world_cam1']
            print('kept T_world_cam1 from the previous file: re-run handeye if the rig moved')
    json.dump(c, open(a.out, 'w'), indent=1)
    print('wrote', a.out)


# ----------------------------------------------------------------------------- hand-eye
def kabsch(A, B):
    """Rigid R,t minimising |R A_i + t - B_i|.  A, B: (N,3)."""
    ca, cb = A.mean(0), B.mean(0)
    H = (A - ca).T @ (B - cb)
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, cb - R @ ca


def cams_in_cam1_frame(calib):
    """Cameras with camera 1 = world, for triangulating points in camera-1 coordinates."""
    import tracker as T
    c = dict(calib); c['T_world_cam1'] = np.eye(4).tolist()
    tmp = os.path.join(HERE, 'calib', '_tmp_cam1.json')
    json.dump(c, open(tmp, 'w'))
    cam1, cam2, _ = T.load_calibration(tmp)
    os.remove(tmp)
    return cam1, cam2


def solve_handeye(P_robot, P_cam1, verbose=True):
    R, t = kabsch(P_cam1, P_robot)
    res = (P_cam1 @ R.T + t) - P_robot
    e = np.linalg.norm(res, axis=1)
    keep = e < max(3 * np.median(e), 0.004)
    if keep.sum() >= 4 and keep.sum() < len(e):
        R, t = kabsch(P_cam1[keep], P_robot[keep])
        res = (P_cam1 @ R.T + t) - P_robot; e = np.linalg.norm(res, axis=1)
    Tm = np.eye(4); Tm[:3, :3] = R; Tm[:3, 3] = t
    if verbose:
        print(f'hand-eye: {len(e)} points, rms {np.sqrt(np.mean(e ** 2)) * 1000:.1f} mm, max {e.max() * 1000:.1f} mm, '
              f'used {int(keep.sum())}')
    return Tm, e


def cmd_handeye(a):
    """CSV columns: rx,ry,rz (robot frame, m: ball centre = FK(tool) + cup-seat offset, or a
    touched point) and EITHER cx,cy,cz (camera-1 frame, m) OR u1,v1,u2,v2 (pixels)."""
    calib = json.load(open(a.calib))
    cam1, cam2 = cams_in_cam1_frame(calib)
    import tracker as T
    Pr, Pc = [], []
    with open(a.points) as fh:
        for row in csv.DictReader(fh):
            Pr.append([float(row[k]) for k in ('rx', 'ry', 'rz')])
            if 'cx' in row and row['cx'] != '':
                Pc.append([float(row[k]) for k in ('cx', 'cy', 'cz')])
            else:
                n1 = cam1.undistort_norm([float(row['u1']), float(row['v1'])])[0]
                n2 = cam2.undistort_norm([float(row['u2']), float(row['v2'])])[0]
                Pc.append(T.triangulate([cam1, cam2], [n1, n2]))
    Tm, e = solve_handeye(np.array(Pr), np.array(Pc))
    calib['T_world_cam1'] = Tm.tolist()
    calib['handeye_rms_mm'] = float(np.sqrt(np.mean(e ** 2)) * 1000)
    json.dump(calib, open(a.calib, 'w'), indent=1)
    print('updated', a.calib)


def cmd_handeye_live(a):
    """Interactive: put the tennis ball in cup_ball_seat, jog the arm to >= 10 well-spread poses
    covering the catch volume; at each pose type the ball-centre robot coordinates (from your
    FK: tool flange -> cup floor -> +96.9 mm along the cup axis) and press Enter. The ball is
    detected in both cameras over 30 frames and triangulated."""
    import tracker as T
    calib = json.load(open(a.calib))
    cam1, cam2 = cams_in_cam1_frame(calib)
    caps = [cv2.VideoCapture(i, cv2.CAP_V4L2) for i in a.cams]
    for c in caps:
        c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        c.set(cv2.CAP_PROP_FRAME_WIDTH, 1280); c.set(cv2.CAP_PROP_FRAME_HEIGHT, 800)
    dets = [T.BallDetector(a.detector) for _ in caps]
    rows = []
    out_csv = a.points
    while True:
        s = input('robot x y z of ball centre in metres (blank = finish): ').strip()
        if not s:
            break
        r = [float(x) for x in s.replace(',', ' ').split()]
        uv = [[], []]
        for _ in range(30):
            for k, c in enumerate(caps):
                ok, im = c.read()
                d = dets[k].detect(im) if ok else None
                if d:
                    uv[k].append(d[:2])
        if min(len(uv[0]), len(uv[1])) < 10:
            print('ball not seen in both cameras; move and retry'); continue
        m = [np.median(np.array(u), 0) for u in uv]
        rows.append(dict(rx=r[0], ry=r[1], rz=r[2], u1=m[0][0], v1=m[0][1], u2=m[1][0], v2=m[1][1]))
        print(f'  pose {len(rows)}: u1v1 {m[0].round(2)}, u2v2 {m[1].round(2)}')
    with open(out_csv, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=['rx', 'ry', 'rz', 'u1', 'v1', 'u2', 'v2'])
        w.writeheader(); w.writerows(rows)
    print('wrote', out_csv)
    a.points = out_csv
    cmd_handeye(a)


def cmd_check(a):
    calib = json.load(open(a.calib))
    for k in ('rms_cam1', 'rms_cam2', 'rms_stereo', 'handeye_rms_mm', 'n_views', 'date'):
        print(f'{k:16s} {calib.get(k)}')
    T = np.array(calib['T']); print('baseline mm', np.linalg.norm(T) * 1000)


# ----------------------------------------------------------------------------- self-test
def render_board_view(board_img, board_size_m, cam_K, cam_D, R_bc, t_bc, size, rng, blur=0.6, noise=2.0):
    """Ray-trace a planar board (z=0 in board frame, x right, y down, origin top-left corner)
    into a distorted pinhole camera. R_bc, t_bc: board -> camera."""
    W, H = size
    uu, vv = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    pts = np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2)
    n = cv2.undistortPoints(pts, cam_K, cam_D).reshape(-1, 2)
    d = np.concatenate([n, np.ones((len(n), 1), np.float32)], 1)          # rays in camera frame
    # board plane: normal = R_bc[:,2], point t_bc
    nrm = R_bc[:, 2]
    s = (nrm @ t_bc) / (d @ nrm)
    P = d * s[:, None]                                                     # camera-frame points
    Pb = (P - t_bc) @ R_bc                                                 # board frame
    bw, bh = board_size_m
    hpx, wpx = board_img.shape
    mx = (Pb[:, 0] / bw * wpx).reshape(H, W).astype(np.float32)
    my = (Pb[:, 1] / bh * hpx).reshape(H, W).astype(np.float32)
    bad = (s <= 0).reshape(H, W)
    img = cv2.remap(board_img, mx, my, cv2.INTER_AREA if False else cv2.INTER_LINEAR,
                    borderMode=cv2.BORDER_CONSTANT, borderValue=150)
    img[bad] = 150
    img = cv2.GaussianBlur(img, (0, 0), blur)
    img = np.clip(img.astype(np.float32) * 0.8 + 25 + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    return img


def cmd_selftest(a):
    import tracker as T
    rng = np.random.default_rng(7)
    true_cams, rig = T.make_rig()
    spec = BOARDS['a2']
    b = make_board(spec)
    sq = spec['squares']
    bw, bh = sq[0] * spec['square'], sq[1] * spec['square']
    tex = b.generateImage((sq[0] * 120, sq[1] * 120), marginSize=0, borderBits=1)
    tmp = os.path.join(HERE, 'calib', 'selftest_pairs')
    os.makedirs(tmp, exist_ok=True)
    for f in glob.glob(os.path.join(tmp, '*.png')):
        os.remove(f)
    c1, c2 = true_cams
    mid = 0.5 * (c1.center + c2.center)
    n = 0
    tries = 0
    while n < a.n and tries < 400:
        tries += 1
        # board somewhere 1.0-3.0 m in front of the rig, tilted up to 40 deg
        dist = rng.uniform(0.8, 2.5)
        fwd = c1.R[2] + c2.R[2]; fwd /= np.linalg.norm(fwd)
        centre = mid + fwd * dist + np.array([0, rng.uniform(-0.5, 0.5) * dist * 0.6, rng.uniform(-0.3, 0.3) * dist * 0.5])
        # board axes: face the rig with random tilt
        # OpenCV board frame: x right, y down, z INTO the board (away from the viewer)
        zb = (centre - mid) / np.linalg.norm(centre - mid)
        ang = rng.normal(size=3) * math.radians(20)
        Rt, _ = cv2.Rodrigues(ang)
        zb = Rt @ zb
        xb = np.cross(zb, [0, 0, 1.0]); xb /= np.linalg.norm(xb)            # board x ~ horizontal, right
        yb = np.cross(zb, xb)                                                # down
        roll, _ = cv2.Rodrigues(zb * rng.uniform(-0.4, 0.4))
        Rwb = roll @ np.stack([xb, yb, zb], 1)                               # board -> world
        origin = centre - Rwb @ np.array([bw / 2, bh / 2, 0])
        imgs = []
        ok = True
        for cam in true_cams:
            R_bc = cam.R @ Rwb; t_bc = cam.R @ origin + cam.t
            corners_b = np.array([[0, 0, 0], [bw, 0, 0], [bw, bh, 0], [0, bh, 0]])
            uv, z = cam.project(corners_b @ Rwb.T + origin)
            if not np.all(cam.in_view(uv, z, margin=-200)):
                ok = False; break
            imgs.append(render_board_view(tex, (bw, bh), cam.K, cam.D, R_bc, t_bc, cam.size, rng))
        if not ok:
            continue
        for k in range(2):
            cv2.imwrite(os.path.join(tmp, f'cam{k}_{n:03d}.png'), imgs[k])
        n += 1
    print(f'rendered {n} synthetic pairs')
    f0 = sorted(glob.glob(os.path.join(tmp, 'cam0_*.png'))); f1 = [f.replace('cam0_', 'cam1_') for f in f0]
    c = calibrate_pairs(f0, f1, spec)
    # compare with truth
    R12 = c2.R @ c1.R.T; T12 = c2.t - R12 @ c1.t
    Rerr = np.degrees(np.linalg.norm(cv2.Rodrigues(np.array(c['R']) @ R12.T)[0]))
    Terr = np.linalg.norm(np.array(c['T']) - T12) * 1000
    ferr = [abs(c['K1'][0][0] / c1.K[0, 0] - 1) * 100, abs(c['K2'][0][0] / c2.K[0, 0] - 1) * 100]
    print(f'vs truth: f error {ferr[0]:.3f}% / {ferr[1]:.3f}%, principal point error '
          f'{abs(c["K1"][0][2] - c1.K[0, 2]):.2f},{abs(c["K1"][1][2] - c1.K[1, 2]):.2f} px, '
          f'stereo rotation error {Rerr:.4f} deg, translation error {Terr:.2f} mm')
    # hand-eye: 15 ball positions in the catch volume, 0.3 px detection noise, 0.5 mm FK noise
    Pw = np.column_stack([rng.uniform(0.1, 0.55, 15), rng.uniform(-0.35, 0.35, 15), rng.uniform(0.2, 0.75, 15)])
    calib_path = os.path.join(HERE, 'calib', 'selftest_stereo.json')
    json.dump(c, open(calib_path, 'w'), indent=1)
    cam1m, cam2m = cams_in_cam1_frame(c)
    Pc = []
    for P in Pw:
        uv1, _ = c1.project(P); uv2, _ = c2.project(P)
        n1 = cam1m.undistort_norm(uv1[0] + rng.normal(0, 0.3, 2))[0]
        n2 = cam2m.undistort_norm(uv2[0] + rng.normal(0, 0.3, 2))[0]
        Pc.append(T.triangulate([cam1m, cam2m], [n1, n2]))
    Tm, e = solve_handeye(Pw + rng.normal(0, 0.0005, Pw.shape), np.array(Pc))
    Ttrue = np.eye(4); Ttrue[:3, :3] = c1.R.T; Ttrue[:3, 3] = c1.center
    Re = np.degrees(np.linalg.norm(cv2.Rodrigues(Tm[:3, :3] @ Ttrue[:3, :3].T)[0]))
    te = np.linalg.norm(Tm[:3, 3] - Ttrue[:3, 3]) * 1000
    c['T_world_cam1'] = Tm.tolist(); c['handeye_rms_mm'] = float(np.sqrt(np.mean(e ** 2)) * 1000)
    json.dump(c, open(calib_path, 'w'), indent=1)
    # end-to-end: triangulate test points in the robot frame with the recovered calibration
    cam1w, cam2w, _ = T.load_calibration(calib_path)
    Pt = np.column_stack([rng.uniform(0.0, 3.0, 200), rng.uniform(-0.4, 0.4, 200), rng.uniform(0.2, 1.4, 200)])
    errs = []
    for P in Pt:
        uv1, _ = c1.project(P); uv2, _ = c2.project(P)
        X = T.triangulate([cam1w, cam2w], [cam1w.undistort_norm(uv1[0])[0], cam2w.undistort_norm(uv2[0])[0]])
        errs.append(np.linalg.norm(X - P))
    errs = np.array(errs) * 1000
    near = errs[Pt[:, 0] < 0.8]
    print(f'hand-eye vs truth: rotation {Re:.3f} deg, translation {te:.2f} mm')
    print(f'end-to-end systematic 3-D error (noise-free pixels): catch zone x<0.8 m median {np.median(near):.1f} mm, '
          f'whole flight median {np.median(errs):.1f} mm, max {errs.max():.1f} mm')
    print('wrote', calib_path)
    if not a.keep:
        import shutil
        shutil.rmtree(tmp, ignore_errors=True)
    return dict(f_err_pct=ferr, rot_err_deg=Rerr, t_err_mm=Terr, handeye_rot_deg=Re, handeye_t_mm=te,
                e2e_catch_median_mm=float(np.median(near)), e2e_all_median_mm=float(np.median(errs)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['board', 'capture', 'stereo', 'handeye', 'handeye-live', 'check', 'selftest'])
    ap.add_argument('--paper', default='poster', choices=list(BOARDS))
    ap.add_argument('--dpi', type=int, default=300)
    ap.add_argument('--square', type=float, default=None, help='measured square size in metres')
    ap.add_argument('--cams', type=int, nargs=2, default=[0, 2])
    ap.add_argument('--pairs', default=os.path.join(HERE, 'calib', 'pairs'))
    ap.add_argument('--count', type=int, default=40)
    ap.add_argument('--exposure-100us', type=int, default=30)
    ap.add_argument('--headless', action='store_true')
    ap.add_argument('--out', default=None)
    ap.add_argument('--calib', default=os.path.join(HERE, 'calib', 'stereo.json'))
    ap.add_argument('--points', default=os.path.join(HERE, 'calib', 'handeye.csv'))
    ap.add_argument('--detector', default='hsv')
    ap.add_argument('-n', type=int, default=30)
    ap.add_argument('--keep', action='store_true', help='(selftest) keep the rendered image pairs')
    a = ap.parse_args()
    if a.cmd == 'stereo' and a.out is None:
        a.out = a.calib
    {'board': cmd_board, 'capture': cmd_capture, 'stereo': cmd_stereo, 'handeye': cmd_handeye,
     'handeye-live': cmd_handeye_live, 'check': cmd_check, 'selftest': cmd_selftest}[a.cmd](a)


if __name__ == '__main__':
    main()
