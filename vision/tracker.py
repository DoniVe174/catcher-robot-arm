#!/usr/bin/env python3
"""
Catcher stage 2: stereo tennis-ball tracker and intercept predictor.

Pipeline (same code for real cameras and --sim):
    2 x UVC camera (MJPEG 1280x800 @ 100-120 fps)  ->  per-frame timestamp
    -> ball detection (HSV threshold + contour + circularity, optional background subtraction,
       or 'mono' brightness/background mode for the monochrome OV9281)
    -> sub-pixel centroid (weighted moments in an ROI) -> undistorted normalised image coords
    -> trajectory fit: ballistic + quadratic drag (+ optional small constant-acceleration term
       with a Gaussian prior that soaks up Magnus/spin), either
         'ray' : fit straight to the 2-D observations of both cameras at their own timestamps
                 (handles unsynchronised cameras exactly), or
         'tri' : interpolate camera A's 2-D track to camera B's timestamps, triangulate,
                 and fit the 3-D points weighted by their full covariance
    -> prediction: where/when the ball crosses the catch plane x = X_CATCH (robot frame)
    -> UDP/JSON datagram to the arm controller on every update.

World frame = robot base frame: origin on the J1 axis at the top face of the plywood, +x toward
the thrower, +z up, +y to the robot's left.

Usage
    python tracker.py --sim --throws 40                 # full image-level simulation
    python tracker.py --sim --sim-level meas --throws 300 # fast measurement-level Monte Carlo
    python tracker.py --calib calib/stereo.json --cams 0 2   # live
    python tracker.py --probe --cams 0 2                 # check modes, fps, timestamp jitter
    python tracker.py --listen                           # print datagrams (controller stand-in)

Requires: numpy, opencv-python(-headless) >= 4.7. matplotlib only for --plot.
"""
import argparse
import collections
import json
import math
import os
import queue
import socket
import sys
import threading
import time

import numpy as np
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))

# ----------------------------------------------------------------------------- constants
G = np.array([0.0, 0.0, -9.81])
BALL_D = 0.067                 # m, ITF: 6.54-6.86 cm
BALL_M = 0.058                 # kg, ITF: 56.0-59.4 g
RHO = 1.20                     # kg/m^3 air, ~20 C
CD_NOM = 0.55                  # fuzzy tennis ball, Re ~ 2-3e4 (literature 0.5-0.6)
X_CATCH = 0.30                 # m, catch plane in front of J1 (robot frame)
FLOOR_Z = -0.77                # m, floor below the plywood top (table 0.75 m + 18 mm ply)


def drag_k(cd=CD_NOM):
    """a_drag = -k |v| v  with k = rho Cd A / (2 m)  [1/m]."""
    return 0.5 * RHO * cd * math.pi * (BALL_D / 2) ** 2 / BALL_M


# ----------------------------------------------------------------------------- geometry
def look_rotation(yaw_deg, pitch_deg):
    """World->camera rotation (OpenCV camera axes: x right, y down, z forward) for a camera
    whose optical axis has the given yaw (about +z, + = toward +y) and pitch (+ = up)."""
    yw, pt = math.radians(yaw_deg), math.radians(pitch_deg)
    f = np.array([math.cos(pt) * math.cos(yw), math.cos(pt) * math.sin(yw), math.sin(pt)])
    r = np.cross(f, [0.0, 0.0, 1.0]); r /= np.linalg.norm(r)
    d = np.cross(f, r)
    return np.vstack([r, d, f])


class Camera:
    """Pinhole + OpenCV distortion. Pose stored world->camera: Xc = R Xw + t."""

    def __init__(self, K, D, R, t, size, name='cam'):
        self.K = np.asarray(K, float).reshape(3, 3)
        self.D = np.asarray(D, float).ravel()
        self.R = np.asarray(R, float).reshape(3, 3)
        self.t = np.asarray(t, float).ravel()
        self.size = tuple(int(s) for s in size)
        self.name = name
        self.f = 0.5 * (self.K[0, 0] + self.K[1, 1])

    @property
    def center(self):
        return -self.R.T @ self.t

    def to_cam(self, Pw):
        return np.atleast_2d(Pw) @ self.R.T + self.t

    def project(self, Pw):
        """World points (N,3) -> distorted pixels (N,2) and depth (N,)."""
        Pw = np.atleast_2d(Pw).astype(float)
        Pc = self.to_cam(Pw)
        rvec, _ = cv2.Rodrigues(self.R)
        uv, _ = cv2.projectPoints(Pw.reshape(-1, 1, 3), rvec, self.t, self.K, self.D)
        return uv.reshape(-1, 2), Pc[:, 2]

    def undistort_norm(self, uv):
        """Distorted pixels (N,2) -> ideal normalised coords (N,2)."""
        uv = np.asarray(uv, float).reshape(-1, 1, 2)
        return cv2.undistortPoints(uv, self.K, self.D).reshape(-1, 2)

    def in_view(self, uv, z, margin=2.0):
        w, h = self.size
        return (z > 0.05) & (uv[:, 0] > margin) & (uv[:, 0] < w - 1 - margin) & \
               (uv[:, 1] > margin) & (uv[:, 1] < h - 1 - margin)


def load_calibration(path):
    """Read the JSON written by calibrate.py. Returns (cam1, cam2, meta).
    cam2 pose follows OpenCV stereoCalibrate: X2 = R X1 + T.  T_world_cam1 (4x4, camera->robot)
    comes from the hand-eye step; identity if absent (then 'world' = camera-1 frame)."""
    with open(path) as fh:
        c = json.load(fh)
    size = c['image_size']
    Twc1 = np.array(c.get('T_world_cam1', np.eye(4).tolist()), float)
    Tc1w = np.linalg.inv(Twc1)
    R1, t1 = Tc1w[:3, :3], Tc1w[:3, 3]
    R12 = np.array(c['R'], float); T12 = np.array(c['T'], float).ravel()
    R2 = R12 @ R1; t2 = R12 @ t1 + T12
    cam1 = Camera(c['K1'], c['D1'], R1, t1, size, 'cam1')
    cam2 = Camera(c['K2'], c['D2'], R2, t2, size, 'cam2')
    return cam1, cam2, c


def write_calibration(path, cam1, cam2, extra=None):
    """Inverse of load_calibration (used by --sim to emit its 'measured' calibration)."""
    R12 = cam2.R @ cam1.R.T
    T12 = cam2.t - R12 @ cam1.t
    Tc1w = np.eye(4); Tc1w[:3, :3] = cam1.R; Tc1w[:3, 3] = cam1.t
    d = dict(image_size=list(cam1.size), K1=cam1.K.tolist(), D1=cam1.D.tolist(),
             K2=cam2.K.tolist(), D2=cam2.D.tolist(), R=R12.tolist(), T=T12.tolist(),
             T_world_cam1=np.linalg.inv(Tc1w).tolist())
    if extra:
        d.update(extra)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w') as fh:
        json.dump(d, fh, indent=1)


# ----------------------------------------------------------------------------- triangulation
def triangulate(cams, norms):
    """Linear (DLT) triangulation from >=2 views in normalised coords.
    cams: list of Camera; norms: list of (2,) arrays. Returns (3,) world point."""
    A = []
    for cam, n in zip(cams, norms):
        P = np.hstack([cam.R, cam.t[:, None]])
        A.append(n[0] * P[2] - P[0])
        A.append(n[1] * P[2] - P[1])
    A = np.array(A)
    _, _, Vt = np.linalg.svd(A)
    X = Vt[-1]
    return X[:3] / X[3]


def triangulate_cov(cams, norms, sig_px):
    """Point + 3x3 covariance by first-order propagation of isotropic pixel noise."""
    X = triangulate(cams, norms)
    J = np.zeros((3, 2 * len(cams)))
    eps = 1e-6
    for i in range(len(cams)):
        for j in range(2):
            nn = [n.copy() for n in norms]
            nn[i][j] += eps
            J[:, 2 * i + j] = (triangulate(cams, nn) - X) / eps
    S = np.diag(np.concatenate([[(s / c.f) ** 2] * 2 for c, s in zip(cams, sig_px)]))
    return X, J @ S @ J.T


# ----------------------------------------------------------------------------- ballistics
def _cumtrapz(f, h):
    out = np.zeros_like(f)
    out[1:] = np.cumsum(0.5 * (f[1:] + f[:-1]), axis=0) * h
    return out


def propagate(p0, v0, acc, k, t_end, h=0.002, iters=4):
    """Integrate  x'' = g + acc - k|x'|x'  from tau=0 to t_end (may be negative) by Picard
    iteration on a uniform grid (vectorised; ~30 us). Returns (tau, x, v)."""
    n = max(2, int(math.ceil(abs(t_end) / h)) + 1)
    hh = math.copysign(abs(t_end) / (n - 1), t_end if t_end != 0 else 1.0)
    tau = np.arange(n) * hh
    v = v0 + np.outer(tau, G + acc)
    for _ in range(iters):
        sp = np.linalg.norm(v, axis=1, keepdims=True)
        v = v0 + _cumtrapz(G + acc - k * sp * v, hh)
    x = p0 + _cumtrapz(v, hh)
    return tau, x, v


def trajectory_eval(p0, v0, acc, k, taus):
    """Positions at arbitrary tau (relative to the state's reference time)."""
    taus = np.asarray(taus, float)
    out = np.zeros((len(taus), 3))
    for sgn in (-1, 1):
        m = (taus < 0) if sgn < 0 else (taus >= 0)
        if not m.any():
            continue
        te = taus[m].min() if sgn < 0 else taus[m].max()
        tau, x, _ = propagate(p0, v0, acc, k, te if te != 0 else 1e-3)
        o = np.argsort(tau)
        for c in range(3):
            out[m, c] = np.interp(taus[m], tau[o], x[o, c])
    return out


def drag_offset(p0, v0, acc, k, taus):
    """D(tau) = x(tau) - (p0 + v0 tau + 1/2 acc tau^2): gravity plus the drag part of the motion
    (non-linear in the state); frozen between Gauss-Newton steps."""
    taus = np.asarray(taus, float)
    lin = p0 + np.outer(taus, v0) + 0.5 * np.outer(taus ** 2, acc)
    return trajectory_eval(p0, v0, acc, k, taus) - lin


def gravity_offset(taus):
    return 0.5 * np.outer(np.asarray(taus, float) ** 2, G)


def simulate_truth(p_rel, v0, cd, spin_cl, spin_axis, t_end, h=0.0005):
    """High-accuracy RK4 'truth' with drag and Magnus lift (a_M = k_L |v| (w_hat x v))."""
    k = drag_k(cd)
    kl = 0.5 * RHO * spin_cl * math.pi * (BALL_D / 2) ** 2 / BALL_M
    w = np.asarray(spin_axis, float); w = w / (np.linalg.norm(w) + 1e-12)

    def acc(v):
        sp = np.linalg.norm(v)
        return G - k * sp * v + kl * sp * np.cross(w, v)

    n = int(math.ceil(t_end / h)) + 1
    ts = np.arange(n) * h
    X = np.zeros((n, 3)); V = np.zeros((n, 3))
    x, v = np.array(p_rel, float), np.array(v0, float)
    for i in range(n):
        X[i], V[i] = x, v
        k1v = acc(v); k1x = v
        k2v = acc(v + 0.5 * h * k1v); k2x = v + 0.5 * h * k1v
        k3v = acc(v + 0.5 * h * k2v); k3x = v + 0.5 * h * k2v
        k4v = acc(v + h * k3v); k4x = v + h * k3v
        x = x + h / 6 * (k1x + 2 * k2x + 2 * k3x + k4x)
        v = v + h / 6 * (k1v + 2 * k2v + 2 * k3v + k4v)
    return ts, X, V


def plane_crossing(tau, x, v, x_plane=X_CATCH, floor=FLOOR_Z):
    """First crossing of x = x_plane while moving toward the robot. Returns (tau*, P*, V*)
    or None (lands on the floor first / never arrives)."""
    below = (x[:, 0] <= x_plane)
    idx = np.nonzero(below)[0]
    if len(idx) == 0:
        return None
    i = idx[0]
    if i == 0:
        return (tau[0], x[0], v[0])
    if np.any(x[:i + 1, 2] < floor):
        return None
    a = (x[i - 1, 0] - x_plane) / (x[i - 1, 0] - x[i, 0])
    return (tau[i - 1] + a * (tau[i] - tau[i - 1]), x[i - 1] + a * (x[i] - x[i - 1]),
            v[i - 1] + a * (v[i] - v[i - 1]))


# ----------------------------------------------------------------------------- trajectory fit
class TrajectoryFit:
    """State theta = [p0(3), v0(3), a(3)] at reference time t_ref (= newest observation).
    Model: P(tau) = p0 + v0 tau + 1/2 a tau^2 + D(tau), D = gravity + drag (from the current
    estimate; exact for gravity, drag re-linearised every iteration).
    'a' is an unmodelled constant acceleration (Magnus, Cd error) with prior N(0, sig_a^2)."""

    def __init__(self, cams, k=None, mode='ray', sig_a=0.1, sig_px=0.3, max_window=0.6):
        self.cams = cams
        self.k = drag_k() if k is None else k
        self.mode = mode
        self.sig_a = sig_a
        self.sig_px = sig_px
        self.max_window = max_window
        self.theta = None
        self.cov = None
        self.t_ref = None
        self.chi2 = 0.0

    # --- design rows: P(tau) = A(tau) theta + D(tau)
    @staticmethod
    def _A(taus):
        n = len(taus)
        A = np.zeros((n, 3, 9))
        I = np.eye(3)
        A[:, :, 0:3] = I
        A[:, :, 3:6] = I * taus[:, None, None]
        A[:, :, 6:9] = I * (0.5 * taus[:, None, None] ** 2)
        return A

    def _prior(self):
        Hp = np.zeros((9, 9))
        if self.sig_a and self.sig_a > 0:
            Hp[6:, 6:] = np.eye(3) / self.sig_a ** 2
        else:
            Hp[6:, 6:] = np.eye(3) * 1e8      # a fixed at 0
        return Hp

    def fit_points(self, t, P, S, t_ref, theta0=None, iters=3):
        """3-D points P (N,3) with covariances S (N,3,3)."""
        taus = np.asarray(t) - t_ref
        A = self._A(taus)
        W = np.linalg.inv(S)
        theta = np.zeros(9) if theta0 is None else theta0.copy()
        Hp = self._prior()
        D = gravity_offset(taus)
        for it in range(iters):
            if it > 0 or theta0 is not None:
                D = drag_offset(theta[:3], theta[3:6], theta[6:], self.k, taus)
            H = np.einsum('nki,nkl,nlj->ij', A, W, A) + Hp
            b = np.einsum('nki,nkl,nl->i', A, W, P - D)
            theta = np.linalg.solve(H, b)
        r = P - (np.einsum('nki,i->nk', A, theta) + D)
        self.chi2 = float(np.einsum('nk,nkl,nl->', r, W, r))
        per = np.einsum('nk,nkl,nl->n', r, W, r)
        return theta, np.linalg.inv(H), per

    def fit_rays(self, t, ci, n, sig, t_ref, theta0, iters=3):
        """2-D observations: times t (N,), camera index ci (N,), normalised coords n (N,2),
        sigma in normalised units sig (N,). Gauss-Newton with Huber reweighting."""
        taus = np.asarray(t) - t_ref
        A = self._A(taus)
        theta = theta0.copy()
        Hp = self._prior()
        Rs = np.array([c.R for c in self.cams]); ts = np.array([c.t for c in self.cams])
        R = Rs[ci]; tc = ts[ci]
        w_h = np.ones(len(taus))
        for it in range(iters):
            D = drag_offset(theta[:3], theta[3:6], theta[6:], self.k, taus)
            Pw = np.einsum('nki,i->nk', A, theta) + D
            Pc = np.einsum('nij,nj->ni', R, Pw) + tc
            z = Pc[:, 2]
            pred = Pc[:, :2] / z[:, None]
            r = n - pred                                    # (N,2)
            Jp = np.zeros((len(taus), 2, 3))
            Jp[:, 0, 0] = 1 / z; Jp[:, 0, 2] = -Pc[:, 0] / z ** 2
            Jp[:, 1, 1] = 1 / z; Jp[:, 1, 2] = -Pc[:, 1] / z ** 2
            J = np.einsum('nab,nbc,nci->nai', Jp, R, A)     # (N,2,9)
            e = np.linalg.norm(r, axis=1) / sig
            w_h = np.where(e < 3.0, 1.0, 3.0 / np.maximum(e, 1e-9))   # Huber, c = 3 sigma
            w = w_h / sig ** 2
            H = np.einsum('nai,n,naj->ij', J, w, J) + Hp
            b = np.einsum('nai,n,na->i', J, w, r) - Hp @ theta
            theta = theta + np.linalg.solve(H, b)
        D = drag_offset(theta[:3], theta[3:6], theta[6:], self.k, taus)
        Pc = np.einsum('nij,nj->ni', R, np.einsum('nki,i->nk', A, theta) + D) + tc
        r = n - Pc[:, :2] / Pc[:, 2:3]
        per = np.sum(r ** 2, axis=1) / sig ** 2
        self.chi2 = float(per.sum())
        return theta, np.linalg.inv(H), per

    def predict(self, x_plane=X_CATCH, horizon=1.5):
        if self.theta is None:
            return None
        p0, v0, a = self.theta[:3], self.theta[3:6], self.theta[6:]
        tau, x, v = propagate(p0, v0, a, self.k, horizon, h=0.002)
        cr = plane_crossing(tau, x, v, x_plane)
        if cr is None:
            return None
        ts, P, V = cr
        # Linearised covariance of the *crossing point* (not of the position at a fixed time):
        # a state error that moves the ball along x changes when it crosses, not where, so
        # dP = (I - V e_x^T / Vx) A dtheta  and  dt = -e_x^T A dtheta / Vx.
        A = self._A(np.array([ts]))[0]
        vx = V[0] if abs(V[0]) > 1e-3 else -1e-3
        ex = np.array([1.0, 0.0, 0.0])
        J = (np.eye(3) - np.outer(V, ex) / vx) @ A
        jt = -(ex @ A) / vx
        C = J @ self.cov @ J.T
        sig_t = float(math.sqrt(max(jt @ self.cov @ jt, 0.0)))
        return dict(t_arrive=self.t_ref + ts, tau=ts, P=P, V=V, cov=C, sigma_t=sig_t)


# ----------------------------------------------------------------------------- detection
class BallDetector:
    """modes: 'hsv'    colour threshold + contour + circularity (colour cameras, e.g. OV9782)
              'hsv+bg' as hsv AND a running-average background difference
              'bg'     background difference only (colour or mono)
              'mono'   brightness threshold OR background difference, for the mono OV9281
    Detection is global (half-resolution) until the ball is acquired, then ROI-gated around the
    predicted position. Centroid = intensity-weighted moments of a soft 'ball-ness' map."""

    def __init__(self, mode='hsv', hsv_lo=(22, 80, 70), hsv_hi=(48, 255, 255), r_min=2.0,
                 r_max=60.0, circ_min=0.45, bg_alpha=0.05, bg_thresh=25, mono_thresh=170):
        self.mode = mode
        self.lo = np.array(hsv_lo, np.uint8); self.hi = np.array(hsv_hi, np.uint8)
        self.r_min, self.r_max, self.circ_min = r_min, r_max, circ_min
        self.bg = None
        self.bg_alpha, self.bg_thresh, self.mono_thresh = bg_alpha, bg_thresh, mono_thresh
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))

    def _gray(self, img):
        return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

    def update_background(self, img, mask_uv=None, mask_r=0):
        g = self._gray(img).astype(np.float32)
        if self.bg is None:
            self.bg = g
            return
        m = None
        if mask_uv is not None:                       # don't learn the ball into the background
            m = np.ones_like(g, np.uint8)
            cv2.circle(m, (int(mask_uv[0]), int(mask_uv[1])), int(mask_r * 2 + 6), 0, -1)
        cv2.accumulateWeighted(g, self.bg, self.bg_alpha, mask=m)

    def _mask(self, img, x0, y0):
        h, w = img.shape[:2]
        masks = []
        if self.mode in ('hsv', 'hsv+bg'):
            hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
            masks.append(cv2.inRange(hsv, self.lo, self.hi))
        if self.mode in ('bg', 'hsv+bg', 'mono') and self.bg is not None:
            g = self._gray(img).astype(np.float32)
            bg = self.bg[y0:y0 + h, x0:x0 + w]
            if bg.shape != g.shape:
                bg = cv2.resize(bg, (w, h), interpolation=cv2.INTER_AREA)
            d = cv2.absdiff(g, bg)
            masks.append(((d > self.bg_thresh) * 255).astype(np.uint8))
        if self.mode == 'mono':
            g = self._gray(img)
            bright = ((g > self.mono_thresh) * 255).astype(np.uint8)
            masks = [cv2.bitwise_or(masks[0], bright) if masks else bright]
        if not masks:
            return None
        m = masks[0]
        for mm in masks[1:]:
            m = cv2.bitwise_and(m, mm)
        return cv2.morphologyEx(m, cv2.MORPH_OPEN, self.kernel) if min(m.shape) > 8 else m

    def _weights(self, roi):
        """Soft ball-ness map for sub-pixel moments."""
        # Saturating weights: sub-pixel information comes from the blob edge, while the
        # interior (shaded: lit from above) gets equal weight, so shading does not bias it.
        if roi.ndim == 3 and self.mode in ('hsv', 'hsv+bg'):
            b, g, r = [c.astype(np.float32) for c in cv2.split(roi)]
            y = 0.5 * (r + g) - b - 40.0                   # 'yellowness': high for optic yellow
        else:
            g = self._gray(roi).astype(np.float32)
            y = np.abs(g - np.median(g))
        top = np.percentile(y, 98)
        return np.clip(y / max(0.5 * top, 1.0), 0, 1)

    def detect(self, img, pred_uv=None, pred_r=None, gate=None):
        H, W = img.shape[:2]
        if pred_uv is not None and gate:
            x0 = int(max(0, pred_uv[0] - gate)); x1 = int(min(W, pred_uv[0] + gate))
            y0 = int(max(0, pred_uv[1] - gate)); y1 = int(min(H, pred_uv[1] + gate))
            if x1 - x0 < 8 or y1 - y0 < 8:
                return None
            sub, scale = img[y0:y1, x0:x1], 1
        else:
            x0 = y0 = 0
            sub, scale = cv2.resize(img, (W // 2, H // 2), interpolation=cv2.INTER_AREA), 2
        m = self._mask(sub, x0, y0) if scale == 1 else self._mask_half(sub)
        if m is None:
            return None
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        best, best_s = None, -1e9
        for c in cnts:
            area = cv2.contourArea(c) * scale ** 2
            if area < math.pi * self.r_min ** 2 * 0.5 or area > math.pi * self.r_max ** 2 * 4:
                continue
            per = cv2.arcLength(c, True) * scale
            circ = 4 * math.pi * area / (per * per + 1e-9)
            (cx, cy), rr = cv2.minEnclosingCircle(c)
            cx, cy, rr = cx * scale + x0, cy * scale + y0, rr * scale
            fill = area / (math.pi * rr * rr + 1e-9)       # blur makes it a capsule: allow
            if circ < self.circ_min and fill < 0.5:
                continue
            s = circ + fill
            if pred_uv is not None:
                s -= math.hypot(cx - pred_uv[0], cy - pred_uv[1]) / max(gate or 50, 1)
            if pred_r:
                s -= abs(math.sqrt(area / math.pi) - pred_r) / max(pred_r, 2)
            if s > best_s:
                best, best_s = (cx, cy, math.sqrt(area / math.pi)), s
        if best is None:
            return None
        cx, cy, r = best
        if cx - r < 1 or cy - r < 1 or cx + r > W - 2 or cy + r > H - 2:
            return None                                    # clipped by the border: biased
        # sub-pixel refinement in full-res ROI
        R = int(math.ceil(r * 1.6 + 4))
        xa, xb = int(max(0, cx - R)), int(min(W, cx + R + 1))
        ya, yb = int(max(0, cy - R)), int(min(H, cy + R + 1))
        roi = img[ya:yb, xa:xb]
        w = self._weights(roi)
        mm = self._mask(roi, xa, ya)
        if mm is not None:
            mm = cv2.dilate(mm, self.kernel, iterations=2)
            w = w * (mm > 0)
        s = w.sum()
        if s <= 0:
            return None
        yy, xx = np.mgrid[ya:yb, xa:xb]
        u = float((w * xx).sum() / s); v = float((w * yy).sum() / s)
        return u, v, r

    def _mask_half(self, sub):
        # background at half res for the global search
        if self.bg is not None and self.mode in ('bg', 'hsv+bg', 'mono'):
            bgh = cv2.resize(self.bg, (sub.shape[1], sub.shape[0]), interpolation=cv2.INTER_AREA)
            saved, self.bg = self.bg, bgh
            try:
                return self._mask(sub, 0, 0)
            finally:
                self.bg = saved
        return self._mask(sub, 0, 0)


# ----------------------------------------------------------------------------- tracker
class StereoTracker:
    """Consumes (cam_index, t, image) in time order; emits predictions."""

    def __init__(self, cams, detector_mode='hsv', fit_mode='ray', sig_px=0.3, sig_a=0.1,
                 min_speed=2.0, x_plane=X_CATCH, k=None, sender=None, gate_px=60):
        self.cams = cams
        self.dets = [BallDetector(detector_mode) for _ in cams]
        self.fitter = TrajectoryFit(cams, k=k, mode=fit_mode, sig_a=sig_a, sig_px=sig_px)
        self.fit_mode = fit_mode
        self.sig_px = sig_px
        self.min_speed = min_speed
        self.x_plane = x_plane
        self.sender = sender
        self.gate_px = gate_px
        self.reset()
        self.timing = collections.defaultdict(list)

    def reset(self):
        self.obs = []                 # (t, ci, uv(2), n(2))
        self._tri_cache = {}
        self.fitter.theta = None
        self.last_seen = [-1e9, -1e9]
        self.seq = 0
        self.last_pred = None

    # predicted pixel location for gating
    def _pred_uv(self, ci, t):
        f = self.fitter
        if f.theta is None:
            # fall back to last 2-D observation of this camera
            mine = [o for o in self.obs if o[1] == ci]
            if mine and t - mine[-1][0] < 0.05:
                return mine[-1][2], None
            return None, None
        P = trajectory_eval(f.theta[:3], f.theta[3:6], f.theta[6:], f.k, [t - f.t_ref])
        uv, z = self.cams[ci].project(P)
        if z[0] <= 0.05:
            return None, None
        return uv[0], self.cams[ci].f * BALL_D / 2 / z[0]

    def process(self, ci, t, img, t_avail=None):
        t0 = time.perf_counter()
        det = self.dets[ci]
        pred_uv, pred_r = self._pred_uv(ci, t)
        gate = self.gate_px if pred_uv is not None else None
        d = det.detect(img, pred_uv, pred_r, gate)
        if d is None and pred_uv is not None and self.fitter.theta is None:
            d = det.detect(img)                            # re-acquire globally
        if det.mode in ('bg', 'hsv+bg', 'mono'):
            det.update_background(img, d[:2] if d else None, d[2] if d else 0)
        self.timing['detect'].append(time.perf_counter() - t0)
        if d is None:
            if t - max(self.last_seen) > 0.12 and self.obs:
                self.reset()                               # throw over / lost
            return None
        return self.add_observation(ci, t, np.array(d[:2]), t_avail)

    def add_observation(self, ci, t, uv, t_avail=None):
        t0 = time.perf_counter()
        if t - max(self.last_seen) > 0.12 and self.obs:
            self.reset()
        self.last_seen[ci] = t
        n = self.cams[ci].undistort_norm(uv)[0]
        o = (t, ci, np.asarray(uv, float), n)
        if self.obs and t < self.obs[-1][0]:               # frames can arrive slightly out of order
            i = len(self.obs)
            while i > 0 and self.obs[i - 1][0] > t:
                i -= 1
            self.obs.insert(i, o)
        else:
            self.obs.append(o)
        # keep a bounded window
        while self.obs and t - self.obs[0][0] > self.fitter.max_window:
            self.obs.pop(0)
        out = self._fit(t)
        self.timing['fit'].append(time.perf_counter() - t0)
        if out is not None and self.sender is not None:
            self.sender.send(out, t_avail)
        return out

    def _triangulated(self):
        """Interpolate each camera-0 observation's partner from camera 1's track (quadratic
        through the 3 nearest samples), triangulate with covariance."""
        o0 = [o for o in self.obs if o[1] == 0]
        o1 = [o for o in self.obs if o[1] == 1]
        if len(o0) < 1 or len(o1) < 2:
            return [], [], []
        t1 = np.array([o[0] for o in o1]); n1 = np.array([o[3] for o in o1])
        T, P, S = [], [], []
        for (t, _, _, n0) in o0:
            if t < t1[0] - 1e-4 or t > t1[-1] + 0.004:   # allow tiny extrapolation only
                continue
            hit = self._tri_cache.get(t)
            if hit is not None:
                T.append(t); P.append(hit[0]); S.append(hit[1])
                continue
            j = int(np.clip(np.searchsorted(t1, t), 1, len(t1) - 1))
            idx = [i for i in (j - 2, j - 1, j, j + 1) if 0 <= i < len(t1)]
            idx = sorted(idx, key=lambda i: abs(t1[i] - t))[:3]
            if len(idx) >= 3 and (max(t1[idx]) - min(t1[idx])) < 0.035:
                c = np.polyfit(t1[idx] - t, n1[idx], 2)
                ni = c[-1]
            else:
                i0, i1 = j - 1, j
                a = (t - t1[i0]) / max(t1[i1] - t1[i0], 1e-6)
                ni = n1[i0] + a * (n1[i1] - n1[i0])
            X, C = triangulate_cov(self.cams, [n0, ni], [self.sig_px, self.sig_px * 1.3])
            T.append(t); P.append(X); S.append(C)
            if t < t1[-1] - 0.012:                     # partner samples on both sides: final
                self._tri_cache[t] = (X, C)
        return np.array(T), np.array(P), np.array(S)

    def _fit(self, t_now):
        f = self.fitter
        if self.fit_mode == 'tri' or f.theta is None:
            T, P, S = self._triangulated()
            if len(T) < 3:
                return None
        elif len(self.obs) < 6:
            return None
        t_ref = max(o[0] for o in self.obs)
        theta0 = None
        if f.theta is not None:                            # shift previous state to new t_ref
            dt = t_ref - f.t_ref
            tau, x, v = propagate(f.theta[:3], f.theta[3:6], f.theta[6:], f.k, dt if dt else 1e-4)
            theta0 = np.concatenate([x[-1], v[-1], f.theta[6:]])
        try:
            if self.fit_mode == 'tri' or theta0 is None:
                th, cov, per = f.fit_points(T, P, S, t_ref, theta0)
            if self.fit_mode == 'ray':
                if theta0 is None:
                    theta0 = th
                tt = np.array([o[0] for o in self.obs]); ci = np.array([o[1] for o in self.obs])
                nn = np.array([o[3] for o in self.obs])
                sig = np.array([self.sig_px / self.cams[c].f for c in ci])
                th, cov, per = f.fit_rays(tt, ci, nn, sig, t_ref, theta0)
                # drop pre-release / outlier observations at the start of the window
                dropped = False
                while len(per) > 8 and per[:3].max() > 25.0:
                    i = int(np.argmax(per[:3]))
                    self.obs.pop(i); dropped = True
                    tt = np.delete(tt, i); ci = np.delete(ci, i); nn = np.delete(nn, i, 0)
                    sig = np.delete(sig, i); per = np.delete(per, i)
                if dropped:
                    th, cov, per = f.fit_rays(tt, ci, nn, sig, t_ref, th)
            else:
                dropped = False
                while len(per) > 6 and per[:2].max() > 25.0:
                    T, P, S = T[1:], P[1:], S[1:]
                    tmin = T[0]
                    self.obs = [o for o in self.obs if o[0] >= tmin - 0.006]
                    th, cov, per = f.fit_points(T, P, S, t_ref, th)
        except np.linalg.LinAlgError:
            return None
        f.theta, f.cov, f.t_ref = th, cov, t_ref
        speed = np.linalg.norm(th[3:6])
        if speed < self.min_speed or th[3] > -0.5:       # must be flying toward the robot
            return None
        pr = f.predict(self.x_plane)
        if pr is None:
            return None
        self.seq += 1
        pr.update(seq=self.seq, t_ref=t_ref, n_obs=len(self.obs), state=th.copy(),
                  chi2_dof=f.chi2 / max(1, 2 * len(self.obs) - 9))
        self.last_pred = pr
        return pr


# ----------------------------------------------------------------------------- UDP output
class UdpSender:
    """One JSON datagram per update, e.g.
    {"type":"intercept","seq":12,"t_ref":..,"t_arrive":..,"t_to_go":0.231,"p":[x,y,z],
     "v":[..],"sigma_p":[..],"sigma_t":0.003,"n_obs":40,"chi2":1.1,"clock":"CLOCK_MONOTONIC"}"""

    def __init__(self, host='127.0.0.1', port=9870):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.n = 0

    def send(self, pr, t_avail=None):
        now = time.monotonic() if t_avail is None else t_avail
        msg = dict(type='intercept', seq=pr['seq'], t_ref=round(pr['t_ref'], 6),
                   t_arrive=round(pr['t_arrive'], 6), t_to_go=round(pr['t_arrive'] - now, 4),
                   p=[round(float(x), 4) for x in pr['P']], v=[round(float(x), 3) for x in pr['V']],
                   sigma_p=[round(float(math.sqrt(max(pr['cov'][i, i], 0))), 4) for i in range(3)],
                   sigma_t=round(pr.get('sigma_t', float('nan')), 4),
                   n_obs=pr['n_obs'], chi2=round(pr['chi2_dof'], 2), x_plane=X_CATCH,
                   clock='CLOCK_MONOTONIC')
        try:
            self.sock.sendto(json.dumps(msg).encode(), self.addr)
            self.n += 1
        except OSError:
            pass
        return msg


def listen(port=9870, count=0):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('0.0.0.0', port))
    print(f'listening on udp/{port}')
    i = 0
    while count == 0 or i < count:
        data, _ = s.recvfrom(4096)
        print(data.decode()); i += 1


# ----------------------------------------------------------------------------- simulation
SIM_RIG = dict(center=(-1.20, 0.0, 1.00), baseline=0.45, pitch=-6.0, converge=2.6,
               f_px=2.8e-3 / 3e-6, size=(1280, 800), dist=(-0.02, 0.005, 0, 0, 0))


def make_rig(center=None, baseline=None, pitch=None, converge=None, f_px=None, size=None,
             dist=None):
    r = dict(SIM_RIG)
    for k_, v_ in dict(center=center, baseline=baseline, pitch=pitch, converge=converge,
                       f_px=f_px, size=size, dist=dist).items():
        if v_ is not None:
            r[k_] = v_
    c = np.array(r['center'], float)
    B = r['baseline']
    toe = math.degrees(math.atan2(B / 2, r['converge'])) if r['converge'] else 0.0
    W, H = r['size']
    K = np.array([[r['f_px'], 0, W / 2 - 0.5], [0, r['f_px'], H / 2 - 0.5], [0, 0, 1]])
    cams = []
    for side, name in ((+1, 'cam1_left'), (-1, 'cam2_right')):
        C = c + np.array([0, side * B / 2, 0])
        R = look_rotation(-side * toe, r['pitch'])
        cams.append(Camera(K, r['dist'], R, -R @ C, (W, H), name))
    return cams, dict(r, toe_in_deg=toe)


def perturb_calibration(cams, rng, f_rel=0.002, c_px=0.5, rot_deg=0.03, t_mm=0.5,
                        world_rot_deg=0.1, world_t_mm=3.0):
    """A 'measured' calibration with realistic errors (intrinsics, stereo extrinsics and the
    camera-to-robot hand-eye transform)."""
    def rotd(deg):
        ax = rng.normal(size=3); ax /= np.linalg.norm(ax)
        R, _ = cv2.Rodrigues(ax * math.radians(deg))
        return R
    out = []
    Rw = rotd(world_rot_deg); tw = rng.normal(size=3) * world_t_mm / 1000 / math.sqrt(3)
    for i, c in enumerate(cams):
        K = c.K.copy()
        K[0, 0] *= 1 + rng.normal() * f_rel; K[1, 1] = K[0, 0]
        K[0, 2] += rng.normal() * c_px; K[1, 2] += rng.normal() * c_px
        R = c.R @ Rw.T; t = c.t - R @ tw                      # common hand-eye error
        if i == 1:                                            # relative stereo error
            dR = rotd(rot_deg); R = dR @ R; t = dR @ t + rng.normal(size=3) * t_mm / 1000 / math.sqrt(3)
        out.append(Camera(K, c.D, R, t, c.size, c.name))
    return out


def random_throw(rng, x_plane=X_CATCH):
    """Release ~3 m away, aimed through a 60 x 40 cm window on the catch plane."""
    rel = np.array([rng.uniform(2.6, 3.2), rng.uniform(-0.3, 0.3), rng.uniform(0.3, 1.1)])
    tgt = np.array([x_plane, rng.uniform(-0.3, 0.3), rng.uniform(0.25, 0.65)])
    T = rng.uniform(0.5, 0.8)
    cd = rng.uniform(0.50, 0.62)
    cl = rng.uniform(0.0, 0.15)
    axis = rng.normal(size=3); axis[2] *= 0.3
    # shoot: find v0 so the true (drag+Magnus) path passes through tgt at time T
    v0 = (tgt - rel) / T - 0.5 * G * T
    for _ in range(8):
        ts, X, V = simulate_truth(rel, v0, cd, cl, axis, T, h=0.001)
        v0 = v0 + (tgt - X[-1]) / T
    ts, X, V = simulate_truth(rel, v0, cd, cl, axis, T + 0.05, h=0.0005)
    return dict(release=rel, target=tgt, T=T, cd=cd, cl=cl, axis=axis, v0=v0, ts=ts, X=X, V=V)


def truth_pos(th, t):
    """Ball position at time t (t<0: in the hand during a 150 ms wind-up, accelerating)."""
    tw = 0.15
    if t < 0:
        s = max(t, -tw)
        return th['release'] + th['v0'] * ((s + tw) ** 2 / (2 * tw) - tw / 2)
    return np.array([np.interp(t, th['ts'], th['X'][:, i]) for i in range(3)])


def make_background(cam, rng, color=True):
    """A plausible room: wall gradient, dark backdrop, floor, a person, a beige box,
    window glare, and low-frequency texture."""
    W, H = cam.size
    yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
    base = 120 + 40 * (xx / W) - 30 * (yy / H)
    tex = cv2.GaussianBlur(rng.normal(0, 25, (H // 8, W // 8)).astype(np.float32), (0, 0), 2)
    base += cv2.resize(tex, (W, H))
    img = np.dstack([base * 1.02, base, base * 0.95]).clip(0, 255).astype(np.uint8)

    def poly_world(pts, col):
        uv, z = cam.project(np.array(pts, float))
        if np.all(z > 0.05):
            cv2.fillPoly(img, [uv.astype(np.int32)], col)
    # floor (grey-brown) and dark backdrop behind the thrower
    poly_world([[0.6, -3, FLOOR_Z], [6, -3, FLOOR_Z], [6, 3, FLOOR_Z], [0.6, 3, FLOOR_Z]], (70, 85, 100))
    poly_world([[4.2, -1.8, FLOOR_Z], [4.2, 1.8, FLOOR_Z], [4.2, 1.8, 1.9], [4.2, -1.8, 1.9]], (28, 28, 30))
    # person (blue shirt, skin head) at x=3.3
    poly_world([[3.4, -0.25, -0.1], [3.4, 0.25, -0.1], [3.4, 0.22, 0.75], [3.4, -0.22, 0.75]], (150, 80, 40))
    poly_world([[3.4, -0.2, FLOOR_Z], [3.4, 0.2, FLOOR_Z], [3.4, 0.2, -0.1], [3.4, -0.2, -0.1]], (60, 50, 45))
    poly_world([[3.4, -0.09, 0.8], [3.4, 0.09, 0.8], [3.4, 0.09, 1.02], [3.4, -0.09, 1.02]], (120, 150, 200))
    # beige cardboard box and a bright window patch
    poly_world([[2.0, 1.0, FLOOR_Z], [2.0, 1.5, FLOOR_Z], [2.0, 1.5, -0.3], [2.0, 1.0, -0.3]], (110, 160, 205))
    poly_world([[3.9, -2.4, 0.6], [3.9, -1.9, 0.6], [3.9, -1.9, 1.5], [3.9, -2.4, 1.5]], (245, 245, 240))
    # the robot itself (black PETG-CF) in the lower middle
    poly_world([[-0.08, -0.1, 0], [-0.08, 0.1, 0], [-0.08, 0.1, 0.6], [-0.08, -0.1, 0.6]], (30, 30, 30))
    if not color:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    return img


BALL_BGR = np.array([60.0, 230.0, 210.0])     # optic yellow under white light (approx.)
SKIN_BGR = np.array([120.0, 150.0, 200.0])


def render_frame(cam, bg, th, t_start, exposure, rng, noise=3.0, jpeg_q=85, color=True,
                 gain=1.0):
    """Render one frame: ball integrated over the exposure (motion blur), hand near release,
    sensor noise, then an MJPEG-like JPEG round trip. Returns (image, encoded_bytes)."""
    img = bg.astype(np.float32).copy()
    W, H = cam.size
    nsub = 7
    ts = t_start + (np.arange(nsub) + 0.5) / nsub * exposure
    P = np.array([truth_pos(th, t) for t in ts])
    uv, z = cam.project(P)
    if np.all(z > 0.1):
        r = cam.f * (BALL_D / 2) / z
        pad = int(np.max(r)) + 3
        xa = int(max(0, uv[:, 0].min() - pad)); xb = int(min(W, uv[:, 0].max() + pad + 1))
        ya = int(max(0, uv[:, 1].min() - pad)); yb = int(min(H, uv[:, 1].max() + pad + 1))
        if xb > xa and yb > ya:
            yy, xx = np.mgrid[ya:yb, xa:xb].astype(np.float32)
            cov = np.zeros_like(xx); shade = np.zeros_like(xx)
            for (u, v), rr in zip(uv, r):
                d = np.hypot(xx - u, yy - v)
                c = np.clip(rr + 0.5 - d, 0, 1)
                cov += c
                shade += c * (1.0 - 0.25 * np.clip((yy - v) / max(rr, 1), -1, 1))  # lit from above
            cov /= nsub; shade = shade / nsub / np.maximum(cov, 1e-6)
            col = BALL_BGR * gain
            if not color:
                col = np.array([col @ [0.114, 0.587, 0.299]])
            roi = img[ya:yb, xa:xb]
            if roi.ndim == 2:
                roi[:] = roi * (1 - cov) + col[0] * shade * cov
            else:
                roi[:] = roi * (1 - cov[..., None]) + col[None, None, :] * (shade * cov)[..., None]
    # the thrower's hand: present until 30 ms after release, below/behind the ball
    tm = t_start + exposure / 2
    if tm < 0.03:
        Ph = truth_pos(th, min(tm, 0.0)) + np.array([0.04, 0, -0.06])
        uvh, zh = cam.project(Ph)
        if zh[0] > 0.1:
            rh = cam.f * 0.045 / zh[0]
            col = SKIN_BGR if color else np.array([SKIN_BGR @ [0.114, 0.587, 0.299]])
            cv2.circle(img, (int(uvh[0, 0]), int(uvh[0, 1])), int(rh),
                       tuple(float(c) for c in col) if color else float(col[0]), -1, cv2.LINE_AA)
    img += rng.normal(0, noise, img.shape).astype(np.float32)
    img = np.clip(img, 0, 255).astype(np.uint8)
    if jpeg_q:
        ok, enc = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, jpeg_q])
        return enc
    return img


def run_sim(args):
    rng = np.random.default_rng(args.seed)
    rig_kw = {}
    if args.baseline: rig_kw['baseline'] = args.baseline
    true_cams, rig = make_rig(**rig_kw)
    meas_cams = perturb_calibration(true_cams, rng) if args.calib_error else true_cams
    # per-process file (parallel sweeps must not read each other's calibration), then publish
    # a copy as calib/sim_calib.json for inspection
    calib_path = os.path.join(HERE, 'calib', f'.sim_calib_{os.getpid()}.json')
    write_calibration(calib_path, meas_cams[0], meas_cams[1],
                      dict(source='tracker.py --sim (perturbed ground truth)', rig=rig))
    cams = list(load_calibration(calib_path)[:2])          # exercise the real loader
    os.replace(calib_path, os.path.join(HERE, 'calib', 'sim_calib.json'))
    color = args.detector != 'mono'
    bgs = [make_background(c, rng, color) for c in true_cams]
    sender = UdpSender(args.udp_host, args.udp_port) if args.udp else None
    fps = args.fps
    period = 1.0 / fps
    exp = args.exposure_ms / 1000
    lat = args.latency_ms / 1000                            # exposure-mid -> host timestamp
    results = []
    cen_err = []
    t_proc = collections.defaultdict(list)
    print(f"sim: {args.throws} throws, level={args.sim_level}, fps={fps}, exp={args.exposure_ms} ms, "
          f"fit={args.fit}, detector={args.detector}, baseline={rig['baseline']} m, "
          f"sync={'hw' if args.sync else 'free-run'}, calib_error={args.calib_error}")
    for n in range(args.throws):
        th = random_throw(rng)
        trk = StereoTracker(cams, detector_mode=args.detector, fit_mode=args.fit,
                            sig_px=args.sig_px, sig_a=args.sig_a, sender=sender,
                            k=drag_k(args.model_cd))
        # frame schedules: free-running cameras with random phase; hw sync = same instants
        ph = rng.uniform(0, period, 2) if not args.sync else np.repeat(rng.uniform(0, period), 2)
        t0, t1 = -0.15, th['T'] + 0.02
        events = []
        for ci in range(2):
            k0 = int(math.floor((t0 - ph[ci]) / period))
            k1 = int(math.ceil((t1 - ph[ci]) / period))
            for kk in range(k0, k1 + 1):
                ts_ = ph[ci] + kk * period                   # exposure start
                if rng.random() < args.drop:
                    continue
                t_mid = ts_ + exp / 2
                t_host = t_mid + lat + rng.normal(0, args.ts_jitter_ms / 1000)
                events.append((t_host, ci, ts_, t_mid))
        events.sort()
        # warm-up the background model on empty frames
        if args.sim_level == 'image' and args.detector in ('bg', 'hsv+bg', 'mono'):
            for ci in range(2):
                for _ in range(5):
                    e = render_frame(true_cams[ci], bgs[ci], dict(th, release=th['release'] + 50),
                                     -1.0, exp, rng, color=color, jpeg_q=0)
                    trk.dets[ci].update_background(e)
        log = []
        for (t_host, ci, ts_, t_mid) in events:
            t_meas = t_host - lat                           # tracker's estimate of mid-exposure
            if args.sim_level == 'image':
                enc = render_frame(true_cams[ci], bgs[ci], th, ts_, exp, rng, color=color,
                                   jpeg_q=args.jpeg_q)
                tp = time.perf_counter()
                img = cv2.imdecode(enc, cv2.IMREAD_COLOR if color else cv2.IMREAD_GRAYSCALE) \
                    if args.jpeg_q else enc
                t_dec = time.perf_counter() - tp
                t_proc['decode'].append(t_dec)
                t_proc['jpeg_kB'].append(len(enc) / 1024 if args.jpeg_q else 0)
                tp = time.perf_counter()
                pr = trk.process(ci, t_meas, img, t_avail=t_host)
                t_pipe = t_dec + time.perf_counter() - tp
                if trk.obs and trk.obs[-1][0] == t_meas and trk.obs[-1][1] == ci:
                    # centroid error vs the true mid-exposure projection
                    Ptrue = truth_pos(th, t_mid)
                    uvt, _ = true_cams[ci].project(Ptrue)
                    cen_err.append(trk.obs[-1][2] - uvt[0])
            else:
                Ptrue = truth_pos(th, t_mid)
                uvt, z = true_cams[ci].project(Ptrue)
                if not true_cams[ci].in_view(uvt, z, margin=20)[0] or t_mid < -0.12:
                    continue
                uvm = uvt[0] + rng.normal(0, args.meas_px, 2)
                tp = time.perf_counter()
                pr = trk.add_observation(ci, t_meas, uvm, t_avail=t_host)
                t_pipe = time.perf_counter() - tp
            t_proc['pipeline'].append(t_pipe)
            if pr is None:
                continue
            t_avail = t_host + t_pipe + args.extra_latency_ms / 1000
            tba = th['T'] - t_avail                         # true time before arrival
            err = np.linalg.norm(pr['P'] - th['target'])
            log.append((tba, err, pr['t_arrive'] - th['T'], t_avail - (0.0), pr['n_obs'],
                        float(np.sqrt(np.trace(pr['cov'])))))
        results.append(dict(T=th['T'], release=th['release'].tolist(), target=th['target'].tolist(),
                            cd=th['cd'], cl=th['cl'], log=log))
        if args.verbose:
            near = [l for l in log if 0.15 < l[0] < 0.25]
            print(f"throw {n:3d}: T={th['T']:.2f}s  preds={len(log):3d}  "
                  f"err@~200ms={np.median([l[1] for l in near]) * 100 if near else float('nan'):.1f} cm")
    summary = summarize(results, args)
    summary['config'] = {k_: v_ for k_, v_ in vars(args).items() if not k_.startswith('_')}
    summary['rig'] = {k_: (list(v_) if isinstance(v_, tuple) else v_) for k_, v_ in rig.items()}
    if cen_err:
        ce = np.array(cen_err)
        summary['centroid_error_px'] = dict(n=len(ce), mean=ce.mean(0).tolist(), std=ce.std(0).tolist(),
                                            median_abs=np.median(np.abs(ce), 0).tolist(),
                                            rms=float(np.sqrt((ce ** 2).sum(1).mean())),
                                            p90=float(np.percentile(np.linalg.norm(ce, axis=1), 90)))
    summary['timing_ms'] = {k_: dict(median=float(np.median(v_) * (1 if k_ == 'jpeg_kB' else 1000)),
                                     p95=float(np.percentile(v_, 95) * (1 if k_ == 'jpeg_kB' else 1000)))
                            for k_, v_ in list(t_proc.items()) if len(v_)}
    if sender:
        summary['udp_datagrams_sent'] = sender.n
    print_summary(summary)
    if args.out:
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, 'w') as fh:
            json.dump(dict(summary=summary, throws=results if args.save_logs else None), fh, indent=1,
                      default=float)
        print('wrote', args.out)
    if args.plot:
        plot_results(results, summary, args.plot)
    return summary


TBA_BINS = [0.45, 0.40, 0.35, 0.30, 0.25, 0.20, 0.15, 0.10, 0.05]


def summarize(results, args):
    rows = []
    for b in TBA_BINS:
        e, dt, cov = [], [], []
        n_with = 0
        for r in results:
            # the latest prediction available at least b seconds before arrival
            cands = [l for l in r['log'] if l[0] >= b]
            if not cands:
                continue
            l = min(cands, key=lambda l: l[0])
            if l[0] > b + 0.03:
                continue
            n_with += 1
            e.append(l[1]); dt.append(l[2]); cov.append(l[5])
        if e:
            rows.append(dict(tba_s=b, n=n_with, frac=n_with / len(results),
                             err_median_cm=float(np.median(e) * 100), err_p90_cm=float(np.percentile(e, 90) * 100),
                             err_mean_cm=float(np.mean(e) * 100),
                             dt_median_ms=float(np.median(np.abs(dt)) * 1000),
                             dt_p90_ms=float(np.percentile(np.abs(dt), 90) * 1000),
                             frac_within_5cm=float(np.mean(np.array(e) < 0.05)),
                             sigma_reported_cm=float(np.median(cov) * 100)))
        else:
            rows.append(dict(tba_s=b, n=0, frac=0.0))
    return dict(n_throws=len(results), by_time_before_arrival=rows)


def print_summary(s):
    print(f"\nprediction error at the catch plane vs time before arrival ({s['n_throws']} throws)")
    print(" t_before  have_pred  median_cm  p90_cm  <5cm   |dt|med_ms  |dt|p90_ms  reported_sigma_cm")
    for r in s['by_time_before_arrival']:
        if r['n'] == 0:
            print(f"  {r['tba_s'] * 1000:4.0f} ms     0%")
            continue
        print(f"  {r['tba_s'] * 1000:4.0f} ms   {r['frac'] * 100:5.0f}%   {r['err_median_cm']:7.1f}  {r['err_p90_cm']:6.1f}"
              f"  {r['frac_within_5cm'] * 100:4.0f}%   {r['dt_median_ms']:8.1f}  {r['dt_p90_ms']:9.1f}"
              f"  {r['sigma_reported_cm']:8.1f}")
    if 'centroid_error_px' in s:
        c = s['centroid_error_px']
        print(f"centroid error (image-level): rms {c['rms']:.2f} px, p90 {c['p90']:.2f} px, "
              f"bias {c['mean'][0]:+.2f},{c['mean'][1]:+.2f} px, std {c['std'][0]:.2f},{c['std'][1]:.2f} px (n={c['n']})")
    if 'timing_ms' in s:
        print('timing (ms): ' + ', '.join(f"{k}: med {v['median']:.2f} p95 {v['p95']:.2f}"
                                          for k, v in s['timing_ms'].items()))


def plot_results(results, summary, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
    for r in results:
        L = np.array(r['log'])
        if len(L):
            ax[0].plot(L[:, 0] * 1000, L[:, 1] * 100, color='#1240e0', alpha=0.15, lw=0.8)
    rows = [r for r in summary['by_time_before_arrival'] if r['n']]
    tb = [r['tba_s'] * 1000 for r in rows]
    ax[0].plot(tb, [r['err_median_cm'] for r in rows], 'o-', color='#ff6a1a', label='median')
    ax[0].plot(tb, [r['err_p90_cm'] for r in rows], 's--', color='#3a3f52', label='90th percentile')
    ax[0].axhline(5, color='grey', lw=0.8, ls=':'); ax[0].text(440, 5.3, '±5 cm target', fontsize=8, ha='right')
    ax[0].set_xlim(500, 0); ax[0].set_ylim(0, 30)
    ax[0].set_xlabel('time before the ball reaches the catch plane [ms]')
    ax[0].set_ylabel('3-D error of predicted intercept [cm]')
    ax[0].legend(frameon=False); ax[0].grid(alpha=0.3)
    ax[1].plot(tb, [r['dt_median_ms'] for r in rows], 'o-', color='#ff6a1a', label='median')
    ax[1].plot(tb, [r['dt_p90_ms'] for r in rows], 's--', color='#3a3f52', label='90th pct')
    ax[1].set_xlim(500, 0); ax[1].set_xlabel('time before arrival [ms]')
    ax[1].set_ylabel('arrival-time error [ms]'); ax[1].grid(alpha=0.3); ax[1].legend(frameon=False)
    c = summary['config']
    fig.suptitle(f"Simulated tracking, {summary['n_throws']} throws: {c['sim_level']}-level, {c['fps']} fps, "
                 f"{c['exposure_ms']} ms exposure, fit={c['fit']}, B={summary['rig']['baseline']} m", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    print('wrote', path)


# ----------------------------------------------------------------------------- live capture
class UVCCamera(threading.Thread):
    """Free-running UVC capture thread. Timestamp = V4L2 buffer timestamp (CLOCK_MONOTONIC,
    set by uvcvideo when the frame's first USB packet arrives) minus a calibrated latency
    offset, giving an estimate of mid-exposure time."""

    def __init__(self, index, out_q, width=1280, height=800, fps=100, exposure_100us=10,
                 latency_s=0.012, gray=False, ci=0):
        super().__init__(daemon=True)
        self.ci, self.q, self.latency, self.gray = ci, out_q, latency_s, gray
        self.cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f'cannot open camera {index}')
        c = self.cap
        c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        c.set(cv2.CAP_PROP_FRAME_WIDTH, width); c.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        c.set(cv2.CAP_PROP_FPS, fps)
        c.set(cv2.CAP_PROP_BUFFERSIZE, 2)
        c.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)        # V4L2 'manual' (1); 3 = aperture priority
        c.set(cv2.CAP_PROP_EXPOSURE, exposure_100us)  # exposure_time_absolute, 100 us units
        self.running = True
        self.n = 0
        self.ts_source = 'v4l2'

    def run(self):
        while self.running:
            if not self.cap.grab():
                continue
            t_host = time.monotonic()
            t_buf = self.cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
            ok, img = self.cap.retrieve()
            if not ok:
                continue
            if not (abs(t_buf - t_host) < 1.0):            # backend gave no usable timestamp
                t_buf = t_host; self.ts_source = 'host'
            if self.gray and img.ndim == 3:
                img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            self.n += 1
            self.q.put((t_buf - self.latency, self.ci, img, t_host))

    def stop(self):
        self.running = False
        time.sleep(0.05)
        self.cap.release()


def run_live(args):
    cams = list(load_calibration(args.calib)[:2])
    q = queue.Queue(maxsize=64)
    caps = [UVCCamera(idx, q, fps=args.fps, exposure_100us=int(round(args.exposure_ms * 10)),
                      latency_s=args.latency_ms / 1000, gray=args.detector == 'mono', ci=i)
            for i, idx in enumerate(args.cams)]
    sender = UdpSender(args.udp_host, args.udp_port)
    trk = StereoTracker(cams, detector_mode=args.detector, fit_mode=args.fit, sig_px=args.sig_px,
                        k=drag_k(args.model_cd),
                        sig_a=args.sig_a, sender=sender)
    for c in caps:
        c.start()
    # Frames are processed the moment they arrive (no re-ordering delay): the fit uses each
    # observation's own timestamp, and add_observation() keeps the window sorted.
    # If the CPU cannot keep up, drop stale frames rather than queue latency.
    print('tracking; Ctrl-C to stop')
    t_print = time.monotonic()
    try:
        while True:
            try:
                t, ci, img, t_host = q.get(timeout=0.5)
            except queue.Empty:
                continue
            if time.monotonic() - t_host > 0.02:
                continue                                     # stale: skip
            pr = trk.process(ci, t, img)
            if pr is not None and args.verbose:
                print(f"seq {pr['seq']} to-go {pr['t_arrive'] - time.monotonic():+.3f}s "
                      f"p=({pr['P'][0]:.3f},{pr['P'][1]:.3f},{pr['P'][2]:.3f})")
            if time.monotonic() - t_print > 5:
                t_print = time.monotonic()
                print(f"frames: {[c.n for c in caps]}, ts={[c.ts_source for c in caps]}, "
                      f"detect med {np.median(trk.timing['detect'][-500:]) * 1000 if trk.timing['detect'] else 0:.2f} ms")
    except KeyboardInterrupt:
        pass
    finally:
        for c in caps:
            c.stop()


def run_probe(args):
    """Report what the cameras actually deliver: mode, fps, timestamp jitter, inter-camera
    phase, decode cost. Run this first on real hardware."""
    import subprocess
    for idx in args.cams:
        try:
            out = subprocess.run(['v4l2-ctl', '-d', f'/dev/video{idx}', '--list-formats-ext'],
                                 capture_output=True, text=True, timeout=5).stdout
            print(f'--- /dev/video{idx}\n{out}')
        except Exception as e:  # noqa
            print('v4l2-ctl not available:', e)
    q = queue.Queue()
    caps = [UVCCamera(idx, q, fps=args.fps, exposure_100us=int(round(args.exposure_ms * 10)),
                      latency_s=0, ci=i) for i, idx in enumerate(args.cams)]
    for c in caps:
        c.start()
    t_end = time.monotonic() + 5
    ts = collections.defaultdict(list)
    bright = collections.defaultdict(list)       # mean frame brightness -> light flicker
    while time.monotonic() < t_end:
        try:
            t, ci, img, th = q.get(timeout=1)
            ts[ci].append((t, th))
            bright[ci].append(float(img[::8, ::8].mean()))
        except queue.Empty:
            pass
    for c in caps:
        c.stop()
    for ci, L in ts.items():
        L = np.array(L)
        d = np.diff(L[:, 0])
        print(f'cam{ci}: {len(L) / 5:.1f} fps, period {np.median(d) * 1000:.2f} ms, jitter(std) '
              f'{d.std() * 1000:.3f} ms, buffer->host delay {np.median(L[:, 1] - L[:, 0]) * 1000:.2f} ms, '
              f'timestamps from {caps[ci].ts_source}')
        b = np.array(bright[ci])
        if len(b) > 10:
            fl = b.std() / max(b.mean(), 1e-6) * 100
            print(f'cam{ci}: mean level {b.mean():.0f}/255 (aim 60-200 on the scene), frame-to-frame '
                  f'brightness flicker {fl:.2f}% {"OK" if fl < 1 else "-> mains/PWM flicker? use DC lights"}'
                  ' (keep the scene static during the probe)')
    if len(ts) == 2 and len(ts[0]) > 10 and len(ts[1]) > 10:
        a = np.array(ts[0])[:, 0]; b = np.array(ts[1])[:, 0]
        per = np.median(np.diff(a))
        ph = ((b[:, None] - a[None, :]) % per).min(axis=1)
        print(f'inter-camera phase: median {np.median(ph) * 1000:.2f} ms (drifts if free-running)')


# ----------------------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sim', action='store_true', help='synthesise cameras and throws')
    ap.add_argument('--probe', action='store_true', help='inspect real cameras')
    ap.add_argument('--listen', action='store_true', help='print UDP datagrams')
    ap.add_argument('--calib', default=os.path.join(HERE, 'calib', 'stereo.json'))
    ap.add_argument('--cams', type=int, nargs=2, default=[0, 2])
    ap.add_argument('--fps', type=float, default=100.0, help='B0332/B0385 MJPEG max is 100 (spec)')
    ap.add_argument('--exposure-ms', type=float, default=1.0)
    ap.add_argument('--latency-ms', type=float, default=12.0,
                    help='mid-exposure -> buffer timestamp; measure with the LED test')
    ap.add_argument('--detector', default='hsv', choices=['hsv', 'hsv+bg', 'bg', 'mono'])
    ap.add_argument('--fit', default='ray', choices=['ray', 'tri'])
    ap.add_argument('--sig-px', type=float, default=0.3, help='centroid noise used for weighting')
    ap.add_argument('--model-cd', type=float, default=CD_NOM, help='drag coefficient the fit assumes')
    ap.add_argument('--sig-a', type=float, default=0.1, help='prior sigma of unmodelled accel (m/s^2); 0 = off')
    ap.add_argument('--udp', action='store_true', help='(sim) also send datagrams')
    ap.add_argument('--udp-host', default='127.0.0.1')
    ap.add_argument('--udp-port', type=int, default=9870)
    # sim options
    ap.add_argument('--throws', type=int, default=30)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--sim-level', default='image', choices=['image', 'meas'])
    ap.add_argument('--meas-px', type=float, default=0.3, help='(meas level) centroid noise px')
    ap.add_argument('--baseline', type=float, default=None)
    ap.add_argument('--sync', action='store_true', help='(sim) hardware-triggered cameras')
    ap.add_argument('--drop', type=float, default=0.01, help='(sim) frame drop probability')
    ap.add_argument('--ts-jitter-ms', type=float, default=0.3)
    ap.add_argument('--extra-latency-ms', type=float, default=1.0, help='UDP + controller pickup')
    ap.add_argument('--jpeg-q', type=int, default=85)
    ap.add_argument('--no-calib-error', dest='calib_error', action='store_false')
    ap.add_argument('--out', default=None)
    ap.add_argument('--plot', default=None)
    ap.add_argument('--save-logs', action='store_true')
    ap.add_argument('-v', '--verbose', action='store_true')
    args = ap.parse_args(argv)
    if args.listen:
        return listen(args.udp_port)
    if args.sim:
        return run_sim(args)
    if args.probe:
        return run_probe(args)
    return run_live(args)


if __name__ == '__main__':
    main()
