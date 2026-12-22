"""Search for a throw that the motors can really do (cross-entropy search). Writes throw.json."""
import json, os, sys, time
os.environ["OMP_NUM_THREADS"] = os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np
from multiprocessing import Pool
from model import export_meshes
from sim import CatchSim, D, LO, HI
S = None
LOW = np.array([-100, -60, -100, -30, -120, -100, 0, -20, -10, .14]); HIGH = np.array([20, 55, 60, 80, 50, 60, 16, 20, 18, .6])

def init():
    global S; S = CatchSim(0, noise=0)

def held(yaw=0):
    """Put the arm in its after-catch pose with the ball resting in the cup."""
    S.reset(1); q = S.home.copy(); q[4] = -80*D - q[1] - q[2]; S.d.qpos[:6] = q; S.released = True; S.phase = "secure"
    S.c[:] = 0; S.c[0] = q; S.cT = 0; S.ct = 0; S.hold = 0; S.p0 = np.array([3., 0, .4])
    x, a = S.kin.fk(q); S.d.qpos[6:9] = x + a*.0; S.d.qvel[:] = 0
    for _ in range(500): S.step()

def score(th):
    held(); S.clear = 1.
    r = S.throw(th)
    if r["lost"] or r["vrel"] is None: return -20., None
    miss = abs(r["z"]-.4) if r["x"] >= 3 else (3-r["x"])*1.5 + 1.1
    s = -miss - 8*max(0, .02-r["clear"])*10 - 3*max(0, (r["speed"]/[20.4, 20.4, 42.9, 21, 21, 9]).max()-.75) - 20*r["sat"].sum()
    return s, r

if __name__ == "__main__":
    limit = float(sys.argv[1]) if len(sys.argv) > 1 else 55
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    out = sys.argv[3] if len(sys.argv) > 3 else "throw.json"
    rng = np.random.default_rng(seed); t0 = time.time()
    mu = np.array([-40, 40, -75, 15, -20, -50, 8, -4, 5, .3]); sd = (HIGH-LOW)/4; best = (-99, None, None)
    export_meshes()
    with Pool(7, init) as pool:
        g = 0
        while time.time()-t0 < limit:
            X = np.clip(rng.normal(mu, sd, (84, 10)), LOW, HIGH); R = pool.map(score, X, chunksize=3)
            o = np.argsort([-r[0] for r in R])[:12]
            if R[o[0]][0] > best[0]: best = (R[o[0]][0], X[o[0]], R[o[0]][1])
            E = np.vstack([X[o], best[1]]); mu = .3*mu + .7*E.mean(0); sd = .3*sd + .7*E.std(0) + (HIGH-LOW)*.004; g += 1
    np.set_printoptions(precision=2, suppress=True, linewidth=200)
    print(f"seed {seed}: {g} rounds, score {best[0]:.3f}\n th {best[1]}"); print({k: v for k, v in (best[2] or {}).items()})
    json.dump(dict(score=best[0], th=list(map(float, best[1]))), open(out, "w"))
