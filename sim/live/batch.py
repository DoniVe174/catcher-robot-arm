"""Throw many balls under different conditions. Usage: python batch.py [throws per case]"""
import os, sys, json, time
os.environ["OMP_NUM_THREADS"] = os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np
from multiprocessing import Pool
from model import export_meshes
from sim import CatchSim, HERE_THROW

CASES = {
    "Baseline (30 x 30 cm window)": {},
    "Wide window (60 x 50 cm)": dict(window=(.30, .25)),
    "Camera noise x2": dict(noise=2.0),
    "Camera noise x3": dict(noise=3.0),
    "Vision delay 60 ms": dict(latency=.060),
    "Bouncy cup (poor foam)": dict(foam=(.006, .3)),
    "Arm 20% heavier, friction x2": dict(mass_scale=1.2, friction_scale=2.0),
    "Motors at 50% torque": dict(torque_scale=.5),
}
_c = {}
def one(a):
    name, seed = a
    if name not in _c: _c.clear(); _c[name] = CatchSim(0, **CASES[name])
    s = _c[name]; s.reset(seed); r = s.run(throw=HERE_THROW); r["case"] = name; return r

if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 100; t0 = time.time()
    export_meshes()                                  # once, before the workers start
    with Pool(max(2, min(14, os.cpu_count()-4))) as p:
        R = p.map(one, [(c, 1000+k) for c in CASES for k in range(n)], chunksize=10)
    print(f"{'case':32s} caught   returned*  peak N.m J1/J2/J3    peak rad/s J1/J2/J3   min gap")
    for c in CASES:
        r = [x for x in R if x["case"] == c]; k = [x for x in r if x["caught"]]; th = [x["thrown"] for x in k if x["thrown"]]
        good = [t for t in th if not t["lost"] and t["x"] >= 3 and abs(t["y"]) < .3 and abs(t["z"]-.4) < .3]
        allr = r + th; pk = np.max([x["peak"] for x in allr], 0); sp = np.max([x["speed"] for x in allr], 0)
        print(f"{c:32s} {len(k):3d}/{n}  {len(good):3d}/{len(k):<3d}    {pk[0]:5.1f} {pk[1]:5.1f} {pk[2]:5.1f}      {sp[0]:5.1f} {sp[1]:5.1f} {sp[2]:5.1f}"
              f"      {min(x['clear'] for x in allr)*100:5.1f} cm")
    print(f"* back within 30 cm of where the thrower let go, 3 m away.   {time.time()-t0:.0f} s")
