"""Live 3D view: the arm catches a ball and throws it back, over and over.
Keys: SPACE pause, S slow motion, N next throw. Mouse: drag to orbit, scroll to zoom."""
import argparse, time
import numpy as np
import mujoco, mujoco.viewer
from sim import CatchSim, HERE_THROW

ap = argparse.ArgumentParser()
ap.add_argument("--throws", type=int, default=0, help="stop after this many (0 = keep going)")
ap.add_argument("--seed", type=int, default=0); ap.add_argument("--noise", type=float, default=1.0)
ap.add_argument("--wide", action="store_true", help="60 x 50 cm catch window"); ap.add_argument("--slow", action="store_true")
a = ap.parse_args()
sim = CatchSim(a.seed, noise=a.noise, window=(.3, .25) if a.wide else (.15, .15))
st = dict(pause=False, slow=a.slow, next=False)

def key(k):
    if k == 32: st["pause"] ^= True
    elif k in (83, 115): st["slow"] ^= True
    elif k in (78, 110): st["next"] = True

caught = back = n = 0; seed = a.seed
with mujoco.viewer.launch_passive(sim.m, sim.d, key_callback=key, show_left_ui=False, show_right_ui=False) as v:
    v.cam.lookat[:] = [1.1, 0, .25]; v.cam.distance = 3.6; v.cam.azimuth = 115; v.cam.elevation = -14
    v.opt.geomgroup[3] = 0
    while v.is_running() and (not a.throws or n < a.throws):
        with v.lock(): sim.reset(seed)
        trail = []; msg = "watching"; result = None; end = None; st["next"] = False; clock = time.perf_counter(); s0 = 0.
        while v.is_running() and not st["next"]:
            if st["pause"]: time.sleep(.02); clock = time.perf_counter(); s0 = sim.d.time; continue
            with v.lock():
                for _ in range(8 if st["slow"] else 32):
                    sim.step()
                t = sim.d.time; ball = sim.d.qpos[6:9].copy()
                if sim.phase == "secure" and result is None and t > sim.tc + .7:
                    result = sim.in_cup(); caught += result
                    if result and HERE_THROW: sim.start_throw(HERE_THROW, t)
                    else: end = t + .8
                if result is None and end is None and t > 2.2: result = False; end = t + .5
                if sim.phase in ("throw", "done") and end is None and (ball[0] >= 3 or ball[2] < -.7):
                    good = ball[0] >= 3 and abs(ball[1]-sim.p0[1]) < .3 and abs(ball[2]-.4) < .3
                    back += good; end = t + .5; msg = "returned" if good else "throw missed"
                if end is None: msg = {"wait": "watching the ball", "move": "moving to intercept", "secure": "securing"}.get(sim.phase, "throwing back")
                elif result is False: msg = "missed"
                if not trail or np.linalg.norm(ball-trail[-1]) > .05: trail.append(ball)
                scn = v.user_scn; scn.ngeom = 0
                def dot(p, r, c):
                    if scn.ngeom < scn.maxgeom:
                        mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, r), np.asarray(p, float), np.eye(3).ravel(), np.array(c, np.float32)); scn.ngeom += 1
                for p in trail[-160:]: dot(p, .007, (.8, .95, .15, .6))
                if sim.phase == "move":
                    for p in sim.path[::6]:
                        if p[0] > .1 and p[2] > -.1: dot(p, .006, (.3, .7, 1, .6))
                    dot(sim.pred, .02, (1, .3, .3, .8))
            v.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, "Throw\nStatus\nCaught\nReturned\nJ2 motor\nKeys",
                         f"{n+1}\n{msg}\n{caught}\n{back}\n{sim.d.ctrl[1]:.0f} of 60 N.m\nSPACE pause, S slow, N next"))
            v.sync()
            if end is not None and sim.d.time > end: break
            wait = (sim.d.time-s0)*(4 if st["slow"] else 1) - (time.perf_counter()-clock)
            if wait > 0: time.sleep(wait)
            elif wait < -.2: clock = time.perf_counter(); s0 = sim.d.time
        n += 1; seed += 1
print(f"{n} throws: {caught} caught, {back} returned")
