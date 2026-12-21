"""Watch simulated catches in a 3D window, drawn with the real CAD part shapes.

    python watch.py                  # gentle tosses, 4x slow motion, a new throw each time
    python watch.py --speed 1        # real time
    python watch.py --fast           # faster, flatter throws (more misses)
    python watch.py --pose           # no throws, just the arm standing still

On a Mac use `mjpython` instead of `python`. Close the window to stop.
Mouse: left-drag to turn, right-drag to move, scroll to zoom.
"""
import argparse, os, time
os.environ['MUJOCO_GL'] = 'glfw'      # works on Windows, Mac and Linux; must come before the imports below
import mujoco
import mujoco.viewer
import numpy as np
from catch_sim import Cfg, Sim, make_throw
from make_media import render_model


def record(cfg, i):
    """Simulate throw i, exactly as catch_sim.py does, and return its recorded motion."""
    throw = make_throw(np.random.default_rng([cfg.seed, i]), cfg.throw_set, cfg.fps)
    return Sim(cfg).run(throw, np.random.default_rng([cfg.seed, i, 7]), record=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.25, help='playback speed, 1 = real time')
    ap.add_argument('--fast', action='store_true', help='faster, flatter throws')
    ap.add_argument('--pose', action='store_true', help='show the arm standing still')
    ap.add_argument('--start', type=int, default=0, help='number of the first throw')
    a = ap.parse_args()
    if a.speed <= 0:
        ap.error('--speed must be more than 0')

    m = render_model()
    d = mujoco.MjData(m)
    if a.pose:
        d.qpos[-7:-4] = [0, 0, -50]            # keep the ball out of the picture
    mujoco.mj_forward(m, d)
    cfg = Cfg(beta=0.3, throw_set='fast' if a.fast else 'toss')      # beta: the recommended cup tilt

    with mujoco.viewer.launch_passive(m, d, show_left_ui=False, show_right_ui=False) as v:
        with v.lock():
            v.cam.lookat[:] = [0.38, 0, 0.37]
            v.cam.distance, v.cam.azimuth, v.cam.elevation = 1.6, 128, -22
            v.opt.sitegroup[:] = 0
        v.sync()
        i = a.start
        while v.is_running():
            if a.pose:
                time.sleep(0.03)
                v.sync()
                continue
            r = record(cfg, i)
            print(f"throw {i}: {r['speed']:.1f} m/s, {'caught' if r['caught'] else 'missed'}", flush=True)
            ts = np.array([x['t'] for x in r['rec']])
            t0 = time.perf_counter()
            while v.is_running():
                t = ts[0] + (time.perf_counter() - t0) * a.speed
                k = min(int(np.searchsorted(ts, t)), len(ts) - 1)
                with v.lock():
                    d.qpos[:] = r['rec'][k]['qpos']
                    mujoco.mj_forward(m, d)
                v.sync()
                if t > ts[-1] + 0.8 * a.speed:      # hold the last frame for 0.8 s
                    break
                time.sleep(1 / 60)
            i += 1


if __name__ == '__main__':
    main()
