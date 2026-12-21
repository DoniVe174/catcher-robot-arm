"""Render the README pictures: simulated catches as a GIF and an exploded view as a PNG.

    simv/bin/python make_media.py            # both, into ../docs
    simv/bin/python make_media.py --still    # one frame per throw, to check the framing

The motion comes from catch_sim.py, unchanged. Only the drawing differs: the real CAD part shapes
(../docs/m/meshes.json, with stand-in motors) replace the simple boxes that the physics uses.
"""
import argparse, base64, json, os, sys
if sys.platform.startswith('linux'):
    os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from catch_sim import Cfg, Sim, make_throw

HERE = os.path.dirname(os.path.abspath(__file__))
DOCS = os.path.join(HERE, '..', 'docs')
OR, WH, BK, CF, AL, BL = '#ff6a1a', '#f2f2ee', '#1b1d22', '#2b2e35', '#9aa0a8', '#2f7de1'
LINKS = ['world', 'turret', 'upper_arm', 'elbow', 'forearm', 'wrist', 'cup']
JOINT_EX = [(0, 0, 50), (0, 0, 90), (0, 0, 90), (60, 0, 0), (200, 0, 0), (120, 0, 0)]   # as in docs/arm3d.js
# mesh: (link, colour, exploded-view offset in mm), the same table as the design page's viewer
PARTS = {
    'plywood': (0, '#c9a46b', (0, 0, -150)), 'base_housing': (0, OR, (0, 0, -90)), 'J1_RS03': (0, BK, (0, 0, -5)),
    'turret': (1, OR, (0, 0, 0)), 'cheek_A_J2': (1, WH, (0, 45, 0)), 'cheek_B_J3': (1, WH, (0, -45, 0)),
    'J2_RS03': (1, BK, (0, 130, 0)), 'J3_RS02': (1, BK, (0, -130, 0)),
    'shoulder_plate_A': (2, OR, (0, 30, 0)), 'shoulder_plate_B': (2, OR, (0, -30, 0)),
    'brg_shoulder_A': (2, AL, (0, 12, 0)), 'brg_shoulder_B': (2, AL, (0, -12, 0)), 'drive_shaft_30T': (2, WH, (0, 0, 0)),
    'tube_upper_A': (2, CF, (0, 30, 45)), 'tube_upper_B': (2, CF, (0, -30, 45)),
    'mid_spacer': (2, WH, (-70, 0, 45)), 'idler_roller': (2, WH, (-110, 0, 45)), 'belt': (2, '#111214', (0, 0, 45)),
    'elbow_plate_A': (2, OR, (0, 30, 90)), 'elbow_plate_B': (2, OR, (0, -30, 90)),
    'brg_elbow_A': (2, AL, (0, 12, 90)), 'brg_elbow_B': (2, AL, (0, -12, 90)),
    'elbow_hub_60T': (3, WH, (0, 0, 0)), 'J4_DM4310': (3, BK, (45, 0, 0)),
    'forearm_flange': (4, OR, (0, 0, 0)), 'forearm_socket': (4, OR, (25, 0, 0)), 'tube_forearm': (4, CF, (75, 0, 0)),
    'wrist_yoke': (4, WH, (130, 0, 0)), 'J5_DM4310': (4, BK, (130, 90, 0)),
    'tool_plate': (5, OR, (0, 0, 0)), 'J6_STS3215': (5, BK, (40, 0, 0)),
    'cup': (6, OR, (0, 0, 0)), 'lip_ring': (6, BL, (50, 0, 0)),
}


def meshes():
    """CAD meshes in metres, in CAD world coordinates (upper arm vertical, forearm level = all joints at zero)."""
    lib = json.load(open(os.path.join(DOCS, 'm', 'meshes.json')))
    out = {}
    for n, m in lib.items():
        v = np.frombuffer(base64.b64decode(m['p']), np.uint16).reshape(-1, 3) * np.array(m['sc']) + np.array(m['lo'])
        f = np.frombuffer(base64.b64decode(m['i']), np.uint16 if m['w'] == 2 else np.uint32).reshape(-1, 3)
        out[n] = (v / 1000, f.astype(int))
    out['belt'] = belt()
    return out


def belt(hs=0.147, ze=0.45859, r1=0.0239, r2=0.0477, w=0.0125, n=120):
    """The HTD belt: the loop around both pulleys, found from the outward normal at each angle."""
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    nx, nz = np.cos(a), np.sin(a)
    top = ze * nz + r2 > hs * nz + r1
    loops = [np.c_[(np.where(top, r2, r1) + o) * nx, np.where(top, ze, hs) + (np.where(top, r2, r1) + o) * nz] for o in (0.0016, -0.0012)]
    V = np.concatenate([np.c_[l[:, 0], np.full(n, y), l[:, 1]] for l in loops for y in (-w, w)])
    F = []
    for i in range(n):
        j = (i + 1) % n
        for p, q, flip in ((0, 1, 0), (2, 3, 1), (0, 2, 1), (1, 3, 0)):   # outside, inside, two edges
            quad = [p * n + i, p * n + j, q * n + j, q * n + i]
            quad = quad[::-1] if flip else quad
            F += [quad[:3], [quad[0], quad[2], quad[3]]]
    return V, np.array(F)


def rgba(h):
    return [int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)] + [1]


def render_model(exploded=False):
    s = mujoco.MjSpec.from_file(os.path.join(HERE, 'catcher.xml'))
    base = s.copy().compile()
    d0 = mujoco.MjData(base)
    mujoco.mj_kinematics(base, d0)
    for g in s.geoms:
        if g.name not in ('bench',) and 'ball' not in g.name:
            g.rgba = [0, 0, 0, 0]
    bm = s.add_material(name='matte_ball')
    bm.rgba, bm.specular = [0.75, 0.88, 0.10, 1], 0
    for g in s.geoms:
        if 'ball' in g.name:
            g.material, g.rgba = 'matte_ball', [0.75, 0.88, 0.10, 1]
    for t in s.textures:
        if t.type == mujoco.mjtTexture.mjTEXTURE_SKYBOX:
            t.builtin = mujoco.mjtBuiltin.mjBUILTIN_FLAT
            t.rgb1 = t.rgb2 = [0.93, 0.945, 0.965]
    b = s.geom('bench')
    fl = s.add_material(name='floor')
    fl.rgba, fl.emission, fl.specular, fl.reflectance = [0.50, 0.52, 0.55, 1], 0, 0, 0
    b.material = 'floor'
    b.rgba = [0.50, 0.52, 0.55, 1]
    b.size = [40, 40, 0.02]
    for l in s.lights:                       # directional, so the floor is evenly lit out to the edge of the picture
        l.type = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
    if exploded:
        b.pos[2] = -0.30
    s.stat.extent, s.stat.center = 1.2, [0.3, 0, 0.3]      # keeps the shadow map on the arm, not the whole floor
    s.visual.quality.shadowsize = 8192
    s.visual.global_.offwidth, s.visual.global_.offheight = 2400, 2000
    s.visual.quality.offsamples = 8
    s.visual.headlight.ambient = [0.38] * 3
    s.visual.headlight.diffuse = [0.35] * 3
    for n, (v, f) in meshes().items():
        link, col, off = PARTS[n]
        me = s.add_mesh(name='m_' + n)
        me.uservert, me.userface = v.ravel().tolist(), f.ravel().tolist()
        me.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
        mat = s.add_material(name='mat_' + n)
        mat.rgba, mat.specular, mat.shininess = rgba(col), 0.25, 0.4
        body = s.worldbody if link == 0 else s.body(LINKS[link])
        p = d0.xpos[base.body(LINKS[link]).id] if link else np.zeros(3)
        ex = (np.array(off) + np.sum(JOINT_EX[:link], 0)) / 1000 if exploded else np.zeros(3)
        body.add_geom(name='v_' + n, type=mujoco.mjtGeom.mjGEOM_MESH, meshname='m_' + n, material='mat_' + n,
                      pos=ex - p, mass=0, contype=0, conaffinity=0)
    return s.compile()


def camera(look, dist, az, el):
    c = mujoco.MjvCamera()
    c.lookat[:], c.distance, c.azimuth, c.elevation = look, dist, az, el
    return c


def no_markers():
    o = mujoco.MjvOption()
    o.sitegroup[:] = 0
    return o


def font(px):
    import matplotlib.font_manager as fm
    return ImageFont.truetype(fm.findfont('DejaVu Sans'), px)


def catch(cfg, i):
    """Replays throw i of the catch_sim.py set and returns the recorded motion if it was caught."""
    sim = Sim(cfg)
    th = make_throw(np.random.default_rng([cfg.seed, i]), cfg.throw_set, cfg.fps)
    r = sim.run(th, np.random.default_rng([cfg.seed, i, 7]), record=True)
    return r if r['caught'] else None


def gif(path, throws, still, W=720, H=440, fps=20, slow=5, before=0.36, after=0.24):
    m = render_model()
    d = mujoco.MjData(m)
    R = mujoco.Renderer(m, H * 2, W * 2)
    cam = camera([0.38, 0, 0.37], 1.3, 128, -27)
    frames = []
    for i in throws:
        r = catch(Cfg(beta=0.3), i)
        if r is None:
            print('throw', i, 'was not caught; skipped')
            continue
        ts = np.array([x['t'] for x in r['rec']])
        tc = r['t_contact']
        marks = np.arange(tc - before, tc + after, 1 / fps / slow)
        marks = [tc - 0.08, tc + 0.1] if still else marks
        for t in marks:
            d.qpos[:] = r['rec'][int(np.argmin(abs(ts - t)))]['qpos']
            mujoco.mj_forward(m, d)
            R.update_scene(d, camera=cam, scene_option=no_markers())
            im = Image.fromarray(R.render()).resize((W, H), Image.LANCZOS)
            dr = ImageDraw.Draw(im)
            dr.text((16, H - 30), f'Simulation, {slow}× slow motion   ·   ball {r["speed"]:.1f} m/s', fill=(60, 68, 82), font=font(14))
            frames.append(im)
        print(f'throw {i}: {r["speed"]:.1f} m/s, contact at {tc:.2f} s')
    if still:
        sheet = Image.new('RGB', (W * 2, H * (len(frames) // 2)))
        for k, im in enumerate(frames):
            sheet.paste(im, (W * (k % 2), H * (k // 2)))
        return sheet.save(path)
    pal = Image.new('RGB', (W, H * 5))
    for k in range(4):
        pal.paste(frames[int((k + 0.5) * len(frames) / 4)], (0, H * k))
    # the ball and lip are small, so give their colours a band of their own or the palette drops them
    for k, c in enumerate([(0.78, 0.92, 0.1), rgba(BL)[:3]]):
        for x in range(W):
            f = 0.35 + 0.95 * x / W
            pal.paste(tuple(min(int(255 * v * f), 255) for v in c), (x, H * 4 + k * H // 2, x + 1, H * 4 + (k + 1) * H // 2))
    pal = pal.quantize(160, method=Image.Quantize.MEDIANCUT)
    q = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
    q[0].save(path, save_all=True, append_images=q[1:], duration=1000 // fps, loop=0, optimize=True)
    print(path, len(q), 'frames', os.path.getsize(path) // 1024, 'KB')


def exploded(path, W=1100, H=1000):
    m = render_model(True)
    d = mujoco.MjData(m)
    m.geom('bench').rgba[3] = 0
    d.qpos[-7:-4] = [0, 0, -50]
    mujoco.mj_forward(m, d)
    R = mujoco.Renderer(m, H * 2, W * 2)
    R.update_scene(d, camera=camera([0.36, 0, 0.31], 2.1, 128, -16), scene_option=no_markers())
    im = np.array(R.render())
    ys, xs = np.where(abs(im.astype(int) - im[0, 0]).sum(2) > 12)      # crop to the arm, with a margin
    y0, y1, x0, x1 = max(ys.min() - 50, 0), ys.max() + 50, max(xs.min() - 50, 0), xs.max() + 50
    Image.fromarray(im[y0:y1, x0:x1]).save(path, optimize=True)
    print(path, os.path.getsize(path) // 1024, 'KB')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--still', action='store_true')
    ap.add_argument('--throws', type=int, nargs='+', default=[3, 0, 2])
    ap.add_argument('--out', default=DOCS)
    a = ap.parse_args()
    gif(os.path.join(a.out, 'catch_still.png' if a.still else 'catch.gif'), a.throws, a.still)
    exploded(os.path.join(a.out, 'exploded.png'))
