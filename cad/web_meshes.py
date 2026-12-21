"""Export light meshes for the design page's 3D viewer (stand-in actuators only)."""
import sys, os, json, importlib.util
import cadquery as cq
here = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('c', os.path.join(here, 'catcher.py')); c = importlib.util.module_from_spec(spec); spec.loader.exec_module(c)
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
names = []
for n, fn, mat, *_ in c.PRINTED:
    if n == 'camera_clamp': continue
    cq.exporters.export(fn(), os.path.join(out, n + '.stl'), tolerance=0.25, angularTolerance=0.35); names.append(n)
for n, sh in c.bought(None).items():
    cq.exporters.export(cq.Workplane().add(sh), os.path.join(out, n + '.stl'), tolerance=0.25, angularTolerance=0.35); names.append(n)
json.dump(dict(names=names, H_S=c.H_S, Z_EL=c.Z_EL, X_WR=c.X_WR), open(os.path.join(out, 'index.json'), 'w'))
