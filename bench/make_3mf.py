"""Make the stage 1 print files (.3mf) from the STL files.

    python make_3mf.py            # writes out/3mf/*.3mf

Each file holds the parts the right way up on a 256 x 256 mm plate (Bambu A1), with walls, infill and
supports stored on each part. Choose the printer and filament in Bambu Studio.
Needs trimesh and numpy.
"""
import os
import zipfile
from xml.sax.saxutils import quoteattr

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
COUPONS = os.path.join(HERE, '..', 'cad', 'out', 'coupons')
OUT = os.path.join(HERE, 'out', '3mf')

STRONG = {'wall_loops': '6', 'sparse_infill_density': '50%', 'sparse_infill_pattern': 'gyroid'}
AS_IS = np.eye(3)
Y_UP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])          # the hub's nose goes on the plate

# file: [(name, STL, rotation, plate position of the centre, settings)]
FILES = {
    '1-fit-coupons': [
        ('RS02_output coupon', os.path.join(COUPONS, 'coupon_RS02_output.stl'), AS_IS, (75, 128),
         {**STRONG, 'enable_support': '0'}),
        ('RS02_mount coupon', os.path.join(COUPONS, 'coupon_RS02_mount.stl'), AS_IS, (155, 128),
         {**STRONG, 'enable_support': '0'}),
    ],
    # supports fill only the top of the big motor hole
    '2-stand': [('stand', os.path.join(HERE, 'out', 'stand.stl'), AS_IS, (128, 128),
                 {**STRONG, 'enable_support': '1', 'support_type': 'tree(auto)', 'support_on_build_plate_only': '0'})],
    # supports hold up the arm; "build plate only" keeps them out of the bar slot
    '3-hub': [('hub', os.path.join(HERE, 'out', 'hub.stl'), Y_UP, (128, 128),
               {**STRONG, 'enable_support': '1', 'support_type': 'normal(auto)', 'support_on_build_plate_only': '1'})],
}

TYPES = '''<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
 <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
 <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
 <Default Extension="config" ContentType="text/xml"/>
</Types>
'''
RELS = '''<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
 <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>
'''


def load(stl, rot):
    m = trimesh.load(stl)
    assert m.is_watertight and m.volume > 0, stl
    v = m.vertices @ rot.T
    v = v - [*(v[:, :2].min(0) + v[:, :2].max(0)) / 2, v[:, 2].min()]        # centred in x and y, sitting on z = 0
    return v, m.faces


def write(path, parts):
    objects, items, config = [], [], []
    for k, (name, stl, rot, (x, y), settings) in enumerate(parts):
        mesh, obj = 2 * k + 1, 2 * k + 2
        v, f = load(stl, rot)
        lo, hi = v[:, :2].min(0) + (x, y), v[:, :2].max(0) + (x, y)
        assert (lo > 5).all() and (hi < 251).all(), f'{name} is off the plate'
        verts = '\n'.join('     <vertex x="%.5f" y="%.5f" z="%.5f"/>' % tuple(p) for p in v)
        tris = '\n'.join('     <triangle v1="%d" v2="%d" v3="%d"/>' % tuple(t) for t in f)
        objects.append(f'  <object id="{mesh}" type="model" name={quoteattr(name)}>\n   <mesh>\n    <vertices>\n{verts}\n'
                       f'    </vertices>\n    <triangles>\n{tris}\n    </triangles>\n   </mesh>\n  </object>\n'
                       f'  <object id="{obj}" type="model" name={quoteattr(name)}>\n   <components>\n'
                       f'    <component objectid="{mesh}"/>\n   </components>\n  </object>\n')
        items.append(f'  <item objectid="{obj}" transform="1 0 0 0 1 0 0 0 1 {x} {y} 0"/>\n')
        meta = ''.join(f'  <metadata key="{a}" value={quoteattr(b)}/>\n' for a, b in {'name': name, **settings}.items())
        config.append(f' <object id="{obj}">\n{meta}  <part id="{mesh}" subtype="normal_part">\n'
                      f'   <metadata key="name" value={quoteattr(name)}/>\n  </part>\n </object>\n')
    model = ('<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" '
             'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">\n'
             ' <metadata name="Title">Catcher robot arm, stage 1</metadata>\n <resources>\n' + ''.join(objects) +
             ' </resources>\n <build>\n' + ''.join(items) + ' </build>\n</model>\n')
    settings = '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n' + ''.join(config) + '</config>\n'
    with zipfile.ZipFile(path, 'w', zipfile.ZIP_DEFLATED) as z:
        for n, s in (('[Content_Types].xml', TYPES), ('_rels/.rels', RELS), ('3D/3dmodel.model', model),
                     ('Metadata/model_settings.config', settings)):
            z.writestr(zipfile.ZipInfo(n, (2026, 1, 1, 0, 0, 0)), s, zipfile.ZIP_DEFLATED)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    for n, parts in FILES.items():
        p = os.path.join(OUT, n + '.3mf')
        write(p, parts)
        print(f'{os.path.relpath(p)}  {os.path.getsize(p) // 1024} KB')
