"""Save the original CAD solids in their neutral assembly frame (millimetres)."""
import argparse
import json
import sys
from io import BytesIO
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import trimesh


def load_solid(name, solid, print_stl):
    raw = solid.to_mesh64()
    source_vertices = np.asarray(raw.vert_properties)[:, :3]
    vertices, index = np.unique(np.round(source_vertices, decimals=7), axis=0, return_inverse=True)
    faces = index[np.asarray(raw.tri_verts)]
    mesh = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
    assert mesh.is_volume and mesh.is_watertight and mesh.is_winding_consistent, name
    assert len(solid.decompose()) == 1, name
    assert np.allclose(mesh.bounds.ravel(), solid.bounding_box(), atol=1e-5), name
    assert np.isclose(mesh.volume, solid.volume(), rtol=1e-6), name
    printed = trimesh.load_mesh(BytesIO(print_stl), file_type='stl')
    assert np.isclose(mesh.volume, printed.volume, rtol=1e-5), name
    assert np.allclose(np.sort(mesh.extents), np.sort(printed.extents), atol=1e-4), name
    print(name, len(vertices), len(faces), np.round(mesh.bounds, 3).tolist(), round(mesh.volume, 3))
    return {'name': name, 'vertices': vertices.tolist(), 'triangles': faces.tolist()}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('design', type=Path, help='Folder containing CAD and EXP-EV30-size-STL.zip')
    p.add_argument('output', type=Path)
    args = p.parse_args()
    sys.path.insert(0, str(args.design.resolve() / 'CAD'))
    from chassis import build_base, build_treadle
    from drive import build_crank, build_link
    bodies = [('Base', build_base()), ('Treadle', build_treadle()),
              ('Crank', build_crank()), ('Link', build_link())]
    with ZipFile(args.design / 'EXP-EV30-size-STL.zip') as archive:
        geometry = [load_solid(name, solid, archive.read(f'{i:02d}_{name}.stl'))
                    for i, (name, solid) in enumerate(bodies, 1)]
    args.output.write_text(json.dumps({'units': 'mm', 'parts': geometry}, separators=(',', ':'), allow_nan=False))


if __name__ == '__main__':
    main()
