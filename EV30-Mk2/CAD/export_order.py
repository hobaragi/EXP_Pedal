"""Export the four printable parts in millimetres, one watertight STL per part."""
import argparse
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
import trimesh

from chassis import POT_MOUNT_BORE, build_base, build_treadle
from drive import build_crank, build_link


def print_mesh(solid, orientation):
    solid = solid.rotate(orientation)
    raw = solid.to_mesh()
    vertices = np.asarray(raw.vert_properties)[:, :3].copy()
    vertices -= vertices.min(axis=0)
    mesh = trimesh.Trimesh(vertices=vertices, faces=np.asarray(raw.tri_verts), process=True)
    if not (mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0):
        raise ValueError("Invalid printable surface")
    return mesh


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--pot-bore", type=float, default=POT_MOUNT_BORE, help="Finished potentiometer bushing hole, mm")
    parser.add_argument("--jack-bore", type=float, default=10.4, help="Finished jack bushing hole, mm")
    parser.add_argument("--shaft", type=float, default=6.0, help="Outside diameter of the knurled shaft, mm")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    parts = [
        ("01_Base", build_base(args.pot_bore, args.jack_bore), (0, 0, 0)),
        ("02_Treadle", build_treadle(), (180, 0, 0)),
        ("03_Crank", build_crank(args.shaft), (90, 0, 0)),
        ("04_Link", build_link(), (90, 0, 0)),
    ]
    with ZipFile(args.output / "EXP-Mk2-STL.zip", "w", ZIP_DEFLATED) as archive:
        for name, solid, orientation in parts:
            if len(solid.decompose()) != 1:
                raise ValueError(f"{name} contains disconnected material")
            mesh = print_mesh(solid, orientation)
            encoded = mesh.export(file_type="stl")
            archive.writestr(f"{name}.stl", encoded)
            print(f"{name} | {np.round(mesh.extents, 2)} mm | {len(mesh.faces)} faces | {mesh.volume:.1f} cubic mm")


if __name__ == "__main__":
    main()
