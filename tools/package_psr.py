"""Development only. Regenerate turbo solids, render meshes and voxel masks."""
from pathlib import Path
import runpy
import struct
import numpy as np
import trimesh
import build123d as b

root = Path(__file__).resolve().parents[1]
groups = runpy.run_path(str(root/'PSR4849G-fit/turbo.py'))['groups']
out = root/'FishGfx.ManifoldCad/TurboAssets'
out.mkdir(exist_ok=True)
# The linkage is rendered as a variable length cylinder between two anchors.
link = groups['IWG'].pop(1)
assert abs(link.volume - np.pi*16*np.linalg.norm([115,-15,-3])) < .001
groups['Rod'] = [b.Solid.make_cylinder(4, 1)]
for name, solids in groups.items():
    compound = b.Compound(list(solids), label=name)
    if name != 'Rod':
        b.export_step(compound, out/(name+'.step'))
    points, faces = compound.tessellate(.12, .15)
    mesh = trimesh.Trimesh(np.array([tuple(p) for p in points]), faces)
    grid = mesh.voxelized(1.5).fill()
    with (out/(name+'.mesh')).open('wb') as f:
        f.write(struct.pack('<ii', len(mesh.vertices), mesh.faces.size))
        f.write(mesh.vertices.astype('<f4').tobytes())
        f.write(mesh.vertex_normals.astype('<f4').tobytes())
        f.write(mesh.faces.astype('<i4').tobytes())
        f.write(struct.pack('<6i',*grid.shape,*np.rint(grid.translation/1.5).astype(int)))
        f.write(np.packbits(grid.matrix, bitorder='little').tobytes())
    print(name,len(solids),len(mesh.vertices),grid.shape,flush=True)
