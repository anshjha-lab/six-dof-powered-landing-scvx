"""Run inside Blender after importing and orienting an OBJ/STL rocket mesh.

Blender world +X must point toward the nose. All mesh objects in the scene
are exported; remove unrelated objects before running this script.
"""
import json
import sys
from pathlib import Path
import bpy

args = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
output = Path(args[0] if args else 'rocket_mesh.json').resolve()
vertices, faces, colors = [], [], []
depsgraph = bpy.context.evaluated_depsgraph_get()
for obj in bpy.context.scene.objects:
    if obj.type != 'MESH':
        continue
    evaluated = obj.evaluated_get(depsgraph)
    mesh = evaluated.to_mesh()
    try:
        offset = len(vertices)
        vertices.extend(list(evaluated.matrix_world @ v.co) for v in mesh.vertices)
        mesh.calc_loop_triangles()
        for tri in mesh.loop_triangles:
            faces.append([offset + index + 1 for index in tri.vertices])
            material = mesh.materials[tri.material_index] if tri.material_index < len(mesh.materials) else None
            colors.append(list(material.diffuse_color[:3]) if material else [0.8, 0.82, 0.85])
    finally:
        evaluated.to_mesh_clear()
if not vertices or not faces:
    raise ValueError('No mesh triangles found. Import a rocket mesh first.')
lower = [min(v[i] for v in vertices) for i in range(3)]
upper = [max(v[i] for v in vertices) for i in range(3)]
if upper[0] <= lower[0]:
    raise ValueError('Orient the rocket length along world +X before exporting.')
scale = 42.0 / (upper[0] - lower[0])
vertices = [[(v[0]-lower[0])*scale-14,
             (v[1]-(lower[1]+upper[1])/2)*scale,
             (v[2]-(lower[2]+upper[2])/2)*scale] for v in vertices]
output.parent.mkdir(parents=True, exist_ok=True)
output.write_text(json.dumps(dict(vertices=vertices, faces=faces, faceColors=colors)), encoding='utf-8')
print(f'Exported {len(faces)} triangles to {output}')
