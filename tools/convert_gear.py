"""Bake the three OpenGameArt display models for the XR64 MD3 loader.

Usage: blender -b --factory-startup -P tools/convert_gear.py -- NAME MODEL
NAME is hunting, enfield, or lightning. For lightning use the low-poly GLB.
The accompanying TGA is a 512 px reduction of the original base-color map.
"""
from pathlib import Path
import struct
import subprocess
import tempfile
import sys

import bpy
import numpy as np


def mesh_arrays(objects, basis):
    vertices, uv, normals, faces = [], [], [], []
    unique = {}
    for original in objects:
        obj = original.evaluated_get(bpy.context.evaluated_depsgraph_get())
        mesh = obj.to_mesh()
        mesh.calc_loop_triangles()
        world = np.array(obj.matrix_world)
        linear = basis @ world[:3, :3]
        normal_basis = np.linalg.inv(linear).T
        positions = [linear @ v.co + basis @ world[:3, 3] for v in mesh.vertices]
        mesh_uv = mesh.uv_layers.active
        if not mesh_uv:
            raise ValueError(f'Missing UVs on {obj.name}')
        for tri in mesh.loop_triangles:
            face = []
            for loop in tri.loops:
                vertex = mesh.loops[loop].vertex_index
                u, v = mesh_uv.data[loop].uv
                normal = normal_basis @ mesh.corner_normals[loop].vector
                normal /= max(1e-12, np.linalg.norm(normal))
                key = (obj.name, vertex, round(u, 6), round(v, 6), *normal.round(4))
                if key not in unique:
                    unique[key] = len(vertices)
                    vertices.append(positions[vertex])
                    normals.append(normal)
                    uv.append((u, 1 - v))
                face.append(unique[key])
            if np.linalg.det(linear) < 0:
                face.reverse()
            faces.append(face)
        obj.to_mesh_clear()
    return np.array(vertices), np.array(uv), np.array(normals), np.array(faces)


def surface(name, positions, uv, normals, triangles):
    selected, indices = np.unique(triangles, return_inverse=True)
    tri_data = indices.reshape(-1, 3)[:, ::-1].astype('<i4').tobytes()
    skin = struct.pack('<64si', f'gear/{name}.tga'.encode(), 0)
    texcoords = uv[selected].astype('<f4').tobytes()
    normal = normals[selected]
    latitude = np.rint(np.arctan2(normal[:, 1], normal[:, 0]) * 128 / np.pi).astype(int) % 256
    longitude = np.rint(np.arccos(np.clip(normal[:, 2], -1, 1)) * 128 / np.pi).astype(int)
    packed = np.zeros((len(selected), 4), dtype='<i2')
    packed[:, :3] = np.rint(positions[selected] * 2048)
    packed[:, 3] = ((latitude << 8) | longitude).astype('<u2').view('<i2')
    offsets = np.cumsum([108, len(tri_data), len(skin), len(texcoords), packed.nbytes])
    header = struct.pack('<4s64s10i', b'IDP3', name.encode(), 0, 1, 1, len(selected),
                         len(triangles), *offsets)
    return header + tri_data + skin + texcoords + packed.tobytes()


def convert(name, source):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    if source.suffix.lower() == '.fbx':
        bpy.ops.import_scene.fbx(filepath=str(source))
    elif source.suffix.lower() == '.glb':
        bpy.ops.import_scene.gltf(filepath=str(source))
    else:
        bpy.ops.wm.open_mainfile(filepath=str(source))
    objects = [o for o in bpy.context.scene.objects if o.type == 'MESH' and o.data.materials]
    basis = {
        'hunting': np.diag([-1, -1, 1]),
        'enfield': np.diag([-1, -1, 1]),
        'lightning': np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]]),
    }[name]
    pos, uv, normals, tri = mesh_arrays(objects, basis)
    if name == 'enfield':
        # The source FBX includes a loose presentation prop below the stock.
        # Its bounds are isolated from the rifle in the original coordinates.
        loose_prop = ((pos > [-0.03, -0.04, -0.42]) &
                      (pos < [0.37, 0.04, -0.33])).all(axis=1)
        tri = tri[~loose_prop[tri].all(axis=1)]
    if not all(np.isfinite(v).all() for v in [pos, uv, normals]):
        raise ValueError('Non-finite model data')
    if not 0 < len(tri) < 16000:
        raise ValueError('Unexpected mesh density, check source selection')
    lower, upper = pos.min(axis=0), pos.max(axis=0)
    extent = upper - lower
    if extent[0] < max(extent[1:]) * 2:
        raise ValueError('Expected longitudinal axis X')
    # Place the pivot just above the stock's grip and normalize display scale.
    pos -= lower + extent * [0.31, 0.5, 0.5]
    pos /= extent[0]
    group = [surface(name, pos, uv, normals, tri[i:i + 1200])
             for i in range(0, len(tri), 1200)]
    body = b''.join(group)
    low, high = pos.min(axis=0) * 32, pos.max(axis=0) * 32
    radius = np.max(np.linalg.norm(pos, axis=1)) * 32
    frame = struct.pack('<10f16s', *low, *high, 0, 0, 0, radius, b'rest')
    header = struct.pack('<4si64s9i', b'IDP3', 15, name.encode(), 0, 1, 0,
                         len(group), 0, 108, 164, 164, 164 + len(body))
    path = Path(__file__).resolve().parents[1] / 'assets' / 'gear' / f'{name}.md3'
    path.write_bytes(header + frame + body)
    # Read the original diffuse pixels directly, including glTF's embedded PNG.
    with tempfile.TemporaryDirectory() as directory:
        if name == 'lightning':
            image = next(im for im in bpy.data.images if im.name.startswith('BaseColorLow'))
            albedo = Path(directory) / 'albedo.png'
            albedo.write_bytes(image.packed_file.data)
        else:
            albedo = source.parent / ('Hunting Rifle.png' if name == 'hunting' else 'FP Hunting Rifle.png')
        subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', str(albedo), '-vf',
                        'scale=512:512:flags=lanczos', '-frames:v', '1', '-pix_fmt',
                        'bgr24', '-rle', '0', str(path.with_suffix('.tga'))], check=True)
    print(f'{name} baked with {len(tri)} triangles across {len(group)} surfaces')


if __name__ == '__main__':
    slug, path = sys.argv[sys.argv.index('--') + 1:]
    convert(slug, Path(path).resolve())
