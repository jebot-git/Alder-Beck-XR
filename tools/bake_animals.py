"""Bake the Kelgar animals and Teh_Bucket's boar into XR64's MD3 coordinates.

Usage: blender --factory-startup -b --disable-autoexec SOURCE.blend \
    --python-exit-code 1 -P tools/bake_animals.py -- assets/animals
Requires ImageMagick 7 for resampling the packed diffuse images.
"""
import math
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import bpy
import numpy as np


SPECIES = {"deer1": "stag", "doe": "doe", "boar_0": "boar", "rabbit": "rabbit"}
species = SPECIES[Path(bpy.data.filepath).stem]
layers = {
    "stag": {"Body": "body", "Head": "head", "Horns": "deer-antlers.png", "Eyes": None},
    "doe": {"Body": "doe-body", "Head": "doe-head", "Eyes": None},
    "boar": {"boar_mesh.000": "boar"},
    # The opaque base mesh contains the complete skin, ears and eyes.
    "rabbit": {"Rabbit": "rabbot-skinn"},
}[species]
height = {"stag": 1.80, "doe": 1.34, "boar": .83, "rabbit": .32}[species]
destination = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
destination.mkdir(parents=True, exist_ok=True)
objects = [bpy.data.objects[name] for name in layers]
arm = next(o for o in bpy.context.scene.objects if o.type == "ARMATURE")
arm.animation_data.use_nla = False
scene = bpy.context.scene
clip_names = ("idle", "walk", "run", "feed", "drink", "rest", "alert", "hurt", "fall")
deer = species in ("stag", "doe")
grid = 1 if len(objects) == 1 else 2
tile = 256


def bake_atlas():
    with tempfile.TemporaryDirectory() as work:
        cmd = ["magick", "-size", f"{grid*tile}x{grid*tile}", "xc:#211810"]
        for index, image in enumerate(layers.values()):
            if image is None:
                continue
            path = Path(work) / f"{index}.png"
            path.write_bytes(bpy.data.images[image].packed_file.data)
            x, y = index % grid * tile, index // grid * tile
            cmd += ["(", str(path), "-background", "#403022", "-alpha", "remove",
                    "-resize", f"{tile}x{tile}!", ")", "-geometry", f"+{x}+{y}", "-composite"]
        subprocess.run(cmd + ["-alpha", "off", "-type", "TrueColor", "-depth", "8",
                              "-compress", "None", str(destination / f"{species}.tga")], check=True)


def evaluate(action_name, frame):
    action = bpy.data.actions[action_name]
    arm.animation_data.action = action
    arm.animation_data.action_slot = action.slots[0]
    scene.frame_set(math.floor(frame), subframe=frame % 1)
    depsgraph = bpy.context.evaluated_depsgraph_get()
    return [ob.evaluated_get(depsgraph) for ob in objects]


def action_sample(clip, t):
    if deer:
        return {
            "idle": ("Idle.000", 160*t), "walk": ("Stand", 0), "run": ("Run", bpy.data.actions["Run"].frame_range[1]*t),
            "feed": ("Eat.001", 118*t), "drink": ("Eat.001", 36+22*t),
            "rest": ("Stand", 0), "alert": ("LookAround.000", 140*t),
            "hurt": ("Stand", 0), "fall": ("Die.000", 16*t),
        }[clip]
    if species == "rabbit":
        return {
            "idle": ("Sitting.000", 550*t), "walk": ("Jump", 24*t), "run": ("Running", 16*t),
            "feed": ("Basic", 0), "drink": ("Basic", 0), "rest": ("Sitting.001", 65+20*t),
            "alert": ("Guarding", 400*t), "hurt": ("Basic", 0), "fall": ("Dying.000", 20*t),
        }[clip]
    return ("walk", 40*t) if clip in ("walk", "run") else ("default", 0)


def coordinates(obj):
    coords = np.empty(len(obj.data.vertices)*3, dtype=np.float32)
    obj.data.vertices.foreach_get("co", coords)
    matrix = np.array(obj.matrix_world)
    world = coords.reshape((-1, 3)) @ matrix[:3, :3].T + matrix[:3, 3]
    # Original deer/rabbit face -Y, boar faces +Y. MD3 faces +X.
    direction = 1 if species == "boar" else -1
    return np.column_stack((world[:, 1]*direction, -world[:, 0]*direction, world[:, 2]))


def smooth(x):
    u = np.clip(x, 0, 1)
    return u*u*(3-2*u)


def additional_motion(points, clip, t):
    # Work in units of standing height. Leave authored action frames intact
    # except for the poses and secondary movements absent from the source rigs.
    p = points / height
    x, y, z = p.T.copy()
    wave = math.sin(math.tau*t)
    head = smooth((x - .08) / .40)
    limb = smooth((.52-z)/.5)
    if clip == "walk" and deer:
        phase = np.where(y < 0, math.pi, 0) + np.where(x < 0, 1.35*math.pi, 0)
        swing = np.sin(math.tau*t + phase)
        p[:, 0] += .18*limb*swing
        p[:, 2] += .075*limb*np.maximum(0, np.cos(math.tau*t + phase))
    if clip == "rest":
        # Fold the lower limbs toward the belly and lower the body into its bed.
        p[:, 0] -= np.sign(x)*limb*.15
        p[:, 2] = .83*np.maximum(0, z-.38) + .13*np.minimum(z,.38)
        p[:, 2] += .009*smooth(z/.5)*wave
    if clip in ("feed", "drink") and not deer:
        angle = head * ((.34 if clip == "drink" else .28) + (.035 if clip == "drink" else .09)*wave)
        p[:, 0] = .04+(x-.04)*np.cos(angle)+(z-.52)*np.sin(angle)
        p[:, 2] = .52-(x-.04)*np.sin(angle)+(z-.52)*np.cos(angle)
    if species == "boar":
        if clip == "run":
            p[:, 0] += .10*limb*np.sin(math.tau*t + np.where(x*y<0,math.pi,0))
            p[:, 2] += .07*abs(wave)
        if clip == "idle":
            p[:, 1] *= 1+.02*wave*smooth(z/.4)
            p[:, 2] += .008*head*wave
        if clip == "alert":
            angle = head*.27*wave
            p[:, 0] = x*np.cos(angle)-y*np.sin(angle)
            p[:, 1] = x*np.sin(angle)+y*np.cos(angle)
            p[:, 2] += .055*head
        if clip == "fall":
            angle = 1.52*smooth(t)
            p[:, 1] = y*math.cos(angle)-z*math.sin(angle)
            p[:, 2] = y*math.sin(angle)+z*math.cos(angle)
            p[:, 2] -= p[:, 2].min()
    if clip == "hurt":
        jerk = math.sin(math.pi*t)**2
        p[:, 1] += .095*jerk*smooth(z/.6)
        p[:, 2] -= .07*jerk*smooth(z/.5)
        p[:, 0] -= .075*jerk*head
    return p*height


def opaque_rabbit_vertices(mesh):
    # The source has twelve disconnected nine-vertex alpha whisker cards.
    # Preserve the two separate eyes and the main body for the opaque pass.
    neighbors = [set() for _ in mesh.vertices]
    for edge in mesh.edges:
        a, b = edge.vertices
        neighbors[a].add(b)
        neighbors[b].add(a)
    unseen = set(range(len(neighbors)))
    opaque = set()
    while unseen:
        stack = [unseen.pop()]
        component = set(stack)
        while stack:
            adjacent = neighbors[stack.pop()] & unseen
            component.update(adjacent)
            unseen.difference_update(adjacent)
            stack.extend(adjacent)
        if len(component) > 9:
            opaque.update(component)
    return opaque


def get_topology(evaluated):
    triangles, source_idx, uv = [], [], []
    offset = 0
    for tile_index, obj in enumerate(evaluated):
        mesh = obj.data
        mesh.calc_loop_triangles()
        lookup = {}
        layer = mesh.uv_layers["UVMap"]
        opaque = opaque_rabbit_vertices(mesh) if species == "rabbit" else None
        for tri in mesh.loop_triangles:
            if opaque is not None and tri.vertices[0] not in opaque:
                continue
            face = []
            for loop_index in tri.loops:
                vertex = mesh.loops[loop_index].vertex_index
                u, v = layer.data[loop_index].uv
                # Single pixel inset prevents bilinear fetches crossing atlas tiles.
                u, v = np.clip([u, 1-v], .5/tile, 1-.5/tile)
                key = (vertex, round(float(u), 6), round(float(v), 6))
                if key not in lookup:
                    lookup[key] = len(uv)
                    uv.append(((tile_index % grid + u)/grid, (tile_index // grid + v)/grid))
                    source_idx.append(offset + vertex)
                face.append(lookup[key])
            triangles.append(face)
        offset += len(mesh.vertices)
    return np.array(triangles), np.array(source_idx), np.array(uv)


def pack_frame(cloud, name, triangles, indices):
    verts = cloud[indices]
    # Accumulate area-weighted normals by original vertex so UV seams stay smooth.
    faces = verts[triangles]
    face_normals = np.cross(faces[:,1]-faces[:,0], faces[:,2]-faces[:,0])
    normals = np.zeros_like(cloud)
    for k in range(3):
        np.add.at(normals, indices[triangles[:,k]], face_normals)
    normals /= np.maximum(1e-10, np.linalg.norm(normals,axis=1))[:,None]
    n = normals[indices]
    longitude = np.rint(np.arccos(n[:,2].clip(-1,1))*256/math.tau).astype(int) & 255
    latitude = np.rint(np.arctan2(n[:,1], n[:,0])*256/math.tau).astype(int) & 255
    packed = np.empty((len(verts),4),dtype="<i2")
    packed[:,:3] = np.rint(verts*2048).astype("<i2")
    packed[:,3] = (longitude + (latitude<<8)).astype("<u2").view("<i2")
    low, high = verts.min(0)*32, verts.max(0)*32
    origin = (low+high)*.5
    radius = np.linalg.norm(verts*32-origin,axis=1).max()
    bounds = struct.pack("<10f16s", *low,*high,*origin,radius,name.encode())
    return bounds, packed.tobytes()


def main():
    bake_atlas()
    initial = evaluate(*action_sample("idle", 0))
    tri, indices, uv = get_topology(initial)
    initial_cloud = np.vstack([coordinates(o) for o in initial])
    low, high = initial_cloud.min(0), initial_cloud.max(0)
    center = (low+high)*.5
    center[2] = low[2]
    scale = height/(high[2]-low[2])
    frames, xyz = bytearray(), bytearray()
    for clip in clip_names:
        for i in range(8):
            # Include both endpoints to close loops under linear interpolation.
            t = i/7
            evaluated = evaluate(*action_sample(clip, t))
            cloud = (np.vstack([coordinates(o) for o in evaluated])-center)*scale
            cloud = additional_motion(cloud, clip, t)
            if clip == "fall":
                cloud[:,2] -= cloud[:,2].min()
            bounds, packed = pack_frame(cloud, f"{clip}{i}", tri, indices)
            frames.extend(bounds)
            xyz.extend(packed)
    nf = len(clip_names)*8
    shader = struct.pack("<64si", f"{species}.tga".encode(), 0)
    polys = tri[:,::-1].astype("<i4").tobytes()  # MD3 stores clockwise indices.
    texcoords = uv.astype("<f4").tobytes()
    ofs_shader = 108+len(polys)
    ofs_uv = ofs_shader+len(shader)
    ofs_xyz = ofs_uv+len(texcoords)
    surface = struct.pack("<4s64s10i", b"IDP3", species.encode(), 0,nf,1,len(uv),len(tri),
                          108,ofs_shader,ofs_uv,ofs_xyz,ofs_xyz+len(xyz)) + polys+shader+texcoords+xyz
    ofs_surf = 108+len(frames)
    header = struct.pack("<4si64s9i", b"IDP3", 15, species.encode(), 0,nf,0,1,0,
                         108,ofs_surf,ofs_surf,ofs_surf+len(surface))
    (destination/f"{species}.md3").write_bytes(header+frames+surface)


main()
