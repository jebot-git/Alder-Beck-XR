"""Remodel the three CC0 OpenGameArt MD3 firearms into articulated static bodies
plus flush-fitting moving MD3 sub-parts, preserving original UVs and TGA textures.

Usage:
    python3 tools/remodel_gear.py [--source-dir DIR]

By default reads assets/gear/{hunting,enfield,lightning}.md3 (or --source-dir) and
writes static bodies + moving sub-part MD3s into assets/gear/.
"""
from collections import deque
from pathlib import Path
import argparse
import struct
import numpy as np


def load_md3(path: Path):
    data = path.read_bytes()
    ident, ver = struct.unpack_from('<4si', data, 0)
    if ident != b'IDP3' or ver != 15:
        raise ValueError(f'Not an MD3 file: {path}')
    num_surfs = struct.unpack_from('<i', data, 84)[0]
    ofs = struct.unpack_from('<i', data, 96)[0]
    verts, uvs, normals, tris = [], [], [], []
    for _ in range(num_surfs):
        _, _, nv, nt = struct.unpack_from('<4i', data, ofs + 72)
        ot, _, ost, ov, oend = struct.unpack_from('<5i', data, ofs + 88)
        base = len(verts)
        for v in range(nv):
            mx, my, mz, npack = struct.unpack_from('<hhhH', data, ofs + ov + v * 8)
            u, tv = struct.unpack_from('<ff', data, ofs + ost + v * 8)
            # XR64 swizzle: (mx, my, mz) -> gun-local (-my, mz, -mx) in metres (2048 = 64 * 32)
            verts.append((-my / 2048.0, mz / 2048.0, -mx / 2048.0))
            uvs.append((u, tv))
            lat = ((npack >> 8) & 0xFF) * (2.0 * np.pi / 256.0)
            lng = (npack & 0xFF) * (2.0 * np.pi / 256.0)
            nmx = np.cos(lat) * np.sin(lng)
            nmy = np.sin(lat) * np.sin(lng)
            nmz = np.cos(lng)
            normals.append((-nmy, nmz, -nmx))
        for t in range(nt):
            # Stored reversed in MD3 (matches convert_gear.py); flip to CCW for internal work
            a, b, c = struct.unpack_from('<3i', data, ofs + ot + t * 12)
            tris.append((base + c, base + b, base + a))
        ofs += oend
    return (np.array(verts, dtype=np.float64),
            np.array(uvs, dtype=np.float64),
            np.array(normals, dtype=np.float64),
            np.array(tris, dtype=np.int32))


def connected_components(verts, tris):
    pos_key = np.round(verts * 2000.0).astype(int)
    pos_map = {}
    v2p = np.zeros(len(verts), dtype=int)
    for i, k in enumerate(map(tuple, pos_key)):
        if k not in pos_map:
            pos_map[k] = len(pos_map)
        v2p[i] = pos_map[k]
    adj = [[] for _ in range(len(pos_map))]
    for a, b, c in tris:
        pa, pb, pc = v2p[a], v2p[b], v2p[c]
        adj[pa].extend((pb, pc))
        adj[pb].extend((pa, pc))
        adj[pc].extend((pa, pb))
    comp = [-1] * len(pos_map)
    cid = 0
    for i in range(len(pos_map)):
        if comp[i] != -1:
            continue
        q = deque([i])
        comp[i] = cid
        while q:
            u = q.popleft()
            for nb in adj[u]:
                if comp[nb] == -1:
                    comp[nb] = cid
                    q.append(nb)
        cid += 1
    return np.array([comp[v2p[t[0]]] for t in tris], dtype=int)


def sample_uv_by_luma(tga_path: Path, uvs: np.ndarray, verts_mask: np.ndarray, target_luma: float):
    """Pick an existing UV from the model's TGA matching target brightness (0..255)."""
    tga = tga_path.read_bytes()
    img = np.frombuffer(tga[18:18 + 512 * 512 * 3], dtype=np.uint8).reshape(512, 512, 3)[:, :, ::-1]
    cand = uvs[verts_mask] if np.any(verts_mask) else uvs
    us = np.clip((cand[:, 0] % 1.0) * 511, 0, 511).astype(int)
    vs = np.clip((cand[:, 1] % 1.0) * 511, 0, 511).astype(int)
    cols = img[vs, us].astype(np.float64)
    # Prefer neutral (low chroma) steel pixels near target_luma
    luma = cols.mean(axis=1)
    chroma = cols.max(axis=1) - cols.min(axis=1)
    score = np.abs(luma - target_luma) + chroma * 1.5
    best = cand[int(np.argmin(score))]
    return float(best[0] % 1.0), float(best[1] % 1.0)


def make_box(lo, hi, uv_pt):
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    faces = [
        ([(x0, y0, z0), (x0, y1, z0), (x1, y1, z0), (x1, y0, z0)], (0, 0, -1)),
        ([(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)], (0, 0,  1)),
        ([(x0, y0, z0), (x0, y0, z1), (x0, y1, z1), (x0, y1, z0)], (-1, 0, 0)),
        ([(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)], ( 1, 0, 0)),
        ([(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)], (0, -1, 0)),
        ([(x0, y1, z0), (x0, y1, z1), (x1, y1, z1), (x1, y1, z0)], (0,  1, 0)),
    ]
    vs, uvs, ns, ts = [], [], [], []
    for quad, n in faces:
        base = len(vs)
        for p in quad:
            vs.append(p)
            uvs.append(uv_pt)
            ns.append(n)
        ts.append((base, base + 1, base + 2))
        ts.append((base, base + 2, base + 3))
    return (np.array(vs, dtype=np.float64), np.array(uvs, dtype=np.float64),
            np.array(ns, dtype=np.float64), np.array(ts, dtype=np.int32))


def make_cylinder_z(center_xy, z0, z1, radius, segs, uv_pt, cap0=True, cap1=True):
    cx, cy = center_xy
    vs, uvs, ns, ts = [], [], [], []
    for i in range(segs):
        a0 = 2.0 * np.pi * i / segs
        a1 = 2.0 * np.pi * (i + 1) / segs
        c0, s0 = np.cos(a0), np.sin(a0)
        c1, s1 = np.cos(a1), np.sin(a1)
        b = len(vs)
        vs.extend([
            (cx + c0 * radius, cy + s0 * radius, z0),
            (cx + c0 * radius, cy + s0 * radius, z1),
            (cx + c1 * radius, cy + s1 * radius, z1),
            (cx + c1 * radius, cy + s1 * radius, z0),
        ])
        uvs.extend([uv_pt] * 4)
        ns.extend([(c0, s0, 0), (c0, s0, 0), (c1, s1, 0), (c1, s1, 0)])
        ts.extend([(b, b + 1, b + 2), (b, b + 2, b + 3)])
        if cap0:
            cb = len(vs)
            vs.extend([(cx, cy, z0), (cx + c1 * radius, cy + s1 * radius, z0),
                       (cx + c0 * radius, cy + s0 * radius, z0)])
            uvs.extend([uv_pt] * 3)
            ns.extend([(0, 0, -1)] * 3)
            ts.append((cb, cb + 1, cb + 2))
        if cap1:
            cb = len(vs)
            vs.extend([(cx, cy, z1), (cx + c0 * radius, cy + s0 * radius, z1),
                       (cx + c1 * radius, cy + s1 * radius, z1)])
            uvs.extend([uv_pt] * 3)
            ns.extend([(0, 0, 1)] * 3)
            ts.append((cb, cb + 1, cb + 2))
    return (np.array(vs, dtype=np.float64), np.array(uvs, dtype=np.float64),
            np.array(ns, dtype=np.float64), np.array(ts, dtype=np.int32))


def make_cylinder_x(center_yz, x0, x1, radius, segs, uv_pt):
    cy, cz = center_yz
    vs, uvs, ns, ts = [], [], [], []
    for i in range(segs):
        a0 = 2.0 * np.pi * i / segs
        a1 = 2.0 * np.pi * (i + 1) / segs
        c0, s0 = np.cos(a0), np.sin(a0)
        c1, s1 = np.cos(a1), np.sin(a1)
        b = len(vs)
        vs.extend([
            (x0, cy + c0 * radius, cz + s0 * radius),
            (x1, cy + c0 * radius, cz + s0 * radius),
            (x1, cy + c1 * radius, cz + s1 * radius),
            (x0, cy + c1 * radius, cz + s1 * radius),
        ])
        uvs.extend([uv_pt] * 4)
        ns.extend([(0, c0, s0), (0, c0, s0), (0, c1, s1), (0, c1, s1)])
        ts.extend([(b, b + 1, b + 2), (b, b + 2, b + 3)])
        for xcap, sgn in ((x0, -1.0), (x1, 1.0)):
            cb = len(vs)
            p1 = (xcap, cy + c0 * radius, cz + s0 * radius)
            p2 = (xcap, cy + c1 * radius, cz + s1 * radius)
            vs.extend([(xcap, cy, cz), p1 if sgn > 0 else p2, p2 if sgn > 0 else p1])
            uvs.extend([uv_pt] * 3)
            ns.extend([(sgn, 0, 0)] * 3)
            ts.append((cb, cb + 1, cb + 2))
    return (np.array(vs, dtype=np.float64), np.array(uvs, dtype=np.float64),
            np.array(ns, dtype=np.float64), np.array(ts, dtype=np.int32))


def concat_meshes(*parts):
    vs, uvs, ns, ts = [], [], [], []
    offset = 0
    for pv, puv, pn, pt in parts:
        if len(pt) == 0:
            continue
        vs.append(pv)
        uvs.append(puv)
        ns.append(pn)
        ts.append(pt + offset)
        offset += len(pv)
    if not vs:
        raise ValueError('Empty mesh')
    return np.vstack(vs), np.vstack(uvs), np.vstack(ns), np.vstack(ts)


def slice_tris(verts, uvs, normals, tris, mask):
    sel_tris = tris[mask]
    uniq, inv = np.unique(sel_tris, return_inverse=True)
    return verts[uniq].copy(), uvs[uniq].copy(), normals[uniq].copy(), inv.reshape(-1, 3).astype(np.int32)


def pack_surface(surf_name: str, shader_rel: str, gun_pos, uvs, gun_norm, tris):
    # Inverse of XR64 swizzle: gun-local (x, y, z) -> MD3 (mx, my, mz) = (-z, -x, y)
    md3_pos = np.column_stack((-gun_pos[:, 2], -gun_pos[:, 0], gun_pos[:, 1]))
    md3_norm = np.column_stack((-gun_norm[:, 2], -gun_norm[:, 0], gun_norm[:, 1]))
    nlen = np.linalg.norm(md3_norm, axis=1, keepdims=True)
    md3_norm = np.where(nlen > 1e-8, md3_norm / np.maximum(nlen, 1e-8), np.array([0.0, 0.0, 1.0]))

    selected, indices = np.unique(tris, return_inverse=True)
    tri_data = indices.reshape(-1, 3)[:, ::-1].astype('<i4').tobytes()
    skin = struct.pack('<64si', shader_rel.encode('ascii'), 0)
    texcoords = uvs[selected].astype('<f4').tobytes()
    n = md3_norm[selected]
    lat = np.rint(np.arctan2(n[:, 1], n[:, 0]) * 128.0 / np.pi).astype(int) % 256
    lng = np.rint(np.arccos(np.clip(n[:, 2], -1.0, 1.0)) * 128.0 / np.pi).astype(int) % 256
    packed = np.zeros((len(selected), 4), dtype='<i2')
    coords = np.rint(md3_pos[selected] * 2048.0)
    if np.any(np.abs(coords) > 32700):
        raise ValueError(f'MD3 int16 overflow in {surf_name}')
    packed[:, :3] = coords.astype('<i2')
    packed[:, 3] = ((lat << 8) | lng).astype('<u2').view('<i2')
    offsets = np.cumsum([108, len(tri_data), len(skin), len(texcoords), packed.nbytes])
    header = struct.pack('<4s64s10i', b'IDP3', surf_name.encode('ascii')[:63], 0, 1, 1,
                         len(selected), len(tris), *offsets)
    return header + tri_data + skin + texcoords + packed.tobytes()


def write_md3(out_path: Path, model_name: str, shader_rel: str, gun_pos, uvs, gun_norm, tris, pivot=(0.0, 0.0, 0.0)):
    p = gun_pos - np.array(pivot, dtype=np.float64)
    # Chunk into surfaces of <= 1200 tris (stays well under MD3 vertex limits)
    groups = [pack_surface(f'{model_name}_{i}', shader_rel, p, uvs, gun_norm, tris[i:i + 1200])
              for i in range(0, len(tris), 1200)]
    body = b''.join(groups)
    md3_pos = np.column_stack((-p[:, 2], -p[:, 0], p[:, 1]))
    low = md3_pos.min(axis=0) * 32.0
    high = md3_pos.max(axis=0) * 32.0
    radius = float(np.max(np.linalg.norm(md3_pos, axis=1)) * 32.0)
    frame = struct.pack('<10f16s', *low, *high, 0.0, 0.0, 0.0, radius, b'rest')
    header = struct.pack('<4si64s9i', b'IDP3', 15, model_name.encode('ascii')[:63], 0, 1, 0,
                         len(groups), 0, 108, 164, 164, 164 + len(body))
    out_path.write_bytes(header + frame + body)
    print(f'  wrote {out_path.name:22s}: {len(tris):4d} tris across {len(groups)} surfs | pivot={tuple(round(x, 4) for x in pivot)}')


def make_rear_u_notch(x_c, y_notch, z_c, base_y, half_gap, ear_w, ear_h, depth, uv_pt):
    """Build a crisp, level rear U-notch iron sight centered on (x_c, y_notch, z_c)."""
    z0, z1 = z_c - depth * 0.5, z_c + depth * 0.5
    parts = [
        # Base saddle rising cleanly up to the notch floor y_notch
        make_box((x_c - half_gap - ear_w, base_y, z0),
                 (x_c + half_gap + ear_w, y_notch, z1), uv_pt),
        # Left sight ear
        make_box((x_c - half_gap - ear_w, y_notch, z0),
                 (x_c - half_gap, y_notch + ear_h, z1), uv_pt),
        # Right sight ear
        make_box((x_c + half_gap, y_notch, z0),
                 (x_c + half_gap + ear_w, y_notch + ear_h, z1), uv_pt),
    ]
    return concat_meshes(*parts)


def make_front_blade(x_c, y_tip, z_c, base_y, half_w, depth, uv_pt):
    """Build a crisp, level front sight blade whose top edge sits exactly at y_tip."""
    z0, z1 = z_c - depth * 0.5, z_c + depth * 0.5
    return concat_meshes(
        make_box((x_c - half_w * 2.1, base_y, z0 - 0.003),
                 (x_c + half_w * 2.1, base_y + (y_tip - base_y) * 0.35, z1 + 0.003), uv_pt),
        make_box((x_c - half_w, base_y, z0),
                 (x_c + half_w, y_tip, z1), uv_pt),
    )


def make_front_bead_pedestal(x_c, y_post_top, z_c, base_y, base_top_y,
                             post_half_w, post_depth, base_half_w, base_depth, uv_pt):
    """Build a stepped front bead pedestal with zero coplanar overlap against barrel or bead.

    Base anchors inside solid barrel steel (`base_y`, well above bore ceiling) and rises clearly
    above the barrel top flat (`base_top_y`); post embeds 1 MD3 tick inside the base and caps
    strictly below the brass bead equator (`y_post_top`).
    """
    bz0, bz1 = z_c - base_depth * 0.5, z_c + base_depth * 0.5
    pz0, pz1 = z_c - post_depth * 0.5, z_c + post_depth * 0.5
    return concat_meshes(
        make_box((x_c - base_half_w, base_y, bz0),
                 (x_c + base_half_w, base_top_y, bz1), uv_pt),
        make_box((x_c - post_half_w, base_top_y - 0.0005, pz0),
                 (x_c + post_half_w, y_post_top, pz1), uv_pt),
    )


def make_receiver_bridge_u_notch(x_c, y_notch, z_c, leg_base_y, half_span, leg_w,
                                 bridge_y0, half_gap, ear_w, ear_h, depth, uv_pt):
    """Build a crisp receiver-mounted bridge U-notch sight clearing a top bolt channel."""
    z0, z1 = z_c - depth * 0.5, z_c + depth * 0.5
    parts = [
        # Left & right mounting legs anchored flush on receiver side walls
        make_box((x_c - half_span - leg_w, leg_base_y, z0),
                 (x_c - half_span, y_notch, z1), uv_pt),
        make_box((x_c + half_span, leg_base_y, z0),
                 (x_c + half_span + leg_w, y_notch, z1), uv_pt),
        # Crossbar arching cleanly over the bolt channel up to notch floor y_notch
        make_box((x_c - half_span - leg_w, bridge_y0, z0),
                 (x_c + half_span + leg_w, y_notch, z1), uv_pt),
        # Left & right sight ears framing the open U-notch
        make_box((x_c - half_gap - ear_w, y_notch, z0),
                 (x_c - half_gap, y_notch + ear_h, z1), uv_pt),
        make_box((x_c + half_gap, y_notch, z0),
                 (x_c + half_gap + ear_w, y_notch + ear_h, z1), uv_pt),
    ]
    return concat_meshes(*parts)


def remodel_hunting(src_dir: Path, out_dir: Path):
    v, uv, n, tr = load_md3(src_dir / 'hunting.md3')
    tc = connected_components(v, tr)
    tga = out_dir / 'hunting.tga'
    steel_uv = sample_uv_by_luma(tga, uv, np.ones(len(uv), dtype=bool), 32.0)
    bright_uv = sample_uv_by_luma(tga, uv, np.ones(len(uv), dtype=bool), 72.0)
    dark_uv = sample_uv_by_luma(tga, uv, np.ones(len(uv), dtype=bool), 12.0)

    # Identify exact lever (c2), external hammer (c3), and crooked original rear/front sight stubs
    lever_mask = np.zeros(len(tr), dtype=bool)
    hammer_mask = np.zeros(len(tr), dtype=bool)
    old_sight_mask = np.zeros(len(tr), dtype=bool)
    for c in np.unique(tc):
        m = tc == c
        pts = v[np.unique(tr[m])]
        lo, hi = pts.min(0), pts.max(0)
        if lo[1] < -0.005 and hi[1] < 0.045 and lo[2] < -0.09 and hi[2] < 0.01 and len(pts) > 50:
            lever_mask |= m
        elif lo[1] > 0.045 and hi[1] > 0.072 and lo[2] > -0.06 and hi[2] < 0.01 and (hi[0] - lo[0]) < 0.014:
            hammer_mask |= m
        # Crooked old rear sight (Y[0.073..0.085], Z[-0.29..-0.21]) and front blade (Y[0.083..0.091], Z[-0.68..-0.65])
        elif lo[1] > 0.072 and hi[1] < 0.087 and lo[2] > -0.30 and hi[2] < -0.20:
            old_sight_mask |= m
        elif lo[1] > 0.082 and hi[1] > 0.089 and lo[2] < -0.65:
            old_sight_mask |= m

    if not np.any(lever_mask) or not np.any(hammer_mask):
        raise RuntimeError('Failed to locate lever/hammer components in hunting.md3')

    # Crisp bore-aligned level iron sights mounted on RECEIVER TOP (Z = -0.0650):
    # X = +0.0003 (bore plane), Y = +0.0950 (+29.1 mm over bore, 0.000 deg level, clearing top bolt Ymax=+0.0815)
    rear_sight = make_receiver_bridge_u_notch(
        0.0003, 0.0950, -0.0650,
        leg_base_y=0.0730, half_span=0.0108, leg_w=0.0036,
        bridge_y0=0.0855, half_gap=0.0014, ear_w=0.0028, ear_h=0.0036, depth=0.0065, uv_pt=steel_uv)
    front_sight = make_front_blade(0.0003, 0.0950, -0.6650, 0.0780, 0.0010, 0.0090, bright_uv)

    # Static body = everything except extracted lever, hammer, crooked old sights + breech recess + level sights
    static_mesh = concat_meshes(
        slice_tris(v, uv, n, tr, ~(lever_mask | hammer_mask | old_sight_mask)),
        make_box((-0.0080, 0.060, -0.125), (0.0080, 0.074, -0.045), dark_uv),
        rear_sight,
        front_sight,
    )
    write_md3(out_dir / 'hunting.md3', 'hunting', 'gear/hunting.tga', *static_mesh)

    # Lever loop = actual OGA lever/guard + rearward curved finger loop tang
    lever_hinge = (0.0, 0.0220, -0.1180)
    lever_mesh = concat_meshes(
        slice_tris(v, uv, n, tr, lever_mask),
        make_box((-0.0046, -0.024, -0.032), (0.0046, -0.014, 0.036), steel_uv),
        make_box((-0.0046, -0.024,  0.028), (0.0046,  0.004, 0.038), steel_uv),
        make_box((-0.0046, -0.004, -0.024), (0.0046,  0.006, 0.036), steel_uv),
    )
    write_md3(out_dir / 'hunting_lever.md3', 'hunting_lever', 'gear/hunting.tga',
              *lever_mesh, pivot=lever_hinge)

    # Hammer = actual OGA hammer
    hammer_pivot = (0.0, 0.0530, -0.0360)
    write_md3(out_dir / 'hunting_hammer.md3', 'hunting_hammer', 'gear/hunting.tga',
              *slice_tris(v, uv, n, tr, hammer_mask), pivot=hammer_pivot)

    # Sliding breech bolt (flush top block)
    bolt_anchor = (0.0, 0.0740, -0.0880)
    bolt_mesh = concat_meshes(
        make_box((-0.0082, 0.0680, -0.1260), (0.0082, 0.0815, -0.0500), bright_uv),
        make_box((-0.0092, 0.0710, -0.1260), (0.0092, 0.0790, -0.1120), steel_uv),
    )
    write_md3(out_dir / 'hunting_bolt.md3', 'hunting_bolt', 'gear/hunting.tga',
              *bolt_mesh, pivot=bolt_anchor)

    # Right-side loading gate (flush on receiver wall X=+0.0151)
    gate_anchor = (0.0154, 0.0500, -0.0950)
    gate_mesh = concat_meshes(
        make_box((0.0138, 0.0425, -0.1140), (0.0168, 0.0575, -0.0760), bright_uv),
        make_box((0.0162, 0.0450, -0.1090), (0.0176, 0.0550, -0.0820), steel_uv),
    )
    write_md3(out_dir / 'hunting_gate.md3', 'hunting_gate', 'gear/hunting.tga',
              *gate_mesh, pivot=gate_anchor)


def sample_neutral_dark_uv(tga_path: Path, target_luma: float = 20.0) -> tuple[float, float]:
    tga = tga_path.read_bytes()
    w = int.from_bytes(tga[12:14], 'little')
    h = int.from_bytes(tga[14:16], 'little')
    bpp = tga[16] // 8
    img = np.frombuffer(tga[18:18 + w * h * bpp], dtype=np.uint8).reshape(h, w, bpp)[:, :, :3][:, :, ::-1]
    rgb = img.astype(np.float32)
    luma = 0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]
    sat = rgb.max(axis=2) - rgb.min(axis=2)
    # Strongly prefer neutral charcoal (low saturation) near target_luma (never wood brown!)
    score = np.abs(luma - target_luma) + sat * 4.0
    flat_idx = int(np.argmin(score))
    y, x = divmod(flat_idx, w)
    return float((x + 0.5) / w), float((y + 0.5) / h)


def filter_degenerate_tris(v: np.ndarray, uv: np.ndarray, n: np.ndarray, tr: np.ndarray,
                           min_area: float = 1e-8):
    pts = v[tr]
    areas = 0.5 * np.linalg.norm(np.cross(pts[:, 1] - pts[:, 0], pts[:, 2] - pts[:, 0]), axis=1)
    keep = areas >= min_area
    return slice_tris(v, uv, n, tr, keep)


def remodel_enfield(src_dir: Path, out_dir: Path):
    v, uv, n, tr = load_md3(src_dir / 'enfield.md3')
    tc = connected_components(v, tr)
    tga = out_dir / 'enfield.tga'
    steel_uv = sample_uv_by_luma(tga, uv, np.ones(len(uv), dtype=bool), 32.0)
    bright_uv = sample_uv_by_luma(tga, uv, np.ones(len(uv), dtype=bool), 68.0)
    dark_uv = sample_neutral_dark_uv(tga, 16.0)

    # Locate detachable box mag (c7), bolt knob (c6), cocking piece/ribs (c9,c10,c12),
    # and bolt body in c8 using the EXACT zero-crossing cut plane Z = -0.1110 (zero serrated spikes!).
    mag_mask = np.zeros(len(tr), dtype=bool)
    bolt_mask = np.zeros(len(tr), dtype=bool)
    centroids = v[tr].mean(axis=1)

    for c in np.unique(tc):
        m = tc == c
        pts = v[np.unique(tr[m])]
        lo, hi = pts.min(0), pts.max(0)
        # Box magazine: under receiver Z[-0.12..-0.03], Y[-0.025..+0.025], X[-0.013..+0.005]
        if lo[1] < -0.010 and hi[1] < 0.025 and lo[2] < -0.095 and hi[2] < -0.030 and hi[0] < 0.006:
            mag_mask |= m
        # Bolt ball knob: X[+0.012..+0.026], Y[+0.050..+0.066], Z[+0.008..+0.025]
        elif lo[0] > 0.012 and lo[1] > 0.048 and lo[2] > 0.005:
            bolt_mask |= m
        # Rear cocking piece / bolt ribs: narrow around bore axis X[-0.008..0.000], Z > -0.015, Y > 0.045
        elif lo[0] > -0.008 and hi[0] < 0.000 and lo[1] > 0.045 and hi[1] < 0.068 and lo[2] > -0.015 and hi[2] < 0.060:
            bolt_mask |= m
        # Combined bolt + front receiver ring (c8): exact zero-crossing split at Z = -0.1110
        elif lo[2] < -0.130 and hi[2] > 0.012 and lo[1] > 0.048 and hi[1] < 0.080:
            bolt_mask |= (m & (centroids[:, 2] >= -0.1110))

    if not np.any(mag_mask) or not np.any(bolt_mask):
        raise RuntimeError('Failed to locate mag/bolt components in enfield.md3')

    bore_pivot = (-0.0042, 0.0615, 0.0)
    mag_top_pivot = (-0.0042, 0.0190, -0.0766)

    # Remove low old front post stub (c15, Y[0.072..0.077], Z=-0.642) and add crisp level sights
    # aligned on bore plane X = -0.0042 at Y = +0.0855 (+24.0 mm over bore)
    old_front_post = np.zeros(len(tr), dtype=bool)
    for c in np.unique(tc):
        m = tc == c
        pts = v[np.unique(tr[m])]
        lo, hi = pts.min(0), pts.max(0)
        if lo[2] < -0.635 and hi[2] > -0.650 and lo[1] > 0.070 and hi[1] < 0.079 and (hi[0] - lo[0]) < 0.003:
            old_front_post |= m

    rear_sight = make_rear_u_notch(-0.0042, 0.0855, 0.0020, 0.0760, 0.0014, 0.0026, 0.0036, 0.0050, steel_uv)
    front_sight = make_front_blade(-0.0042, 0.0855, -0.6450, 0.0670, 0.0009, 0.0080, bright_uv)

    # Static Enfield body + clean dark chamber breech cap & cavity floor + recessed magwell cap + level sights
    base_static = filter_degenerate_tris(*slice_tris(v, uv, n, tr, ~(mag_mask | bolt_mask | old_front_post)))
    # Verify programmatically that ZERO spikes/slivers protrude inside the open chamber interior
    sv_chk, str_chk = base_static[0], base_static[3]
    for i0, i1, i2 in str_chk:
        pts = sv_chk[[i0, i1, i2]]
        cen = pts.mean(0)
        if -0.1100 < cen[2] < -0.0610 and cen[1] > 0.0560 and abs(cen[0] + 0.0042) < 0.0080:
            raise RuntimeError(f'Stray spike triangle inside Enfield open chamber at {cen}!')
    print('  [OK] enfield open chamber verified spike-free (clean Z=-0.1110 cut)')
    static_mesh = concat_meshes(
        base_static,
        make_cylinder_z((-0.0042, 0.0615), -0.1130, -0.1108, 0.0068, 12, dark_uv),
        make_box((-0.0110, 0.0495, -0.1108), (0.0024, 0.0532, -0.0595), dark_uv),
        make_box((-0.0105, 0.0140, -0.1080), (0.0020, 0.0220, -0.0450), dark_uv),
        rear_sight,
        front_sight,
    )
    write_md3(out_dir / 'enfield.md3', 'enfield', 'gear/enfield.tga', *static_mesh)

    # Bolt assembly = clean zero-crossing OGA bolt body + ball knob + cocking piece + solid bolt cylinder
    bolt_mesh = concat_meshes(
        filter_degenerate_tris(*slice_tris(v, uv, n, tr, bolt_mask)),
        make_cylinder_z((-0.0042, 0.0615), -0.110, 0.024, 0.0059, 12, bright_uv),
    )
    write_md3(out_dir / 'enfield_bolt.md3', 'enfield_bolt', 'gear/enfield.tga',
              *bolt_mesh, pivot=bore_pivot)

    # Detachable box magazine = extracted OGA box mag + flush top feed lips & dark follower cap
    mag_mesh = concat_meshes(
        slice_tris(v, uv, n, tr, mag_mask),
        make_box((-0.0110, 0.0170, -0.1080), (-0.0062, 0.0225, -0.0460), bright_uv),
        make_box((-0.0022, 0.0170, -0.1080), ( 0.0026, 0.0225, -0.0460), bright_uv),
        make_box((-0.0062, 0.0145, -0.1070), (-0.0022, 0.0185, -0.0470), dark_uv),
    )
    write_md3(out_dir / 'enfield_mag.md3', 'enfield_mag', 'gear/enfield.tga',
              *mag_mesh, pivot=mag_top_pivot)

    # Rear-left receiver safety flag embedded directly inside solid left receiver wall
    # (Z=0.000..+0.010, Y=0.056..0.064 -> solid receiver steel spans X[-0.0170..-0.0093]; 0.0 mm gap).
    safety_pivot = (-0.0165, 0.0600, 0.0075)
    safety_mesh = concat_meshes(
        make_cylinder_x((0.0600, 0.0075), -0.0198, -0.0100, 0.0030, 8, steel_uv),
        make_box((-0.0206, 0.0600, 0.0057), (-0.0172, 0.0715, 0.0095), bright_uv),
    )
    write_md3(out_dir / 'enfield_safety.md3', 'enfield_safety', 'gear/enfield.tga',
              *safety_mesh, pivot=safety_pivot)


def remodel_lightning(src_dir: Path, out_dir: Path):
    v, uv, n, tr = load_md3(src_dir / 'lightning.md3')
    tc = connected_components(v, tr)
    tga = out_dir / 'lightning.tga'
    steel_uv = sample_uv_by_luma(tga, uv, np.ones(len(uv), dtype=bool), 58.0)
    bright_uv = sample_uv_by_luma(tga, uv, np.ones(len(uv), dtype=bool), 130.0)
    dark_uv = sample_neutral_dark_uv(tga, 20.0)

    pump_mask = np.zeros(len(tr), dtype=bool)
    bolt_mask = np.zeros(len(tr), dtype=bool)
    old_sight_mask = np.zeros(len(tr), dtype=bool)
    for c in np.unique(tc):
        m = tc == c
        pts = v[np.unique(tr[m])]
        lo, hi = pts.min(0), pts.max(0)
        # Walnut pump forend (c4): X[-0.018..+0.018], Y[+0.030..+0.075], Z[-0.32..-0.18]
        if (hi[0] - lo[0]) > 0.026 and lo[2] < -0.28 and hi[2] < -0.17 and lo[1] > 0.025:
            pump_mask |= m
        # Top breech bolt slide (c0): narrow strip X[-0.004..+0.004], Y[+0.073..+0.082], Z[-0.13..-0.02]
        elif (hi[0] - lo[0]) < 0.008 and lo[1] > 0.072 and hi[1] < 0.083 and lo[2] < -0.11 and hi[2] > -0.05:
            bolt_mask |= m
        # Old rear sight leaf + its two side mounting screws (c7/c8/c11/c12: Y > 0.082, Z in [-0.28..-0.19]),
        # tiny stray receiver nub (c3: Y > 0.080, Z in [-0.135..-0.105]), and old front blade (c9: Y > 0.086, Z < -0.64)
        elif lo[1] > 0.082 and lo[2] > -0.28 and hi[2] < -0.19:
            old_sight_mask |= m
        elif lo[1] > 0.080 and hi[1] < 0.087 and lo[2] > -0.135 and hi[2] < -0.105 and (hi[0] - lo[0]) < 0.005:
            old_sight_mask |= m
        elif lo[1] > 0.086 and lo[2] < -0.64:
            old_sight_mask |= m

    if not np.any(pump_mask) or not np.any(bolt_mask):
        raise RuntimeError('Failed to locate pump/bolt components in lightning.md3')

    # Crisp level shotgun sights mounted on RECEIVER TOP (Z = -0.0700):
    # X = +0.0002 (bore plane), Y = +0.0954 (+23.7 mm over bore, 0.000 deg level).
    # Front pedestal base sits inside solid barrel wall (Y=0.0840, clear of bore ceiling 0.0820)
    # and rises +2.44 mm above barrel top flat (0.0869 -> 0.0894) with zero coplanar overlap;
    # narrow post caps at Y=0.0938 (-1.65 mm below shotgun brass bead center Y=0.0954).
    rear_sight = make_rear_u_notch(0.0002, 0.0954, -0.0700, 0.0865, 0.0020, 0.0028, 0.0036, 0.0065, steel_uv)
    front_sight = make_front_bead_pedestal(
        0.0002, 0.0938, -0.6600,
        base_y=0.0840, base_top_y=0.0894,
        post_half_w=0.00095, post_depth=0.0049,
        base_half_w=0.0025, base_depth=0.0150,
        uv_pt=bright_uv,
    )

    # Static body minus pump forend & crooked old sights (keep top receiver rib/roof intact!)
    # + continuous mag tube + crisp dark-charcoal ejection port plate strictly inside ray-cast-verified
    # flat right receiver cheek (X=+0.01172): Z[-0.0900..-0.0420], Y[+0.0595..+0.0725], X[+0.0121..+0.0126]
    # (all 4 corners backed by solid receiver steel — zero rear-top silhouette overhang!).
    static_mesh = concat_meshes(
        slice_tris(v, uv, n, tr, ~(pump_mask | old_sight_mask)),
        make_cylinder_z((0.0, 0.0510), -0.340, -0.135, 0.0102, 12, steel_uv),
        make_box((0.0121, 0.0595, -0.0900), (0.0126, 0.0725, -0.0420), dark_uv),
        rear_sight,
        front_sight,
    )
    write_md3(out_dir / 'lightning.md3', 'lightning', 'gear/lightning.tga', *static_mesh)

    # Pump forend slide = strictly the extracted OGA walnut forend (no external receiver-flank steel rails!)
    # Slides cleanly +0.088 m along the under-barrel mag tube strictly forward of the ejection port (Z = -0.090).
    pump_pivot = (0.0, 0.0527, -0.2490)
    pump_mesh = slice_tris(v, uv, n, tr, pump_mask)
    pump_max_z_racked = float(pump_mesh[0][:, 2].max()) + 0.088
    if pump_max_z_racked > -0.095:
        raise RuntimeError(f'lightning_pump racked Zmax={pump_max_z_racked:+.4f} overlaps ejection port (-0.090)!')
    print(f'  [OK] lightning_pump strictly walnut forend (racked Zmax={pump_max_z_racked:+.4f} < port Z=-0.0900)')
    write_md3(out_dir / 'lightning_pump.md3', 'lightning_pump', 'gear/lightning.tga',
              *pump_mesh, pivot=pump_pivot)

    # Full-coverage retracting steel breech bolt pivoted at rear of port (0, 0, -0.0430), spanning
    # world Z[-0.0890..-0.0430] (local Z[-0.0460..0.0]), X[+0.0130..+0.0139], Y[+0.0605..+0.0715].
    # Scaled in local Z by (1 - 0.74*travel) in drawPumpParts -> 100% closed at travel=0, retracts
    # cleanly rearward to Z[-0.0550..-0.0430] at travel=1 with zero rear overhang & zero Z-fighting!
    bolt_pivot = (0.0, 0.0, -0.0430)
    bolt_mesh = make_box((0.0130, 0.0605, -0.0890), (0.0139, 0.0715, -0.0430), bright_uv)
    bolt_min_x = float(bolt_mesh[0][:, 0].min())
    bolt_max_x = float(bolt_mesh[0][:, 0].max())
    bolt_max_y = float(bolt_mesh[0][:, 1].max())
    if bolt_min_x <= 0.0128 or bolt_max_x >= 0.0145 or bolt_max_y > 0.0720:
        raise RuntimeError(f'lightning_bolt bounds error: X[{bolt_min_x:+.4f}..{bolt_max_x:+.4f}], Ymax={bolt_max_y:+.4f}')
    print(f'  [OK] lightning_bolt full-port retracting (X[{bolt_min_x:+.4f}..{bolt_max_x:+.4f}], Z[-0.0890..-0.0430], pivot Z=-0.0430)')
    write_md3(out_dir / 'lightning_bolt.md3', 'lightning_bolt', 'gear/lightning.tga',
              *bolt_mesh, pivot=bolt_pivot)

    # Underside shell carrier/lifter flap STRICTLY forward of trigger guard (trigger guard Z in [-0.0825, -0.0117])
    lifter_pivot = (0.0, 0.0385, -0.0935)
    lifter_mesh = make_box((-0.0082, 0.0365, -0.1365), (0.0082, 0.0405, -0.0935), bright_uv)
    # Mathematically verify >= 8 mm Z clearance from trigger guard across all pivot angles [0..0.60 rad]
    tg_pts = static_mesh[0]
    tg_pts = tg_pts[(tg_pts[:, 1] < 0.036) & (tg_pts[:, 2] > -0.18) & (tg_pts[:, 2] < 0.02)]
    tg_zmin = float(tg_pts[:, 2].min())
    lv_local = lifter_mesh[0] - np.array(lifter_pivot)
    min_clearance = 1e9
    for angle in np.linspace(0.0, 0.60, 25):
        c_a, s_a = np.cos(angle), np.sin(angle)
        # Matches WeaponArt rotX(+angle): y' = c*y - s*z, z' = s*y + c*z
        wy = lifter_pivot[1] + c_a * lv_local[:, 1] - s_a * lv_local[:, 2]
        wz = lifter_pivot[2] + s_a * lv_local[:, 1] + c_a * lv_local[:, 2]
        clearance = tg_zmin - float(wz.max())
        min_clearance = min(min_clearance, clearance)
        if np.any((wz > tg_zmin) & (wy < 0.036)):
            raise RuntimeError(f'Lifter clips trigger guard at angle={angle:.2f} rad!')
    if min_clearance < 0.008:
        raise RuntimeError(f'Lifter clearance {min_clearance*1000:.1f}mm < 8mm from trigger guard!')
    print(f'  [OK] lightning_lifter clearance from trigger guard (Zmin={tg_zmin:+.4f}): {min_clearance*1000:.2f} mm across 0..0.60 rad')
    write_md3(out_dir / 'lightning_lifter.md3', 'lightning_lifter', 'gear/lightning.tga',
              *lifter_mesh, pivot=lifter_pivot)

    # Cross-bolt safety pin seated flush inside solid upper-mid receiver steel (X[-0.0146..+0.0146], Y=+0.056, Z=-0.030)
    safety_pivot = (0.0, 0.0560, -0.0300)
    safety_mesh = make_cylinder_x((0.0560, -0.0300), -0.0148, 0.0148, 0.0026, 10, steel_uv)
    write_md3(out_dir / 'lightning_safety.md3', 'lightning_safety', 'gear/lightning.tga',
              *safety_mesh, pivot=safety_pivot)


def update_lightning_front_sight(out_dir: Path):
    """Replace only the front sight pedestal in an already-remodeled lightning.md3."""
    md3_path = out_dir / 'lightning.md3'
    v, uv, n, tr = load_md3(md3_path)
    tc = connected_components(v, tr)
    tga = out_dir / 'lightning.tga'
    bright_uv = sample_uv_by_luma(tga, uv, np.ones(len(uv), dtype=bool), 130.0)

    old_front_mask = np.zeros(len(tr), dtype=bool)
    matched_comps = 0
    for c in np.unique(tc):
        m = tc == c
        if int(m.sum()) != 12:
            continue
        pts = v[np.unique(tr[m])]
        lo, hi = pts.min(0), pts.max(0)
        if lo[2] < -0.64 and hi[2] > -0.68 and lo[1] > 0.080 and (hi[0] - lo[0]) < 0.008:
            old_front_mask |= m
            matched_comps += 1
    if matched_comps != 2 or int(old_front_mask.sum()) != 24:
        raise RuntimeError(f'Expected 2 front sight boxes (24 tris) in lightning.md3, found {matched_comps} ({int(old_front_mask.sum())} tris)')

    front_sight = make_front_bead_pedestal(
        0.0002, 0.0938, -0.6600,
        base_y=0.0840, base_top_y=0.0894,
        post_half_w=0.00095, post_depth=0.0049,
        base_half_w=0.0025, base_depth=0.0150,
        uv_pt=bright_uv,
    )
    updated = concat_meshes(slice_tris(v, uv, n, tr, ~old_front_mask), front_sight)
    write_md3(md3_path, 'lightning', 'gear/lightning.tga', *updated)

    # Reload and mathematically verify >= 1.9 mm clearance from all barrel/bore horizontal faces
    vv, _, _, tt = load_md3(md3_path)
    ttc = connected_components(vv, tt)
    barrel_ys, sight_ys = [], []
    for ti, tri in enumerate(tt):
        p = vv[tri]
        if p[:, 2].min() > -0.640 or p[:, 2].max() < -0.680 or p[:, 1].max() < 0.075:
            continue
        nm = np.cross(p[1] - p[0], p[2] - p[0])
        nlen = float(np.linalg.norm(nm))
        if nlen < 1e-12 or abs(nm[1] / nlen) < 0.85:
            continue
        y_val = float(p[:, 1].mean())
        if int((ttc == ttc[ti]).sum()) == 12:
            sight_ys.append(y_val)
        else:
            barrel_ys.append(y_val)
    min_dy = min(abs(sy - by) for sy in sight_ys for by in barrel_ys)
    print(f'  [OK] lightning front sight horizontal min |dY| vs barrel/bore = {min_dy * 1000:.2f} mm')
    if min_dy < 0.0019:
        raise RuntimeError(f'Front sight too close to barrel/bore plane: {min_dy * 1000:.2f} mm < 1.9 mm')


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-dir', type=Path, default=root / 'assets' / 'gear')
    parser.add_argument('--update-lightning-sight', action='store_true',
                        help='Update only the shotgun front sight pedestal in assets/gear/lightning.md3')
    args = parser.parse_args()
    out_dir = root / 'assets' / 'gear'
    if args.update_lightning_sight:
        print('Updating lightning.md3 front sight bead pedestal...')
        update_lightning_front_sight(out_dir)
        print('Done.')
        return
    print('Remodeling CC0 OGA firearms into articulated MD3 sub-parts...')
    remodel_hunting(args.source_dir, out_dir)
    remodel_enfield(args.source_dir, out_dir)
    remodel_lightning(args.source_dir, out_dir)
    print('Done.')


if __name__ == '__main__':
    main()
