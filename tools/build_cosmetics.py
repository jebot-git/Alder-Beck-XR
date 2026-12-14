"""Build all 14 low-poly Gouraud-shaded MD3 cosmetic models + 256x256 24-bit TGA textures
for Alder Beck's Player Customization Wardrobe (5 Glasses + 9 Hats).

Zero-overlap / zero-shimmer design:
  - XR64 MeshRenderer renders ActorArt triangles double-sided (oneSided=0), so thin membranes
    (lenses, feathers) are strictly single-sided (never coplanar back-to-back triangles).
  - Brims, cuffs, and visors use clean non-overlapping solid thickness (>= 3.5 mm) or
    single continuous watertight lofts (zero interior crown shells hidden behind bands/cuffs).
  - Automated coplanar / near-coplanar (< 1.8 mm) overlap audit runs on every exported MD3!

Coordinate convention (XR64 head-local metres):
  +X right, +Y up, -Z forward (face looking -Z)
  Head center: (0, 0, 0), crown top: Y = +0.105, head radius ~ 0.088 m
  Eyes: (+/-0.032, +0.015, -0.088), ears: (+/-0.082, +0.010, -0.005)

Usage:
    python3 tools/build_cosmetics.py
"""
from pathlib import Path
import struct
import math
import numpy as np


# --- MD3 & TGA Binary Writers (exact match to XR64 vesper::md3::Model & iron::decodeTga) ---

def write_tga(out_path: Path, rgb: np.ndarray):
    h, w, c = rgb.shape
    assert c == 3
    img = np.clip(np.rint(rgb), 0, 255).astype(np.uint8)
    bgr = img[:, :, ::-1].copy()
    # Uncompressed 24-bit top-down BGR TGA (desc = 0x20)
    header = struct.pack('<BBBHHBHHHHBB', 0, 0, 2, 0, 0, 0, 0, 0, w, h, 24, 0x20)
    out_path.write_bytes(header + bgr.tobytes())


def pack_surface(surf_name: str, shader_rel: str, pos, uvs, norm, tris):
    # Inverse of XR64 swizzle: local (x, y, z) -> MD3 (mx, my, mz) = (-z, -x, y)
    md3_pos = np.column_stack((-pos[:, 2], -pos[:, 0], pos[:, 1]))
    md3_norm = np.column_stack((-norm[:, 2], -norm[:, 0], norm[:, 1]))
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


def audit_no_coplanar_overlaps(model_name: str, pos: np.ndarray, tris: np.ndarray, min_sep=0.0018):
    """Detect any coplanar or near-coplanar (< min_sep) overlapping non-adjacent triangle pairs."""
    v0 = pos[tris[:, 0]]
    v1 = pos[tris[:, 1]]
    v2 = pos[tris[:, 2]]
    e1 = v1 - v0
    e2 = v2 - v0
    fn = np.cross(e1, e2)
    area2 = np.linalg.norm(fn, axis=1)
    valid = area2 > 1e-10
    v0, v1, v2, fn = v0[valid], v1[valid], v2[valid], fn[valid]
    fn = fn / np.linalg.norm(fn, axis=1, keepdims=True)
    tri_v = np.stack([v0, v1, v2], axis=1)  # (N, 3, 3)
    bmin = tri_v.min(axis=1)
    bmax = tri_v.max(axis=1)
    # Quantized vertex keys for fast shared-vertex detection
    q = np.rint(tri_v * 5000.0).astype(np.int64)
    n = len(v0)
    clashes = 0
    for i in range(n):
        # Broad-phase AABB expanded by min_sep
        ov = (bmin[i + 1:, 0] <= bmax[i, 0] + min_sep) & (bmax[i + 1:, 0] >= bmin[i, 0] - min_sep) & \
             (bmin[i + 1:, 1] <= bmax[i, 1] + min_sep) & (bmax[i + 1:, 1] >= bmin[i, 1] - min_sep) & \
             (bmin[i + 1:, 2] <= bmax[i, 2] + min_sep) & (bmax[i + 1:, 2] >= bmin[i, 2] - min_sep)
        cands = np.nonzero(ov)[0] + (i + 1)
        if len(cands) == 0:
            continue
        # Parallel normal check (|dot| > 0.96)
        dots = np.abs(fn[cands] @ fn[i])
        cands = cands[dots > 0.96]
        if len(cands) == 0:
            continue
        qi = q[i]
        for j in cands:
            qj = q[j]
            # Check if they share any vertex
            shared = False
            for a in range(3):
                for b in range(3):
                    if qi[a, 0] == qj[b, 0] and qi[a, 1] == qj[b, 1] and qi[a, 2] == qj[b, 2]:
                        shared = True
                        break
                if shared:
                    break
            if shared:
                continue
            # Check signed plane distances of all 3 vertices of j to plane i
            dists = np.abs((tri_v[j] - v0[i]) @ fn[i])
            if dists.max() >= min_sep:
                continue
            # Project both triangles onto plane i's 2D basis and test 2D triangle overlap (SAT)
            ni = fn[i]
            ref = np.array([1.0, 0.0, 0.0]) if abs(ni[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
            ax = np.cross(ni, ref)
            ax /= np.linalg.norm(ax)
            ay = np.cross(ni, ax)
            p2i = np.column_stack(((tri_v[i] - v0[i]) @ ax, (tri_v[i] - v0[i]) @ ay))
            p2j = np.column_stack(((tri_v[j] - v0[i]) @ ax, (tri_v[j] - v0[i]) @ ay))
            separated = False
            for poly in (p2i, p2j):
                for k in range(3):
                    ed = poly[(k + 1) % 3] - poly[k]
                    axis = np.array([-ed[1], ed[0]])
                    al = np.linalg.norm(axis)
                    if al < 1e-10:
                        continue
                    axis /= al
                    pi_proj = p2i @ axis
                    pj_proj = p2j @ axis
                    if pi_proj.max() <= pj_proj.min() + 1e-5 or pj_proj.max() <= pi_proj.min() + 1e-5:
                        separated = True
                        break
                if separated:
                    break
            if not separated:
                clashes += 1
    if clashes > 0:
        raise ValueError(f'Coplanar overlap shimmer detected in {model_name}: {clashes} clashing pair(s)!')


def write_md3(out_path: Path, model_name: str, shader_rel: str, pos, uvs, norm, tris):
    audit_no_coplanar_overlaps(model_name, pos, tris)
    groups = [pack_surface(f'{model_name}_{i}', shader_rel, pos, uvs, norm, tris[i:i + 1200])
              for i in range(0, len(tris), 1200)]
    body = b''.join(groups)
    md3_pos = np.column_stack((-pos[:, 2], -pos[:, 0], pos[:, 1]))
    low = md3_pos.min(axis=0) * 32.0
    high = md3_pos.max(axis=0) * 32.0
    radius = float(np.max(np.linalg.norm(md3_pos, axis=1)) * 32.0)
    frame = struct.pack('<10f16s', *low, *high, 0.0, 0.0, 0.0, radius, b'rest')
    header = struct.pack('<4si64s9i', b'IDP3', 15, model_name.encode('ascii')[:63], 0, 1, 0,
                         len(groups), 0, 108, 164, 164, 164 + len(body))
    out_path.write_bytes(header + frame + body)
    print(f'  wrote {out_path.name:24s}: {len(tris):4d} tris across {len(groups)} surf(s) | 0 overlaps')


# --- Procedural Mesh Primitives ---

class MeshBuilder:
    def __init__(self):
        self.v = []
        self.uv = []
        self.n = []
        self.t = []

    def add_tri(self, p0, p1, p2, n0, n1, n2, uv0, uv1, uv2):
        b = len(self.v)
        self.v.extend([p0, p1, p2])
        self.n.extend([n0, n1, n2])
        self.uv.extend([uv0, uv1, uv2])
        self.t.append((b, b + 1, b + 2))

    def add_quad(self, p0, p1, p2, p3, n0, n1, n2, n3, uv0, uv1, uv2, uv3):
        b = len(self.v)
        self.v.extend([p0, p1, p2, p3])
        self.n.extend([n0, n1, n2, n3])
        self.uv.extend([uv0, uv1, uv2, uv3])
        self.t.append((b, b + 1, b + 2))
        self.t.append((b, b + 2, b + 3))

    def add_flat_quad(self, p0, p1, p2, p3, uv_box=(0.1, 0.1, 0.4, 0.4)):
        e1 = np.array(p1) - np.array(p0)
        e2 = np.array(p2) - np.array(p0)
        n = np.cross(e1, e2)
        ln = np.linalg.norm(n)
        n = n / ln if ln > 1e-8 else np.array([0.0, 1.0, 0.0])
        u0, v0, u1, v1 = uv_box
        self.add_quad(p0, p1, p2, p3, n, n, n, n, (u0, v0), (u1, v0), (u1, v1), (u0, v1))

    def add_box(self, lo, hi, uv_box=(0.05, 0.05, 0.45, 0.45)):
        x0, y0, z0 = lo
        x1, y1, z1 = hi
        self.add_flat_quad((x0, y0, z0), (x0, y1, z0), (x1, y1, z0), (x1, y0, z0), uv_box)
        self.add_flat_quad((x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1), uv_box)
        self.add_flat_quad((x0, y0, z0), (x0, y0, z1), (x0, y1, z1), (x0, y1, z0), uv_box)
        self.add_flat_quad((x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1), uv_box)
        self.add_flat_quad((x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1), uv_box)
        self.add_flat_quad((x0, y1, z0), (x0, y1, z1), (x1, y1, z1), (x1, y1, z0), uv_box)

    def add_tube(self, pts, radii, segs=8, uv_band=(0.05, 0.05, 0.45, 0.45), cap0=True, cap1=True, closed=False):
        """Sweep a circular cross-section along 3D polyline pts."""
        pts = [np.array(p, dtype=np.float64) for p in pts]
        if isinstance(radii, (int, float)):
            radii = [float(radii)] * len(pts)
        n_pts = len(pts)
        rings = []
        ring_ns = []
        u0, v0, u1, v1 = uv_band

        prev_u = None
        for i in range(n_pts):
            if closed:
                t = pts[(i + 1) % n_pts] - pts[(i - 1) % n_pts]
            elif i == 0:
                t = pts[1] - pts[0]
            elif i == n_pts - 1:
                t = pts[-1] - pts[-2]
            else:
                t = pts[i + 1] - pts[i - 1]
            tl = np.linalg.norm(t)
            t = t / tl if tl > 1e-8 else np.array([0.0, 1.0, 0.0])

            if prev_u is None:
                ref = np.array([0.0, 1.0, 0.0]) if abs(t[1]) < 0.85 else np.array([1.0, 0.0, 0.0])
                u = np.cross(t, ref)
                u /= max(1e-8, np.linalg.norm(u))
            else:
                u = prev_u - np.dot(prev_u, t) * t
                ul = np.linalg.norm(u)
                if ul < 1e-6:
                    ref = np.array([0.0, 1.0, 0.0]) if abs(t[1]) < 0.85 else np.array([1.0, 0.0, 0.0])
                    u = np.cross(t, ref)
                    ul = np.linalg.norm(u)
                u /= ul
            v = np.cross(t, u)
            prev_u = u

            ring = []
            rns = []
            for s in range(segs):
                a = 2.0 * math.pi * s / segs
                d = math.cos(a) * u + math.sin(a) * v
                ring.append(pts[i] + d * radii[i])
                rns.append(d)
            rings.append(ring)
            ring_ns.append(rns)

        steps = n_pts if closed else (n_pts - 1)
        for i in range(steps):
            j = (i + 1) % n_pts
            tv0 = v0 + (v1 - v0) * (i / max(1, steps))
            tv1 = v0 + (v1 - v0) * ((i + 1) / max(1, steps))
            for s in range(segs):
                sn = (s + 1) % segs
                tu0 = u0 + (u1 - u0) * (s / segs)
                tu1 = u0 + (u1 - u0) * ((s + 1) / segs)
                self.add_quad(
                    rings[i][s], rings[j][s], rings[j][sn], rings[i][sn],
                    ring_ns[i][s], ring_ns[j][s], ring_ns[j][sn], ring_ns[i][sn],
                    (tu0, tv0), (tu0, tv1), (tu1, tv1), (tu1, tv0)
                )

        if not closed:
            if cap0:
                t0 = pts[0] - pts[1]
                t0 /= max(1e-8, np.linalg.norm(t0))
                for s in range(segs):
                    sn = (s + 1) % segs
                    self.add_tri(pts[0], rings[0][sn], rings[0][s], t0, t0, t0,
                                 (u0, v0), (u1, v0), (u0, v1))
            if cap1:
                t1 = pts[-1] - pts[-2]
                t1 /= max(1e-8, np.linalg.norm(t1))
                for s in range(segs):
                    sn = (s + 1) % segs
                    self.add_tri(pts[-1], rings[-1][s], rings[-1][sn], t1, t1, t1,
                                 (u0, v0), (u1, v0), (u0, v1))

    def add_loft(self, rings_xyz, uv_band=(0.05, 0.05, 0.95, 0.45), cap_top=False, cap_bot=False):
        """Single-sided smooth-normal loft (never duplicates coplanar backfaces!)."""
        nr = len(rings_xyz)
        ns = len(rings_xyz[0])
        pts = [[np.array(p, dtype=np.float64) for p in r] for r in rings_xyz]
        u0, v0, u1, v1 = uv_band

        norms = [[np.zeros(3) for _ in range(ns)] for _ in range(nr)]
        for i in range(nr):
            for s in range(ns):
                p_prev = pts[i][(s - 1) % ns]
                p_next = pts[i][(s + 1) % ns]
                ts = p_next - p_prev
                if i == 0:
                    ti = pts[1][s] - pts[0][s]
                elif i == nr - 1:
                    ti = pts[nr - 1][s] - pts[nr - 2][s]
                else:
                    ti = pts[i + 1][s] - pts[i - 1][s]
                n = np.cross(ti, ts)
                ln = np.linalg.norm(n)
                if ln < 1e-8:
                    c = np.mean(pts[i], axis=0)
                    d = pts[i][s] - c
                    dl = np.linalg.norm(d)
                    n = d / dl if dl > 1e-8 else np.array([0.0, 1.0, 0.0])
                else:
                    n /= ln
                norms[i][s] = n

        for i in range(nr - 1):
            tv0 = v0 + (v1 - v0) * (i / max(1, nr - 1))
            tv1 = v0 + (v1 - v0) * ((i + 1) / max(1, nr - 1))
            for s in range(ns):
                sn = (s + 1) % ns
                tu0 = u0 + (u1 - u0) * (s / ns)
                tu1 = u0 + (u1 - u0) * ((s + 1) / ns)
                self.add_quad(
                    pts[i][s], pts[i][sn], pts[i + 1][sn], pts[i + 1][s],
                    norms[i][s], norms[i][sn], norms[i + 1][sn], norms[i + 1][s],
                    (tu0, tv0), (tu1, tv0), (tu1, tv1), (tu0, tv1)
                )

        if cap_top:
            c = np.mean(pts[-1], axis=0)
            nt = np.array([0.0, 1.0, 0.0])
            for s in range(ns):
                sn = (s + 1) % ns
                self.add_tri(c, pts[-1][s], pts[-1][sn], nt, nt, nt,
                             ((u0 + u1) * 0.5, v1), (u0, v1), (u1, v1))
        if cap_bot:
            c = np.mean(pts[0], axis=0)
            nb = np.array([0.0, -1.0, 0.0])
            for s in range(ns):
                sn = (s + 1) % ns
                self.add_tri(c, pts[0][sn], pts[0][s], nb, nb, nb,
                             ((u0 + u1) * 0.5, v0), (u1, v0), (u0, v0))

    def add_sphere(self, center, rx, ry, rz, segs=10, rings=6, uv_band=(0.05, 0.55, 0.45, 0.95)):
        cx, cy, cz = center
        ring_list = []
        for r in range(rings + 1):
            phi = -math.pi * 0.5 + math.pi * (r / rings)
            cp, sp = math.cos(phi), math.sin(phi)
            # Keep polar rings slightly non-degenerate to avoid zero-area pole overlap
            rad_scale = max(0.06, cp)
            rr = []
            for s in range(segs):
                th = 2.0 * math.pi * s / segs
                rr.append((cx + rx * rad_scale * math.cos(th),
                           cy + ry * sp,
                           cz + rz * rad_scale * math.sin(th)))
            ring_list.append(rr)
        self.add_loft(ring_list, uv_band=uv_band, cap_top=True, cap_bot=True)

    def add_polygon_lens(self, ring_pts, inset_scale=0.94, uv_band=(0.55, 0.05, 0.95, 0.45)):
        """Single-sided cleanly inset lens nestled inside hollow frame rim (zero backface shimmer!)."""
        raw = [np.array(p, dtype=np.float64) for p in ring_pts]
        c = np.mean(raw, axis=0)
        pts = [c + (p - c) * inset_scale for p in raw]
        u0, v0, u1, v1 = uv_band
        uc, vc = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
        nf = np.array([0.0, 0.0, -1.0])
        n = len(pts)
        for i in range(n):
            j = (i + 1) % n
            a0 = 2.0 * math.pi * i / n
            a1 = 2.0 * math.pi * j / n
            uv_a = (uc + 0.42 * (u1 - u0) * math.cos(a0), vc + 0.42 * (v1 - v0) * math.sin(a0))
            uv_b = (uc + 0.42 * (u1 - u0) * math.cos(a1), vc + 0.42 * (v1 - v0) * math.sin(a1))
            self.add_tri(c, pts[i], pts[j], nf, nf, nf, (uc, vc), uv_a, uv_b)

    def build(self):
        return (np.array(self.v, dtype=np.float64),
                np.array(self.uv, dtype=np.float64),
                np.array(self.n, dtype=np.float64),
                np.array(self.t, dtype=np.int32))


# --- Procedural 256x256 4-Quadrant Material Atlas Generator ---

def make_atlas_tga(q00_fn, q10_fn, q01_fn, q11_fn, seed=42):
    S = 256
    h = S // 2
    rng = np.random.default_rng(seed)
    u = np.linspace(0.0, 1.0, h, endpoint=False)[None, :]
    v = np.linspace(0.0, 1.0, h, endpoint=False)[:, None]
    uu = np.broadcast_to(u, (h, h))
    vv = np.broadcast_to(v, (h, h))
    img = np.zeros((S, S, 3), dtype=np.float64)
    img[:h, :h] = q00_fn(uu, vv, rng)
    img[:h, h:] = q10_fn(uu, vv, rng)
    img[h:, :h] = q01_fn(uu, vv, rng)
    img[h:, h:] = q11_fn(uu, vv, rng)
    return img


def mat_solid(rgb, grain=4.0, weave=0.0):
    base = np.array(rgb, dtype=np.float64)
    def fn(uu, vv, rng):
        out = np.broadcast_to(base, (*uu.shape, 3)).copy()
        if weave > 0.0:
            w = (np.sin(uu * 2 * np.pi * 24) * np.sin(vv * 2 * np.pi * 24)) * weave
            out += w[:, :, None]
        if grain > 0.0:
            out += rng.normal(0.0, grain, (*uu.shape, 1))
        return out
    return fn


def mat_tweed(rgb_a, rgb_b):
    a = np.array(rgb_a, dtype=np.float64)
    b = np.array(rgb_b, dtype=np.float64)
    def fn(uu, vv, rng):
        herring = np.sin((uu * 18.0 + np.abs(np.sin(vv * np.pi * 6.0)) * 2.0) * 2.0 * np.pi)
        m = (herring * 0.5 + 0.5)[:, :, None]
        out = a * (1.0 - m) + b * m
        out += rng.normal(0.0, 5.5, (*uu.shape, 1))
        return out
    return fn


def mat_knit(rgb, rib_amp=14.0):
    base = np.array(rgb, dtype=np.float64)
    def fn(uu, vv, rng):
        rib = np.sin(uu * 2.0 * np.pi * 22.0) * rib_amp
        stitch = np.sin(vv * 2.0 * np.pi * 32.0 + np.sin(uu * 2.0 * np.pi * 22.0)) * 5.0
        out = base[None, None, :] + (rib + stitch)[:, :, None]
        out += rng.normal(0.0, 3.5, (*uu.shape, 1))
        return out
    return fn


def mat_lens(rgb_top, rgb_bot, sheen=26.0):
    t = np.array(rgb_top, dtype=np.float64)
    b = np.array(rgb_bot, dtype=np.float64)
    def fn(uu, vv, rng):
        out = t[None, None, :] * (1.0 - vv[:, :, None]) + b[None, None, :] * vv[:, :, None]
        diag = np.exp(-(((uu + vv - 0.85) / 0.14) ** 2)) * sheen
        diag2 = np.exp(-(((uu + vv - 1.12) / 0.06) ** 2)) * (sheen * 0.5)
        out += (diag + diag2)[:, :, None]
        return out
    return fn


def mat_metal(rgb, brush=10.0):
    base = np.array(rgb, dtype=np.float64)
    def fn(uu, vv, rng):
        hi = np.sin(vv * np.pi) * 18.0 + np.sin(uu * 2.0 * np.pi * 12.0) * brush * 0.4
        out = base[None, None, :] + hi[:, :, None] + rng.normal(0.0, 2.5, (*uu.shape, 1))
        return out
    return fn


def mat_wizard_stars(rgb_cloth, rgb_star):
    c = np.array(rgb_cloth, dtype=np.float64)
    s = np.array(rgb_star, dtype=np.float64)
    def fn(uu, vv, rng):
        out = c[None, None, :] + (np.sin(uu * 2 * np.pi * 16) * 4.0)[:, :, None]
        out += rng.normal(0.0, 3.0, (*uu.shape, 1))
        centers = [(0.20, 0.24), (0.68, 0.18), (0.42, 0.56), (0.82, 0.62), (0.18, 0.78), (0.58, 0.84)]
        for cx, cy in centers:
            dx = uu - cx
            dy = vv - cy
            d = np.sqrt(dx * dx + dy * dy)
            star = np.maximum(
                np.exp(-((np.abs(dx) / 0.014) ** 2 + (np.abs(dy) / 0.055) ** 2)),
                np.exp(-((np.abs(dy) / 0.014) ** 2 + (np.abs(dx) / 0.055) ** 2))
            )
            star = np.clip(star + np.exp(-((d / 0.022) ** 2)), 0.0, 1.0)
            out = out * (1.0 - star[:, :, None]) + s[None, None, :] * star[:, :, None]
        return out
    return fn


# --- Helper: Clean Non-Overlapping Eyeglass Temples (starts strictly outside outer rim) ---

def add_glasses_temples(mb: MeshBuilder, hinge_x, hinge_y, hinge_z, radius=0.0024,
                        uv_band=(0.05, 0.05, 0.45, 0.45), tip_uv=(0.05, 0.55, 0.45, 0.95), cable_hook=False):
    for side in (-1.0, 1.0):
        # Single continuous clean temple tube per side (no coplanar joint overlap!)
        x_start = hinge_x + radius * 1.15
        pts = [
            (side * x_start,          hinge_y,         hinge_z + radius * 0.6),
            (side * (x_start + 0.012), hinge_y,        hinge_z + 0.014),
            (side * 0.083,            hinge_y - 0.001, -0.044),
            (side * 0.084,            hinge_y - 0.003, -0.004),
        ]
        mb.add_tube(pts, radius, segs=6, uv_band=uv_band, cap0=False, cap1=True)
        # Ear tip starts cleanly behind temple end (+4 mm gap so end-caps stay well separated)
        if cable_hook:
            tip_pts = [
                (side * 0.084, hinge_y - 0.003,  0.002),
                (side * 0.084, hinge_y - 0.006,  0.014),
                (side * 0.083, hinge_y - 0.017,  0.023),
                (side * 0.082, hinge_y - 0.029,  0.018),
                (side * 0.081, hinge_y - 0.033,  0.008),
            ]
        else:
            tip_pts = [
                (side * 0.084, hinge_y - 0.003,  0.002),
                (side * 0.084, hinge_y - 0.006,  0.015),
                (side * 0.082, hinge_y - 0.022,  0.027),
            ]
        mb.add_tube(tip_pts, radius * 1.12, segs=6, uv_band=tip_uv, cap0=False, cap1=True)


# --- 5 Glasses Builders (zero coplanar overlaps) ---

def build_glasses_round(out_dir: Path):
    mb = MeshBuilder()
    y_eye, z_front = 0.015, -0.098
    r_lens = 0.021
    for side in (-1.0, 1.0):
        cx = side * 0.032
        ring = [(cx + r_lens * math.cos(2 * math.pi * i / 16),
                 y_eye + r_lens * math.sin(2 * math.pi * i / 16), z_front)
                for i in range(16)]
        mb.add_tube(ring, 0.0024, segs=6, uv_band=(0.05, 0.05, 0.45, 0.45), closed=True)
        mb.add_polygon_lens(ring, inset_scale=0.90, uv_band=(0.55, 0.05, 0.95, 0.45))
    # Arched wire nose bridge stopping cleanly at inner rim edges
    bridge = [(-0.009, y_eye + 0.003, z_front),
              (-0.004, y_eye + 0.007, z_front - 0.003),
              ( 0.004, y_eye + 0.007, z_front - 0.003),
              ( 0.009, y_eye + 0.003, z_front)]
    mb.add_tube(bridge, 0.0020, segs=6, uv_band=(0.05, 0.05, 0.45, 0.45), cap0=False, cap1=False)
    add_glasses_temples(mb, 0.053, y_eye + 0.003, z_front, radius=0.0022)
    tex = make_atlas_tga(
        mat_metal((52, 54, 58), brush=6.0),
        mat_lens((158, 182, 198), (118, 138, 152), sheen=38.0),
        mat_solid((38, 36, 36), grain=2.0),
        mat_metal((90, 92, 96)),
        seed=101
    )
    write_tga(out_dir / 'glasses_round.tga', tex)
    write_md3(out_dir / 'glasses_round.md3', 'glasses_round', 'assets/cosmetics/glasses_round.tga', *mb.build())


def build_glasses_square(out_dir: Path):
    mb = MeshBuilder()
    y_eye, z_front = 0.015, -0.098
    for side in (-1.0, 1.0):
        cx = side * 0.035
        contour = [
            (cx - 0.022, y_eye + 0.016, z_front),
            (cx + 0.022, y_eye + 0.016, z_front),
            (cx + 0.024, y_eye + 0.008, z_front),
            (cx + 0.020, y_eye - 0.013, z_front),
            (cx + 0.012, y_eye - 0.017, z_front),
            (cx - 0.012, y_eye - 0.017, z_front),
            (cx - 0.020, y_eye - 0.013, z_front),
            (cx - 0.024, y_eye + 0.008, z_front),
        ]
        mb.add_tube(contour, 0.0038, segs=6, uv_band=(0.05, 0.05, 0.45, 0.45), closed=True)
        mb.add_polygon_lens(contour, inset_scale=0.84, uv_band=(0.55, 0.05, 0.95, 0.45))
        # Signature corner metal rivet studs sitting cleanly proud in front of corner frame (-0.1055..-0.1030)
        rx = cx + side * 0.022
        mb.add_box((rx - 0.0024, y_eye + 0.012, z_front - 0.0072),
                   (rx + 0.0024, y_eye + 0.015, z_front - 0.0046), (0.55, 0.55, 0.95, 0.95))
    # Chunky keyhole brow bridge cleanly between inner frame rims (X = -0.010..+0.010)
    mb.add_box((-0.010, y_eye + 0.009, z_front - 0.0036),
               ( 0.010, y_eye + 0.017, z_front + 0.0036), (0.05, 0.05, 0.45, 0.45))
    add_glasses_temples(mb, 0.059, y_eye + 0.012, z_front, radius=0.0034,
                        uv_band=(0.05, 0.05, 0.45, 0.45), tip_uv=(0.05, 0.05, 0.45, 0.45))
    tex = make_atlas_tga(
        mat_tweed((44, 30, 22), (76, 46, 26)),
        mat_lens((42, 48, 46), (26, 30, 28), sheen=34.0),
        mat_solid((32, 24, 18), grain=2.0),
        mat_metal((212, 206, 188)),
        seed=102
    )
    write_tga(out_dir / 'glasses_square.tga', tex)
    write_md3(out_dir / 'glasses_square.md3', 'glasses_square', 'assets/cosmetics/glasses_square.tga', *mb.build())


def build_glasses_tactical(out_dir: Path):
    mb = MeshBuilder()
    y_eye = 0.016
    # Curved wrap-around matte-black brow bar strictly above the lens top edge (+4.5 mm clearance)
    brow_pts = []
    for i in range(13):
        u = -1.0 + 2.0 * i / 12.0
        x = u * 0.068
        z = -0.104 + 0.022 * (u * u)
        y = y_eye + 0.021 - 0.004 * (u * u)
        brow_pts.append((x, y, z))
    mb.add_tube(brow_pts, 0.0038, segs=6, uv_band=(0.05, 0.05, 0.45, 0.45))
    # Wrap-around amber shooting lenses cleanly below brow bar and strictly outside nose bridge (|X| >= 0.010)
    for side in (-1.0, 1.0):
        pts = [
            (side * 0.010, y_eye + 0.016, -0.104),
            (side * 0.036, y_eye + 0.016, -0.098),
            (side * 0.064, y_eye + 0.013, -0.084),
            (side * 0.065, y_eye - 0.009, -0.082),
            (side * 0.040, y_eye - 0.016, -0.096),
            (side * 0.014, y_eye - 0.012, -0.102),
        ]
        if side < 0:
            pts = list(reversed(pts))
        mb.add_polygon_lens(pts, inset_scale=0.96, uv_band=(0.55, 0.05, 0.95, 0.45))
    # Single clean nose pad bridge strictly between left & right lenses (X = -0.007..+0.007)
    mb.add_box((-0.007, y_eye - 0.006, -0.105), (0.007, y_eye + 0.015, -0.099), (0.05, 0.55, 0.45, 0.95))
    add_glasses_temples(mb, 0.068, y_eye + 0.016, -0.082, radius=0.0034,
                        uv_band=(0.05, 0.05, 0.45, 0.45), tip_uv=(0.05, 0.55, 0.45, 0.95))
    tex = make_atlas_tga(
        mat_solid((32, 34, 34), grain=3.0),
        mat_lens((242, 174, 34), (206, 126, 18), sheen=44.0),
        mat_solid((64, 68, 56), grain=4.0),
        mat_metal((110, 112, 114)),
        seed=103
    )
    write_tga(out_dir / 'glasses_tactical.tga', tex)
    write_md3(out_dir / 'glasses_tactical.md3', 'glasses_tactical', 'assets/cosmetics/glasses_tactical.tga', *mb.build())


def build_glasses_aviator(out_dir: Path):
    mb = MeshBuilder()
    y_eye, z_front = 0.014, -0.098
    for side in (-1.0, 1.0):
        cx = side * 0.035
        ring = [
            (cx - side * 0.021, y_eye + 0.015, z_front),
            (cx + side * 0.004, y_eye + 0.016, z_front),
            (cx + side * 0.023, y_eye + 0.013, z_front),
            (cx + side * 0.026, y_eye - 0.002, z_front),
            (cx + side * 0.019, y_eye - 0.018, z_front),
            (cx + side * 0.004, y_eye - 0.022, z_front),
            (cx - side * 0.011, y_eye - 0.015, z_front),
            (cx - side * 0.021, y_eye - 0.001, z_front),
        ]
        if side < 0:
            ring = list(reversed(ring))
        mb.add_tube(ring, 0.0022, segs=6, uv_band=(0.05, 0.05, 0.45, 0.45), closed=True)
        mb.add_polygon_lens(ring, inset_scale=0.89, uv_band=(0.55, 0.05, 0.95, 0.45))
    # Double gold aviator brow bar cleanly spaced between inner rims
    mb.add_tube([(-0.014, y_eye + 0.019, z_front), (0.014, y_eye + 0.019, z_front)],
                0.0019, segs=6, uv_band=(0.05, 0.05, 0.45, 0.45), cap0=False, cap1=False)
    mb.add_tube([(-0.012, y_eye + 0.009, z_front), (0.0, y_eye + 0.011, z_front - 0.002), (0.012, y_eye + 0.009, z_front)],
                0.0018, segs=6, uv_band=(0.05, 0.05, 0.45, 0.45), cap0=False, cap1=False)
    add_glasses_temples(mb, 0.059, y_eye + 0.012, z_front, radius=0.0020,
                        uv_band=(0.05, 0.05, 0.45, 0.45), tip_uv=(0.05, 0.55, 0.45, 0.95))
    tex = make_atlas_tga(
        mat_metal((218, 178, 72), brush=12.0),
        mat_lens((32, 58, 44), (18, 36, 28), sheen=46.0),
        mat_solid((36, 30, 24), grain=2.0),
        mat_metal((236, 200, 96)),
        seed=104
    )
    write_tga(out_dir / 'glasses_aviator.tga', tex)
    write_md3(out_dir / 'glasses_aviator.md3', 'glasses_aviator', 'assets/cosmetics/glasses_aviator.tga', *mb.build())


def build_glasses_brass(out_dir: Path):
    mb = MeshBuilder()
    y_eye, z_front = 0.015, -0.098
    r_lens = 0.022
    for side in (-1.0, 1.0):
        cx = side * 0.033
        ring = [(cx + r_lens * math.cos(2 * math.pi * i / 18),
                 y_eye + r_lens * math.sin(2 * math.pi * i / 18), z_front)
                for i in range(18)]
        mb.add_tube(ring, 0.0030, segs=7, uv_band=(0.05, 0.05, 0.45, 0.45), closed=True)
        mb.add_polygon_lens(ring, inset_scale=0.86, uv_band=(0.55, 0.05, 0.95, 0.45))
    bridge = [(-0.009, y_eye + 0.004, z_front),
              (-0.004, y_eye + 0.011, z_front - 0.004),
              ( 0.004, y_eye + 0.011, z_front - 0.004),
              ( 0.009, y_eye + 0.004, z_front)]
    mb.add_tube(bridge, 0.0024, segs=6, uv_band=(0.05, 0.05, 0.45, 0.45), cap0=False, cap1=False)
    add_glasses_temples(mb, 0.056, y_eye + 0.003, z_front, radius=0.0023,
                        uv_band=(0.05, 0.05, 0.45, 0.45), tip_uv=(0.05, 0.05, 0.45, 0.45), cable_hook=True)
    tex = make_atlas_tga(
        mat_metal((184, 144, 62), brush=14.0),
        mat_lens((196, 166, 108), (154, 124, 76), sheen=36.0),
        mat_metal((142, 106, 44)),
        mat_metal((222, 186, 98)),
        seed=105
    )
    write_tga(out_dir / 'glasses_brass.tga', tex)
    write_md3(out_dir / 'glasses_brass.md3', 'glasses_brass', 'assets/cosmetics/glasses_brass.tga', *mb.build())


# --- 9 Hat Builders (zero coplanar overlaps, clean single continuous shells & proud bands) ---

def ellipse_ring(cx, cy, cz, rx, rz, segs=16, wave_y=0.0, front_dip=0.0):
    ring = []
    for i in range(segs):
        a = 2.0 * math.pi * i / segs
        ca, sa = math.cos(a), math.sin(a)
        dy = wave_y * math.cos(2.0 * a) + front_dip * (-sa)
        ring.append((cx + rx * ca, cy + dy, cz + rz * sa))
    return ring


def add_solid_visor(mb: MeshBuilder, r_inner, length, y_base, y_drop, span_rad, thick=0.0045,
                    uv_box=(0.55, 0.05, 0.95, 0.45)):
    """Build a crisp solid-thickness curved front visor (top, bottom, and outer rim; zero coplanar faces)."""
    def vpt(u, a, dy):
        r = r_inner + u * length * math.cos(a * 0.65)
        x = r * math.sin(a)
        z = -r * math.cos(a)
        y = y_base - u * y_drop - 0.008 * (math.sin(a) ** 2) + dy
        return (x, y, z)
    nu, ns = 4, 6
    for k in range(nu):
        u0, u1 = k / nu, (k + 1) / nu
        for s in range(ns):
            a0 = (-1.0 + 2.0 * s / ns) * span_rad
            a1 = (-1.0 + 2.0 * (s + 1) / ns) * span_rad
            # Top surface
            t0, t1, t2, t3 = vpt(u0, a0, 0.0), vpt(u0, a1, 0.0), vpt(u1, a1, 0.0), vpt(u1, a0, 0.0)
            mb.add_flat_quad(t0, t1, t2, t3, uv_box)
            # Bottom surface cleanly offset -thick (-4.5 mm!)
            b0, b1, b2, b3 = vpt(u0, a0, -thick), vpt(u0, a1, -thick), vpt(u1, a1, -thick), vpt(u1, a0, -thick)
            mb.add_flat_quad(b1, b0, b3, b2, uv_box)
            # Outer lip wall on last radial strip
            if k == nu - 1:
                mb.add_flat_quad(t3, t2, b2, b3, uv_box)


def build_hat_flatcap(out_dir: Path):
    mb = MeshBuilder()
    rings = [
        ellipse_ring(0.0, 0.062,  0.002, 0.095, 0.104, 16),
        ellipse_ring(0.0, 0.090, -0.008, 0.104, 0.122, 16, front_dip=-0.010),
        ellipse_ring(0.0, 0.118, -0.018, 0.100, 0.124, 16, front_dip=-0.018),
        ellipse_ring(0.0, 0.133, -0.008, 0.070, 0.086, 16, front_dip=-0.012),
        ellipse_ring(0.0, 0.139,  0.002, 0.022, 0.028, 16),
    ]
    mb.add_loft(rings, uv_band=(0.04, 0.04, 0.46, 0.46), cap_top=True)
    # Solid curved front visor starting cleanly at r=0.106 (outside brow ring, zero overlap!)
    add_solid_visor(mb, r_inner=0.106, length=0.056, y_base=0.060, y_drop=0.016, span_rad=1.02, thick=0.0048)
    # Top tweed button lofted cleanly above crown cap (zero bottom-face coplanar clash!)
    btn_rings = [
        ellipse_ring(0.0, 0.1415, 0.004, 0.0095, 0.0095, 8),
        ellipse_ring(0.0, 0.1455, 0.004, 0.0075, 0.0075, 8),
    ]
    mb.add_loft(btn_rings, uv_band=(0.05, 0.55, 0.45, 0.95), cap_top=True)
    tex = make_atlas_tga(
        mat_tweed((112, 92, 68), (82, 66, 48)),
        mat_tweed((78, 62, 44), (58, 46, 34)),
        mat_solid((62, 48, 34), grain=4.0),
        mat_metal((164, 134, 72)),
        seed=201
    )
    write_tga(out_dir / 'hat_flatcap.tga', tex)
    write_md3(out_dir / 'hat_flatcap.md3', 'hat_flatcap', 'assets/cosmetics/hat_flatcap.tga', *mb.build())


def build_hat_beanie(out_dir: Path):
    mb = MeshBuilder()
    # Folded ribbed cuff cleanly terminating at y=0.092 (zero overlap with dome!)
    cuff = [
        ellipse_ring(0.0, 0.044, 0.004, 0.095, 0.102, 18),
        ellipse_ring(0.0, 0.050, 0.004, 0.106, 0.113, 18),
        ellipse_ring(0.0, 0.088, 0.004, 0.106, 0.112, 18),
        ellipse_ring(0.0, 0.092, 0.004, 0.097, 0.103, 18),
    ]
    mb.add_loft(cuff, uv_band=(0.04, 0.54, 0.46, 0.96))
    # Knit dome starts strictly at exact seam y=0.092 -> zero overlapping vertical walls!
    dome = [
        ellipse_ring(0.0, 0.092, 0.004, 0.097, 0.103, 18),
        ellipse_ring(0.0, 0.124, 0.010, 0.094, 0.100, 18),
        ellipse_ring(0.0, 0.155, 0.018, 0.081, 0.087, 18),
        ellipse_ring(0.0, 0.176, 0.024, 0.052, 0.056, 18),
        ellipse_ring(0.0, 0.186, 0.028, 0.015, 0.017, 18),
    ]
    mb.add_loft(dome, uv_band=(0.04, 0.04, 0.46, 0.46), cap_top=True)
    tex = make_atlas_tga(
        mat_knit((72, 86, 68), rib_amp=10.0),
        mat_knit((62, 74, 58), rib_amp=12.0),
        mat_knit((56, 68, 52), rib_amp=16.0),
        mat_solid((138, 110, 74), grain=3.0),
        seed=202
    )
    write_tga(out_dir / 'hat_beanie.tga', tex)
    write_md3(out_dir / 'hat_beanie.md3', 'hat_beanie', 'assets/cosmetics/hat_beanie.tga', *mb.build())


def build_hat_army(out_dir: Path):
    mb = MeshBuilder()
    crown = [
        ellipse_ring(0.0, 0.056, 0.002, 0.095, 0.102, 18),
        ellipse_ring(0.0, 0.096, 0.002, 0.094, 0.100, 18),
        ellipse_ring(0.0, 0.138, 0.002, 0.090, 0.095, 18),
        ellipse_ring(0.0, 0.144, 0.002, 0.084, 0.088, 18),
    ]
    mb.add_loft(crown, uv_band=(0.04, 0.04, 0.46, 0.46), cap_top=True)
    # Sturdy solid-thickness front sun visor starting cleanly outside front crown (r=0.104)
    add_solid_visor(mb, r_inner=0.104, length=0.064, y_base=0.061, y_drop=0.015, span_rad=1.08, thick=0.0048)
    tex = make_atlas_tga(
        mat_solid((84, 94, 62), grain=4.5, weave=5.0),
        mat_solid((68, 76, 50), grain=4.0, weave=4.0),
        mat_solid((56, 62, 42), grain=3.0),
        mat_metal((146, 134, 92)),
        seed=203
    )
    write_tga(out_dir / 'hat_army.tga', tex)
    write_md3(out_dir / 'hat_army.md3', 'hat_army', 'assets/cosmetics/hat_army.tga', *mb.build())


def build_hat_fedora(out_dir: Path):
    mb = MeshBuilder()
    # Single-layer sweeping brim cleanly joined to leather band base (zero double-sided overlap!)
    brim = [
        ellipse_ring(0.0, 0.064, 0.0, 0.098, 0.106, 20),
        ellipse_ring(0.0, 0.060, 0.0, 0.135, 0.146, 20, wave_y=0.006, front_dip=-0.012),
        ellipse_ring(0.0, 0.064, 0.0, 0.168, 0.180, 20, wave_y=0.010, front_dip=-0.020),
    ]
    mb.add_loft(brim, uv_band=(0.04, 0.04, 0.46, 0.46))
    # Dark leather hatband forms the lower crown section directly (y=0.064..0.094, stepped slightly proud)
    band = [
        ellipse_ring(0.0, 0.064, 0.0, 0.098, 0.106, 20),
        ellipse_ring(0.0, 0.092, 0.0, 0.097, 0.105, 20),
        ellipse_ring(0.0, 0.094, 0.0, 0.094, 0.102, 20),
    ]
    mb.add_loft(band, uv_band=(0.54, 0.04, 0.96, 0.46))
    # Pinched crown begins strictly at y=0.094 (zero hidden interior wall behind band!)
    crown = []
    for k, (y, rx, rz, pinch) in enumerate([
        (0.094, 0.094, 0.102, 0.00),
        (0.134, 0.088, 0.098, 0.16),
        (0.168, 0.078, 0.090, 0.24),
        (0.182, 0.056, 0.072, 0.14),
    ]):
        ring = []
        for i in range(20):
            a = 2.0 * math.pi * i / 20
            ca, sa = math.cos(a), math.sin(a)
            front_w = max(0.0, -sa)
            r_mod = 1.0 - pinch * front_w * (ca * ca)
            crease = -0.012 * (1.0 - abs(ca)) if k == 3 else 0.0
            ring.append((rx * r_mod * ca, y + crease, rz * sa))
        crown.append(ring)
    mb.add_loft(crown, uv_band=(0.04, 0.04, 0.46, 0.46), cap_top=True)
    # Small brass side buckle sitting strictly proud (+3 mm outside band at X = -0.106..-0.100)
    mb.add_box((-0.106, 0.070, -0.016), (-0.100, 0.088, 0.012), (0.55, 0.55, 0.95, 0.95))
    tex = make_atlas_tga(
        mat_solid((124, 96, 66), grain=5.5, weave=3.0),
        mat_solid((52, 34, 22), grain=3.5),
        mat_solid((96, 72, 48), grain=4.0),
        mat_metal((208, 174, 78)),
        seed=204
    )
    write_tga(out_dir / 'hat_fedora.tga', tex)
    write_md3(out_dir / 'hat_fedora.md3', 'hat_fedora', 'assets/cosmetics/hat_fedora.tga', *mb.build())


def build_hat_robinhood(out_dir: Path):
    mb = MeshBuilder()
    # Folded turn-up archer brim cuff cleanly spaced outside crown (zero double-sided overlap!)
    cuff = [
        ellipse_ring(0.0, 0.056, -0.008, 0.098, 0.120, 18),
        ellipse_ring(0.0, 0.068, -0.016, 0.114, 0.148, 18, wave_y=0.012, front_dip=-0.014),
        ellipse_ring(0.0, 0.104, -0.012, 0.110, 0.136, 18, wave_y=0.014, front_dip=-0.018),
        ellipse_ring(0.0, 0.104, -0.010, 0.094, 0.118, 18, wave_y=0.010, front_dip=-0.014),
    ]
    mb.add_loft(cuff, uv_band=(0.04, 0.54, 0.46, 0.96))
    # Peaked boat-shaped crown starting strictly at top inner lip of cuff (y=0.104, zero overlap!)
    crown = [
        ellipse_ring(0.0, 0.104, -0.010, 0.094, 0.118, 18, wave_y=0.010, front_dip=-0.014),
        ellipse_ring(0.0, 0.136,  0.004, 0.076, 0.124, 18, front_dip=-0.018),
        ellipse_ring(0.0, 0.166,  0.024, 0.046, 0.108, 18, front_dip=-0.020),
        ellipse_ring(0.0, 0.192,  0.050, 0.016, 0.066, 18, front_dip=-0.014),
    ]
    mb.add_loft(crown, uv_band=(0.04, 0.04, 0.46, 0.46), cap_top=True)
    # Sweeping red-gold feather cleanly outside left cuff (X = -0.118..-0.140, single-sided vane!)
    f_pts = [
        (-0.116, 0.088, -0.016),
        (-0.128, 0.150,  0.008),
        (-0.136, 0.216,  0.046),
        (-0.142, 0.270,  0.095),
    ]
    mb.add_tube(f_pts, [0.0028, 0.0026, 0.0022, 0.0014], segs=5, uv_band=(0.55, 0.55, 0.95, 0.95))
    for k in range(3):
        p0, p1 = np.array(f_pts[k]), np.array(f_pts[k + 1])
        w0 = 0.007 + 0.018 * math.sin((k / 3.0) * math.pi)
        w1 = 0.007 + 0.018 * math.sin(((k + 1) / 3.0) * math.pi)
        side_v = np.array([-0.004, 0.008, -0.018])
        side_v /= np.linalg.norm(side_v)
        # Offset vane +4 mm outside quill shaft so it never clashes with shaft tube!
        off = np.array([-0.0045, 0.0, 0.0])
        mb.add_flat_quad(p0 + off - side_v * w0, p0 + off + side_v * w0,
                         p1 + off + side_v * w1, p1 + off - side_v * w1,
                         (0.55, 0.05, 0.95, 0.45))
    tex = make_atlas_tga(
        mat_solid((46, 98, 52), grain=5.0, weave=4.0),
        mat_lens((228, 72, 42), (242, 186, 54), sheen=12.0),
        mat_solid((34, 76, 38), grain=5.0, weave=5.0),
        mat_metal((220, 184, 78)),
        seed=205
    )
    write_tga(out_dir / 'hat_robinhood.tga', tex)
    write_md3(out_dir / 'hat_robinhood.md3', 'hat_robinhood', 'assets/cosmetics/hat_robinhood.tga', *mb.build())


def build_hat_santa(out_dir: Path):
    mb = MeshBuilder()
    # Plush fluffy white trim band cleanly ending at y=0.096 (zero overlap with crimson cone!)
    trim = [
        ellipse_ring(0.0, 0.048, 0.0, 0.095, 0.102, 18),
        ellipse_ring(0.0, 0.056, 0.0, 0.112, 0.118, 18),
        ellipse_ring(0.0, 0.086, 0.0, 0.112, 0.118, 18),
        ellipse_ring(0.0, 0.096, 0.0, 0.096, 0.102, 18),
    ]
    mb.add_loft(trim, uv_band=(0.04, 0.54, 0.46, 0.96))
    # Crimson drooping cone starts strictly at exact seam y=0.096 -> zero overlap!
    spine = [
        (0.000, 0.096, 0.000, 0.096),
        (0.010, 0.154, 0.008, 0.084),
        (0.032, 0.208, 0.025, 0.066),
        (0.072, 0.244, 0.052, 0.045),
        (0.114, 0.236, 0.074, 0.026),
        (0.138, 0.200, 0.086, 0.012),
    ]
    mb.add_loft([ellipse_ring(cx, cy, cz, r, r * 1.04, 16) for cx, cy, cz, r in spine],
                uv_band=(0.04, 0.04, 0.46, 0.46), cap_top=True)
    # Fluffy white pom-pom cleanly below the cone tip (y=0.168, radius=0.028 -> clean contact, zero clash)
    mb.add_sphere((0.146, 0.168, 0.091), 0.028, 0.028, 0.028, segs=10, rings=6, uv_band=(0.04, 0.54, 0.46, 0.96))
    tex = make_atlas_tga(
        mat_solid((194, 34, 38), grain=6.0, weave=4.0),
        mat_solid((164, 24, 28), grain=5.0),
        mat_solid((242, 240, 236), grain=9.0),
        mat_solid((236, 232, 224), grain=8.0),
        seed=206
    )
    write_tga(out_dir / 'hat_santa.tga', tex)
    write_md3(out_dir / 'hat_santa.md3', 'hat_santa', 'assets/cosmetics/hat_santa.tga', *mb.build())


def build_hat_magician(out_dir: Path):
    mb = MeshBuilder()
    # Sleek curled upturned brim joined cleanly to crimson band base
    brim = [
        ellipse_ring(0.0, 0.064, 0.0, 0.098, 0.106, 20),
        ellipse_ring(0.0, 0.062, 0.0, 0.132, 0.142, 20, wave_y=0.012),
        ellipse_ring(0.0, 0.074, 0.0, 0.156, 0.166, 20, wave_y=0.018),
    ]
    mb.add_loft(brim, uv_band=(0.04, 0.04, 0.46, 0.46))
    # Crimson satin band forms the lower wall directly (y=0.064..0.104, zero hidden crown behind it!)
    band = [
        ellipse_ring(0.0, 0.064, 0.0, 0.098, 0.106, 20),
        ellipse_ring(0.0, 0.102, 0.0, 0.096, 0.103, 20),
        ellipse_ring(0.0, 0.104, 0.0, 0.093, 0.100, 20),
    ]
    mb.add_loft(band, uv_band=(0.54, 0.04, 0.96, 0.46))
    # Tall black satin stovepipe crown starts strictly at y=0.104 -> zero overlap!
    crown = [
        ellipse_ring(0.0, 0.104, 0.0, 0.093, 0.100, 20),
        ellipse_ring(0.0, 0.162, 0.0, 0.090, 0.097, 20),
        ellipse_ring(0.0, 0.226, 0.0, 0.098, 0.105, 20),
        ellipse_ring(0.0, 0.272, 0.0, 0.106, 0.114, 20),
        ellipse_ring(0.0, 0.276, 0.0, 0.102, 0.110, 20),
    ]
    mb.add_loft(crown, uv_band=(0.04, 0.04, 0.46, 0.46), cap_top=True)
    tex = make_atlas_tga(
        mat_metal((36, 38, 44), brush=8.0),
        mat_metal((178, 34, 42), brush=10.0),
        mat_solid((26, 26, 30), grain=2.0),
        mat_metal((212, 180, 74)),
        seed=207
    )
    write_tga(out_dir / 'hat_magician.tga', tex)
    write_md3(out_dir / 'hat_magician.md3', 'hat_magician', 'assets/cosmetics/hat_magician.tga', *mb.build())


def build_hat_witch(out_dir: Path):
    mb = MeshBuilder()
    # Wide sweeping organic wavy midnight brim
    brim = [
        ellipse_ring(0.0, 0.064, 0.0, 0.098, 0.106, 20),
        ellipse_ring(0.0, 0.056, 0.0, 0.152, 0.160, 20, wave_y=0.010, front_dip=-0.010),
        ellipse_ring(0.0, 0.058, 0.0, 0.208, 0.214, 20, wave_y=0.018, front_dip=-0.016),
    ]
    mb.add_loft(brim, uv_band=(0.04, 0.04, 0.46, 0.46))
    # Violet sash band forms lower cone wall directly (y=0.064..0.106)
    band = [
        ellipse_ring(0.0, 0.064, 0.0, 0.098, 0.106, 20),
        ellipse_ring(0.0, 0.104, 0.0, 0.090, 0.096, 20),
        ellipse_ring(0.0, 0.106, 0.0, 0.087, 0.093, 20),
    ]
    mb.add_loft(band, uv_band=(0.54, 0.04, 0.96, 0.46))
    # Single clean mitered hollow gold front buckle (zero internal seam faces, proud of violet band)
    zb0, zb1 = -0.115, -0.108
    gold_uv = (0.55, 0.55, 0.95, 0.95)
    ox, oy0, oy1 = 0.024, 0.068, 0.104
    ix, iy0, iy1 = 0.014, 0.076, 0.096
    outer = [(-ox, oy0), (ox, oy0), (ox, oy1), (-ox, oy1)]
    inner = [(-ix, iy0), (ix, iy0), (ix, iy1), (-ix, iy1)]
    for k in range(4):
        nk = (k + 1) % 4
        # Front face (zb0), back face (zb1), outer rim, inner window rim
        mb.add_flat_quad((outer[k][0], outer[k][1], zb0), (inner[k][0], inner[k][1], zb0),
                         (inner[nk][0], inner[nk][1], zb0), (outer[nk][0], outer[nk][1], zb0), gold_uv)
        mb.add_flat_quad((outer[k][0], outer[k][1], zb1), (outer[nk][0], outer[nk][1], zb1),
                         (inner[nk][0], inner[nk][1], zb1), (inner[k][0], inner[k][1], zb1), gold_uv)
        mb.add_flat_quad((outer[k][0], outer[k][1], zb0), (outer[nk][0], outer[nk][1], zb0),
                         (outer[nk][0], outer[nk][1], zb1), (outer[k][0], outer[k][1], zb1), gold_uv)
        mb.add_flat_quad((inner[k][0], inner[k][1], zb1), (inner[nk][0], inner[nk][1], zb1),
                         (inner[nk][0], inner[nk][1], zb0), (inner[k][0], inner[k][1], zb0), gold_uv)
    # Crooked bent-tip spire begins strictly at y=0.106 -> zero overlap!
    spire = [
        ( 0.000, 0.106,  0.000, 0.087),
        (-0.008, 0.170,  0.006, 0.068),
        (-0.024, 0.240,  0.020, 0.048),
        ( 0.006, 0.302,  0.036, 0.028),
        ( 0.054, 0.336,  0.054, 0.012),
        ( 0.088, 0.346,  0.066, 0.004),
    ]
    mb.add_loft([ellipse_ring(x, y, z, r, r, 16) for x, y, z, r in spire],
                uv_band=(0.04, 0.04, 0.46, 0.46), cap_top=True)
    tex = make_atlas_tga(
        mat_solid((38, 34, 50), grain=5.0, weave=4.0),
        mat_solid((118, 48, 152), grain=4.0, weave=3.0),
        mat_solid((28, 24, 38), grain=4.0),
        mat_metal((234, 192, 68), brush=14.0),
        seed=208
    )
    write_tga(out_dir / 'hat_witch.tga', tex)
    write_md3(out_dir / 'hat_witch.md3', 'hat_witch', 'assets/cosmetics/hat_witch.tga', *mb.build())


def build_hat_wizard(out_dir: Path):
    mb = MeshBuilder()
    # Wide sweeping royal-blue brim terminating cleanly at inner edge of golden rim piping (r=0.190..0.196)
    brim = [
        ellipse_ring(0.0, 0.064, 0.0, 0.098, 0.106, 20),
        ellipse_ring(0.0, 0.058, 0.0, 0.148, 0.156, 20, wave_y=0.008, front_dip=-0.010),
        ellipse_ring(0.0, 0.060, 0.0, 0.190, 0.196, 20, wave_y=0.012, front_dip=-0.014),
    ]
    mb.add_loft(brim, uv_band=(0.04, 0.04, 0.46, 0.46))
    # Golden braided rim piping cleanly OUTSIDE brim outer edge (r=0.198..0.204, radius=0.0055 -> zero overlap!)
    rim_ring = ellipse_ring(0.0, 0.060, 0.0, 0.198, 0.204, 20, wave_y=0.012, front_dip=-0.014)
    mb.add_tube(rim_ring, 0.0052, segs=6, uv_band=(0.55, 0.55, 0.95, 0.95), closed=True)
    # Ornate golden hatband forms lower spire section directly (y=0.064..0.102)
    band = [
        ellipse_ring(0.0, 0.064, 0.0, 0.098, 0.106, 20),
        ellipse_ring(0.0, 0.100, 0.0, 0.092, 0.098, 20),
        ellipse_ring(0.0, 0.102, 0.0, 0.089, 0.095, 20),
    ]
    mb.add_loft(band, uv_band=(0.55, 0.55, 0.95, 0.95))
    # Tall gently curving royal-blue star-studded mystic spire begins strictly at y=0.102 -> zero overlap!
    spire = [
        (0.000, 0.102,  0.000, 0.089),
        (0.004, 0.170,  0.008, 0.072),
        (0.012, 0.244,  0.022, 0.052),
        (0.022, 0.314,  0.042, 0.030),
        (0.032, 0.368,  0.068, 0.010),
        (0.038, 0.382,  0.084, 0.004),
    ]
    mb.add_loft([ellipse_ring(x, y, z, r, r, 16) for x, y, z, r in spire],
                uv_band=(0.04, 0.04, 0.46, 0.46), cap_top=True)
    tex = make_atlas_tga(
        mat_wizard_stars((38, 62, 138), (242, 206, 82)),
        mat_solid((32, 52, 118), grain=4.0),
        mat_solid((26, 42, 98), grain=4.0),
        mat_metal((236, 196, 74), brush=12.0),
        seed=209
    )
    write_tga(out_dir / 'hat_wizard.tga', tex)
    write_md3(out_dir / 'hat_wizard.md3', 'hat_wizard', 'assets/cosmetics/hat_wizard.tga', *mb.build())


def main():
    root = Path(__file__).resolve().parents[1]
    out_dir = root / 'assets' / 'cosmetics'
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f'Generating & auditing 14 zero-overlap low-poly MD3 cosmetics into {out_dir}...')
    # 5 Glasses
    build_glasses_round(out_dir)
    build_glasses_square(out_dir)
    build_glasses_tactical(out_dir)
    build_glasses_aviator(out_dir)
    build_glasses_brass(out_dir)
    # 9 Hats
    build_hat_flatcap(out_dir)
    build_hat_beanie(out_dir)
    build_hat_army(out_dir)
    build_hat_fedora(out_dir)
    build_hat_robinhood(out_dir)
    build_hat_santa(out_dir)
    build_hat_magician(out_dir)
    build_hat_witch(out_dir)
    build_hat_wizard(out_dir)
    print('Done: ALL 14 MD3 cosmetics passed automated coplanar-overlap audit with 0 clashes!')


if __name__ == '__main__':
    main()
