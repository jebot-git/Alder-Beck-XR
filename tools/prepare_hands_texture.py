"""Generate a clean 512x512 natural human skin + plain hunting jacket sleeve
texture (assets/hands/skin.tga) matching the exact UV V-bands of arms.bin:
  - V in [0.000, 0.468]: Plain matte olive/field-drab woven canvas jacket sleeve
  - V in [0.468, 0.505]: Folded/ribbed jacket cuff hem + wrist shadow rim
  - V in [0.505, 1.000]: Natural warm human skin (wrist, palm, fingers; zero veins)

Output format: 512x512 uncompressed 24-bit top-down BGR TGA (desc=0x20),
matching iron::decodeTga top-down UV convention (row = V * 512).
"""
from pathlib import Path
import struct
import numpy as np


def smoothstep(edge0, edge1, x):
    t = np.clip((x - edge0) / max(1e-6, edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def tileable_noise(h, w, seed, freqs=(8, 16, 32, 64)):
    rng = np.random.default_rng(seed)
    acc = np.zeros((h, w), dtype=np.float64)
    weight = 1.0
    total_w = 0.0
    y = np.linspace(0.0, 2.0 * np.pi, h, endpoint=False)[:, None]
    x = np.linspace(0.0, 2.0 * np.pi, w, endpoint=False)[None, :]
    for f in freqs:
        field = np.zeros((h, w), dtype=np.float64)
        for _ in range(4):
            kx = int(rng.integers(1, max(2, f // 2)))
            ky = int(rng.integers(1, max(2, f // 2)))
            ph = float(rng.uniform(0.0, 2.0 * np.pi))
            sx = float(rng.choice([-1.0, 1.0]))
            field += np.sin(sx * kx * x + ky * y + ph)
        acc += weight * (field / 4.0)
        total_w += weight
        weight *= 0.55
    return acc / max(1e-6, total_w)


def generate_hands_texture(out_path: Path):
    w, h = 512, 512
    u = np.linspace(0.0, 1.0, w, endpoint=False)[None, :]
    v = np.linspace(0.0, 1.0, h, endpoint=False)[:, None]
    uu = np.broadcast_to(u, (h, w))
    vv = np.broadcast_to(v, (h, w))

    rng = np.random.default_rng(20261212)
    fine_grain = rng.normal(0.0, 1.0, (h, w))
    soft_noise = tileable_noise(h, w, seed=4091)
    med_noise = tileable_noise(h, w, seed=7717, freqs=(4, 10, 22))

    # --- 1. Plain matte olive / field-drab woven canvas hunting jacket sleeve ---
    sleeve_base = np.array([82.0, 92.0, 68.0])
    # Fine woven canvas twill texture (cross-hatch)
    warp = np.sin(uu * 2.0 * np.pi * 128.0) * 0.5 + 0.5
    weft = np.sin(vv * 2.0 * np.pi * 128.0) * 0.5 + 0.5
    weave = (warp * 0.55 + weft * 0.45 - 0.5) * 9.0
    # Subtle lengthwise sleeve seam near U=0.02 and subtle drape variation
    seam_dist = np.minimum(np.abs(uu - 0.50), np.minimum(uu, 1.0 - uu))
    seam = -10.0 * np.exp(-((seam_dist / 0.008) ** 2))
    stitch = 5.0 * np.exp(-(((seam_dist - 0.011) / 0.0025) ** 2)) * (np.sin(vv * 2.0 * np.pi * 90.0) > 0.2)
    sleeve_rgb = (
        sleeve_base[None, None, :]
        + (weave + seam + stitch + soft_noise * 6.0 + med_noise * 4.5 + fine_grain * 2.0)[:, :, None]
    )

    # --- 2. Ribbed/folded jacket cuff hem (V in [0.464, 0.506]) ---
    cuff_base = np.array([62.0, 70.0, 52.0])
    cuff_rib = np.sin(uu * 2.0 * np.pi * 72.0) * 6.5
    cuff_stitch_top = -12.0 * np.exp(-(((vv - 0.468) / 0.0035) ** 2))
    cuff_rgb = (
        cuff_base[None, None, :]
        + (cuff_rib + cuff_stitch_top + soft_noise * 4.0 + fine_grain * 1.8)[:, :, None]
    )

    # --- 3. Natural warm human skin (V >= 0.506, zero veins) ---
    skin_base = np.array([214.0, 172.0, 142.0])
    # Subtle natural warmth variation: slightly rosier knuckles/fingertips, warm palm
    knuckle_band = np.exp(-(((vv - 0.76) / 0.045) ** 2))
    palm_band = np.exp(-(((vv - 0.66) / 0.065) ** 2))
    tip_band = smoothstep(0.91, 0.985, vv)
    skin_rgb = np.broadcast_to(skin_base[None, None, :], (h, w, 3)).copy()
    skin_rgb[:, :, 0] += knuckle_band * 7.0 + palm_band * 4.0 + tip_band * 6.0
    skin_rgb[:, :, 1] += knuckle_band * 1.0 + palm_band * 1.5 + tip_band * 3.0
    skin_rgb[:, :, 2] -= knuckle_band * 2.0 - tip_band * 4.0
    # Subtle fine skin pore/tonal grain (natural matte skin, no dark veins)
    skin_rgb += (soft_noise * 4.5 + med_noise * 3.5 + fine_grain * 1.8)[:, :, None]

    # Soft cast shadow on wrist right under the cuff edge
    wrist_ao = 1.0 - 0.24 * np.exp(-((np.maximum(0.0, vv - 0.504) / 0.016) ** 2))
    skin_rgb *= wrist_ao[:, :, None]

    # Blend sleeve -> cuff -> skin cleanly along V
    t_cuff = smoothstep(0.462, 0.470, vv)
    t_skin = smoothstep(0.501, 0.507, vv)
    cloth_rgb = sleeve_rgb * (1.0 - t_cuff[:, :, None]) + cuff_rgb * t_cuff[:, :, None]
    final_rgb = cloth_rgb * (1.0 - t_skin[:, :, None]) + skin_rgb * t_skin[:, :, None]

    img = np.clip(np.rint(final_rgb), 0, 255).astype(np.uint8)
    bgr = img[:, :, ::-1].copy()

    # Uncompressed 24-bit top-down TGA (desc = 0x20)
    header = struct.pack('<BBBHHBHHHHBB', 0, 0, 2, 0, 0, 0, 0, 0, w, h, 24, 0x20)
    out_path.write_bytes(header + bgr.tobytes())
    print(f'Wrote {out_path} ({w}x{h} 24-bit top-down TGA, {len(header) + bgr.nbytes} bytes)')


if __name__ == '__main__':
    root = Path(__file__).resolve().parents[1]
    generate_hands_texture(root / 'assets' / 'hands' / 'skin.tga')
