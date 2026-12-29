"""Build the SatNav Forza-styled arrow-stack model package (build/ets2_satnav.scs).

Generates flat top-quad Prism3D ribbon pieces (1.1 m wide x 1.0 m long) for all
four renderer bands (blue/cruise, green/gentle, yellow/caution, red/braking)
with 256x256 mipmapped A8R8G8B8 Forza chevron-stack textures.
"""
from pathlib import Path
import struct
import sys
from zipfile import ZipFile, ZIP_DEFLATED

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "third_party/BackingLanePrediction/assets/base"
sys.path.insert(0, str(ROOT / "third_party/BackingLanePrediction/tools"))
from make_assets import make_material, make_pmd, make_pmg as base_make_pmg

TEX_SIZE = 256
HALF_WIDTH = 0.55   # 1.10 m total width
HALF_LENGTH = 0.50  # 1.00 m segment length (matches non-overlapping 1.0 m spacing)
BOUND_RADIUS = 0.80

# (body_rgb, core_rgb, rim_rgb) in sRGB 0..255
BAND_PALETTES = {
    "blue":   ((24, 196, 255), (195, 246, 255), (6, 42, 68)),    # Forza electric cyan (cruise)
    "green":  ((42, 232, 118), (204, 255, 224), (8, 56, 26)),    # Gentle bend / throttle
    "yellow": ((255, 198, 24), (255, 246, 186), (72, 48, 4)),    # Moderate curve / lift
    "red":    ((255, 48, 42),  (255, 200, 196), (74, 8, 8)),     # Tight turn / braking zone
}


def render_forza_arrow_stack(body_rgb, core_rgb, rim_rgb, size=TEX_SIZE):
    """Render a 2-chevron Forza-style forward-pointing arrow stack (RGBA uint8).

    UV orientation after make_flat_pmg():
      row 0 (V = 0.0) -> +Z (forward along route)
      row H-1 (V = 1.0) -> -Z (rear / closer to truck)
    """
    # 2x supersampled evaluation grid for crisp anti-aliased edges.
    ss = 2
    n = size * ss
    u = (np.arange(n, dtype=np.float32) + 0.5) / n
    v = (np.arange(n, dtype=np.float32) + 0.5) / n
    uu, vv = np.meshgrid(u, v)

    dx = np.abs(uu - 0.5)

    # Two identically pitched chevrons per 1.0 m tile (pitch = 0.50 m) so the
    # arrow stack tiles seamlessly across consecutive 1.0 m pieces.
    wing_half = 0.415
    slope = 0.205 / wing_half  # V drop from center apex to outer wing tip
    stroke = 0.235             # Vertical thickness of each chevron band
    wing_fade = 0.012
    edge_aa = 1.5 / n

    # Compute signed distance (in V-equivalent units) to the closest of the two chevrons.
    # Negative inside the chevron body, positive outside.
    sdf = np.full((n, n), 1.0, dtype=np.float32)
    spine_t = np.zeros((n, n), dtype=np.float32)  # 0 at leading edge, 1 at trailing edge

    for apex_v in (0.032, 0.532):
        v_lead = apex_v + slope * dx
        v_trail = v_lead + stroke

        # Distance outside leading/trailing sloped edges (normalized to Euclidean units)
        inv_norm = 1.0 / np.sqrt(1.0 + slope * slope)
        d_lead = (v_lead - vv) * inv_norm
        d_trail = (vv - v_trail) * inv_norm
        # Wing outer vertical bevel clip
        d_wing = dx - wing_half
        # Soft bevel on the sharp tip so apex looks cleanly machined
        d_tip = (apex_v + 0.008) - vv

        d_chev = np.maximum(np.maximum(d_lead, d_trail), np.maximum(d_wing, d_tip))
        closer = d_chev < sdf
        sdf = np.where(closer, d_chev, sdf)
        local_t = np.clip((vv - v_lead) / stroke, 0.0, 1.0)
        spine_t = np.where(closer, local_t, spine_t)

    # Dark contrast rim sits just around the chevron silhouette for sunlit asphalt readability.
    rim_width = 0.015
    outer_alpha = np.clip(0.5 - (sdf - rim_width) / (2.0 * edge_aa), 0.0, 1.0)
    body_mask = np.clip(0.5 - sdf / (2.0 * edge_aa), 0.0, 1.0)

    # Inner luminous core: brightest along the leading V-edge and center spine,
    # slightly tapering toward the trailing edge and outer wings.
    lead_boost = np.exp(-((spine_t - 0.22) / 0.28) ** 2)
    center_boost = np.clip(1.0 - (dx / wing_half) * 0.45, 0.45, 1.0)
    core_mix = np.clip(0.58 * lead_boost * center_boost, 0.0, 0.72)

    body = np.array(body_rgb, dtype=np.float32)
    core = np.array(core_rgb, dtype=np.float32)
    rim = np.array(rim_rgb, dtype=np.float32)

    fill_rgb = body * (1.0 - core_mix[..., None]) + core * core_mix[..., None]
    # Subtle rear fade inside each chevron for directional motion cue
    rear_shade = (1.0 - 0.16 * spine_t)[..., None]
    fill_rgb = fill_rgb * rear_shade

    rgb = rim * (1.0 - body_mask[..., None]) + fill_rgb * body_mask[..., None]

    # Peak opacity ~0.88 on body, ~0.72 on contrast rim, tapering gently at wing tips
    wing_atten = np.clip(1.0 - np.maximum(0.0, dx - (wing_half - wing_fade)) / wing_fade * 0.25, 0.75, 1.0)
    alpha = outer_alpha * (0.72 * (1.0 - body_mask) + 0.88 * body_mask) * wing_atten

    # Downsample 2x2 in premultiplied alpha to target resolution.
    premul = rgb * alpha[..., None]
    premul = premul.reshape(size, ss, size, ss, 3).mean(axis=(1, 3))
    alpha = alpha.reshape(size, ss, size, ss).mean(axis=(1, 3))

    out_rgb = np.zeros_like(premul)
    nz = alpha > 1e-4
    out_rgb[nz] = premul[nz] / alpha[nz, None]

    rgba = np.empty((size, size, 4), dtype=np.uint8)
    rgba[..., :3] = np.clip(np.round(out_rgb), 0, 255).astype(np.uint8)
    rgba[..., 3] = np.clip(np.round(alpha * 255.0), 0, 255).astype(np.uint8)
    return rgba


def build_mipmaps(rgba):
    """Build full mipmap chain down to 1x1 using premultiplied-alpha box filtering."""
    levels = [rgba]
    cur_rgb = rgba[..., :3].astype(np.float32)
    cur_a = rgba[..., 3].astype(np.float32) / 255.0
    h, w = cur_a.shape
    while w > 1 or h > 1:
        nw = max(1, w // 2)
        nh = max(1, h // 2)
        premul = cur_rgb * cur_a[..., None]
        premul = premul.reshape(nh, h // nh, nw, w // nw, 3).mean(axis=(1, 3))
        cur_a = cur_a.reshape(nh, h // nh, nw, w // nw).mean(axis=(1, 3))
        cur_rgb = np.zeros_like(premul)
        nz = cur_a > 1e-4
        cur_rgb[nz] = premul[nz] / cur_a[nz, None]
        mip = np.empty((nh, nw, 4), dtype=np.uint8)
        mip[..., :3] = np.clip(np.round(cur_rgb), 0, 255).astype(np.uint8)
        mip[..., 3] = np.clip(np.round(cur_a * 255.0), 0, 255).astype(np.uint8)
        levels.append(mip)
        w, h = nw, nh
    return levels


def encode_dds_a8r8g8b8(rgba):
    """Encode an RGBA uint8 numpy array into an A8R8G8B8 DDS with full mipmaps."""
    h, w, _ = rgba.shape
    levels = build_mipmaps(rgba)
    # DDSD_CAPS | DDSD_HEIGHT | DDSD_WIDTH | DDSD_PITCH | DDSD_PIXELFORMAT | DDSD_MIPMAPCOUNT
    flags = 0x0002100F
    # DDSCAPS_COMPLEX | DDSCAPS_TEXTURE | DDSCAPS_MIPMAP
    caps = 0x00401008
    header = struct.pack(
        "<4s7I44s8I5I",
        b"DDS ",
        124,           # dwSize
        flags,         # dwFlags
        h,             # dwHeight
        w,             # dwWidth
        w * 4,         # dwPitchOrLinearSize
        0,             # dwDepth
        len(levels),   # dwMipMapCount
        b"\x00" * 44,  # dwReserved1
        32,            # ddspf.dwSize
        0x41,          # ddspf.dwFlags (DDPF_RGB | DDPF_ALPHAPIXELS)
        0,             # ddspf.dwFourCC
        32,            # ddspf.dwRGBBitCount
        0x00FF0000,    # dwRBitMask
        0x0000FF00,    # dwGBitMask
        0x000000FF,    # dwBBitMask
        0xFF000000,    # dwABitMask
        caps,          # dwCaps
        0, 0, 0, 0,    # dwCaps2..4, dwReserved2
    )
    assert len(header) == 128
    chunks = [header]
    for mip in levels:
        # A8R8G8B8 in little-endian memory is B, G, R, A.
        bgra = mip[..., [2, 1, 0, 3]]
        chunks.append(bgra.tobytes())
    return b"".join(chunks)


def make_mipmapped_tobj(dds_path):
    """Build SCS binary .tobj with linear mipmap filtering and clamp_to_edge."""
    base = bytearray((BASE / "guide_color.tobj").read_bytes()[:0x28])
    base[0x1a] = 0x01  # mag_filter = linear
    base[0x1b] = 0x01  # min_filter = linear
    base[0x1c] = 0x01  # mip_filter = linear (trilinear with our DDS mip chain)
    base[0x1e] = 0x02  # addr_u = clamp_to_edge
    base[0x1f] = 0x02  # addr_v = clamp_to_edge
    path = dds_path.encode("ascii")
    return bytes(base) + struct.pack("<Q", len(path)) + path


def make_flat_arrow_pmg(half_width=HALF_WIDTH, half_length=HALF_LENGTH, radius=BOUND_RADIUS):
    """Resize sweep_edge.pmg into a flat top-quad ribbon with forward-aligned UVs.

    - Keeps Prism3D PMG v1.5 binary layout byte-compatible.
    - Flips top-face V so +Z (driving direction) maps to V=0.0 (top of DDS)
      and -Z (rear) maps to V=1.0 (bottom of DDS).
    - Collapses non-top box triangles to degenerate indices so side walls and
      bottom face do not render vertical/double arrow ghosts.
    """
    data = bytearray(base_make_pmg(half_width, half_length, radius))
    vtx_base = 0xEC
    stride = 36
    # Top face vertices are v16..v19:
    #   v16: (-w, y, -l) rear-left  -> (0, 1)
    #   v17: (+w, y, -l) rear-right -> (1, 1)
    #   v18: (+w, y, +l) front-right -> (1, 0)
    #   v19: (-w, y, +l) front-left -> (0, 0)
    top_uvs = {
        16: (0.0, 1.0),
        17: (1.0, 1.0),
        18: (1.0, 0.0),
        19: (0.0, 0.0),
    }
    for v_idx, (u_val, v_val) in top_uvs.items():
        uv_off = vtx_base + v_idx * stride + 28
        struct.pack_into("<2f", data, uv_off, u_val, v_val)

    # Index buffer starts at 0x44C (36 uint16 = 12 triangles).
    # Keep only top face triangles t08 (16,17,18) and t09 (16,18,19).
    idx_off = 0x44C
    new_indices = []
    for tri in range(12):
        if tri == 8:
            new_indices.extend((16, 17, 18))
        elif tri == 9:
            new_indices.extend((16, 18, 19))
        else:
            new_indices.extend((16, 16, 16))
    struct.pack_into("<36H", data, idx_off, *new_indices)
    return bytes(data)


def write_preview_sheet(band_rgba, out_path):
    """Save a visual preview comparing all 4 bands tiled 2x vertically on asphalt."""
    tile = TEX_SIZE
    pad = 24
    cols = len(band_rgba)
    width = pad + cols * (tile + pad)
    height = pad * 2 + tile * 2
    canvas = Image.new("RGBA", (width, height), (36, 40, 46, 255))
    # Subtle lane-surface asphalt variation
    arr = np.array(canvas)
    rng = np.random.default_rng(7)
    noise = rng.integers(-6, 7, size=(height, width, 1))
    arr[..., :3] = np.clip(arr[..., :3].astype(np.int16) + noise, 0, 255).astype(np.uint8)
    canvas = Image.fromarray(arr, "RGBA")

    for i, name in enumerate(("blue", "green", "yellow", "red")):
        img = Image.fromarray(band_rgba[name], "RGBA")
        x = pad + i * (tile + pad)
        canvas.alpha_composite(img, (x, pad))
        canvas.alpha_composite(img, (x, pad + tile))
    canvas.save(out_path)


def build_package(output_path=None, preview_path=None):
    output = Path(output_path) if output_path else ROOT / "build/ets2_satnav.scs"
    output.parent.mkdir(parents=True, exist_ok=True)

    pmg = make_flat_arrow_pmg()
    files = {}
    band_rgba = {}
    for band, (body, core, rim) in BAND_PALETTES.items():
        model = f"/model/rto_guides/line_{band}"
        rgba = render_forza_arrow_stack(body, core, rim)
        band_rgba[band] = rgba
        files[model + ".dds"] = encode_dds_a8r8g8b8(rgba)
        files[model + ".tobj"] = make_mipmapped_tobj(model + ".dds")
        # Pure white diffuse so texture colors + bright core + dark rim are not double-multiplied.
        files[model + ".mat"] = make_material(
            (255, 255, 255), model + ".tobj", (1.8, 200.0), "eut2.dif.lum.over"
        )
        files[model + ".pmd"] = make_pmd(model + ".mat")
        files[model + ".pmg"] = pmg

    files["/manifest.sii"] = (
        b'SiiNunit\n{\nmod_package : .satnav {\n package_version: "0.2"\n'
        b' display_name: "ETS2 SatNav Driving Trace"\n author: "ETS2 SatNav HUD"\n'
        b' category[]: "interior"\n description_file: "description.txt"\n}\n}\n'
    )
    files["/description.txt"] = (
        b"In-world Forza-styled SatNav arrow-stack navigation ribbon. Requires the ETS2 SatNav plugin.\n"
        b"Model geometry derived from the MIT-licensed Reverse Posture Assistant and Backing & Lane Prediction projects.\n"
    )

    with ZipFile(output, "w", ZIP_DEFLATED) as archive:
        for name, contents in files.items():
            archive.writestr(name.lstrip("/"), contents)

    if preview_path:
        write_preview_sheet(band_rgba, preview_path)
    return output


if __name__ == "__main__":
    preview = ROOT / "build/forza_arrows_preview.png" if "--preview" in sys.argv else None
    out = build_package(preview_path=preview)
    print(out)
