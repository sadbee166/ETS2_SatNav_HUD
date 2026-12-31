"""Build the SatNav Forza-styled arrow model package (build/ets2_satnav.scs).

Generates flat top-quad Prism3D arrow pieces (three widths, four lengths) for all
four renderer bands (blue/cruise, green/gentle, yellow/caution, red/braking)
with 256x256 mipmapped A8R8G8B8 Forza chevron textures.
"""
from pathlib import Path
import struct
import sys
from zipfile import ZipFile, ZIP_DEFLATED

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "third_party/BackingLanePrediction/assets/base"
sys.path.insert(0, str(ROOT / "third_party/BackingLanePrediction/tools"))
from make_assets import make_material, make_pmd, make_pmg as base_make_pmg

TEX_SIZE = 256
HALF_WIDTH = 0.55   # 1.10 m total width
HALF_LENGTH = 0.50  # default 1.00 m model for a 0.90 m arrow
BOUND_RADIUS = 0.80
MODEL_LENGTHS = (0.5, 1.0, 1.5, 2.0)
GLOW_HALF_WIDTHS = (HALF_WIDTH, 0.64, 0.74)
GLOW_LUMINANCE_NIGHT = (1.8, 5.0, 12.0)
GLOW_LUMINANCE_DAY = (200.0, 900.0, 2600.0)
DRIFT_GLOW_LEVELS = 12
DRIFT_GLOW_HALF_WIDTH = 0.65
DRIFT_GLOW_END_FADE = 0.08
CENTER_THREAD_LEVELS = 6
CENTER_THREAD_HALF_WIDTH = 0.05
CENTER_THREAD_TEX_SIZE = 64

# (body_rgb, core_rgb, rim_rgb) in sRGB 0..255
BAND_PALETTES = {
    "blue":   ((24, 196, 255), (195, 246, 255), (6, 42, 68)),    # Forza electric cyan (cruise)
    "green":  ((42, 232, 118), (204, 255, 224), (8, 56, 26)),    # Gentle bend / throttle
    "yellow": ((255, 198, 24), (255, 246, 186), (72, 48, 4)),    # Moderate curve / lift
    "red":    ((255, 48, 42),  (255, 200, 196), (74, 8, 8)),     # Tight turn / braking zone
}


def render_forza_arrow(body_rgb, core_rgb, rim_rgb, size=TEX_SIZE, glow_tier=0):
    """Render a single Forza-style forward-pointing arrow (RGBA uint8).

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

    # Double the original chevron's longitudinal proportions within one tile.
    wing_half = 0.415
    slope = 0.410 / wing_half  # V drop from center apex to outer wing tip
    stroke = 0.470             # Vertical thickness of each chevron band
    wing_fade = 0.012
    edge_aa = 1.5 / n

    # Negative inside the chevron body, positive outside.
    apex_v = 0.064
    v_lead = apex_v + slope * dx
    v_trail = v_lead + stroke
    inv_norm = 1.0 / np.sqrt(1.0 + slope * slope)
    d_lead = (v_lead - vv) * inv_norm
    d_trail = (vv - v_trail) * inv_norm
    d_wing = dx - wing_half
    d_tip = (apex_v + 0.016) - vv
    sdf = np.maximum(np.maximum(d_lead, d_trail), np.maximum(d_wing, d_tip))
    spine_t = np.clip((vv - v_lead) / stroke, 0.0, 1.0)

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
    white = np.array([255.0, 255.0, 255.0], dtype=np.float32)

    if glow_tier == 1:
        # Vivid brightened chevron with a luminous band-colored halo.
        body = body * 0.55 + white * 0.45
        core = core * 0.25 + white * 0.75
        rim = np.array(body_rgb, dtype=np.float32)
        core_mix = np.clip(0.78 * lead_boost * center_boost + 0.18, 0.0, 0.90)
    elif glow_tier >= 2:
        # White-hot energy core surrounded by an intense band-colored bloom halo.
        body = body * 0.25 + white * 0.75
        core = white
        rim = np.array(body_rgb, dtype=np.float32) * 0.70 + white * 0.30
        core_mix = np.clip(0.92 * lead_boost * center_boost + 0.35, 0.0, 1.0)

    fill_rgb = body * (1.0 - core_mix[..., None]) + core * core_mix[..., None]
    # Subtle rear fade inside each chevron for directional motion cue
    rear_shade = (1.0 - (0.16 if glow_tier == 0 else 0.06) * spine_t)[..., None]
    fill_rgb = fill_rgb * rear_shade

    rgb = rim * (1.0 - body_mask[..., None]) + fill_rgb * body_mask[..., None]

    # Peak opacity ~0.88 on base body, stepping up to opaque with a feathered outer halo on glow tiers.
    wing_atten = np.clip(1.0 - np.maximum(0.0, dx - (wing_half - wing_fade)) / wing_fade * 0.25, 0.75, 1.0)
    if glow_tier == 0:
        alpha = outer_alpha * (0.72 * (1.0 - body_mask) + 0.88 * body_mask) * wing_atten
    else:
        body_opacity = 0.95 if glow_tier == 1 else 1.0
        rim_opacity = 0.85 if glow_tier == 1 else 0.95
        base_alpha = outer_alpha * (rim_opacity * (1.0 - body_mask) + body_opacity * body_mask) * wing_atten
        halo_radius = 0.045 if glow_tier == 1 else 0.075
        halo_peak = 0.45 if glow_tier == 1 else 0.72
        halo = np.exp(-np.maximum(0.0, sdf) ** 2 / (2.0 * (halo_radius * 0.5) ** 2)) * halo_peak
        halo_rgb = np.array(body_rgb, dtype=np.float32) * (0.85 if glow_tier == 1 else 0.65) + white * (0.15 if glow_tier == 1 else 0.35)
        outside = np.clip(1.0 - outer_alpha, 0.0, 1.0)
        rgb = rgb * outer_alpha[..., None] + halo_rgb * outside[..., None]
        alpha = np.maximum(base_alpha, halo)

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


def render_drift_glow(strength, size=TEX_SIZE):
    """Feathered amber light with a warm core and transparent perimeter."""
    axis = (np.arange(size, dtype=np.float32) + 0.5) / size
    x = np.abs(2.0 * axis - 1.0)
    across = np.cos(np.pi * x / 2.0) ** 2
    ends = np.clip(np.minimum(axis, 1.0 - axis) / DRIFT_GLOW_END_FADE, 0.0, 1.0)
    ends = ends * ends * (3.0 - 2.0 * ends)
    alpha = 0.68 * strength * ends[:, None] * across[None, :]
    amber = np.array([255, 144, 32], dtype=np.float32)
    core = np.array([255, 228, 155], dtype=np.float32)
    rgb = amber + (core - amber) * across[:, None] ** 2
    rgba = np.empty((size, size, 4), dtype=np.uint8)
    rgba[..., :3] = np.round(rgb)[None, :, :].astype(np.uint8)
    rgba[..., 3] = np.round(alpha * 255.0).astype(np.uint8)
    return rgba


def render_center_thread(strength, size=CENTER_THREAD_TEX_SIZE):
    """Minimalist luminous hairline along the centerline, seamless along Z."""
    axis = (np.arange(size, dtype=np.float32) + 0.5) / size
    x = np.abs(2.0 * axis - 1.0)
    core = np.exp(-((x / 0.24) ** 2))
    glow = np.cos(np.pi * x / 2.0) ** 2
    profile = 0.65 * core + 0.35 * glow
    alpha = (0.18 + 0.58 * strength) * profile
    cyan = np.array([90.0, 215.0, 255.0], dtype=np.float32)
    white = np.array([245.0, 252.0, 255.0], dtype=np.float32)
    core_mix = np.clip(core * (0.45 + 0.45 * strength), 0.0, 1.0)
    rgb_row = cyan[None, :] * (1.0 - core_mix[:, None]) + white[None, :] * core_mix[:, None]
    rgba = np.empty((size, size, 4), dtype=np.uint8)
    rgba[..., :3] = np.round(rgb_row)[None, :, :].astype(np.uint8)
    rgba[..., 3] = np.round(alpha * 255.0)[None, :].astype(np.uint8)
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


def make_flat_arrow_pmg(half_width=HALF_WIDTH, half_length=HALF_LENGTH, radius=BOUND_RADIUS, slice_mode="full"):
    """Resize sweep_edge.pmg into a flat top-quad ribbon with forward-aligned UVs.

    - Keeps Prism3D PMG v1.5 binary layout byte-compatible.
    - Flips top-face V so +Z (driving direction) maps to V=0.0 (top of DDS)
      and -Z (rear) maps to V=1.0 (bottom of DDS).
    - Optionally slices x=0 for pixel-seamless left/right half-chevron wings
      that reuse the exact same texture/material.
    - Collapses non-top box triangles to degenerate indices so side walls and
      bottom face do not render vertical/double arrow ghosts.
    """
    data = bytearray(base_make_pmg(half_width, half_length, radius))
    vtx_base = 0xEC
    stride = 36
    # Top face vertices are v16..v19:
    #   v16: (-w, y, -l) rear-right  -> (0, 1)
    #   v17: (+w, y, -l) rear-left   -> (1, 1)
    #   v18: (+w, y, +l) front-left  -> (1, 0)
    #   v19: (-w, y, +l) front-right -> (0, 0)
    if slice_mode == "left":
        # Local +X is LEFT of the +Z driving direction. Keep x in [0, +w], u in [0.5, 1.0].
        for v_idx in (16, 19):
            struct.pack_into("<f", data, vtx_base + v_idx * stride, 0.0)
        top_uvs = {
            16: (0.5, 1.0),
            17: (1.0, 1.0),
            18: (1.0, 0.0),
            19: (0.5, 0.0),
        }
    elif slice_mode == "right":
        # Local -X is RIGHT of the +Z driving direction. Keep x in [-w, 0], u in [0.0, 0.5].
        for v_idx in (17, 18):
            struct.pack_into("<f", data, vtx_base + v_idx * stride, 0.0)
        top_uvs = {
            16: (0.0, 1.0),
            17: (0.5, 1.0),
            18: (0.5, 0.0),
            19: (0.0, 0.0),
        }
    else:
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
    """Compare per-tier chevron textures and physical widths. HDR bloom renders in-game."""
    tile = TEX_SIZE
    pad = 24
    label_width = 128
    width = label_width + pad + 4 * (tile + pad)
    height = pad * 2 + 3 * (tile + pad)
    canvas = Image.new("RGBA", (width, height), (36, 40, 46, 255))
    # Subtle lane-surface asphalt variation
    arr = np.array(canvas)
    rng = np.random.default_rng(7)
    noise = rng.integers(-6, 7, size=(height, width, 1))
    arr[..., :3] = np.clip(arr[..., :3].astype(np.int16) + noise, 0, 255).astype(np.uint8)
    canvas = Image.fromarray(arr, "RGBA")

    draw = ImageDraw.Draw(canvas)
    draw.text((pad, 8), "Per-tier chevron textures and physical width; HDR bloom rendered in-game.", fill=(230, 234, 240, 255))
    for tier, label in enumerate(("Base", "Glow 1", "Glow 2")):
        y = pad * 2 + tier * (tile + pad)
        draw.text((pad, y + tile // 2 - 14),
                  f"{label}\nN {GLOW_LUMINANCE_NIGHT[tier]} / D {GLOW_LUMINANCE_DAY[tier]:.0f}",
                  fill=(230, 234, 240, 255))
        for i, name in enumerate(BAND_PALETTES):
            img = Image.fromarray(band_rgba[(name, tier)], "RGBA")
            scaled_width = round(tile * GLOW_HALF_WIDTHS[tier] / max(GLOW_HALF_WIDTHS))
            img = img.resize((scaled_width, tile), Image.Resampling.LANCZOS)
            x = label_width + pad + i * (tile + pad) + (tile - scaled_width) // 2
            canvas.alpha_composite(img, (x, y))
    canvas.save(out_path)


def build_package(output_path=None, preview_path=None):
    output = Path(output_path) if output_path else ROOT / "build/ets2_satnav.scs"
    output.parent.mkdir(parents=True, exist_ok=True)

    files = {}
    band_rgba = {}
    for tier, half_width in enumerate(GLOW_HALF_WIDTHS):
        shape_pmgs = {
            "": [make_flat_arrow_pmg(half_width=half_width, half_length=length / 2,
                                     radius=(half_width**2 + (length / 2)**2)**0.5 + 0.06,
                                     slice_mode="full")
                 for length in MODEL_LENGTHS],
            "_l": [make_flat_arrow_pmg(half_width=half_width, half_length=length / 2,
                                       radius=(half_width**2 + (length / 2)**2)**0.5 + 0.06,
                                       slice_mode="left")
                   for length in MODEL_LENGTHS],
            "_r": [make_flat_arrow_pmg(half_width=half_width, half_length=length / 2,
                                       radius=(half_width**2 + (length / 2)**2)**0.5 + 0.06,
                                       slice_mode="right")
                   for length in MODEL_LENGTHS],
        }
        for band, (body, core, rim) in BAND_PALETTES.items():
            base_model = f"/model/rto_guides/line_{band}"
            model = base_model + (f"_g{tier}" if tier else "")
            rgba = render_forza_arrow(body, core, rim, glow_tier=tier)
            band_rgba[(band, tier)] = rgba
            files[model + ".dds"] = encode_dds_a8r8g8b8(rgba)
            files[model + ".tobj"] = make_mipmapped_tobj(model + ".dds")
            # Scale both night and daytime HDR emission across glow tiers so
            # pulses read clearly under midday sun as well as at night.
            files[model + ".mat"] = make_material(
                (255, 255, 255), model + ".tobj",
                (GLOW_LUMINANCE_NIGHT[tier], GLOW_LUMINANCE_DAY[tier]),
                "eut2.dif.lum.over",
            )
            pmd_bytes = make_pmd(model + ".mat")
            for suffix, pmgs in shape_pmgs.items():
                for i, pmg in enumerate(pmgs):
                    variant = f"{model}{suffix}_{i + 1}"
                    files[variant + ".pmd"] = pmd_bytes
                    files[variant + ".pmg"] = pmg

    # Placement is animated continuously by the plugin. Prism3D's placement
    # transform has no per-instance opacity, so use twelve feathered materials.
    drift_pmgs = []
    for length in MODEL_LENGTHS:
        # Adjacent glow quads overlap at their feathered ends when the arrow
        # length matches the placement interval, as on the default trace.
        half_length = length / (2.0 * (1.0 - DRIFT_GLOW_END_FADE))
        drift_pmgs.append(make_flat_arrow_pmg(
            half_width=DRIFT_GLOW_HALF_WIDTH, half_length=half_length,
            radius=(DRIFT_GLOW_HALF_WIDTH**2 + half_length**2)**0.5 + 0.06
        ))
    for level in range(1, DRIFT_GLOW_LEVELS + 1):
        model = f"/model/rto_guides/line_drift_{level}"
        rgba = render_drift_glow(level / DRIFT_GLOW_LEVELS)
        files[model + ".dds"] = encode_dds_a8r8g8b8(rgba)
        files[model + ".tobj"] = make_mipmapped_tobj(model + ".dds")
        files[model + ".mat"] = make_material(
            (255, 255, 255), model + ".tobj", (3.2, 200.0), "eut2.dif.lum.over"
        )
        for i, pmg in enumerate(drift_pmgs):
            variant = f"{model}_{i + 1}"
            files[variant + ".pmd"] = make_pmd(model + ".mat")
            files[variant + ".pmg"] = pmg

    thread_pmgs = [
        make_flat_arrow_pmg(
            half_width=CENTER_THREAD_HALF_WIDTH, half_length=length / 2.0,
            radius=(CENTER_THREAD_HALF_WIDTH**2 + (length / 2.0)**2)**0.5 + 0.06
        )
        for length in MODEL_LENGTHS
    ]
    for level in range(1, CENTER_THREAD_LEVELS + 1):
        strength = level / CENTER_THREAD_LEVELS
        model = f"/model/rto_guides/line_thread_{level}"
        rgba = render_center_thread(strength)
        files[model + ".dds"] = encode_dds_a8r8g8b8(rgba)
        files[model + ".tobj"] = make_mipmapped_tobj(model + ".dds")
        files[model + ".mat"] = make_material(
            (255, 255, 255), model + ".tobj",
            (1.0 + 1.0 * strength, 100.0 + 140.0 * strength),
            "eut2.dif.lum.over",
        )
        pmd_bytes = make_pmd(model + ".mat")
        for i, pmg in enumerate(thread_pmgs):
            variant = f"{model}_{i + 1}"
            files[variant + ".pmd"] = pmd_bytes
            files[variant + ".pmg"] = pmg

    files["/manifest.sii"] = (
        b'SiiNunit\n{\nmod_package : .satnav {\n package_version: "0.3"\n'
        b' display_name: "ETS2 SatNav Driving Trace"\n author: "ETS2 SatNav HUD"\n'
        b' category[]: "interior"\n description_file: "description.txt"\n}\n}\n'
    )
    files["/description.txt"] = (
        b"In-world Forza-styled SatNav arrow navigation ribbon. Requires the ETS2 SatNav plugin.\n"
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
