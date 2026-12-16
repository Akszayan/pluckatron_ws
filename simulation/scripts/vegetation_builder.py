#!/usr/bin/env python3
"""Procedural Sparse Vegetation & Peripheral Boundary Tree Builder.

Creates lightweight reusable Gazebo models under `models/vegetation/`:
  - grass_tuft_01..02 : sparse field grass tufts (visual only)
  - field_weed_01..02 : small broadleaf weeds (visual only)
  - coconut_palm_01..02 : tall peripheral coconut palms matching field reference
  - boundary_shrub_01 : peripheral boundary shrub
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
from PIL import Image, ImageFilter

WS_ROOT = Path(__file__).resolve().parents[2]
JASMINE_SCRIPTS = WS_ROOT / "models" / "jasmine_plant" / "scripts"
if str(JASMINE_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(JASMINE_SCRIPTS))

from generate_jasmine_glb import (  # noqa: E402
    MeshBucket,
    add_double_sided_sheet,
    add_swept_tube,
    cubic_bezier,
    export_glb,
    heightmap_to_normal_png,
    img_to_png,
    normalize,
)


def _make_foliage_tex(
    rng: np.random.Generator,
    rgb_low: Tuple[float, float, float],
    rgb_high: Tuple[float, float, float],
    rough: float = 0.62,
    size: int = 128,
) -> Tuple[bytes, bytes, bytes]:
    H, W = size, size
    v = np.linspace(0.0, 1.0, H)[:, None]
    noise = rng.normal(0.0, 0.08, (H, W)).astype(np.float32)
    base = np.zeros((H, W, 3), dtype=np.float32)
    for c in range(3):
        base[..., c] = rgb_low[c] * (1.0 - v) + rgb_high[c] * v + noise * 24.0
    mr = np.zeros((H, W, 3), dtype=np.float32)
    mr[..., 1] = np.clip(rough + noise * 0.4, 0.25, 0.95) * 255.0
    return img_to_png(base), heightmap_to_normal_png(noise, strength=1.5), img_to_png(mr)


def _make_bark_tex(rng: np.random.Generator, size: int = 128) -> Tuple[bytes, bytes, bytes]:
    H, W = size, size
    rings = np.sin(np.linspace(0.0, 26.0 * math.pi, H))[:, None] * 0.5 + 0.5
    noise = rng.normal(0.0, 0.12, (H, W)).astype(np.float32)
    h = 0.55 * rings.astype(np.float32) + 0.45 * noise
    base = np.zeros((H, W, 3), dtype=np.float32)
    base[..., 0] = 92.0 + h * 36.0
    base[..., 1] = 74.0 + h * 28.0
    base[..., 2] = 58.0 + h * 20.0
    mr = np.zeros((H, W, 3), dtype=np.float32)
    mr[..., 1] = 0.90 * 255.0
    return img_to_png(base), heightmap_to_normal_png(h, strength=3.0), img_to_png(mr)


def _write_static_model(
    model_dir: Path,
    name: str,
    mesh_rel: str,
    collision_cylinder: Tuple[float, float, float] | None = None,
    label: int = 10,
) -> None:
    model_dir.mkdir(parents=True, exist_ok=True)
    col_block = ""
    if collision_cylinder is not None:
        rad, length, z_off = collision_cylinder
        col_block = f"""
      <collision name="{name}_collision">
        <pose>0 0 {z_off:.4f} 0 0 0</pose>
        <geometry><cylinder><radius>{rad:.4f}</radius><length>{length:.4f}</length></cylinder></geometry>
      </collision>"""
    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">{col_block}
      <visual name="{name}_visual">
        <geometry>
          <mesh>
            <uri>model://{name}/{mesh_rel}</uri>
          </mesh>
        </geometry>
      </visual>
    </link>
  </model>
</sdf>
"""
    (model_dir / "model.sdf").write_text(sdf, encoding="utf-8")
    cfg = f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>Pluckatron Robotics</name></author>
  <description>Procedural agricultural vegetation asset ({name}).</description>
</model>
"""
    (model_dir / "model.config").write_text(cfg, encoding="utf-8")


def _build_grass_tuft(out_dir: Path, name: str, seed: int, n_blades: int = 14) -> None:
    """Build unit-height (0.10 m canonical) grass tuft GLB."""
    rng = np.random.default_rng(seed)
    bucket = MeshBucket("grass")
    for k in range(n_blades):
        az = (2.0 * math.pi * k) / n_blades + float(rng.uniform(-0.35, 0.35))
        r0 = float(rng.uniform(0.0, 0.022))
        h = float(rng.uniform(0.065, 0.105))
        lean = float(rng.uniform(0.020, 0.055))
        w0 = float(rng.uniform(0.0045, 0.0075))
        out_dir_v = np.array([math.cos(az), math.sin(az), 0.0])
        side_v = np.array([-math.sin(az), math.cos(az), 0.0])
        base_pt = np.array([r0 * math.cos(az), r0 * math.sin(az), -0.005])
        nv = 5
        verts, uvs = [], []
        for iv in range(nv):
            v = iv / (nv - 1)
            center = base_pt + out_dir_v * (lean * (v ** 1.6)) + np.array([0.0, 0.0, h * v])
            hw = 0.5 * w0 * (1.0 - 0.92 * (v ** 1.1))
            verts.append(center - side_v * hw)
            verts.append(center + side_v * hw)
            uvs.append([0.0, v])
            uvs.append([1.0, v])
        tris = []
        for iv in range(nv - 1):
            a, b = 2 * iv, 2 * iv + 1
            c, d = 2 * (iv + 1), 2 * (iv + 1) + 1
            tris.extend([a, b, d, a, d, c])
        add_double_sided_sheet(
            [bucket], np.array(verts, dtype=np.float32), np.array(uvs, dtype=np.float32),
            np.array(tris, dtype=np.uint32), half_thickness=0.0002,
        )
    tex_map = {0: _make_foliage_tex(rng, (62.0, 88.0, 34.0), (112.0, 148.0, 52.0), rough=0.68)}
    export_glb(
        str(out_dir / "meshes" / f"{name}.glb"),
        [(bucket, {"name": "grass", "tex_id": 0, "doubleSided": False})],
        tex_map, name,
    )
    _write_static_model(out_dir, name, f"meshes/{name}.glb", collision_cylinder=None, label=10)


def _build_field_weed(out_dir: Path, name: str, seed: int) -> None:
    """Build small broadleaf agricultural weed (0.10 m canonical height)."""
    rng = np.random.default_rng(seed)
    stem_b = MeshBucket("stem")
    leaf_b = MeshBucket("leaf")
    h = float(rng.uniform(0.08, 0.11))
    pts = cubic_bezier(
        np.array([0.0, 0.0, -0.004]),
        np.array([0.005, 0.0, 0.35 * h]),
        np.array([-0.004, 0.004, 0.72 * h]),
        np.array([0.003, -0.002, h]),
        np.linspace(0.0, 1.0, 6),
    )
    add_swept_tube([stem_b], pts, np.linspace(0.0022, 0.0010, 6), radial_segs=5, cap_end=True)

    for k in range(7):
        az = k * 2.39996 + float(rng.uniform(-0.2, 0.2))
        z_frac = 0.28 + 0.65 * (k / 6.0)
        p_idx = min(len(pts) - 1, int(z_frac * (len(pts) - 1)))
        orig = pts[p_idx]
        f_dir = normalize(np.array([math.cos(az), math.sin(az), float(rng.uniform(0.15, 0.45))]))
        side = normalize(np.cross(f_dir, np.array([0.0, 0.0, 1.0])))
        up = np.cross(side, f_dir)
        llen = float(rng.uniform(0.025, 0.040))
        lwid = llen * 0.55
        verts, uvs, tris = [], [], []
        nu, nv = 5, 6
        for iv in range(nv):
            v = iv / (nv - 1)
            w_env = math.sin(v * math.pi) ** 0.65
            for iu in range(nu):
                u = iu / (nu - 1)
                s = (u - 0.5) * 2.0
                pt = orig + f_dir * (v * llen) + side * (s * 0.5 * lwid * w_env) + up * (0.002 * math.sin(v * math.pi))
                verts.append(pt)
                uvs.append([u, v])
        for iv in range(nv - 1):
            for iu in range(nu - 1):
                a, b = iv * nu + iu, (iv + 1) * nu + iu
                c, d = (iv + 1) * nu + iu + 1, iv * nu + iu + 1
                tris.extend([a, b, c, a, c, d])
        add_double_sided_sheet(
            [leaf_b], np.array(verts, dtype=np.float32), np.array(uvs, dtype=np.float32),
            np.array(tris, dtype=np.uint32), half_thickness=0.00018,
        )

    tex_map = {
        0: _make_foliage_tex(rng, (64.0, 96.0, 34.0), (96.0, 134.0, 44.0), rough=0.60),
        1: _make_foliage_tex(rng, (56.0, 108.0, 28.0), (104.0, 152.0, 48.0), rough=0.45),
    }
    export_glb(
        str(out_dir / "meshes" / f"{name}.glb"),
        [
            (stem_b, {"name": "weed_stem", "tex_id": 0, "doubleSided": False}),
            (leaf_b, {"name": "weed_leaf", "tex_id": 1, "doubleSided": False}),
        ],
        tex_map, name,
    )
    _write_static_model(out_dir, name, f"meshes/{name}.glb", collision_cylinder=None, label=11)


def _build_coconut_palm(out_dir: Path, name: str, seed: int, height_m: float = 8.0) -> None:
    """Build peripheral coconut palm tree matching background trees in Image 1."""
    rng = np.random.default_rng(seed)
    trunk_b = MeshBucket("trunk")
    frond_b = MeshBucket("frond")

    lean_az = float(rng.uniform(0.0, 2.0 * math.pi))
    lean_mag = float(rng.uniform(0.35, 0.95))
    lean_v = np.array([math.cos(lean_az) * lean_mag, math.sin(lean_az) * lean_mag, 0.0])

    p0 = np.array([0.0, 0.0, -0.15])
    p1 = lean_v * 0.25 + np.array([0.0, 0.0, 0.35 * height_m])
    p2 = lean_v * 0.85 + np.array([0.0, 0.0, 0.72 * height_m])
    p3 = lean_v + np.array([0.0, 0.0, height_m])
    ts = np.linspace(0.0, 1.0, 14)
    trunk_pts = cubic_bezier(p0, p1, p2, p3, ts)
    rads = np.linspace(0.22, 0.11, len(ts))
    add_swept_tube([trunk_b], trunk_pts, rads, radial_segs=8, cap_end=True)

    crown = trunk_pts[-1]
    n_fronds = 14
    for k in range(n_fronds):
        tier = k % 2
        az = (2.0 * math.pi * k) / n_fronds + float(rng.uniform(-0.18, 0.18))
        flen = float(rng.uniform(2.3, 3.1))
        arch_z = 0.75 if tier == 0 else 0.30
        droop_z = -0.75 if tier == 0 else -1.15
        out = np.array([math.cos(az), math.sin(az), 0.0])
        side = np.array([-math.sin(az), math.cos(az), 0.0])
        fp0 = crown
        fp1 = crown + out * (0.35 * flen) + np.array([0.0, 0.0, arch_z])
        fp2 = crown + out * (0.75 * flen) + np.array([0.0, 0.0, 0.15])
        fp3 = crown + out * flen + np.array([0.0, 0.0, droop_z])
        fts = np.linspace(0.0, 1.0, 10)
        fpts = cubic_bezier(fp0, fp1, fp2, fp3, fts)
        add_swept_tube([frond_b], fpts, np.linspace(0.032, 0.008, len(fts)), radial_segs=4, cap_end=True)

        # Pinnate palm leaflets along frond spine
        for idx in range(2, len(fpts)):
            base_f = fpts[idx]
            frac = idx / (len(fpts) - 1)
            ll = 0.58 * math.sin(frac * math.pi * 0.92 + 0.2) + 0.16
            for sgn in (-1.0, 1.0):
                ldir = normalize(sgn * side * 0.86 + out * 0.32 + np.array([0.0, 0.0, -0.45]))
                tip = base_f + ldir * ll
                mid = 0.5 * (base_f + tip) + np.array([0.0, 0.0, 0.04])
                w_dir = normalize(out) * 0.042
                verts = np.array([
                    base_f - w_dir * 0.4, base_f + w_dir * 0.4,
                    mid - w_dir, mid + w_dir,
                    tip - w_dir * 0.1, tip + w_dir * 0.1,
                ], dtype=np.float32)
                uvs = np.array([[0, 0], [1, 0], [0, 0.5], [1, 0.5], [0, 1], [1, 1]], dtype=np.float32)
                tris = np.array([0, 1, 3, 0, 3, 2, 2, 3, 5, 2, 5, 4], dtype=np.uint32)
                add_double_sided_sheet([frond_b], verts, uvs, tris, half_thickness=0.002)

    tex_map = {
        0: _make_bark_tex(rng, size=128),
        1: _make_foliage_tex(rng, (38.0, 78.0, 24.0), (76.0, 128.0, 38.0), rough=0.52),
    }
    export_glb(
        str(out_dir / "meshes" / f"{name}.glb"),
        [
            (trunk_b, {"name": "palm_trunk", "tex_id": 0, "doubleSided": False}),
            (frond_b, {"name": "palm_fronds", "tex_id": 1, "doubleSided": False}),
        ],
        tex_map, name,
    )
    _write_static_model(
        out_dir, name, f"meshes/{name}.glb",
        collision_cylinder=(0.18, height_m * 0.85, height_m * 0.425),
        label=12,
    )


def _build_boundary_shrub(out_dir: Path, name: str, seed: int) -> None:
    """Build low peripheral field shrub (~1.1 m wide, ~1.2 m tall)."""
    rng = np.random.default_rng(seed)
    stem_b = MeshBucket("stem")
    leaf_b = MeshBucket("leaf")
    for k in range(10):
        az = (2.0 * math.pi * k) / 10.0 + float(rng.uniform(-0.25, 0.25))
        h = float(rng.uniform(0.75, 1.15))
        lean = float(rng.uniform(0.25, 0.55))
        out = np.array([math.cos(az), math.sin(az), 0.0])
        pts = cubic_bezier(
            np.array([0.0, 0.0, -0.02]),
            out * (0.2 * lean) + np.array([0.0, 0.0, 0.35 * h]),
            out * (0.7 * lean) + np.array([0.0, 0.0, 0.72 * h]),
            out * lean + np.array([0.0, 0.0, h]),
            np.linspace(0.0, 1.0, 7),
        )
        add_swept_tube([stem_b], pts, np.linspace(0.015, 0.005, 7), radial_segs=5, cap_end=True)
        for p_idx in range(2, len(pts)):
            for m in range(3):
                laz = az + float(rng.uniform(-1.4, 1.4))
                ld = normalize(np.array([math.cos(laz), math.sin(laz), float(rng.uniform(-0.2, 0.6))]))
                side = normalize(np.cross(ld, np.array([0.0, 0.0, 1.0])))
                orig = pts[p_idx]
                ll = float(rng.uniform(0.11, 0.18))
                lw = ll * 0.58
                verts = np.array([
                    orig,
                    orig + ld * (0.45 * ll) - side * (0.5 * lw),
                    orig + ld * (0.45 * ll) + side * (0.5 * lw),
                    orig + ld * ll,
                ], dtype=np.float32)
                uvs = np.array([[0.5, 0.0], [0.0, 0.5], [1.0, 0.5], [0.5, 1.0]], dtype=np.float32)
                tris = np.array([0, 1, 3, 0, 3, 2], dtype=np.uint32)
                add_double_sided_sheet([leaf_b], verts, uvs, tris, half_thickness=0.001)

    tex_map = {
        0: _make_bark_tex(rng, size=64),
        1: _make_foliage_tex(rng, (46.0, 92.0, 28.0), (88.0, 136.0, 42.0), rough=0.55),
    }
    export_glb(
        str(out_dir / "meshes" / f"{name}.glb"),
        [
            (stem_b, {"name": "shrub_stem", "tex_id": 0, "doubleSided": False}),
            (leaf_b, {"name": "shrub_leaf", "tex_id": 1, "doubleSided": False}),
        ],
        tex_map, name,
    )
    _write_static_model(out_dir, name, f"meshes/{name}.glb", collision_cylinder=(0.35, 0.9, 0.45), label=13)


def ensure_vegetation_models(veg_root: Path, seed: int) -> Dict[str, List[str]]:
    """Build reusable grass, weed, palm, and boundary shrub models under models/vegetation/."""
    veg_root.mkdir(parents=True, exist_ok=True)
    _build_grass_tuft(veg_root / "grass_tuft_01", "grass_tuft_01", seed + 11, n_blades=12)
    _build_grass_tuft(veg_root / "grass_tuft_02", "grass_tuft_02", seed + 17, n_blades=16)
    _build_field_weed(veg_root / "field_weed_01", "field_weed_01", seed + 23)
    _build_field_weed(veg_root / "field_weed_02", "field_weed_02", seed + 29)
    _build_coconut_palm(veg_root / "coconut_palm_01", "coconut_palm_01", seed + 37, height_m=5.4)
    _build_coconut_palm(veg_root / "coconut_palm_02", "coconut_palm_02", seed + 43, height_m=6.4)
    _build_boundary_shrub(veg_root / "boundary_shrub_01", "boundary_shrub_01", seed + 53)
    return {
        "grass": ["grass_tuft_01", "grass_tuft_02"],
        "weeds": ["field_weed_01", "field_weed_02"],
        "palms": ["coconut_palm_01", "coconut_palm_02"],
        "shrubs": ["boundary_shrub_01"],
    }
