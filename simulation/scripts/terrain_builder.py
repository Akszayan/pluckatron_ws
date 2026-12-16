#!/usr/bin/env python3
"""Procedural Agricultural Terrain Builder for Pluckatron Jasmine Farm.

Generates a reddish-brown cultivated soil terrain with raised planting ridges,
compacted row pathways, rolling natural undulation, soil micro-roughness,
earthen perimeter bunds, PBR textures, and an aligned collision STL mesh.
"""

from __future__ import annotations

import math
import os
import struct
import sys
from pathlib import Path
from typing import Any, Callable, Dict, List, Tuple

import numpy as np
from PIL import Image, ImageFilter

WS_ROOT = Path(__file__).resolve().parents[2]
JASMINE_SCRIPTS = WS_ROOT / "models" / "jasmine_plant" / "scripts"
if str(JASMINE_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(JASMINE_SCRIPTS))

from generate_jasmine_glb import (  # noqa: E402
    MeshBucket,
    compute_smooth_normals,
    export_glb,
    heightmap_to_normal_png,
    img_to_png,
)


def _fbm_grid(rng: np.random.Generator, nx: int, ny: int, octaves: int = 3) -> np.ndarray:
    """Generate smooth multi-octave 2D noise in [-1, 1] using bilinear upsampling."""
    acc = np.zeros((ny, nx), dtype=np.float64)
    amp = 1.0
    norm = 0.0
    for oct_idx in range(octaves):
        grid_n = max(4, min(nx, ny) // (2 ** (octaves - oct_idx)))
        coarse = rng.uniform(-1.0, 1.0, (grid_n, grid_n)).astype(np.float32)
        img = Image.fromarray(((coarse * 0.5 + 0.5) * 255.0).clip(0, 255).astype(np.uint8))
        up = img.resize((nx, ny), Image.Resampling.BICUBIC).filter(ImageFilter.GaussianBlur(radius=1.2))
        arr = (np.asarray(up, dtype=np.float64) / 255.0) * 2.0 - 1.0
        acc += amp * arr
        norm += amp
        amp *= 0.5
    return acc / max(norm, 1e-6)


def write_binary_stl(out_path: Path, verts: np.ndarray, indices: np.ndarray) -> None:
    """Write an indexed triangle mesh as a compact binary STL for Gazebo collision."""
    tris = indices.reshape(-1, 3)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "wb") as f:
        header = b"Pluckatron Farm Terrain Collision Mesh".ljust(80, b"\x00")
        f.write(header)
        f.write(struct.pack("<I", len(tris)))
        for i0, i1, i2 in tris:
            v0, v1, v2 = verts[i0], verts[i1], verts[i2]
            n = np.cross(v1 - v0, v2 - v0)
            nl = float(np.linalg.norm(n))
            if nl > 1e-12:
                n = n / nl
            else:
                n = np.array([0.0, 0.0, 1.0], dtype=np.float32)
            f.write(struct.pack("<3f3f3f3fH", *n, *v0, *v1, *v2, 0))


class TerrainField:
    """Callable deterministic 2D terrain heightfield z(x, y) matching visual & collision."""

    def __init__(
        self,
        half_x: float,
        half_y: float,
        farm_half_x: float,
        farm_half_y: float,
        row_y_local: List[float],
        row_spacing: float,
        pathway_width: float,
        orientation_rad: float,
        offset_xy: Tuple[float, float],
        terrain_cfg: Dict[str, Any],
        seed: int,
    ) -> None:
        self.half_x = half_x
        self.half_y = half_y
        self.farm_half_x = farm_half_x
        self.farm_half_y = farm_half_y
        self.row_y_local = list(row_y_local)
        self.row_spacing = max(row_spacing, 0.3)
        self.pathway_width = max(pathway_width, 0.2)
        self.cos_a = math.cos(-orientation_rad)
        self.sin_a = math.sin(-orientation_rad)
        self.ox, self.oy = offset_xy
        self.cfg = terrain_cfg

        rng = np.random.default_rng(seed + 101)
        self._noise_nx = 128
        self._noise_ny = 128
        self._macro_noise = _fbm_grid(rng, self._noise_nx, self._noise_ny, octaves=3)
        self._micro_noise = _fbm_grid(rng, self._noise_nx, self._noise_ny, octaves=2)

    def _sample_grid(self, grid: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        u = np.clip((x + self.half_x) / (2.0 * self.half_x), 0.0, 0.9999) * (self._noise_nx - 1)
        v = np.clip((y + self.half_y) / (2.0 * self.half_y), 0.0, 0.9999) * (self._noise_ny - 1)
        i0 = np.floor(v).astype(np.int32)
        j0 = np.floor(u).astype(np.int32)
        i1 = np.minimum(i0 + 1, self._noise_ny - 1)
        j1 = np.minimum(j0 + 1, self._noise_nx - 1)
        fy = v - i0
        fx = u - j0
        return (
            (1 - fy) * ((1 - fx) * grid[i0, j0] + fx * grid[i0, j1])
            + fy * ((1 - fx) * grid[i1, j0] + fx * grid[i1, j1])
        )

    def eval_arrays(self, x: np.ndarray, y: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return (z, ridge_mask, path_mask) arrays for arbitrary world XY arrays."""
        dx = x - self.ox
        dy = y - self.oy
        lx = self.cos_a * dx - self.sin_a * dy
        ly = self.sin_a * dx + self.cos_a * dy

        h_var = float(self.cfg.get("height_variation_m", 0.045))
        rough = float(self.cfg.get("soil_roughness_m", 0.014))
        ridge_h = float(self.cfg.get("row_ridge_height_m", 0.036))
        path_dep = float(self.cfg.get("pathway_depression_m", 0.014))
        bund_h = float(self.cfg.get("bund_height_m", 0.14))

        macro = self._sample_grid(self._macro_noise, x, y) * h_var
        micro = self._sample_grid(self._micro_noise, x, y) * rough

        # Smooth crop bed ridge along each row within row X extent
        in_row_x = np.exp(-np.maximum(0.0, np.abs(lx) - (self.farm_half_x + 0.35)) ** 2 / 0.25)
        ridge_mask = np.zeros_like(x, dtype=np.float64)
        for ry in self.row_y_local:
            sigma_r = max(0.18, 0.28 * (self.row_spacing - self.pathway_width * 0.5))
            ridge_mask = np.maximum(ridge_mask, np.exp(-((ly - ry) / sigma_r) ** 2))
        ridge_mask *= in_row_x

        # Compacted footpath strip mid-way between adjacent rows
        path_mask = np.zeros_like(x, dtype=np.float64)
        if len(self.row_y_local) >= 2:
            for idx in range(len(self.row_y_local) - 1):
                mid_y = 0.5 * (self.row_y_local[idx] + self.row_y_local[idx + 1])
                sigma_p = max(0.14, 0.45 * self.pathway_width)
                path_mask = np.maximum(path_mask, np.exp(-((ly - mid_y) / sigma_p) ** 2))
            path_mask *= in_row_x

        # Earthen perimeter bund near the cultivated boundary edge
        bund_x = self.farm_half_x + 0.85
        bund_y = self.farm_half_y + 0.85
        d_edge = np.minimum(np.abs(np.abs(lx) - bund_x), np.abs(np.abs(ly) - bund_y))
        inside_outer = (np.abs(lx) <= bund_x + 0.9) & (np.abs(ly) <= bund_y + 0.9)
        bund = np.where(inside_outer, bund_h * np.exp(-(d_edge / 0.38) ** 2), 0.0)

        z = macro + micro + ridge_h * ridge_mask - path_dep * path_mask + bund
        return z, ridge_mask, path_mask

    def height_at(self, x: float, y: float) -> float:
        z, _, _ = self.eval_arrays(np.array([x], dtype=np.float64), np.array([y], dtype=np.float64))
        return float(z[0])


def _make_terrain_textures(
    terrain_field: TerrainField,
    plant_xy: List[Tuple[float, float]],
    terrain_cfg: Dict[str, Any],
    seed: int,
) -> Tuple[bytes, bytes, bytes]:
    """Generate world-mapped PBR reddish-brown agricultural soil albedo, normal & roughness."""
    H, W = 512, 512
    rng = np.random.default_rng(seed + 202)

    xs = np.linspace(-terrain_field.half_x, terrain_field.half_x, W)
    ys = np.linspace(-terrain_field.half_y, terrain_field.half_y, H)
    X, Y = np.meshgrid(xs, ys)
    _, ridge_mask, path_mask = terrain_field.eval_arrays(X, Y)

    # Plant base moisture darkening mask
    moist_mask = np.zeros_like(X, dtype=np.float32)
    for px, py in plant_xy:
        d2 = (X - px) ** 2 + (Y - py) ** 2
        moist_mask = np.maximum(moist_mask, np.exp(-d2 / (0.38 ** 2)).astype(np.float32))

    # Multi-scale soil clod & tilth grain
    coarse = _fbm_grid(rng, 256, 256, octaves=3)
    coarse_up = np.asarray(
        Image.fromarray(((coarse * 0.5 + 0.5) * 255).clip(0, 255).astype(np.uint8)).resize((W, H), Image.Resampling.BILINEAR),
        dtype=np.float32,
    ) / 255.0
    fine = rng.uniform(0.0, 1.0, (H, W)).astype(np.float32)
    clod = np.asarray(
        Image.fromarray((rng.uniform(0, 255, (512, 512))).astype(np.uint8)).resize((W, H), Image.Resampling.BILINEAR),
        dtype=np.float32,
    ) / 255.0
    h_tex = 0.45 * coarse_up + 0.35 * clod + 0.20 * fine

    soil_rgb = np.array(terrain_cfg.get("soil_color_rgb", [0.43, 0.28, 0.19]), dtype=np.float32) * 255.0
    path_rgb = np.array(terrain_cfg.get("pathway_color_rgb", [0.49, 0.37, 0.27]), dtype=np.float32) * 255.0

    # Blend tilled bed soil and compacted pathway soil
    pm = path_mask.astype(np.float32)[..., None]
    rm = ridge_mask.astype(np.float32)[..., None]
    mm = moist_mask[..., None]

    base = soil_rgb[None, None, :] * (1.0 - 0.65 * pm) + path_rgb[None, None, :] * (0.65 * pm)
    # Clod tonal variation
    grain = (h_tex[..., None] - 0.5) * 48.0
    base = base + grain
    # Slightly darker rich moist soil near plant bases & ridges
    base = base * (1.0 - 0.16 * mm - 0.08 * rm)

    # Occasional dry pebble / leaf litter flecks matching reference Image 2
    pebble_mask = rng.random((H, W)) > 0.9965
    base[pebble_mask] = np.array([156.0, 126.0, 96.0], dtype=np.float32)

    # Very faint dry grass residue along pathway margins
    dry_straw = (pm[..., 0] > 0.25) & (rng.random((H, W)) > 0.991)
    base[dry_straw] = np.array([124.0, 120.0, 74.0], dtype=np.float32)

    mr = np.zeros((H, W, 3), dtype=np.float32)
    mr[..., 1] = np.clip(0.94 - 0.06 * h_tex - 0.04 * pm[..., 0], 0.78, 0.97) * 255.0

    norm_height = h_tex * (1.0 - 0.35 * pm[..., 0]) + 0.25 * ridge_mask.astype(np.float32)
    return img_to_png(base), heightmap_to_normal_png(norm_height, strength=4.2), img_to_png(mr)


def build_farm_terrain(
    out_dir: Path,
    half_x: float,
    half_y: float,
    farm_half_x: float,
    farm_half_y: float,
    row_y_local: List[float],
    row_spacing: float,
    pathway_width: float,
    orientation_rad: float,
    offset_xy: Tuple[float, float],
    plant_xy: List[Tuple[float, float]],
    terrain_cfg: Dict[str, Any],
    seed: int,
) -> TerrainField:
    """Generate farm_terrain model (visual GLB, collision STL, model.sdf, model.config)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    meshes_dir = out_dir / "meshes"
    meshes_dir.mkdir(parents=True, exist_ok=True)

    field = TerrainField(
        half_x=half_x,
        half_y=half_y,
        farm_half_x=farm_half_x,
        farm_half_y=farm_half_y,
        row_y_local=row_y_local,
        row_spacing=row_spacing,
        pathway_width=pathway_width,
        orientation_rad=orientation_rad,
        offset_xy=offset_xy,
        terrain_cfg=terrain_cfg,
        seed=seed,
    )

    res = float(terrain_cfg.get("grid_resolution_m", 0.28))
    nx_vis = max(48, min(180, int(round((2.0 * half_x) / max(res * 0.75, 0.12))) + 1))
    ny_vis = max(48, min(180, int(round((2.0 * half_y) / max(res * 0.75, 0.12))) + 1))

    def build_grid(nx: int, ny: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        xs = np.linspace(-half_x, half_x, nx)
        ys = np.linspace(-half_y, half_y, ny)
        X, Y = np.meshgrid(xs, ys)
        Z, _, _ = field.eval_arrays(X, Y)
        U = (X + half_x) / (2.0 * half_x)
        V = (Y + half_y) / (2.0 * half_y)
        verts = np.stack([X, Y, Z], axis=-1).reshape(-1, 3).astype(np.float32)
        uvs = np.stack([U, V], axis=-1).reshape(-1, 2).astype(np.float32)
        tris = []
        for iy in range(ny - 1):
            for ix in range(nx - 1):
                a = iy * nx + ix
                b = a + 1
                c = (iy + 1) * nx + ix
                d = c + 1
                tris.extend([a, b, d, a, d, c])
        return verts, uvs, np.array(tris, dtype=np.uint32)

    vis_v, vis_uv, vis_idx = build_grid(nx_vis, ny_vis)
    vis_n = compute_smooth_normals(vis_v, vis_idx)
    bucket = MeshBucket("soil_terrain")
    bucket.add_mesh(vis_v, vis_n, vis_uv, vis_idx)

    tex_tuple = _make_terrain_textures(field, plant_xy, terrain_cfg, seed)
    tex_map = {0: tex_tuple}
    mat_cfg = {"name": "farm_soil", "tex_id": 0, "doubleSided": False}
    export_glb(str(meshes_dir / "farm_terrain_visual.glb"), [(bucket, mat_cfg)], tex_map, "farm_terrain")

    # Slightly coarser collision mesh for fast DART/ODE ground & wheel contact
    nx_col = max(32, min(90, int(round((2.0 * half_x) / max(res, 0.25))) + 1))
    ny_col = max(32, min(90, int(round((2.0 * half_y) / max(res, 0.25))) + 1))
    col_v, _, col_idx = build_grid(nx_col, ny_col)
    write_binary_stl(meshes_dir / "farm_terrain_collision.stl", col_v, col_idx)

    mu = float(terrain_cfg.get("soil_friction_mu", 0.92))
    mu2 = float(terrain_cfg.get("soil_friction_mu2", 0.92))
    kp = float(terrain_cfg.get("soil_contact_kp", 1.0e7))
    kd = float(terrain_cfg.get("soil_contact_kd", 1.0e3))

    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="farm_terrain">
    <static>true</static>
    <link name="terrain_link">
      <collision name="terrain_collision">
        <geometry>
          <mesh>
            <uri>model://farm_terrain/meshes/farm_terrain_collision.stl</uri>
          </mesh>
        </geometry>
        <surface>
          <friction>
            <ode>
              <mu>{mu}</mu>
              <mu2>{mu2}</mu2>
            </ode>
          </friction>
          <contact>
            <ode>
              <kp>{kp}</kp>
              <kd>{kd}</kd>
            </ode>
          </contact>
        </surface>
      </collision>
      <visual name="terrain_skirt_visual">
        <pose>0 0 -0.18 0 0 0</pose>
        <geometry>
          <plane><normal>0 0 1</normal><size>{max(half_x, half_y) * 8.0:.1f} {max(half_x, half_y) * 8.0:.1f}</size></plane>
        </geometry>
        <material>
          <ambient>0.28 0.18 0.12 1</ambient>
          <diffuse>0.36 0.23 0.15 1</diffuse>
          <specular>0.01 0.01 0.01 1</specular>
        </material>
      </visual>
      <visual name="terrain_visual">
        <geometry>
          <mesh>
            <uri>model://farm_terrain/meshes/farm_terrain_visual.glb</uri>
          </mesh>
        </geometry>
      </visual>
    </link>
  </model>
</sdf>
"""
    (out_dir / "model.sdf").write_text(sdf, encoding="utf-8")

    config = """<?xml version="1.0"?>
<model>
  <name>farm_terrain</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>Pluckatron Robotics</name></author>
  <description>Procedurally generated reddish-brown agricultural jasmine farm terrain.</description>
</model>
"""
    (out_dir / "model.config").write_text(config, encoding="utf-8")
    return field
