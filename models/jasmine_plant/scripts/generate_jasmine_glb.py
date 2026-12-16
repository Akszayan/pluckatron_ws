#!/usr/bin/env python3
"""Parameterized & Randomizable 3D Jasminum sambac (Arabian Jasmine) Generator.

Generates:
  1. Combined visual mesh: meshes/jasmine_plant.glb
  2. Semantic part meshes: meshes/parts/{pot,soil,stems,leaves,calyx_sepals,corolla_tubes,buds,flowers}.glb
  3. Per-branch compliant meshes (in each branch's root frame): meshes/branches/branch_XX.glb
  4. Per-pluckable detachable meshes (in each item's calyx_base frame):
       meshes/pluckables/bud_XX.glb, flower_XX.glb
  5. Gazebo Harmonic model.sdf with:
       - 2-DoF spring-damper compliant branches (<enable_wind>true</enable_wind>)
       - Individual detachable bud & flower rigid bodies with collision & gz-sim-label-system
       - Force-threshold BreakableJointSystem plugin on EVERY pluckable bud & flower
       - Per-bud & per-flower target/calyx/cut <frame>s
  6. ROS 2 URDF (urdf/jasmine_plant.urdf) + attribute metadata (config/plant_attributes.{yaml,json})

Usage:
  python3 generate_jasmine_glb.py --seed 42
  python3 generate_jasmine_glb.py --seed 101 --bud-break-force 0.30 --flower-break-force 0.20
"""

import argparse
import io
import json
import math
import os
import shutil
import struct
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import yaml
from PIL import Image, ImageFilter


MODEL_DIR = "/home/akszayan/lerobot_ws/Pluckatron_lerobot/gazebo/models/jasmine_plant"
DEFAULT_CONFIG = os.path.join(MODEL_DIR, "config", "plant_config.yaml")

SEMANTIC_LABELS = {
    "pot": 1,
    "soil": 2,
    "stem": 3,
    "leaf": 4,
    "calyx_sepals": 5,
    "corolla_tube": 6,
    "bud": 7,
    "flower": 8,
}


def normalize(v: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(v, axis=-1, keepdims=True)
    return np.where(n > 1e-12, v / np.maximum(n, 1e-12), 0.0)


def rotation_matrix_from_vectors(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    if c < -0.999999:
        ortho = np.array([1.0, 0.0, 0.0]) if abs(a[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        axis = np.cross(a, ortho)
        axis /= np.linalg.norm(axis)
        K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        return np.eye(3) + 2.0 * (K @ K)
    s = np.linalg.norm(v)
    if s < 1e-12:
        return np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + (K @ K) * ((1.0 - c) / (s * s))


def rot_to_rpy(R: np.ndarray) -> List[float]:
    sy = math.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    if sy > 1e-6:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = 0.0
    return [round(float(roll), 5), round(float(pitch), 5), round(float(yaw), 5)]


def euler_xyz(rx: float, ry: float, rz: float) -> np.ndarray:
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def cubic_bezier(p0: np.ndarray, p1: np.ndarray, p2: np.ndarray, p3: np.ndarray, t: np.ndarray) -> np.ndarray:
    u = 1.0 - t
    return (
        (u ** 3)[:, None] * p0
        + (3.0 * (u ** 2) * t)[:, None] * p1
        + (3.0 * u * (t ** 2))[:, None] * p2
        + (t ** 3)[:, None] * p3
    )


def cubic_bezier_tangent(p0: np.ndarray, p1: np.ndarray, p2: np.ndarray, p3: np.ndarray, t: np.ndarray) -> np.ndarray:
    u = 1.0 - t
    tan = (
        (3.0 * (u ** 2))[:, None] * (p1 - p0)
        + (6.0 * u * t)[:, None] * (p2 - p1)
        + (3.0 * (t ** 2))[:, None] * (p3 - p2)
    )
    return normalize(tan)


def rvec(v: np.ndarray) -> List[float]:
    return [round(float(x), 5) for x in v]


class MeshBucket:
    def __init__(self, name: str):
        self.name = name
        self.positions: List[np.ndarray] = []
        self.normals: List[np.ndarray] = []
        self.uvs: List[np.ndarray] = []
        self.indices: List[np.ndarray] = []
        self.vert_count = 0

    def add_mesh(self, pos: np.ndarray, norm: np.ndarray, uv: np.ndarray, idx: np.ndarray) -> None:
        pos = np.asarray(pos, dtype=np.float32)
        norm = np.asarray(norm, dtype=np.float32)
        uv = np.asarray(uv, dtype=np.float32)
        idx = np.asarray(idx, dtype=np.uint32) + self.vert_count
        self.positions.append(pos)
        self.normals.append(norm)
        self.uvs.append(uv)
        self.indices.append(idx)
        self.vert_count += len(pos)

    def add_transformed(
        self,
        pos: np.ndarray,
        norm: np.ndarray,
        uv: np.ndarray,
        idx: np.ndarray,
        origin: np.ndarray,
        R_inv: Optional[np.ndarray] = None,
    ) -> None:
        p = pos - origin[None, :]
        n = norm
        if R_inv is not None:
            p = p @ R_inv.T
            n = n @ R_inv.T
        self.add_mesh(p, n, uv, idx)

    def build(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        pos = np.vstack(self.positions).astype(np.float32)
        norm = np.vstack(self.normals).astype(np.float32)
        uv = np.vstack(self.uvs).astype(np.float32)
        idx = np.concatenate(self.indices).astype(np.uint32)
        return pos, norm, uv, idx


def compute_smooth_normals(pos: np.ndarray, idx: np.ndarray) -> np.ndarray:
    tris = idx.reshape(-1, 3)
    v0, v1, v2 = pos[tris[:, 0]], pos[tris[:, 1]], pos[tris[:, 2]]
    fn = np.cross(v1 - v0, v2 - v0)
    vn = np.zeros_like(pos, dtype=np.float64)
    np.add.at(vn, tris[:, 0], fn)
    np.add.at(vn, tris[:, 1], fn)
    np.add.at(vn, tris[:, 2], fn)
    n = np.linalg.norm(vn, axis=1, keepdims=True)
    vn = np.where(n > 1e-12, vn / np.maximum(n, 1e-12), np.array([0.0, 0.0, 1.0]))
    return vn.astype(np.float32)


def add_double_sided_sheet(
    buckets: List[MeshBucket],
    verts: np.ndarray,
    uvs: np.ndarray,
    tris_front: np.ndarray,
    half_thickness: float = 0.00018,
    local_transform: Optional[Tuple[MeshBucket, np.ndarray, Optional[np.ndarray]]] = None,
) -> None:
    norms_f = compute_smooth_normals(verts, tris_front)
    vf = verts + norms_f * half_thickness
    vb = verts - norms_f * half_thickness
    tris_b = tris_front.reshape(-1, 3)[:, ::-1].reshape(-1)
    for b in buckets:
        b.add_mesh(vf, norms_f, uvs, tris_front)
        b.add_mesh(vb, -norms_f, uvs, tris_b)
    if local_transform is not None:
        lb, orig, R_inv = local_transform
        lb.add_transformed(vf, norms_f, uvs, tris_front, orig, R_inv)
        lb.add_transformed(vb, -norms_f, uvs, tris_b, orig, R_inv)


def add_swept_tube(
    buckets: List[MeshBucket],
    points: np.ndarray,
    radii: np.ndarray,
    radial_segs: int = 8,
    cap_end: bool = True,
    local_transform: Optional[Tuple[MeshBucket, np.ndarray, Optional[np.ndarray]]] = None,
) -> None:
    n_pts = len(points)
    tangents = np.zeros_like(points)
    tangents[0] = points[1] - points[0]
    tangents[-1] = points[-1] - points[-2]
    if n_pts > 2:
        tangents[1:-1] = points[2:] - points[:-2]
    tangents = normalize(tangents)

    t0 = tangents[0]
    ref = np.array([1.0, 0.0, 0.0]) if abs(t0[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    normal = np.cross(t0, ref)
    normal /= np.linalg.norm(normal)
    binormal = np.cross(t0, normal)

    angles = np.linspace(0.0, 2.0 * math.pi, radial_segs + 1)
    cos_a, sin_a = np.cos(angles), np.sin(angles)

    verts, norms, uvs = [], [], []
    dists = np.zeros(n_pts)
    dists[1:] = np.cumsum(np.linalg.norm(points[1:] - points[:-1], axis=1))
    total_len = max(dists[-1], 1e-5)

    for i in range(n_pts):
        ti = tangents[i]
        if i > 0:
            R = rotation_matrix_from_vectors(tangents[i - 1], ti)
            normal = R @ normal
            normal -= np.dot(normal, ti) * ti
            nl = np.linalg.norm(normal)
            if nl > 1e-12:
                normal /= nl
            binormal = np.cross(ti, normal)
        r = radii[i]
        v_coord = dists[i] / total_len
        for j in range(radial_segs + 1):
            dir_vec = cos_a[j] * normal + sin_a[j] * binormal
            verts.append(points[i] + r * dir_vec)
            norms.append(dir_vec)
            uvs.append([j / radial_segs, v_coord])

    verts_arr = np.array(verts, dtype=np.float32)
    norms_arr = np.array(norms, dtype=np.float32)
    uvs_arr = np.array(uvs, dtype=np.float32)

    stride = radial_segs + 1
    tris = []
    for i in range(n_pts - 1):
        for j in range(radial_segs):
            a, b = i * stride + j, (i + 1) * stride + j
            c, d = (i + 1) * stride + (j + 1), i * stride + (j + 1)
            tris.extend([a, b, c, a, c, d])

    if cap_end:
        tip_idx = len(verts_arr)
        verts_arr = np.vstack([verts_arr, points[-1][None, :]])
        norms_arr = np.vstack([norms_arr, tangents[-1][None, :]])
        uvs_arr = np.vstack([uvs_arr, np.array([[0.5, 1.0]], dtype=np.float32)])
        ring_start = (n_pts - 1) * stride
        for j in range(radial_segs):
            tris.extend([ring_start + j, tip_idx, ring_start + j + 1])

    idx_arr = np.array(tris, dtype=np.uint32)
    for b in buckets:
        b.add_mesh(verts_arr, norms_arr, uvs_arr, idx_arr)
    if local_transform is not None:
        lb, orig, R_inv = local_transform
        lb.add_transformed(verts_arr, norms_arr, uvs_arr, idx_arr, orig, R_inv)


# ---------------------------------------------------------------------------
# Procedural PBR Textures
# ---------------------------------------------------------------------------

def heightmap_to_normal_png(height: np.ndarray, strength: float = 2.5) -> bytes:
    dy, dx = np.gradient(height)
    nx, ny, nz = -dx * strength, -dy * strength, np.ones_like(height)
    inv_len = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz)
    rgb = np.stack(
        [
            ((nx * inv_len) * 0.5 + 0.5) * 255.0,
            ((ny * inv_len) * 0.5 + 0.5) * 255.0,
            ((nz * inv_len) * 0.5 + 0.5) * 255.0,
        ],
        axis=-1,
    ).clip(0, 255).astype(np.uint8)
    buf = io.BytesIO()
    Image.fromarray(rgb, mode="RGB").save(buf, format="PNG")
    return buf.getvalue()


def img_to_png(arr: np.ndarray) -> bytes:
    buf = io.BytesIO()
    Image.fromarray(arr.clip(0, 255).astype(np.uint8), mode="RGB").save(buf, format="PNG")
    return buf.getvalue()


def make_pot_textures(rng: np.random.Generator) -> Tuple[bytes, bytes, bytes]:
    H, W = 256, 256
    noise = rng.normal(0.0, 1.0, (H, W))
    img_n = Image.fromarray(((noise * 0.15 + 0.5).clip(0, 1) * 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(radius=1.5))
    n_arr = np.asarray(img_n, dtype=np.float32) / 255.0 - 0.5
    v_grad = np.linspace(-0.04, 0.04, H)[:, None]
    base = np.zeros((H, W, 3), dtype=np.float32)
    base[..., 0] = 104.0 + n_arr * 14.0 + v_grad * 35.0
    base[..., 1] = 122.0 + n_arr * 16.0 + v_grad * 40.0
    base[..., 2] = 58.0 + n_arr * 10.0 + v_grad * 22.0
    mr = np.zeros((H, W, 3), dtype=np.float32)
    mr[..., 1] = (0.42 + n_arr * 0.06) * 255.0
    return img_to_png(base), heightmap_to_normal_png(n_arr * 0.4, strength=1.2), img_to_png(mr)


def make_soil_textures(rng: np.random.Generator) -> Tuple[bytes, bytes, bytes]:
    H, W = 512, 512
    coarse = np.asarray(
        Image.fromarray(rng.integers(0, 255, (128, 128), dtype=np.uint8))
        .resize((W, H), Image.Resampling.BILINEAR)
        .filter(ImageFilter.GaussianBlur(radius=2.0)),
        dtype=np.float32,
    ) / 255.0
    medium = np.asarray(
        Image.fromarray(rng.integers(0, 255, (256, 256), dtype=np.uint8))
        .resize((W, H), Image.Resampling.BILINEAR),
        dtype=np.float32,
    ) / 255.0
    fine = rng.uniform(0.0, 1.0, (H, W)).astype(np.float32)
    h = 0.45 * coarse + 0.35 * medium + 0.20 * fine
    base = np.zeros((H, W, 3), dtype=np.float32)
    base[..., 0] = 56.0 + h * 46.0
    base[..., 1] = 43.0 + h * 35.0
    base[..., 2] = 32.0 + h * 25.0
    base[rng.random((H, W)) > 0.994] = np.array([135.0, 118.0, 95.0])
    mr = np.zeros((H, W, 3), dtype=np.float32)
    mr[..., 1] = (0.93 - h * 0.06) * 255.0
    return img_to_png(base), heightmap_to_normal_png(h, strength=5.0), img_to_png(mr)


def make_stem_textures(rng: np.random.Generator) -> Tuple[bytes, bytes, bytes]:
    H, W = 256, 256
    stripes = rng.normal(0.0, 1.0, (32, W))
    stripes = np.asarray(
        Image.fromarray(((stripes * 0.2 + 0.5).clip(0, 1) * 255).astype(np.uint8))
        .resize((W, H), Image.Resampling.BILINEAR),
        dtype=np.float32,
    ) / 255.0
    v_grad = np.linspace(0.0, 1.0, H)[:, None]
    base = np.zeros((H, W, 3), dtype=np.float32)
    base[..., 0] = 66.0 * (1.0 - v_grad) + 86.0 * v_grad + (stripes - 0.5) * 18.0
    base[..., 1] = 110.0 * (1.0 - v_grad) + 150.0 * v_grad + (stripes - 0.5) * 22.0
    base[..., 2] = 38.0 * (1.0 - v_grad) + 46.0 * v_grad + (stripes - 0.5) * 10.0
    mr = np.zeros((H, W, 3), dtype=np.float32)
    mr[..., 1] = (0.62 - 0.14 * v_grad) * 255.0
    return img_to_png(base), heightmap_to_normal_png(stripes, strength=1.8), img_to_png(mr)


def make_calyx_textures(rng: np.random.Generator) -> Tuple[bytes, bytes, bytes]:
    H, W = 128, 128
    v_grad = np.linspace(0.0, 1.0, H)[:, None]
    noise = rng.normal(0.0, 0.05, (H, W)).astype(np.float32)
    base = np.zeros((H, W, 3), dtype=np.float32)
    base[..., 0] = 78.0 + 26.0 * v_grad + noise * 20.0
    base[..., 1] = 148.0 + 28.0 * v_grad + noise * 22.0
    base[..., 2] = 44.0 + 12.0 * v_grad + noise * 12.0
    mr = np.zeros((H, W, 3), dtype=np.float32)
    mr[..., 1] = (0.50 + noise * 0.5) * 255.0
    return img_to_png(base), heightmap_to_normal_png(noise, strength=1.2), img_to_png(mr)


def make_leaf_textures(rng: np.random.Generator) -> Tuple[bytes, bytes, bytes]:
    H, W = 512, 512
    u = np.linspace(0.0, 1.0, W)[None, :]
    v = np.linspace(0.0, 1.0, H)[:, None]
    abs_du = np.abs(u - 0.5)
    midrib = np.exp(-((abs_du / (0.024 * (1.0 - 0.55 * v))) ** 2))
    vein_field = np.zeros((H, W), dtype=np.float32)
    for k in range(1, 8):
        v0 = 0.08 + k * 0.115
        v_curve = v0 + 0.24 * (abs_du ** 1.25) * (1.0 + 0.3 * v0)
        dist = np.abs(v - v_curve)
        mask = (abs_du > 0.008) & (abs_du < 0.46)
        vein_field = np.maximum(vein_field, mask * np.exp(-((dist / 0.010) ** 2)) * (1.0 - abs_du * 1.3))

    micro = np.asarray(
        Image.fromarray(rng.integers(0, 255, (128, 128), dtype=np.uint8))
        .resize((W, H), Image.Resampling.BILINEAR)
        .filter(ImageFilter.GaussianBlur(radius=1.2)),
        dtype=np.float32,
    ) / 255.0 - 0.5
    base = np.zeros((H, W, 3), dtype=np.float32)
    base[..., 0] = 56.0 + 24.0 * v + 38.0 * midrib + 18.0 * vein_field + micro * 14.0
    base[..., 1] = 130.0 + 34.0 * v + 42.0 * midrib + 22.0 * vein_field + micro * 20.0
    base[..., 2] = 28.0 + 10.0 * v + 18.0 * midrib + 8.0 * vein_field + micro * 8.0
    mr = np.zeros((H, W, 3), dtype=np.float32)
    mr[..., 1] = np.clip(0.28 + 0.12 * midrib + 0.07 * vein_field + micro * 0.04, 0.20, 0.52) * 255.0
    height = 0.5 + 0.35 * midrib - 0.18 * vein_field + 0.06 * micro
    return img_to_png(base), heightmap_to_normal_png(height, strength=3.2), img_to_png(mr)


def make_petal_textures(rng: np.random.Generator, size: int = 256) -> Tuple[bytes, bytes, bytes]:
    H, W = size, size
    v = np.linspace(0.0, 1.0, H)[:, None]
    stria = rng.normal(0.0, 1.0, (max(8, H // 16), W))
    stria = np.asarray(
        Image.fromarray(((stria * 0.25 + 0.5).clip(0, 1) * 255).astype(np.uint8))
        .resize((W, H), Image.Resampling.BILINEAR),
        dtype=np.float32,
    ) / 255.0
    base_tint = np.exp(-((v / 0.22) ** 2))
    base = np.zeros((H, W, 3), dtype=np.float32)
    base[..., 0] = 252.0 - 22.0 * base_tint + (stria - 0.5) * 6.0
    base[..., 1] = 251.0 - 8.0 * base_tint + (stria - 0.5) * 6.0
    base[..., 2] = 244.0 - 44.0 * base_tint + (stria - 0.5) * 6.0
    mr = np.zeros((H, W, 3), dtype=np.float32)
    mr[..., 1] = (0.45 + (stria - 0.5) * 0.06) * 255.0
    return img_to_png(base), heightmap_to_normal_png(stria * 0.35, strength=1.2), img_to_png(mr)


# ---------------------------------------------------------------------------
# Botanical Mesh + Attribute Builders
# ---------------------------------------------------------------------------

def build_pot_and_soil(
    pot_bucket: MeshBucket,
    soil_bucket: MeshBucket,
    rng: np.random.Generator,
    attrs: Dict[str, Any],
) -> None:
    profile = [
        (0.000, 0.000), (0.052, 0.000), (0.056, 0.004), (0.064, 0.025),
        (0.072, 0.055), (0.078, 0.085), (0.081, 0.112), (0.084, 0.116),
        (0.085, 0.123), (0.083, 0.126), (0.078, 0.126), (0.076, 0.123),
        (0.075, 0.105),
    ]
    n_prof, n_seg = len(profile), 48
    thetas = np.linspace(0.0, 2.0 * math.pi, n_seg + 1)
    verts, uvs = [], []
    for i, (r, z) in enumerate(profile):
        v_coord = i / (n_prof - 1)
        for j, th in enumerate(thetas):
            verts.append([r * math.cos(th), r * math.sin(th), z])
            uvs.append([j / n_seg, v_coord])
    verts_arr = np.array(verts, dtype=np.float32)
    uvs_arr = np.array(uvs, dtype=np.float32)
    tris, stride = [], n_seg + 1
    for i in range(n_prof - 1):
        for j in range(n_seg):
            a, b = i * stride + j, (i + 1) * stride + j
            c, d = (i + 1) * stride + (j + 1), i * stride + (j + 1)
            tris.extend([a, c, b, a, d, c])
    idx_arr = np.array(tris, dtype=np.uint32)
    pot_bucket.add_mesh(verts_arr, compute_smooth_normals(verts_arr, idx_arr), uvs_arr, idx_arr)

    n_rings, r_max = 14, 0.076
    s_verts, s_uvs = [], []
    for ir in range(n_rings + 1):
        frac = ir / n_rings
        r = frac * r_max
        for j, th in enumerate(thetas):
            bump = 0.0020 * math.sin(5.0 * th + 2.0 * frac) * frac * (1.0 - frac) + (rng.uniform(-0.0008, 0.0008) if ir > 0 else 0.0)
            z = 0.120 - 0.008 * (frac ** 1.7) + bump
            x, y = r * math.cos(th), r * math.sin(th)
            s_verts.append([x, y, z])
            s_uvs.append([0.5 + 0.5 * (x / r_max), 0.5 + 0.5 * (y / r_max)])
    s_verts_arr = np.array(s_verts, dtype=np.float32)
    s_uvs_arr = np.array(s_uvs, dtype=np.float32)
    s_tris = []
    for i in range(n_rings):
        for j in range(n_seg):
            a, b = i * stride + j, (i + 1) * stride + j
            c, d = (i + 1) * stride + (j + 1), i * stride + (j + 1)
            s_tris.extend([a, b, c, a, c, d])
    s_idx_arr = np.array(s_tris, dtype=np.uint32)
    soil_bucket.add_mesh(s_verts_arr, compute_smooth_normals(s_verts_arr, s_idx_arr), s_uvs_arr, s_idx_arr)

    attrs["pot"] = {
        "base_radius_m": 0.052, "rim_outer_radius_m": 0.085,
        "rim_inner_radius_m": 0.076, "height_m": 0.126, "mass_kg": 0.85,
    }
    attrs["soil"] = {"radius_m": 0.076, "center_z_m": 0.120, "edge_z_m": 0.112}


def add_leaf(
    leaf_bucket: MeshBucket,
    stem_bucket: MeshBucket,
    branch_leaf_bucket: MeshBucket,
    branch_stem_bucket: MeshBucket,
    branch_root: np.ndarray,
    origin: np.ndarray,
    forward_dir: np.ndarray,
    up_hint: np.ndarray,
    length: float,
    width: float,
    roll_angle: float,
    pitch_angle: float,
    droop: float,
    branch_link_name: str,
    stem_id: str,
    attrs: Dict[str, Any],
) -> None:
    f = forward_dir / np.linalg.norm(forward_dir)
    r = np.cross(f, up_hint)
    if np.linalg.norm(r) < 1e-6:
        r = np.cross(f, np.array([1.0, 0.0, 0.0]))
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    u /= np.linalg.norm(u)

    cp, sp = math.cos(pitch_angle), math.sin(pitch_angle)
    f_p = cp * f + sp * u
    u_p = -sp * f + cp * u

    cr, sr = math.cos(roll_angle), math.sin(roll_angle)
    r_rot = cr * r + sr * u_p
    u_rot = -sr * r + cr * u_p
    R_leaf = np.column_stack([r_rot, f_p, u_rot])

    pet_len = min(0.008, 0.14 * length)
    pet_pts = np.array([
        origin,
        origin + f_p * (0.5 * pet_len) + u_rot * 0.0012,
        origin + f_p * pet_len + u_rot * 0.0016,
    ])
    add_swept_tube(
        [stem_bucket], pet_pts, np.array([0.0009, 0.0008, 0.0007]), radial_segs=5, cap_end=False,
        local_transform=(branch_stem_bucket, branch_root, None),
    )
    blade_base = pet_pts[-1]

    nu, nv = 9, 13
    verts, uvs = [], []
    for iv in range(nv):
        v = iv / (nv - 1)
        if v < 0.36:
            w_env = math.sin((v / 0.36) * (math.pi / 2.0)) ** 0.72
        else:
            t_rem = (v - 0.36) / 0.64
            w_env = (math.cos(t_rem * (math.pi / 2.0))) ** 0.85
        z_arch = length * (0.10 * math.sin(v * math.pi) - droop * (v ** 2.0))
        y_pos = v * length
        for iu in range(nu):
            u_norm = iu / (nu - 1)
            s = (u_norm - 0.5) * 2.0
            x_pos = s * (0.5 * width) * w_env
            z_fold = 0.06 * width * abs(s) * w_env + 0.0016 * math.sin(v * 3.0 * math.pi) * (s * s)
            local_pt = np.array([x_pos, y_pos, z_arch + z_fold], dtype=np.float32)
            verts.append(blade_base + (R_leaf @ local_pt))
            uvs.append([u_norm, v])

    verts_arr = np.array(verts, dtype=np.float32)
    uvs_arr = np.array(uvs, dtype=np.float32)
    tris = []
    for iv in range(nv - 1):
        for iu in range(nu - 1):
            a, b = iv * nu + iu, (iv + 1) * nu + iu
            c, d_i = (iv + 1) * nu + (iu + 1), iv * nu + (iu + 1)
            tris.extend([a, b, c, a, c, d_i])
    add_double_sided_sheet(
        [leaf_bucket], verts_arr, uvs_arr, np.array(tris, dtype=np.uint32),
        half_thickness=0.00018, local_transform=(branch_leaf_bucket, branch_root, None),
    )

    blade_center = blade_base + R_leaf @ np.array([0.0, 0.45 * length, length * (0.09 - droop * 0.20)])
    blade_tip = blade_base + R_leaf @ np.array([0.0, length, -droop * length])
    attrs["leaves"].append({
        "id": f"leaf_{len(attrs['leaves']) + 1:03d}",
        "branch_link": branch_link_name,
        "stem_id": stem_id,
        "petiole_base_xyz": rvec(origin),
        "blade_base_xyz": rvec(blade_base),
        "blade_center_xyz": rvec(blade_center),
        "blade_tip_xyz": rvec(blade_tip),
        "forward_dir": rvec(f_p),
        "normal_dir": rvec(u_rot),
        "length_m": round(float(length), 5),
        "width_m": round(float(width), 5),
    })


def add_calyx_on_pluckable(
    calyx_bucket: MeshBucket,
    local_calyx_bucket: MeshBucket,
    calyx_base: np.ndarray,
    R_inv: np.ndarray,
    axis_dir: np.ndarray,
    scale: float,
) -> float:
    """Build green receptacle cup & 8 needle sepals attached to the pluckable bud/flower (falls with it when cut)."""
    d = axis_dir / np.linalg.norm(axis_dir)
    R = rotation_matrix_from_vectors(np.array([0.0, 0.0, 1.0]), d)

    cup_pts = np.array([
        calyx_base,
        calyx_base + d * (0.0022 * scale),
        calyx_base + d * (0.0040 * scale),
    ])
    add_swept_tube(
        [calyx_bucket], cup_pts,
        np.array([0.0011 * scale, 0.0022 * scale, 0.0018 * scale]),
        radial_segs=7, cap_end=False,
        local_transform=(local_calyx_bucket, calyx_base, R_inv),
    )

    sepal_len = 0.013 * scale
    for k in range(8):
        ang = (2.0 * math.pi * k) / 8.0 + 0.15 * math.sin(k * 2.3)
        out = R @ np.array([math.cos(ang), math.sin(ang), 0.0])
        flare = 0.55 + 0.25 * math.sin(k * 1.7)
        p0 = calyx_base + d * (0.0028 * scale) + out * (0.0018 * scale)
        p1 = p0 + d * (0.45 * sepal_len) + out * (0.35 * flare * sepal_len)
        p2 = p0 + d * (0.85 * sepal_len) + out * (0.72 * flare * sepal_len)
        p3 = p0 + d * (1.05 * sepal_len) + out * (0.98 * flare * sepal_len)
        s_pts = cubic_bezier(p0, p1, p2, p3, np.linspace(0.0, 1.0, 5))
        add_swept_tube(
            [calyx_bucket], s_pts,
            np.linspace(0.00058 * scale, 0.00014 * scale, 5),
            radial_segs=4, cap_end=True,
            local_transform=(local_calyx_bucket, calyx_base, R_inv),
        )
    return sepal_len


def add_jasmine_bud(
    calyx_bucket: MeshBucket,
    branch_calyx_bucket: MeshBucket,
    tube_bucket: MeshBucket,
    bud_bucket: MeshBucket,
    branch_root: np.ndarray,
    branch_link_name: str,
    pedicel_base: np.ndarray,
    calyx_base: np.ndarray,
    axis_dir: np.ndarray,
    scale: float,
    stem_id: str,
    cyme_id: str,
    attrs: Dict[str, Any],
    pluckable_meshes: List[Tuple[str, List[Tuple[MeshBucket, str]]]],
) -> None:
    d = axis_dir / np.linalg.norm(axis_dir)
    R = rotation_matrix_from_vectors(np.array([0.0, 0.0, 1.0]), d)
    R_inv = R.T

    # Local pluckable buckets (origin = calyx_base, +Z = d) including green calyx + needle sepals
    local_calyx = MeshBucket("calyx_sepals")
    local_tube = MeshBucket("corolla_tube")
    local_bud = MeshBucket("bud")

    sepal_len = add_calyx_on_pluckable(calyx_bucket, local_calyx, calyx_base, R_inv, d, scale)

    t_len = 0.012 * scale
    tube_pts = np.array([
        calyx_base + d * (0.0025 * scale),
        calyx_base + d * (0.5 * t_len),
        calyx_base + d * t_len,
    ])
    add_swept_tube(
        [tube_bucket], tube_pts,
        np.array([0.0013 * scale, 0.0014 * scale, 0.0018 * scale]),
        radial_segs=7, cap_end=False,
        local_transform=(local_tube, calyx_base, R_inv),
    )
    bud_base = calyx_base + d * t_len

    bud_h = 0.016 * scale
    max_r = 0.0054 * scale
    n_v, n_u = 13, 20
    verts, uvs = [], []
    for iv in range(n_v):
        v = iv / (n_v - 1)
        if v < 0.35:
            r_base = max_r * (0.35 + 0.65 * math.sin((v / 0.35) * (math.pi / 2.0)) ** 0.75)
        else:
            t_top = (v - 0.35) / 0.65
            r_base = max_r * (math.cos(t_top * (math.pi / 2.0)) ** 0.9)
        z = v * bud_h
        for iu in range(n_u + 1):
            u_norm = iu / n_u
            th = u_norm * 2.0 * math.pi
            pleat = 1.0 + 0.09 * math.sin(5.0 * th - 2.6 * v) * math.sin(v * math.pi)
            r = max(r_base * pleat, 1e-5 if iv < n_v - 1 else 0.0)
            local_pt = np.array([r * math.cos(th), r * math.sin(th), z], dtype=np.float32)
            verts.append(bud_base + (R @ local_pt))
            uvs.append([u_norm, 0.15 + 0.85 * v])

    verts_arr = np.array(verts, dtype=np.float32)
    uvs_arr = np.array(uvs, dtype=np.float32)
    tris = []
    stride = n_u + 1
    for iv in range(n_v - 1):
        for iu in range(n_u):
            a, b = iv * stride + iu, (iv + 1) * stride + iu
            c, d_idx = (iv + 1) * stride + (iu + 1), iv * stride + (iu + 1)
            tris.extend([a, b, c, a, c, d_idx])
    idx_arr = np.array(tris, dtype=np.uint32)
    norms_arr = compute_smooth_normals(verts_arr, idx_arr)
    bud_bucket.add_mesh(verts_arr, norms_arr, uvs_arr, idx_arr)
    local_bud.add_transformed(verts_arr, norms_arr, uvs_arr, idx_arr, calyx_base, R_inv)

    bud_id = f"bud_{len(attrs['buds']) + 1:02d}"
    bud_center = bud_base + d * (0.45 * bud_h)
    bud_tip = bud_base + d * bud_h
    harvest_cut = 0.5 * (pedicel_base + calyx_base)
    rpy = rot_to_rpy(R)

    pluckable_meshes.append((f"{bud_id}.glb", [(local_calyx, "calyx_sepals"), (local_tube, "corolla_tube"), (local_bud, "bud")]))

    attrs["buds"].append({
        "id": bud_id,
        "type": "bud",
        "detachable": True,
        "branch_link": branch_link_name,
        "parent_stem_id": stem_id,
        "cyme_id": cyme_id,
        "mesh_file": f"meshes/pluckables/{bud_id}.glb",
        "pedicel_base_xyz": rvec(pedicel_base),
        "harvest_cut_xyz": rvec(harvest_cut),
        "calyx_base_xyz": rvec(calyx_base),
        "calyx_local_xyz": rvec(calyx_base - branch_root),
        "sepal_count": 8,
        "sepal_length_m": round(float(sepal_len), 5),
        "corolla_tube_tip_xyz": rvec(bud_base),
        "bud_center_xyz": rvec(bud_center),
        "bud_tip_xyz": rvec(bud_tip),
        "axis_dir": rvec(d),
        "rpy": rpy,
        "bud_height_m": round(float(bud_h), 5),
        "bud_radius_m": round(float(max_r), 5),
        "total_length_m": round(float(t_len + bud_h), 5),
        "scale": round(float(scale), 4),
    })


def add_petal(
    flower_bucket: MeshBucket,
    local_flower: MeshBucket,
    calyx_base: np.ndarray,
    R_inv: np.ndarray,
    center: np.ndarray,
    R_flower: np.ndarray,
    azimuth: float,
    tilt_from_axis: float,
    length: float,
    width: float,
    cup_depth: float,
    curl: float,
) -> None:
    R_p = R_flower @ euler_xyz(0.0, 0.0, azimuth) @ euler_xyz(tilt_from_axis, 0.0, 0.0)
    nu, nv = 6, 8
    verts, uvs = [], []
    for iv in range(nv):
        v = iv / (nv - 1)
        w_env = math.sin((v ** 0.72) * math.pi) ** 0.65
        if v < 0.15:
            w_env = max(w_env, 0.18)
        z_local = v * length
        y_curl = curl * length * (v ** 1.8)
        for iu in range(nu):
            u_norm = iu / (nu - 1)
            s = (u_norm - 0.5) * 2.0
            x_local = s * 0.5 * width * w_env
            y_cup = -cup_depth * width * (1.0 - s * s) * math.sin(v * math.pi)
            local_pt = np.array([x_local, y_curl + y_cup, z_local], dtype=np.float32)
            verts.append(center + (R_p @ local_pt))
            uvs.append([u_norm, 0.22 + 0.78 * v])

    verts_arr = np.array(verts, dtype=np.float32)
    uvs_arr = np.array(uvs, dtype=np.float32)
    tris = []
    for iv in range(nv - 1):
        for iu in range(nu - 1):
            a, b = iv * nu + iu, (iv + 1) * nu + iu
            c, d_idx = (iv + 1) * nu + (iu + 1), iv * nu + (iu + 1)
            tris.extend([a, b, c, a, c, d_idx])
    add_double_sided_sheet(
        [flower_bucket], verts_arr, uvs_arr, np.array(tris, dtype=np.uint32),
        half_thickness=0.00012, local_transform=(local_flower, calyx_base, R_inv),
    )


def add_jasmine_flower(
    calyx_bucket: MeshBucket,
    branch_calyx_bucket: MeshBucket,
    tube_bucket: MeshBucket,
    flower_bucket: MeshBucket,
    branch_root: np.ndarray,
    branch_link_name: str,
    pedicel_base: np.ndarray,
    calyx_base: np.ndarray,
    axis_dir: np.ndarray,
    scale: float,
    rng: np.random.Generator,
    stem_id: str,
    cyme_id: str,
    attrs: Dict[str, Any],
    pluckable_meshes: List[Tuple[str, List[Tuple[MeshBucket, str]]]],
) -> None:
    d = axis_dir / np.linalg.norm(axis_dir)
    R_flower = rotation_matrix_from_vectors(np.array([0.0, 0.0, 1.0]), d)
    R_inv = R_flower.T

    local_calyx = MeshBucket("calyx_sepals")
    local_tube = MeshBucket("corolla_tube")
    local_flower = MeshBucket("flower")

    sepal_len = add_calyx_on_pluckable(calyx_bucket, local_calyx, calyx_base, R_inv, d, scale)

    t_len = 0.0135 * scale
    tube_pts = np.array([
        calyx_base + d * (0.0025 * scale),
        calyx_base + d * (0.5 * t_len),
        calyx_base + d * t_len,
    ])
    add_swept_tube(
        [tube_bucket], tube_pts,
        np.array([0.0013 * scale, 0.0014 * scale, 0.0018 * scale]),
        radial_segs=7, cap_end=False,
        local_transform=(local_tube, calyx_base, R_inv),
    )
    center = calyx_base + d * t_len

    whorls = [
        (8, 1.28, 0.0175 * scale, 0.0095 * scale, 0.14, 0.16, 0.0),
        (7, 0.86, 0.0150 * scale, 0.0085 * scale, 0.18, 0.10, 0.42),
        (5, 0.46, 0.0108 * scale, 0.0068 * scale, 0.24, 0.04, 0.85),
    ]
    for count, tilt, plen, pwid, cup, curl, az0 in whorls:
        for k in range(count):
            jitter_az = float(rng.uniform(-0.10, 0.10))
            jitter_tilt = float(rng.uniform(-0.08, 0.08))
            jitter_len = float(rng.uniform(0.92, 1.08))
            az = az0 + (2.0 * math.pi * k) / count + jitter_az
            add_petal(
                flower_bucket, local_flower, calyx_base, R_inv,
                center - d * (0.0012 * scale), R_flower,
                az, tilt + jitter_tilt, plen * jitter_len, pwid, cup, curl,
            )

    flower_id = f"flower_{len(attrs['flowers']) + 1:02d}"
    harvest_cut = 0.5 * (pedicel_base + calyx_base)
    rpy = rot_to_rpy(R_flower)

    pluckable_meshes.append((f"{flower_id}.glb", [(local_calyx, "calyx_sepals"), (local_tube, "corolla_tube"), (local_flower, "flower")]))

    attrs["flowers"].append({
        "id": flower_id,
        "type": "flower",
        "detachable": True,
        "branch_link": branch_link_name,
        "parent_stem_id": stem_id,
        "cyme_id": cyme_id,
        "mesh_file": f"meshes/pluckables/{flower_id}.glb",
        "pedicel_base_xyz": rvec(pedicel_base),
        "harvest_cut_xyz": rvec(harvest_cut),
        "calyx_base_xyz": rvec(calyx_base),
        "calyx_local_xyz": rvec(calyx_base - branch_root),
        "sepal_count": 8,
        "sepal_length_m": round(float(sepal_len), 5),
        "corolla_tube_tip_xyz": rvec(center),
        "bloom_center_xyz": rvec(center + d * (0.004 * scale)),
        "axis_dir": rvec(d),
        "rpy": rpy,
        "bloom_diameter_m": round(float(2.0 * 0.0175 * scale * math.sin(1.28)), 5),
        "petal_whorls": [8, 7, 5],
        "scale": round(float(scale), 4),
    })


def add_cyme_cluster(
    stem_bucket: MeshBucket,
    calyx_bucket: MeshBucket,
    tube_bucket: MeshBucket,
    bud_bucket: MeshBucket,
    flower_bucket: MeshBucket,
    branch_stem_bucket: MeshBucket,
    branch_calyx_bucket: MeshBucket,
    branch_root: np.ndarray,
    branch_link_name: str,
    tip_pos: np.ndarray,
    tip_dir: np.ndarray,
    rng: np.random.Generator,
    mode: str,
    stem_id: str,
    cfg: Dict[str, Any],
    attrs: Dict[str, Any],
    pluckable_meshes: List[Tuple[str, List[Tuple[MeshBucket, str]]]],
) -> None:
    d = tip_dir / np.linalg.norm(tip_dir)
    R = rotation_matrix_from_vectors(np.array([0.0, 0.0, 1.0]), d)
    cyme_id = f"cyme_{len(attrs['cymes']) + 1:02d}"

    gcfg = cfg["generation"]
    n_min = int(gcfg["buds_per_cyme_min"])
    n_max = int(gcfg["buds_per_cyme_max"])
    n_laterals = int(rng.integers(n_min, max(n_min + 1, n_max + 1)))
    flower_prob = float(gcfg["flower_vs_bud_prob"])

    specs = []
    if mode == "buds_only":
        specs.append((d, "bud", float(rng.uniform(0.98, 1.15))))
    else:
        specs.append((d, "flower" if rng.random() < (0.42 + flower_prob) else "bud", float(rng.uniform(0.98, 1.15))))

    az0 = float(rng.uniform(0.0, 2.0 * math.pi))
    for i in range(n_laterals):
        az = az0 + (2.0 * math.pi * i) / n_laterals + float(rng.uniform(-0.25, 0.25))
        spread = float(rng.uniform(0.32, 0.58))
        lat_dir = normalize(R @ np.array([spread * math.cos(az), spread * math.sin(az), 0.90]))
        kind = "bud" if (mode == "buds_only" or rng.random() >= flower_prob) else "flower"
        sc = float(rng.uniform(0.80, 1.06))
        specs.append((lat_dir, kind, sc))

    bud_ids_before = len(attrs["buds"])
    flower_ids_before = len(attrs["flowers"])

    for idx_s, (sub_dir, kind, sc) in enumerate(specs):
        ped_len = float(rng.uniform(0.011, 0.018)) * (1.12 if idx_s == 0 else 1.0)
        p0 = tip_pos
        p1 = tip_pos + d * (0.4 * ped_len) + sub_dir * (0.2 * ped_len)
        p2 = tip_pos + sub_dir * (0.75 * ped_len)
        p3 = tip_pos + sub_dir * ped_len
        ped_pts = cubic_bezier(p0, p1, p2, p3, np.linspace(0.0, 1.0, 5))
        add_swept_tube(
            [stem_bucket], ped_pts, np.linspace(0.0010, 0.00075, 5),
            radial_segs=5, cap_end=False,
            local_transform=(branch_stem_bucket, branch_root, None),
        )
        if kind == "flower":
            add_jasmine_flower(
                calyx_bucket, branch_calyx_bucket, tube_bucket, flower_bucket,
                branch_root, branch_link_name, ped_pts[0], ped_pts[-1],
                sub_dir, sc, rng, stem_id, cyme_id, attrs, pluckable_meshes,
            )
        else:
            add_jasmine_bud(
                calyx_bucket, branch_calyx_bucket, tube_bucket, bud_bucket,
                branch_root, branch_link_name, ped_pts[0], ped_pts[-1],
                sub_dir, sc, stem_id, cyme_id, attrs, pluckable_meshes,
            )

    attrs["cymes"].append({
        "id": cyme_id,
        "branch_link": branch_link_name,
        "stem_id": stem_id,
        "base_xyz": rvec(tip_pos),
        "axis_dir": rvec(d),
        "bud_ids": [b["id"] for b in attrs["buds"][bud_ids_before:]],
        "flower_ids": [f["id"] for f in attrs["flowers"][flower_ids_before:]],
    })


def build_plant_canopy(
    stem_bucket: MeshBucket,
    leaf_bucket: MeshBucket,
    calyx_bucket: MeshBucket,
    tube_bucket: MeshBucket,
    bud_bucket: MeshBucket,
    flower_bucket: MeshBucket,
    rng: np.random.Generator,
    cfg: Dict[str, Any],
    attrs: Dict[str, Any],
    branch_meshes: List[Tuple[str, List[Tuple[MeshBucket, str]]]],
    pluckable_meshes: List[Tuple[str, List[Tuple[MeshBucket, str]]]],
) -> None:
    soil_z = 0.116
    gcfg = cfg["generation"]
    n_branches = int(gcfg["num_primary_branches"])
    h_min = float(gcfg["branch_height_min_m"])
    h_max = float(gcfg["branch_height_max_m"])
    l_min = float(gcfg["branch_lean_min_m"])
    l_max = float(gcfg["branch_lean_max_m"])
    shoot_prob = float(gcfg["lateral_shoot_prob"])
    buds_only_prob = float(gcfg["cyme_buds_only_prob"])

    # Generate randomized branch root configurations evenly spaced with organic jitter
    az_offset = float(rng.uniform(0.0, 2.0 * math.pi))
    for stem_i in range(n_branches):
        is_lower = (n_branches >= 7) and (stem_i >= n_branches - 2)
        az = az_offset + (2.0 * math.pi * stem_i) / max(n_branches - (2 if n_branches >= 7 else 0), 1)
        if is_lower:
            az = az_offset + (math.pi * (stem_i - (n_branches - 2))) + float(rng.uniform(-0.45, 0.45))
        else:
            az += float(rng.uniform(-0.28, 0.28))

        r_root = float(rng.uniform(0.004, 0.020))
        bx = r_root * math.cos(az + float(rng.uniform(-0.4, 0.4)))
        by = r_root * math.sin(az + float(rng.uniform(-0.4, 0.4)))

        if is_lower:
            height = float(rng.uniform(0.110, 0.135))
            lean = float(rng.uniform(0.075, 0.100))
        else:
            height = float(rng.uniform(h_min, h_max))
            lean = float(rng.uniform(l_min, l_max))

        mode = "buds_only" if rng.random() < buds_only_prob else "mixed"

        stem_id = f"main_stem_{stem_i + 1:02d}"
        branch_link_name = f"branch_{stem_i + 1:02d}_link"
        branch_root = np.array([bx, by, soil_z], dtype=np.float64)

        b_stem = MeshBucket("stem")
        b_leaf = MeshBucket("leaf")
        b_calyx = MeshBucket("calyx_sepals")

        out_dir = np.array([math.cos(az), math.sin(az), 0.0])
        p0 = branch_root
        p1 = p0 + out_dir * (0.35 * lean) + np.array([0.0, 0.0, 0.36 * height])
        p2 = p0 + out_dir * (0.86 * lean) + np.array([0.0, 0.0, 0.76 * height])
        p3 = p0 + out_dir * (1.00 * lean) + np.array([0.0, 0.0, height])

        ts = np.linspace(0.0, 1.0, 14)
        pts = cubic_bezier(p0, p1, p2, p3, ts)
        tans = cubic_bezier_tangent(p0, p1, p2, p3, ts)
        rads = np.linspace(0.0030 if not is_lower else 0.0022, 0.0012, len(ts))
        add_swept_tube(
            [stem_bucket], pts, rads, radial_segs=7, cap_end=False,
            local_transform=(b_stem, branch_root, None),
        )

        attrs["branches"].append({
            "id": f"branch_{stem_i + 1:02d}",
            "link_name": branch_link_name,
            "mesh_file": f"meshes/branches/branch_{stem_i + 1:02d}.glb",
            "root_xyz": rvec(branch_root),
            "azimuth_rad": round(float(az), 5),
            "height_m": round(float(height), 5),
            "lean_m": round(float(lean), 5),
        })
        attrs["stems"].append({
            "id": stem_id,
            "branch_link": branch_link_name,
            "kind": "primary",
            "parent_stem_id": None,
            "base_xyz": rvec(pts[0]),
            "tip_xyz": rvec(pts[-1]),
            "base_radius_m": round(float(rads[0]), 5),
            "tip_radius_m": round(float(rads[-1]), 5),
            "length_m": round(float(np.sum(np.linalg.norm(pts[1:] - pts[:-1], axis=1))), 5),
        })

        node_indices = [2, 4, 6, 8, 10, 12] if not is_lower else [3, 6, 9, 12]
        for k_idx, ni in enumerate(node_indices):
            pos_n = pts[ni]
            pair_az = az + (math.pi / 2.0) * (k_idx % 2) + float(rng.uniform(-0.25, 0.25))
            side = normalize(np.array([math.cos(pair_az), math.sin(pair_az), 0.0]))
            for sgn in (-1.0, 1.0):
                leaf_dir = normalize(sgn * side * 0.92 + out_dir * 0.28 + np.array([0.0, 0.0, float(rng.uniform(-0.10, 0.25))]))
                leaf_len = float(rng.uniform(0.052, 0.072)) * (1.08 - 0.22 * (k_idx / max(len(node_indices), 1)))
                leaf_wid = leaf_len * float(rng.uniform(0.58, 0.66))
                add_leaf(
                    leaf_bucket, stem_bucket, b_leaf, b_stem, branch_root,
                    pos_n, leaf_dir, np.array([0.0, 0.0, 1.0]),
                    leaf_len, leaf_wid,
                    roll_angle=float(rng.uniform(-0.45, 0.45)),
                    pitch_angle=float(rng.uniform(-0.24, 0.22)),
                    droop=float(rng.uniform(0.16, 0.28)),
                    branch_link_name=branch_link_name,
                    stem_id=stem_id,
                    attrs=attrs,
                )

            if (not is_lower) and k_idx in (1, 3) and rng.random() < shoot_prob:
                sub_id = f"{stem_id}_shoot_{k_idx}"
                sub_az = pair_az + (0.50 if k_idx == 1 else -0.50) + float(rng.uniform(-0.28, 0.28))
                sub_out = np.array([math.cos(sub_az), math.sin(sub_az), 0.0])
                sub_len = float(rng.uniform(0.068, 0.095))
                sp0 = pos_n
                sp1 = sp0 + sub_out * (0.45 * sub_len) + np.array([0.0, 0.0, 0.28 * sub_len])
                sp2 = sp0 + sub_out * (0.80 * sub_len) + np.array([0.0, 0.0, 0.68 * sub_len])
                sp3 = sp0 + sub_out * (0.90 * sub_len) + np.array([0.0, 0.0, 0.96 * sub_len])
                sts = np.linspace(0.0, 1.0, 9)
                spts = cubic_bezier(sp0, sp1, sp2, sp3, sts)
                stans = cubic_bezier_tangent(sp0, sp1, sp2, sp3, sts)
                srads = np.linspace(0.0018, 0.0009, len(sts))
                add_swept_tube(
                    [stem_bucket], spts, srads, radial_segs=6, cap_end=False,
                    local_transform=(b_stem, branch_root, None),
                )

                attrs["stems"].append({
                    "id": sub_id,
                    "branch_link": branch_link_name,
                    "kind": "lateral_shoot",
                    "parent_stem_id": stem_id,
                    "base_xyz": rvec(spts[0]),
                    "tip_xyz": rvec(spts[-1]),
                    "base_radius_m": round(float(srads[0]), 5),
                    "tip_radius_m": round(float(srads[-1]), 5),
                    "length_m": round(float(np.sum(np.linalg.norm(spts[1:] - spts[:-1], axis=1))), 5),
                })

                for sk_idx, sni in enumerate([2, 5, 7]):
                    spos = spts[sni]
                    sp_az = sub_az + (math.pi / 2.0) * (sk_idx % 2)
                    sside = normalize(np.array([math.cos(sp_az), math.sin(sp_az), 0.0]))
                    for sgn in (-1.0, 1.0):
                        ld = normalize(sgn * sside * 0.90 + sub_out * 0.30 + np.array([0.0, 0.0, float(rng.uniform(-0.08, 0.22))]))
                        ll = float(rng.uniform(0.042, 0.058))
                        lw = ll * float(rng.uniform(0.57, 0.65))
                        add_leaf(
                            leaf_bucket, stem_bucket, b_leaf, b_stem, branch_root,
                            spos, ld, np.array([0.0, 0.0, 1.0]),
                            ll, lw,
                            roll_angle=float(rng.uniform(-0.40, 0.40)),
                            pitch_angle=float(rng.uniform(-0.20, 0.22)),
                            droop=float(rng.uniform(0.16, 0.26)),
                            branch_link_name=branch_link_name,
                            stem_id=sub_id,
                            attrs=attrs,
                        )

                if rng.random() < 0.80:
                    add_cyme_cluster(
                        stem_bucket, calyx_bucket, tube_bucket, bud_bucket, flower_bucket,
                        b_stem, b_calyx, branch_root, branch_link_name,
                        spts[-1], stans[-1], rng, mode, sub_id, cfg, attrs, pluckable_meshes,
                    )

        for sgn in (-1.0, 1.0):
            tip_side = normalize(np.array([-out_dir[1], out_dir[0], 0.0]))
            ld = normalize(sgn * tip_side * 0.85 + out_dir * 0.35 + np.array([0.0, 0.0, 0.15]))
            add_leaf(
                leaf_bucket, stem_bucket, b_leaf, b_stem, branch_root,
                pts[-2], ld, np.array([0.0, 0.0, 1.0]),
                float(rng.uniform(0.040, 0.052)), float(rng.uniform(0.024, 0.032)),
                roll_angle=float(rng.uniform(-0.25, 0.25)),
                pitch_angle=0.10, droop=0.18,
                branch_link_name=branch_link_name, stem_id=stem_id, attrs=attrs,
            )

        add_cyme_cluster(
            stem_bucket, calyx_bucket, tube_bucket, bud_bucket, flower_bucket,
            b_stem, b_calyx, branch_root, branch_link_name,
            pts[-1], tans[-1], rng, mode, stem_id, cfg, attrs, pluckable_meshes,
        )

        branch_meshes.append((f"branch_{stem_i + 1:02d}.glb", [
            (b_stem, "stem"),
            (b_leaf, "leaf"),
            (b_calyx, "calyx_sepals"),
        ]))


# ---------------------------------------------------------------------------
# glTF 2.0 (.glb) Writer
# ---------------------------------------------------------------------------

def pad4(data: bytes, fill: bytes = b"\x00") -> bytes:
    rem = len(data) % 4
    return data + fill * (4 - rem) if rem else data


def export_glb(
    out_path: str,
    parts: List[Tuple[MeshBucket, Dict]],
    tex_tuple_map: Dict[int, Tuple[bytes, bytes, bytes]],
    node_name: str = "jasmine_plant",
) -> None:
    bin_buf = bytearray()
    buffer_views, accessors, images_gltf, textures, materials = [], [], [], [], []

    def append_bytes(raw: bytes, target: Optional[int] = None) -> int:
        while len(bin_buf) % 4 != 0:
            bin_buf.append(0)
        offset = len(bin_buf)
        bin_buf.extend(raw)
        bv = {"buffer": 0, "byteOffset": offset, "byteLength": len(raw)}
        if target is not None:
            bv["target"] = target
        bv_idx = len(buffer_views)
        buffer_views.append(bv)
        return bv_idx

    mat_index_by_key: Dict[str, int] = {}
    primitives = []

    for bucket, mat_cfg in parts:
        if bucket.vert_count == 0:
            continue
        key = mat_cfg["name"]
        if key not in mat_index_by_key:
            albedo_png, normal_png, mr_png = tex_tuple_map[mat_cfg["tex_id"]]
            base_img_idx = len(images_gltf)
            for p_bytes in (albedo_png, normal_png, mr_png):
                images_gltf.append({"bufferView": append_bytes(p_bytes), "mimeType": "image/png"})
            base_tex_idx = len(textures)
            textures.extend([
                {"sampler": 0, "source": base_img_idx},
                {"sampler": 0, "source": base_img_idx + 1},
                {"sampler": 0, "source": base_img_idx + 2},
            ])
            mat_dict = {
                "name": key,
                "doubleSided": mat_cfg.get("doubleSided", False),
                "pbrMetallicRoughness": {
                    "baseColorTexture": {"index": base_tex_idx},
                    "metallicRoughnessTexture": {"index": base_tex_idx + 2},
                    "metallicFactor": 1.0,
                    "roughnessFactor": 1.0,
                },
                "normalTexture": {"index": base_tex_idx + 1},
            }
            if "emissiveFactor" in mat_cfg:
                mat_dict["emissiveFactor"] = mat_cfg["emissiveFactor"]
            mat_index_by_key[key] = len(materials)
            materials.append(mat_dict)

        pos, norm, uv, idx = bucket.build()
        pos_acc = len(accessors)
        accessors.append({
            "bufferView": append_bytes(pos.tobytes(), 34962), "componentType": 5126,
            "count": len(pos), "type": "VEC3",
            "min": pos.min(axis=0).tolist(), "max": pos.max(axis=0).tolist(),
        })
        norm_acc = len(accessors)
        accessors.append({
            "bufferView": append_bytes(norm.tobytes(), 34962), "componentType": 5126,
            "count": len(norm), "type": "VEC3",
        })
        uv_acc = len(accessors)
        accessors.append({
            "bufferView": append_bytes(uv.tobytes(), 34962), "componentType": 5126,
            "count": len(uv), "type": "VEC2",
        })
        idx_acc = len(accessors)
        accessors.append({
            "bufferView": append_bytes(idx.tobytes(), 34963), "componentType": 5125,
            "count": len(idx), "type": "SCALAR",
        })
        primitives.append({
            "attributes": {"POSITION": pos_acc, "NORMAL": norm_acc, "TEXCOORD_0": uv_acc},
            "indices": idx_acc, "material": mat_index_by_key[key], "mode": 4,
        })

    while len(bin_buf) % 4 != 0:
        bin_buf.append(0)

    gltf = {
        "asset": {"version": "2.0", "generator": "generate_jasmine_glb.py"},
        "scene": 0, "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0, "name": node_name}],
        "meshes": [{"name": f"{node_name}_mesh", "primitives": primitives}],
        "samplers": [{"magFilter": 9729, "minFilter": 9987, "wrapS": 10497, "wrapT": 10497}],
        "images": images_gltf, "textures": textures, "materials": materials,
        "bufferViews": buffer_views, "accessors": accessors,
        "buffers": [{"byteLength": len(bin_buf)}],
    }

    json_bytes = pad4(json.dumps(gltf, separators=(",", ":")).encode("utf-8"), fill=b" ")
    total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_buf)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, total_len))
        f.write(struct.pack("<II", len(json_bytes), 0x4E4F534A))
        f.write(json_bytes)
        f.write(struct.pack("<II", len(bin_buf), 0x004E4942))
        f.write(bin_buf)


# ---------------------------------------------------------------------------
# SDF & URDF Writers
# ---------------------------------------------------------------------------

def write_model_sdf(cfg: Dict[str, Any], attrs: Dict[str, Any]) -> None:
    bc = cfg["branch_compliance"]
    det = cfg["detachment"]
    pp = cfg["pluckable_physics"]
    wind_b = "true" if cfg["wind"]["enable_wind_on_branches"] else "false"
    wind_p = "true" if cfg["wind"]["enable_wind_on_pluckables"] else "false"

    stiff = float(bc["spring_stiffness_nm_rad"])
    damp = float(bc["damping_nms_rad"])
    lim = float(bc["joint_limit_rad"])
    bmass = float(bc["branch_mass_kg"])

    lines = [
        '<?xml version="1.0"?>',
        '<sdf version="1.9">',
        '  <model name="jasmine_plant">',
        '    <static>false</static>',
        '',
        '    <!-- =============================================================== -->',
        '    <!-- Root Link: Olive Nursery Pot & Loamy Soil                       -->',
        '    <!-- =============================================================== -->',
        '    <link name="pot_link">',
        '      <inertial>',
        '        <pose>0 0 0.065 0 0 0</pose>',
        '        <mass>0.85</mass>',
        '        <inertia>',
        '          <ixx>0.0026</ixx><ixy>0.0</ixy><ixz>0.0</ixz>',
        '          <iyy>0.0026</iyy><iyz>0.0</iyz><izz>0.0024</izz>',
        '        </inertia>',
        '      </inertial>',
        '      <collision name="pot_collision">',
        '        <pose>0 0 0.0625 0 0 0</pose>',
        '        <geometry><cylinder><radius>0.078</radius><length>0.125</length></cylinder></geometry>',
        '        <surface><friction><ode><mu>0.85</mu><mu2>0.85</mu2></ode></friction></surface>',
        '      </collision>',
        '      <visual name="pot_visual">',
        '        <geometry><mesh><uri>model://jasmine_plant/meshes/parts/pot.glb</uri></mesh></geometry>',
        '        <plugin filename="gz-sim-label-system" name="gz::sim::systems::Label">',
        f'          <label>{SEMANTIC_LABELS["pot"]}</label>',
        '        </plugin>',
        '      </visual>',
        '      <visual name="soil_visual">',
        '        <geometry><mesh><uri>model://jasmine_plant/meshes/parts/soil.glb</uri></mesh></geometry>',
        '        <plugin filename="gz-sim-label-system" name="gz::sim::systems::Label">',
        f'          <label>{SEMANTIC_LABELS["soil"]}</label>',
        '        </plugin>',
        '      </visual>',
        '    </link>',
        '    <joint name="pot_fixed_to_world" type="fixed">',
        '      <parent>world</parent>',
        '      <child>pot_link</child>',
        '    </joint>',
        '',
        '    <!-- =============================================================== -->',
        '    <!-- Compliant Wind-Swaying Branches (2-DoF Spring-Damper Roots)     -->',
        '    <!-- =============================================================== -->',
    ]

    for br in attrs["branches"]:
        bid = br["id"]
        lname = br["link_name"]
        rx, ry, rz = br["root_xyz"]
        pitch_link = f"{bid}_sway_intermediate_link"
        lines.extend([
            f'    <link name="{pitch_link}">',
            f'      <pose relative_to="pot_link">{rx} {ry} {rz} 0 0 0</pose>',
            '      <inertial><mass>0.002</mass><inertia><ixx>2e-6</ixx><iyy>2e-6</iyy><izz>2e-6</izz></inertia></inertial>',
            '    </link>',
            f'    <joint name="{bid}_sway_x_joint" type="revolute">',
            '      <parent>pot_link</parent>',
            f'      <child>{pitch_link}</child>',
            '      <axis>',
            '        <xyz>1 0 0</xyz>',
            f'        <limit><lower>{-lim}</lower><upper>{lim}</upper><effort>5.0</effort><velocity>5.0</velocity></limit>',
            f'        <dynamics><spring_reference>0.0</spring_reference><spring_stiffness>{stiff}</spring_stiffness><damping>{damp}</damping></dynamics>',
            '      </axis>',
            '    </joint>',
            f'    <link name="{lname}">',
            f'      <pose relative_to="{pitch_link}">0 0 0 0 0 0</pose>',
            f'      <enable_wind>{wind_b}</enable_wind>',
            '      <inertial>',
            '        <pose>0 0 0.10 0 0 0</pose>',
            f'        <mass>{bmass}</mass>',
            '        <inertia><ixx>1.8e-4</ixx><iyy>1.8e-4</iyy><izz>5.0e-5</izz></inertia>',
            '      </inertial>',
            f'      <visual name="{bid}_visual">',
            f'        <geometry><mesh><uri>model://jasmine_plant/{br["mesh_file"]}</uri></mesh></geometry>',
            '        <plugin filename="gz-sim-label-system" name="gz::sim::systems::Label">',
            f'          <label>{SEMANTIC_LABELS["leaf"]}</label>',
            '        </plugin>',
            '      </visual>',
            '    </link>',
            f'    <joint name="{bid}_sway_y_joint" type="revolute">',
            f'      <parent>{pitch_link}</parent>',
            f'      <child>{lname}</child>',
            '      <axis>',
            '        <xyz>0 1 0</xyz>',
            f'        <limit><lower>{-lim}</lower><upper>{lim}</upper><effort>5.0</effort><velocity>5.0</velocity></limit>',
            f'        <dynamics><spring_reference>0.0</spring_reference><spring_stiffness>{stiff}</spring_stiffness><damping>{damp}</damping></dynamics>',
            '      </axis>',
            '    </joint>',
            '',
        ])

    lines.extend([
        '    <!-- =============================================================== -->',
        '    <!-- Individual Detachable Pluckables (Buds & Flowers)               -->',
        '    <!-- Each item has a ForceTorque anchor + runtime DetachableJoint    -->',
        '    <!-- that breaks automatically when pull force >= minimal threshold. -->',
        '    <!-- =============================================================== -->',
    ])

    all_pluckables = attrs["buds"] + attrs["flowers"]
    for item in all_pluckables:
        iid = item["id"]
        itype = item["type"]
        parent_branch = item["branch_link"]
        lx, ly, lz = item["calyx_local_xyz"]
        r, p, y = item["rpy"]

        is_bud = (itype == "bud")
        mass = float(pp["bud_mass_kg"] if is_bud else pp["flower_mass_kg"])
        amass = float(pp["anchor_mass_kg"])
        c_rad = float(pp["bud_collision_radius_m"] if is_bud else pp["flower_collision_radius_m"])
        c_len = float(pp["bud_collision_length_m"] if is_bud else pp["flower_collision_length_m"])
        c_kp = float(pp.get("bud_contact_kp", 3200.0) if is_bud else pp.get("flower_contact_kp", 1600.0))
        c_kd = float(pp.get("bud_contact_kd", 28.0) if is_bud else pp.get("flower_contact_kd", 18.0))
        c_min_d = float(pp.get("bud_min_depth_m", 0.0002) if is_bud else pp.get("flower_min_depth_m", 0.0002))
        c_cfm = float(pp.get("bud_soft_cfm", 0.0025) if is_bud else pp.get("flower_soft_cfm", 0.0040))
        c_erp = float(pp.get("bud_soft_erp", 0.18) if is_bud else pp.get("flower_soft_erp", 0.15))
        b_force = float(det["bud_break_force_n"] if is_bud else det["flower_break_force_n"])
        b_torque = float(det["bud_break_torque_nm"] if is_bud else det["flower_break_torque_nm"])
        y_force = float(det.get("bud_plastic_yield_n", 0.15) if is_bud else det.get("flower_plastic_yield_n", 0.10))
        f_imp = float(det.get("bud_fracture_impulse_ns", 0.020) if is_bud else det.get("flower_fracture_impulse_ns", 0.015))
        hold_ms = float(det["min_hold_ms"])
        grace_s = float(det["startup_grace_s"])
        sem_lbl = SEMANTIC_LABELS["bud"] if is_bud else SEMANTIC_LABELS["flower"]

        anchor_link = f"{iid}_anchor_link"
        ft_joint = f"{iid}_ft_joint"
        child_link = f"{iid}_link"

        lines.extend([
            f'    <link name="{anchor_link}">',
            f'      <pose relative_to="{parent_branch}">{lx} {ly} {lz} {r} {p} {y}</pose>',
            f'      <inertial><mass>{amass}</mass><inertia><ixx>2e-6</ixx><iyy>2e-6</iyy><izz>2e-6</izz></inertia></inertial>',
            '    </link>',
            f'    <joint name="{ft_joint}" type="fixed">',
            f'      <parent>{parent_branch}</parent>',
            f'      <child>{anchor_link}</child>',
            '    </joint>',
            f'    <link name="{child_link}">',
            f'      <pose relative_to="{anchor_link}">0 0 0 0 0 0</pose>',
            f'      <enable_wind>{wind_p}</enable_wind>',
            '      <inertial>',
            f'        <pose>0 0 {round(0.45 * c_len, 5)} 0 0 0</pose>',
            f'        <mass>{mass}</mass>',
            '        <inertia><ixx>5e-6</ixx><iyy>5e-6</iyy><izz>5e-6</izz></inertia>',
            '      </inertial>',
            f'      <collision name="{iid}_collision">',
            f'        <pose>0 0 {round(0.45 * c_len, 5)} 0 0 0</pose>',
            f'        <geometry><cylinder><radius>{c_rad}</radius><length>{c_len}</length></cylinder></geometry>',
            '        <surface>',
            '          <contact><ode>',
            f'            <kp>{c_kp}</kp><kd>{c_kd}</kd><min_depth>{c_min_d}</min_depth><soft_cfm>{c_cfm}</soft_cfm><soft_erp>{c_erp}</soft_erp><max_vel>0.15</max_vel>',
            '          </ode></contact>',
            '          <friction><ode><mu>1.8</mu><mu2>1.8</mu2></ode></friction>',
            '        </surface>',
            '      </collision>',
            f'      <visual name="{iid}_visual">',
            f'        <geometry><mesh><uri>model://jasmine_plant/{item["mesh_file"]}</uri></mesh></geometry>',
            '        <plugin filename="gz-sim-label-system" name="gz::sim::systems::Label">',
            f'          <label>{sem_lbl}</label>',
            '        </plugin>',
            '      </visual>',
            '    </link>',
            '    <plugin filename="libjasmine_breakable_joint_system.so" name="jasmine_gz_plugins::BreakableJointSystem">',
            f'      <anchor_link>{anchor_link}</anchor_link>',
            f'      <child_link>{child_link}</child_link>',
            f'      <ft_joint>{ft_joint}</ft_joint>',
            f'      <item_id>{iid}</item_id>',
            f'      <item_type>{itype}</item_type>',
            f'      <break_force_n>{b_force}</break_force_n>',
            f'      <break_torque_nm>{b_torque}</break_torque_nm>',
            f'      <plastic_yield_n>{y_force}</plastic_yield_n>',
            f'      <fracture_impulse_ns>{f_imp}</fracture_impulse_ns>',
            f'      <min_hold_ms>{hold_ms}</min_hold_ms>',
            f'      <startup_grace_s>{grace_s}</startup_grace_s>',
            f'      <detach_topic>/jasmine_plant/detach/{iid}</detach_topic>',
            '      <status_topic>/jasmine_plant/detached_events</status_topic>',
            '    </plugin>',
            f'    <frame name="{iid}_frame" attached_to="{child_link}"><pose>0 0 {round(0.55 * c_len, 5)} 0 0 0</pose></frame>',
            f'    <frame name="{iid}_calyx_frame" attached_to="{anchor_link}"><pose>0 0 0 0 0 0</pose></frame>',
            f'    <frame name="{iid}_cut_frame" attached_to="{anchor_link}"><pose>0 0 -0.004 0 0 0</pose></frame>',
            '',
        ])

    lines.extend(['  </model>', '</sdf>'])
    with open(os.path.join(MODEL_DIR, "model.sdf"), "w") as f:
        f.write("\n".join(lines) + "\n")


def write_urdf(attrs: Dict[str, Any]) -> None:
    urdf_dir = os.path.join(MODEL_DIR, "urdf")
    os.makedirs(urdf_dir, exist_ok=True)
    lines = [
        '<?xml version="1.0"?>',
        '<robot name="jasmine_plant">',
        '  <link name="pot_link">',
        '    <inertial><origin xyz="0 0 0.065" rpy="0 0 0"/><mass value="0.85"/><inertia ixx="0.0026" ixy="0" ixz="0" iyy="0.0026" iyz="0" izz="0.0024"/></inertial>',
        '    <visual><geometry><mesh filename="model://jasmine_plant/meshes/parts/pot.glb"/></geometry></visual>',
        '    <visual><geometry><mesh filename="model://jasmine_plant/meshes/parts/soil.glb"/></geometry></visual>',
        '    <collision><origin xyz="0 0 0.0625" rpy="0 0 0"/><geometry><cylinder radius="0.078" length="0.125"/></geometry></collision>',
        '  </link>',
        '  <link name="stem_link"><visual><geometry><mesh filename="model://jasmine_plant/meshes/parts/stems.glb"/></geometry></visual></link>',
        '  <joint name="pot_to_stem_joint" type="fixed"><parent link="pot_link"/><child link="stem_link"/></joint>',
        '  <link name="leaf_link"><visual><geometry><mesh filename="model://jasmine_plant/meshes/parts/leaves.glb"/></geometry></visual></link>',
        '  <joint name="stem_to_leaf_joint" type="fixed"><parent link="stem_link"/><child link="leaf_link"/></joint>',
        '  <link name="calyx_sepals_link"><visual><geometry><mesh filename="model://jasmine_plant/meshes/parts/calyx_sepals.glb"/></geometry></visual></link>',
        '  <joint name="stem_to_calyx_joint" type="fixed"><parent link="stem_link"/><child link="calyx_sepals_link"/></joint>',
        '  <link name="corolla_tube_link"><visual><geometry><mesh filename="model://jasmine_plant/meshes/parts/corolla_tubes.glb"/></geometry></visual></link>',
        '  <joint name="calyx_to_tube_joint" type="fixed"><parent link="calyx_sepals_link"/><child link="corolla_tube_link"/></joint>',
        '  <link name="bud_link"><visual><geometry><mesh filename="model://jasmine_plant/meshes/parts/buds.glb"/></geometry></visual></link>',
        '  <joint name="tube_to_bud_joint" type="fixed"><parent link="corolla_tube_link"/><child link="bud_link"/></joint>',
        '  <link name="flower_link"><visual><geometry><mesh filename="model://jasmine_plant/meshes/parts/flowers.glb"/></geometry></visual></link>',
        '  <joint name="tube_to_flower_joint" type="fixed"><parent link="corolla_tube_link"/><child link="flower_link"/></joint>',
    ]
    for b in attrs["buds"]:
        bx, by, bz = b["bud_center_xyz"]
        r, p, y = b["rpy"]
        bid = b["id"]
        lines.extend([
            f'  <link name="{bid}_frame"/>',
            f'  <joint name="{bid}_frame_joint" type="fixed"><origin xyz="{bx} {by} {bz}" rpy="{r} {p} {y}"/><parent link="bud_link"/><child link="{bid}_frame"/></joint>',
        ])
    for fl in attrs["flowers"]:
        fx, fy, fz = fl["bloom_center_xyz"]
        r, p, y = fl["rpy"]
        fid = fl["id"]
        lines.extend([
            f'  <link name="{fid}_frame"/>',
            f'  <joint name="{fid}_frame_joint" type="fixed"><origin xyz="{fx} {fy} {fz}" rpy="{r} {p} {y}"/><parent link="flower_link"/><child link="{fid}_frame"/></joint>',
        ])
    lines.append('</robot>')
    with open(os.path.join(urdf_dir, "jasmine_plant.urdf"), "w") as f:
        f.write("\n".join(lines) + "\n")


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Generate randomized/detachable 3D Jasminum sambac model for Gazebo.")
    p.add_argument("--config", default=DEFAULT_CONFIG, help="Path to plant_config.yaml")
    p.add_argument("--seed", type=int, default=None, help="Random seed for branches, leaves, buds, flowers")
    p.add_argument("--num-branches", type=int, default=None, help="Override number of primary branches")
    p.add_argument("--bud-break-force", type=float, default=None, help="Override minimal force (N) to detach buds")
    p.add_argument("--flower-break-force", type=float, default=None, help="Override minimal force (N) to detach flowers")
    p.add_argument("--branch-stiffness", type=float, default=None, help="Override branch joint spring stiffness (Nm/rad)")
    p.add_argument("--branch-damping", type=float, default=None, help="Override branch joint damping (Nms/rad)")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    with open(args.config, "r") as f:
        cfg = yaml.safe_load(f)

    if args.seed is not None:
        cfg["generation"]["seed"] = int(args.seed)
    if args.num_branches is not None:
        cfg["generation"]["num_primary_branches"] = int(args.num_branches)
    if args.bud_break_force is not None:
        cfg["detachment"]["bud_break_force_n"] = float(args.bud_break_force)
    if args.flower_break_force is not None:
        cfg["detachment"]["flower_break_force_n"] = float(args.flower_break_force)
    if args.branch_stiffness is not None:
        cfg["branch_compliance"]["spring_stiffness_nm_rad"] = float(args.branch_stiffness)
    if args.branch_damping is not None:
        cfg["branch_compliance"]["damping_nms_rad"] = float(args.branch_damping)

    seed = int(cfg["generation"]["seed"])
    rng = np.random.default_rng(seed)

    # Clean stale branch / pluckable GLBs from previous runs
    for sub in ("meshes/branches", "meshes/pluckables"):
        dpath = os.path.join(MODEL_DIR, sub)
        if os.path.isdir(dpath):
            shutil.rmtree(dpath)
        os.makedirs(dpath, exist_ok=True)

    pot_bucket = MeshBucket("pot")
    soil_bucket = MeshBucket("soil")
    stem_bucket = MeshBucket("stem")
    leaf_bucket = MeshBucket("leaf")
    calyx_bucket = MeshBucket("calyx_sepals")
    tube_bucket = MeshBucket("corolla_tube")
    bud_bucket = MeshBucket("bud")
    flower_bucket = MeshBucket("flower")

    attrs: Dict[str, Any] = {
        "species": "Jasminum sambac (Arabian Jasmine)",
        "generation_seed": seed,
        "config": cfg,
        "semantic_labels": SEMANTIC_LABELS,
        "pot": {},
        "soil": {},
        "branches": [],
        "stems": [],
        "leaves": [],
        "cymes": [],
        "buds": [],
        "flowers": [],
    }

    branch_meshes: List[Tuple[str, List[Tuple[MeshBucket, str]]]] = []
    pluckable_meshes: List[Tuple[str, List[Tuple[MeshBucket, str]]]] = []

    build_pot_and_soil(pot_bucket, soil_bucket, rng, attrs)
    build_plant_canopy(
        stem_bucket, leaf_bucket, calyx_bucket, tube_bucket, bud_bucket, flower_bucket,
        rng, cfg, attrs, branch_meshes, pluckable_meshes,
    )

    tex_map = {
        0: make_pot_textures(rng),
        1: make_soil_textures(rng),
        2: make_stem_textures(rng),
        3: make_leaf_textures(rng),
        4: make_calyx_textures(rng),
        5: make_petal_textures(rng, size=256),
        6: make_petal_textures(rng, size=64),  # compact textures for 60+ individual pluckable GLBs
    }

    mat_cfgs = {
        "pot": {"name": "pot", "tex_id": 0, "doubleSided": False},
        "soil": {"name": "soil", "tex_id": 1, "doubleSided": False},
        "stem": {"name": "stem", "tex_id": 2, "doubleSided": False},
        "leaf": {"name": "leaf", "tex_id": 3, "doubleSided": False},
        "calyx_sepals": {"name": "calyx_sepals", "tex_id": 4, "doubleSided": False},
        "corolla_tube": {"name": "corolla_tube", "tex_id": 5, "doubleSided": False, "emissiveFactor": [0.10, 0.12, 0.08]},
        "bud": {"name": "bud", "tex_id": 5, "doubleSided": False, "emissiveFactor": [0.14, 0.14, 0.13]},
        "flower": {"name": "flower", "tex_id": 5, "doubleSided": False, "emissiveFactor": [0.14, 0.14, 0.13]},
    }
    compact_mat_cfgs = {
        "calyx_sepals": {"name": "calyx_sepals", "tex_id": 4, "doubleSided": False},
        "corolla_tube": {"name": "corolla_tube", "tex_id": 6, "doubleSided": False, "emissiveFactor": [0.10, 0.12, 0.08]},
        "bud": {"name": "bud", "tex_id": 6, "doubleSided": False, "emissiveFactor": [0.14, 0.14, 0.13]},
        "flower": {"name": "flower", "tex_id": 6, "doubleSided": False, "emissiveFactor": [0.14, 0.14, 0.13]},
    }

    # 1. Combined GLB
    all_parts = [
        (pot_bucket, mat_cfgs["pot"]), (soil_bucket, mat_cfgs["soil"]),
        (stem_bucket, mat_cfgs["stem"]), (leaf_bucket, mat_cfgs["leaf"]),
        (calyx_bucket, mat_cfgs["calyx_sepals"]), (tube_bucket, mat_cfgs["corolla_tube"]),
        (bud_bucket, mat_cfgs["bud"]), (flower_bucket, mat_cfgs["flower"]),
    ]
    export_glb(os.path.join(MODEL_DIR, "meshes", "jasmine_plant.glb"), all_parts, tex_map, "jasmine_plant")

    # 2. Semantic Part GLBs
    for fname, b, mkey in [
        ("pot.glb", pot_bucket, "pot"), ("soil.glb", soil_bucket, "soil"),
        ("stems.glb", stem_bucket, "stem"), ("leaves.glb", leaf_bucket, "leaf"),
        ("calyx_sepals.glb", calyx_bucket, "calyx_sepals"), ("corolla_tubes.glb", tube_bucket, "corolla_tube"),
        ("buds.glb", bud_bucket, "bud"), ("flowers.glb", flower_bucket, "flower"),
    ]:
        export_glb(os.path.join(MODEL_DIR, "meshes", "parts", fname), [(b, mat_cfgs[mkey])], tex_map, mkey)

    # 3. Per-Branch Compliant GLBs
    for bfname, blist in branch_meshes:
        export_glb(
            os.path.join(MODEL_DIR, "meshes", "branches", bfname),
            [(b, mat_cfgs[mkey]) for b, mkey in blist],
            tex_map, bfname.replace(".glb", ""),
        )

    # 4. Individual Detachable Bud & Flower GLBs
    for pfname, plist in pluckable_meshes:
        export_glb(
            os.path.join(MODEL_DIR, "meshes", "pluckables", pfname),
            [(b, compact_mat_cfgs[mkey]) for b, mkey in plist],
            tex_map, pfname.replace(".glb", ""),
        )

    attrs["summary"] = {
        "branch_count": len(attrs["branches"]),
        "stem_count": len(attrs["stems"]),
        "leaf_count": len(attrs["leaves"]),
        "cyme_count": len(attrs["cymes"]),
        "bud_count": len(attrs["buds"]),
        "flower_count": len(attrs["flowers"]),
        "total_pluckable_count": len(attrs["buds"]) + len(attrs["flowers"]),
    }

    cfg_dir = os.path.join(MODEL_DIR, "config")
    with open(os.path.join(cfg_dir, "plant_attributes.json"), "w") as f:
        json.dump(attrs, f, indent=2)
    with open(os.path.join(cfg_dir, "plant_attributes.yaml"), "w") as f:
        yaml.safe_dump(attrs, f, sort_keys=False)

    write_model_sdf(cfg, attrs)
    write_urdf(attrs)

    print(f"[seed={seed}] Summary:", attrs["summary"])


if __name__ == "__main__":
    main()
