#!/usr/bin/env python3
"""Field-Planted Jasminum sambac Bush Model Builder for Pluckatron Farm.

Reuses botanical geometry primitives from `models/jasmine_plant/scripts/generate_jasmine_glb.py`
while optimizing meshes, PBR materials, and cluster compliance so full multi-row
Gazebo Harmonic UI plantations (25 to 150+ bushes) load fast and stay interactive.
"""

from __future__ import annotations

import io
import json
import math
import struct
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from PIL import Image

WS_ROOT = Path(__file__).resolve().parents[2]
JASMINE_SCRIPTS = WS_ROOT / "models" / "jasmine_plant" / "scripts"
if str(JASMINE_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(JASMINE_SCRIPTS))

from generate_jasmine_glb import (  # noqa: E402
    MeshBucket,
    SEMANTIC_LABELS,
    add_calyx_on_pluckable,
    add_double_sided_sheet,
    add_jasmine_bud,
    add_jasmine_flower,
    add_swept_tube,
    cubic_bezier,
    cubic_bezier_tangent,
    make_leaf_textures,
    normalize,
    pad4,
    rot_to_rpy,
    rotation_matrix_from_vectors,
    rvec,
)

STAGE_FLOWER_PROB = {
    "bud_heavy": 0.06,
    "harvest_ready": 0.14,
    "mixed": 0.34,
    "full_bloom": 0.62,
}


def export_compact_glb(
    out_path: Path,
    parts: List[Tuple[MeshBucket, Dict[str, Any]]],
    tex_map: Dict[int, Tuple[bytes, bytes, bytes]],
    node_name: str,
) -> None:
    """Write a compact glTF 2.0 GLB supporting both textured (leaf) and factor-only PBR materials."""
    bin_buf = bytearray()
    buffer_views: List[Dict[str, Any]] = []
    accessors: List[Dict[str, Any]] = []
    images_gltf: List[Dict[str, Any]] = []
    textures: List[Dict[str, Any]] = []
    materials: List[Dict[str, Any]] = []

    def append_bytes(raw: bytes, target: Optional[int] = None) -> int:
        while len(bin_buf) % 4 != 0:
            bin_buf.append(0)
        offset = len(bin_buf)
        bin_buf.extend(raw)
        bv: Dict[str, Any] = {"buffer": 0, "byteOffset": offset, "byteLength": len(raw)}
        if target is not None:
            bv["target"] = target
        bv_idx = len(buffer_views)
        buffer_views.append(bv)
        return bv_idx

    mat_index_by_key: Dict[str, int] = {}
    primitives: List[Dict[str, Any]] = []

    for bucket, mat_cfg in parts:
        if bucket.vert_count == 0:
            continue
        key = mat_cfg["name"]
        if key not in mat_index_by_key:
            pbr: Dict[str, Any] = {
                "metallicFactor": float(mat_cfg.get("metallic", 0.0)),
                "roughnessFactor": float(mat_cfg.get("roughness", 0.55)),
            }
            mat_dict: Dict[str, Any] = {
                "name": key,
                "doubleSided": mat_cfg.get("doubleSided", False),
                "pbrMetallicRoughness": pbr,
            }
            if "tex_id" in mat_cfg and mat_cfg["tex_id"] in tex_map:
                albedo_png, _, _ = tex_map[mat_cfg["tex_id"]]
                img_idx = len(images_gltf)
                images_gltf.append({"bufferView": append_bytes(albedo_png), "mimeType": "image/png"})
                tex_idx = len(textures)
                textures.append({"sampler": 0, "source": img_idx})
                pbr["baseColorTexture"] = {"index": tex_idx}
            else:
                pbr["baseColorFactor"] = mat_cfg.get("baseColorFactor", [1.0, 1.0, 1.0, 1.0])

            if "emissiveFactor" in mat_cfg:
                mat_dict["emissiveFactor"] = mat_cfg["emissiveFactor"]

            mat_index_by_key[key] = len(materials)
            materials.append(mat_dict)

        pos, norm, uv, idx = bucket.build()
        pos_acc = len(accessors)
        accessors.append({
            "bufferView": append_bytes(pos.tobytes(), 34962),
            "componentType": 5126,
            "count": len(pos),
            "type": "VEC3",
            "min": pos.min(axis=0).tolist(),
            "max": pos.max(axis=0).tolist(),
        })
        norm_acc = len(accessors)
        accessors.append({
            "bufferView": append_bytes(norm.tobytes(), 34962),
            "componentType": 5126,
            "count": len(norm),
            "type": "VEC3",
        })
        uv_acc = len(accessors)
        accessors.append({
            "bufferView": append_bytes(uv.tobytes(), 34962),
            "componentType": 5126,
            "count": len(uv),
            "type": "VEC2",
        })
        idx_acc = len(accessors)
        accessors.append({
            "bufferView": append_bytes(idx.tobytes(), 34963),
            "componentType": 5125,
            "count": len(idx),
            "type": "SCALAR",
        })
        primitives.append({
            "attributes": {"POSITION": pos_acc, "NORMAL": norm_acc, "TEXCOORD_0": uv_acc},
            "indices": idx_acc,
            "material": mat_index_by_key[key],
            "mode": 4,
        })

    while len(bin_buf) % 4 != 0:
        bin_buf.append(0)

    gltf: Dict[str, Any] = {
        "asset": {"version": "2.0", "generator": "jasmine_bush_builder.py"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0, "name": node_name}],
        "meshes": [{"name": f"{node_name}_mesh", "primitives": primitives}],
        "materials": materials,
        "bufferViews": buffer_views,
        "accessors": accessors,
        "buffers": [{"byteLength": len(bin_buf)}],
    }
    if images_gltf:
        gltf["samplers"] = [{"magFilter": 9729, "minFilter": 9987, "wrapS": 10497, "wrapT": 10497}]
        gltf["images"] = images_gltf
        gltf["textures"] = textures

    json_bytes = pad4(json.dumps(gltf, separators=(",", ":")).encode("utf-8"), fill=b" ")
    total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_buf)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, total_len))
        f.write(struct.pack("<II", len(json_bytes), 0x4E4F534A))
        f.write(json_bytes)
        f.write(struct.pack("<II", len(bin_buf), 0x004E4942))
        f.write(bin_buf)


def _downscale_tex_tuple(tex: Tuple[bytes, bytes, bytes], size: int) -> Tuple[bytes, bytes, bytes]:
    out = []
    for raw in tex:
        im = Image.open(io.BytesIO(raw)).resize((size, size), Image.Resampling.BILINEAR)
        buf = io.BytesIO()
        im.save(buf, format="PNG", optimize=True)
        out.append(buf.getvalue())
    return out[0], out[1], out[2]


def _add_fast_leaf(
    leaf_bucket: MeshBucket,
    stem_bucket: MeshBucket,
    branch_root: np.ndarray,
    origin: np.ndarray,
    forward_dir: np.ndarray,
    up_hint: np.ndarray,
    length: float,
    width: float,
    roll_angle: float,
    pitch_angle: float,
    droop: float,
) -> None:
    """Lightweight 4x6 ovate jasmine leaf (~6x fewer triangles than tabletop model)."""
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

    pet_len = min(0.007, 0.12 * length)
    blade_base = origin + f_p * pet_len + u_rot * 0.0014

    nu, nv = 4, 6
    verts, uvs = [], []
    for iv in range(nv):
        v = iv / (nv - 1)
        if v < 0.36:
            w_env = math.sin((v / 0.36) * (math.pi / 2.0)) ** 0.72
        else:
            w_env = (math.cos(((v - 0.36) / 0.64) * (math.pi / 2.0))) ** 0.85
        z_arch = length * (0.10 * math.sin(v * math.pi) - droop * (v ** 2.0))
        y_pos = v * length
        for iu in range(nu):
            u_norm = iu / (nu - 1)
            s = (u_norm - 0.5) * 2.0
            x_pos = s * (0.5 * width) * w_env
            z_fold = 0.06 * width * abs(s) * w_env
            verts.append(blade_base + (R_leaf @ np.array([x_pos, y_pos, z_arch + z_fold], dtype=np.float32)))
            uvs.append([u_norm, v])

    tris = []
    for iv in range(nv - 1):
        for iu in range(nu - 1):
            a, b = iv * nu + iu, (iv + 1) * nu + iu
            c, d_i = (iv + 1) * nu + (iu + 1), iv * nu + (iu + 1)
            tris.extend([a, b, c, a, c, d_i])

    add_double_sided_sheet(
        [MeshBucket("_")], np.array(verts, dtype=np.float32), np.array(uvs, dtype=np.float32),
        np.array(tris, dtype=np.uint32), half_thickness=0.0002,
        local_transform=(leaf_bucket, branch_root, None),
    )


def _add_fast_bud_or_flower(
    kind: str,
    b_calyx: MeshBucket,
    b_tube: MeshBucket,
    b_petal: MeshBucket,
    branch_root: np.ndarray,
    calyx_base: np.ndarray,
    sub_dir: np.ndarray,
    scale: float,
    rng: np.random.Generator,
) -> None:
    """Compact bud or flower geometry using shared botanical helpers."""
    tmp_attrs: Dict[str, Any] = {"buds": [], "flowers": []}
    tmp_meshes: List[Tuple[str, List[Tuple[MeshBucket, str]]]] = []
    R_item = rotation_matrix_from_vectors(np.array([0.0, 0.0, 1.0]), sub_dir)
    if kind == "flower":
        add_jasmine_flower(
            MeshBucket("c"), b_calyx, MeshBucket("t"), MeshBucket("f"),
            branch_root, "b", calyx_base - sub_dir * 0.008, calyx_base,
            sub_dir, scale, rng, "s", "c", tmp_attrs, tmp_meshes,
        )
    else:
        add_jasmine_bud(
            MeshBucket("c"), b_calyx, MeshBucket("t"), MeshBucket("b"),
            branch_root, "b", calyx_base - sub_dir * 0.008, calyx_base,
            sub_dir, scale, "s", "c", tmp_attrs, tmp_meshes,
        )
    _, layers = tmp_meshes[0]
    for lb, mkey in layers:
        pos, norm, uv, idx = lb.build()
        pos_w = (pos @ R_item.T) + calyx_base[None, :]
        norm_w = norm @ R_item.T
        target = {"calyx_sepals": b_calyx, "corolla_tube": b_tube, "bud": b_petal, "flower": b_petal}[mkey]
        target.add_transformed(pos_w, norm_w, uv, idx, branch_root, None)


def ensure_pluckable_archetypes(field_root: Path, seed: int = 42) -> Dict[str, str]:
    """Build compact shared bud and flower archetype GLBs (factor-only PBR, ~30KB each)."""
    arch_dir = field_root / "archetypes" / "meshes"
    arch_dir.mkdir(parents=True, exist_ok=True)
    (field_root / "archetypes" / "model.config").write_text(
        '<?xml version="1.0"?>\n<model><name>archetypes</name><version>1.0</version>'
        '<description>Shared bud and flower archetype meshes.</description></model>\n',
        encoding="utf-8",
    )

    mat_cfgs = {
        "calyx_sepals": {"name": "calyx_sepals", "baseColorFactor": [0.32, 0.56, 0.18, 1.0], "roughness": 0.55},
        "corolla_tube": {"name": "corolla_tube", "baseColorFactor": [0.90, 0.94, 0.84, 1.0], "roughness": 0.48, "emissiveFactor": [0.10, 0.12, 0.08]},
        "bud": {"name": "bud", "baseColorFactor": [0.97, 0.97, 0.94, 1.0], "roughness": 0.45, "emissiveFactor": [0.14, 0.14, 0.13]},
        "flower": {"name": "flower", "baseColorFactor": [0.98, 0.98, 0.95, 1.0], "roughness": 0.45, "emissiveFactor": [0.14, 0.14, 0.13]},
    }
    rng = np.random.default_rng(seed + 901)
    dummy_attrs: Dict[str, Any] = {"buds": [], "flowers": []}
    dummy_meshes: List[Tuple[str, List[Tuple[MeshBucket, str]]]] = []

    add_jasmine_bud(
        MeshBucket("c"), MeshBucket("bc"), MeshBucket("t"), MeshBucket("b"),
        np.zeros(3), "b_link", np.array([0.0, 0.0, -0.01]), np.zeros(3),
        np.array([0.0, 0.0, 1.0]), 1.12, "s", "c", dummy_attrs, dummy_meshes,
    )
    export_compact_glb(arch_dir / "bud_archetype.glb", [(b, mat_cfgs[k]) for b, k in dummy_meshes[0][1]], {}, "bud_archetype")

    dummy_meshes.clear()
    add_jasmine_flower(
        MeshBucket("c"), MeshBucket("bc"), MeshBucket("t"), MeshBucket("f"),
        np.zeros(3), "b_link", np.array([0.0, 0.0, -0.01]), np.zeros(3),
        np.array([0.0, 0.0, 1.0]), 1.08, rng, "s", "c", dummy_attrs, dummy_meshes,
    )
    export_compact_glb(arch_dir / "flower_archetype.glb", [(b, mat_cfgs[k]) for b, k in dummy_meshes[0][1]], {}, "flower_archetype")

    return {
        "bud": "model://archetypes/meshes/bud_archetype.glb",
        "flower": "model://archetypes/meshes/flower_archetype.glb",
    }


def build_field_jasmine_variant(
    variant_dir: Path,
    variant_name: str,
    seed: int,
    height_m: float,
    canopy_width_m: float,
    canopy_depth_m: float,
    branch_count: int,
    branch_length_scale: float,
    leaf_density: float,
    bud_density: float,
    flower_density: float,
    flower_stage: str,
    physics_cfg: Dict[str, Any],
    archetypes: Dict[str, str],
    with_breakables: bool,
    plant_label_name: Optional[str] = None,
    semantic_labels: bool = False,
) -> Dict[str, Any]:
    """Build a lightweight, high-FPS field Jasminum sambac variant grouped into 4 sway clusters."""
    variant_dir.mkdir(parents=True, exist_ok=True)
    meshes_dir = variant_dir / "meshes"
    meshes_dir.mkdir(parents=True, exist_ok=True)

    rng = np.random.default_rng(seed)
    n_canes = max(6, int(branch_count))
    n_clusters = 4
    rx_scale = (canopy_width_m * 0.5) / 0.425
    ry_scale = (canopy_depth_m * 0.5) / 0.425
    h_scale = height_m / 0.85

    base_f_prob = STAGE_FLOWER_PROB.get(flower_stage, 0.14)
    flower_prob = float(np.clip(base_f_prob * flower_density, 0.02, 0.80))

    # Only 1 compact 128x128 leaf albedo texture per cluster GLB; stems/petals use PBR factors!
    tex_map = {2: _downscale_tex_tuple(make_leaf_textures(rng), 128)}
    mat_cfgs = {
        "woody_stem": {"name": "woody_stem", "baseColorFactor": [0.44, 0.36, 0.25, 1.0], "roughness": 0.86},
        "stem": {"name": "stem", "baseColorFactor": [0.22, 0.44, 0.13, 1.0], "roughness": 0.58},
        "leaf": {"name": "leaf", "tex_id": 2, "roughness": 0.34, "doubleSided": False},
        "calyx_sepals": {"name": "calyx_sepals", "baseColorFactor": [0.32, 0.56, 0.18, 1.0], "roughness": 0.55},
        "corolla_tube": {"name": "corolla_tube", "baseColorFactor": [0.90, 0.94, 0.84, 1.0], "roughness": 0.48, "emissiveFactor": [0.10, 0.12, 0.08]},
        "bud": {"name": "bud", "baseColorFactor": [0.97, 0.97, 0.94, 1.0], "roughness": 0.45, "emissiveFactor": [0.14, 0.14, 0.13]},
        "flower": {"name": "flower", "baseColorFactor": [0.98, 0.98, 0.95, 1.0], "roughness": 0.45, "emissiveFactor": [0.14, 0.14, 0.13]},
    }

    clusters_meta: List[Dict[str, Any]] = []
    detach_candidates: List[Dict[str, Any]] = []
    total_buds = 0
    total_flowers = 0
    total_leaves = 0

    az_offset = float(rng.uniform(0.0, 2.0 * math.pi))
    canes_by_cluster: List[List[int]] = [[] for _ in range(n_clusters)]
    for ci in range(n_canes):
        canes_by_cluster[ci % n_clusters].append(ci)

    for cl_idx, cane_indices in enumerate(canes_by_cluster):
        cl_az_mid = az_offset + (2.0 * math.pi * cl_idx) / n_clusters
        cl_root = np.array([0.025 * math.cos(cl_az_mid), 0.025 * math.sin(cl_az_mid), -0.012], dtype=np.float64)
        cl_link = f"cluster_{cl_idx + 1:02d}_link"

        b_woody = MeshBucket("woody_stem")
        b_stem = MeshBucket("stem")
        b_leaf = MeshBucket("leaf")
        b_calyx = MeshBucket("calyx_sepals")
        b_tube = MeshBucket("corolla_tube")
        b_bud = MeshBucket("bud")
        b_flower = MeshBucket("flower")

        cane_tips: List[np.ndarray] = []

        for bi in cane_indices:
            is_inner = bi < max(2, n_canes // 3)
            az = az_offset + (2.0 * math.pi * bi) / n_canes + float(rng.uniform(-0.22, 0.22))
            if is_inner:
                r_root = float(rng.uniform(0.008, 0.036))
                b_h = float(rng.uniform(0.74, 0.88)) * h_scale * branch_length_scale
                lean = float(rng.uniform(0.14, 0.25)) * branch_length_scale
            else:
                r_root = float(rng.uniform(0.024, 0.072))
                b_h = float(rng.uniform(0.58, 0.80)) * h_scale * branch_length_scale
                lean = float(rng.uniform(0.25, 0.40)) * branch_length_scale
            b_h = min(b_h, height_m * 1.03)

            p0 = np.array([r_root * math.cos(az), r_root * math.sin(az), -0.012], dtype=np.float64)
            out_dir = np.array([math.cos(az) * rx_scale, math.sin(az) * ry_scale, 0.0])
            p1 = p0 + out_dir * (0.28 * lean) + np.array([0.0, 0.0, 0.34 * b_h])
            p2 = p0 + out_dir * (0.78 * lean) + np.array([0.0, 0.0, 0.74 * b_h])
            p3 = p0 + out_dir * (1.00 * lean) + np.array([0.0, 0.0, b_h])
            cane_tips.append(p3)

            ts = np.linspace(0.0, 1.0, 11)
            pts = cubic_bezier(p0, p1, p2, p3, ts)
            tans = cubic_bezier_tangent(p0, p1, p2, p3, ts)

            split_idx = 4
            add_swept_tube(
                [MeshBucket("_")], pts[:split_idx + 1], np.linspace(0.0082, 0.0050, split_idx + 1),
                radial_segs=5, cap_end=False, local_transform=(b_woody, cl_root, None),
            )
            add_swept_tube(
                [MeshBucket("_")], pts[split_idx:], np.linspace(0.0050, 0.0020, len(ts) - split_idx),
                radial_segs=5, cap_end=False, local_transform=(b_stem, cl_root, None),
            )

            base_nodes = [4, 6, 8, 9]
            if leaf_density > 1.15:
                base_nodes = [3, 5, 7, 8, 9]
            elif leaf_density < 0.75:
                base_nodes = [5, 7, 9]

            for k_idx, ni in enumerate(base_nodes):
                pos_n = pts[ni]
                pair_az = az + (math.pi / 2.0) * (k_idx % 2) + float(rng.uniform(-0.25, 0.25))
                side = normalize(np.array([math.cos(pair_az), math.sin(pair_az), 0.0]))
                for sgn in (-1.0, 1.0):
                    leaf_dir = normalize(sgn * side * 0.90 + normalize(out_dir) * 0.30 + np.array([0.0, 0.0, float(rng.uniform(-0.10, 0.26))]))
                    llen = float(rng.uniform(0.068, 0.095)) * (1.05 - 0.14 * (k_idx / max(len(base_nodes), 1)))
                    _add_fast_leaf(
                        b_leaf, b_stem, cl_root, pos_n, leaf_dir, np.array([0.0, 0.0, 1.0]),
                        llen, llen * float(rng.uniform(0.60, 0.70)),
                        float(rng.uniform(-0.4, 0.4)), float(rng.uniform(-0.2, 0.22)), float(rng.uniform(0.14, 0.24)),
                    )
                    total_leaves += 1

                if ni >= 4 and rng.random() < min(0.96, 0.85 * leaf_density):
                    sub_az = az + (0.68 if k_idx % 2 == 0 else -0.68) + float(rng.uniform(-0.3, 0.3))
                    sub_out = np.array([math.cos(sub_az) * rx_scale, math.sin(sub_az) * ry_scale, 0.0])
                    sub_len = float(rng.uniform(0.16, 0.26)) * branch_length_scale
                    sp0 = pos_n
                    sp1 = sp0 + sub_out * (0.45 * sub_len) + np.array([0.0, 0.0, 0.25 * sub_len])
                    sp2 = sp0 + sub_out * (0.85 * sub_len) + np.array([0.0, 0.0, 0.65 * sub_len])
                    sp3 = sp0 + sub_out * sub_len + np.array([0.0, 0.0, 0.85 * sub_len])
                    spts = cubic_bezier(sp0, sp1, sp2, sp3, np.linspace(0.0, 1.0, 5))
                    stans = cubic_bezier_tangent(sp0, sp1, sp2, sp3, np.linspace(0.0, 1.0, 5))
                    add_swept_tube(
                        [MeshBucket("_")], spts, np.linspace(0.0026, 0.0012, 5),
                        radial_segs=4, cap_end=False, local_transform=(b_stem, cl_root, None),
                    )
                    for sk_idx, sni in enumerate([1, 2, 3]):
                        sp_az = sub_az + (math.pi / 2.0) * (sk_idx % 2)
                        sside = normalize(np.array([math.cos(sp_az), math.sin(sp_az), 0.0]))
                        for sgn in (-1.0, 1.0):
                            ld = normalize(sgn * sside * 0.88 + normalize(sub_out) * 0.32 + np.array([0.0, 0.0, float(rng.uniform(-0.08, 0.22))]))
                            ll = float(rng.uniform(0.056, 0.078))
                            _add_fast_leaf(
                                b_leaf, b_stem, cl_root, spts[sni], ld, np.array([0.0, 0.0, 1.0]),
                                ll, ll * float(rng.uniform(0.58, 0.66)),
                                float(rng.uniform(-0.35, 0.35)), float(rng.uniform(-0.18, 0.2)), float(rng.uniform(0.14, 0.24)),
                            )
                            total_leaves += 1
                    if rng.random() < 0.85:
                        nb, nf = _populate_cyme(
                            b_stem, b_calyx, b_tube, b_bud, b_flower, cl_root, cl_link,
                            spts[-1], stans[-1], rng, bud_density, flower_prob,
                            detach_candidates, allow_detachable=with_breakables,
                        )
                        total_buds += nb
                        total_flowers += nf

            nb, nf = _populate_cyme(
                b_stem, b_calyx, b_tube, b_bud, b_flower, cl_root, cl_link,
                pts[-1], tans[-1], rng, bud_density, flower_prob,
                detach_candidates, allow_detachable=with_breakables,
            )
            total_buds += nb
            total_flowers += nf

        mesh_rel = f"meshes/cluster_{cl_idx + 1:02d}.glb"
        parts = [
            (b_woody, mat_cfgs["woody_stem"]),
            (b_stem, mat_cfgs["stem"]),
            (b_leaf, mat_cfgs["leaf"]),
            (b_calyx, mat_cfgs["calyx_sepals"]),
            (b_tube, mat_cfgs["corolla_tube"]),
            (b_bud, mat_cfgs["bud"]),
            (b_flower, mat_cfgs["flower"]),
        ]
        export_compact_glb(variant_dir / mesh_rel, parts, tex_map, f"{variant_name}_cl{cl_idx + 1:02d}")

        avg_tip = np.mean(cane_tips, axis=0)
        col_vec = avg_tip - cl_root
        col_len = float(np.linalg.norm(col_vec))
        R_col = rotation_matrix_from_vectors(np.array([0.0, 0.0, 1.0]), col_vec / max(col_len, 1e-5))
        clusters_meta.append({
            "id": f"cluster_{cl_idx + 1:02d}",
            "link_name": cl_link,
            "mesh_rel": mesh_rel,
            "root_xyz": rvec(cl_root),
            "col_center_xyz": rvec(0.5 * col_vec),
            "col_rpy": rot_to_rpy(R_col),
            "col_len": round(col_len * 0.85, 4),
        })

    max_det = int(physics_cfg.get("max_detachable_per_plant", 10))
    selected_detach: List[Dict[str, Any]] = []
    unselected: List[Dict[str, Any]] = []
    if with_breakables and detach_candidates:
        ordered = sorted(detach_candidates, key=lambda c: c["world_z"], reverse=True)
        selected_detach = ordered[:max_det]
        unselected = ordered[max_det:]
    else:
        unselected = detach_candidates

    stiff = float(physics_cfg.get("branch_stiffness_nm_rad", 0.95)) * 2.4
    damp = float(physics_cfg.get("branch_damping_nms_rad", 0.22)) * 2.4
    lim = float(physics_cfg.get("branch_joint_limit_rad", 0.38))
    bmass = float(physics_cfg.get("branch_mass_kg", 0.068)) * 2.5
    enable_col = bool(physics_cfg.get("enable_branch_collision", True))
    col_rad = float(physics_cfg.get("branch_collision_radius_m", 0.08))
    wind_b = "true" if physics_cfg.get("enable_wind", True) else "false"

    det = physics_cfg.get("detachment", {})
    bud_m = float(det.get("bud_mass_kg", 0.0025))
    fl_m = float(det.get("flower_mass_kg", 0.0035))
    req_pinch = "true" if det.get("require_pinch", False) else "false"
    hold_ms = float(det.get("min_hold_ms", 15.0))
    grace_s = float(det.get("startup_grace_s", 1.5))

    uri_prefix = f"model://{variant_name}"
    topic_ns = plant_label_name or variant_name

    def _lbl_xml(label_val: int) -> List[str]:
        if not semantic_labels:
            return []
        return [
            '        <plugin filename="gz-sim-label-system" name="gz::sim::systems::Label">',
            f'          <label>{label_val}</label>',
            '        </plugin>',
        ]

    lines = [
        '<?xml version="1.0"?>',
        '<sdf version="1.9">',
        f'  <model name="{variant_name}">',
        '    <static>false</static>',
        '    <link name="root_link">',
        '      <inertial>',
        '        <pose>0 0 0.04 0 0 0</pose>',
        '        <mass>1.5</mass>',
        '        <inertia><ixx>0.005</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.005</iyy><iyz>0</iyz><izz>0.005</izz></inertia>',
        '      </inertial>',
        '      <collision name="root_collar_collision">',
        '        <pose>0 0 0.05 0 0 0</pose>',
        '        <geometry><cylinder><radius>0.085</radius><length>0.12</length></cylinder></geometry>',
        '        <surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface>',
        '      </collision>',
        '    </link>',
        '    <joint name="root_fixed_to_world" type="fixed">',
        '      <parent>world</parent>',
        '      <child>root_link</child>',
        '    </joint>',
        '',
    ]

    unselected_by_cluster: Dict[str, List[Dict[str, Any]]] = {}
    for item in unselected:
        unselected_by_cluster.setdefault(item["branch_link"], []).append(item)

    for cl in clusters_meta:
        cid = cl["id"]
        lname = cl["link_name"]
        rx, ry, rz = cl["root_xyz"]
        pitch_link = f"{cid}_sway_intermediate_link"
        lines.extend([
            f'    <link name="{pitch_link}">',
            f'      <pose relative_to="root_link">{rx} {ry} {rz} 0 0 0</pose>',
            '      <inertial><mass>0.01</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>',
            '    </link>',
            f'    <joint name="{cid}_sway_x_joint" type="revolute">',
            '      <parent>root_link</parent>',
            f'      <child>{pitch_link}</child>',
            '      <axis>',
            '        <xyz>1 0 0</xyz>',
            f'        <limit><lower>{-lim}</lower><upper>{lim}</upper><effort>12.0</effort><velocity>5.0</velocity></limit>',
            f'        <dynamics><spring_reference>0.0</spring_reference><spring_stiffness>{stiff}</spring_stiffness><damping>{damp}</damping></dynamics>',
            '      </axis>',
            '    </joint>',
            f'    <link name="{lname}">',
            f'      <pose relative_to="{pitch_link}">0 0 0 0 0 0</pose>',
            f'      <enable_wind>{wind_b}</enable_wind>',
            '      <inertial>',
            f'        <pose>{cl["col_center_xyz"][0]} {cl["col_center_xyz"][1]} {cl["col_center_xyz"][2]} 0 0 0</pose>',
            f'        <mass>{bmass}</mass>',
            '        <inertia><ixx>0.004</ixx><iyy>0.004</iyy><izz>0.001</izz></inertia>',
            '      </inertial>',
        ])
        if enable_col:
            cx, cy, cz = cl["col_center_xyz"]
            cr, cp, cyaw = cl["col_rpy"]
            lines.extend([
                f'      <collision name="{cid}_collision">',
                f'        <pose>{cx} {cy} {cz} {cr} {cp} {cyaw}</pose>',
                f'        <geometry><cylinder><radius>{col_rad}</radius><length>{cl["col_len"]}</length></cylinder></geometry>',
                '        <surface><friction><ode><mu>0.75</mu><mu2>0.75</mu2></ode></friction></surface>',
                '      </collision>',
            ])
        lines.extend([
            f'      <visual name="{cid}_visual">',
            f'        <geometry><mesh><uri>{uri_prefix}/{cl["mesh_rel"]}</uri></mesh></geometry>',
            *_lbl_xml(SEMANTIC_LABELS["leaf"]),
            '      </visual>',
        ])
        for uidx, uitem in enumerate(unselected_by_cluster.get(lname, [])):
            ux, uy, uz = uitem["calyx_local_xyz"]
            ur, up, uyaw = uitem["rpy"]
            sc = uitem["scale"]
            auri = archetypes[uitem["type"]]
            lbl = SEMANTIC_LABELS["bud"] if uitem["type"] == "bud" else SEMANTIC_LABELS["flower"]
            lines.extend([
                f'      <visual name="{cid}_tip_{uidx:02d}_visual">',
                f'        <pose>{ux} {uy} {uz} {ur} {up} {uyaw}</pose>',
                f'        <geometry><mesh><uri>{auri}</uri><scale>{sc} {sc} {sc}</scale></mesh></geometry>',
                *_lbl_xml(lbl),
                '      </visual>',
            ])
        lines.extend([
            '    </link>',
            f'    <joint name="{cid}_sway_y_joint" type="revolute">',
            f'      <parent>{pitch_link}</parent>',
            f'      <child>{lname}</child>',
            '      <axis>',
            '        <xyz>0 1 0</xyz>',
            f'        <limit><lower>{-lim}</lower><upper>{lim}</upper><effort>12.0</effort><velocity>5.0</velocity></limit>',
            f'        <dynamics><spring_reference>0.0</spring_reference><spring_stiffness>{stiff}</spring_stiffness><damping>{damp}</damping></dynamics>',
            '      </axis>',
            '    </joint>',
            '',
        ])

    bud_cnt, fl_cnt = 0, 0
    for item in selected_detach:
        is_bud = item["type"] == "bud"
        if is_bud:
            bud_cnt += 1
            iid = f"bud_{bud_cnt:02d}"
            mass = bud_m
            c_rad, c_len = 0.008, 0.028
            bf = float(det.get("bud_break_force_n", 1.50))
            bt = float(det.get("bud_break_torque_nm", 0.030))
            yf = float(det.get("bud_plastic_yield_n", 0.35))
            fi = float(det.get("bud_fracture_impulse_ns", 0.035))
            sem_lbl = SEMANTIC_LABELS["bud"]
        else:
            fl_cnt += 1
            iid = f"flower_{fl_cnt:02d}"
            mass = fl_m
            c_rad, c_len = 0.016, 0.022
            bf = float(det.get("flower_break_force_n", 0.70))
            bt = float(det.get("flower_break_torque_nm", 0.020))
            yf = float(det.get("flower_plastic_yield_n", 0.20))
            fi = float(det.get("flower_fracture_impulse_ns", 0.020))
            sem_lbl = SEMANTIC_LABELS["flower"]

        p_branch = item["branch_link"]
        lx, ly, lz = item["calyx_local_xyz"]
        rr, rp, ry = item["rpy"]
        sc = item["scale"]
        auri = archetypes[item["type"]]
        anchor_link = f"{iid}_anchor_link"
        ft_joint = f"{iid}_ft_joint"
        child_link = f"{iid}_link"

        lines.extend([
            f'    <link name="{anchor_link}">',
            f'      <pose relative_to="{p_branch}">{lx} {ly} {lz} {rr} {rp} {ry}</pose>',
            '      <inertial><mass>0.001</mass><inertia><ixx>2e-6</ixx><iyy>2e-6</iyy><izz>2e-6</izz></inertia></inertial>',
            '    </link>',
            f'    <joint name="{ft_joint}" type="fixed">',
            f'      <parent>{p_branch}</parent>',
            f'      <child>{anchor_link}</child>',
            '    </joint>',
            f'    <link name="{child_link}">',
            f'      <pose relative_to="{anchor_link}">0 0 0 0 0 0</pose>',
            f'      <enable_wind>{wind_b}</enable_wind>',
            '      <inertial>',
            f'        <pose>0 0 {round(0.45 * c_len, 5)} 0 0 0</pose>',
            f'        <mass>{mass}</mass>',
            '        <inertia><ixx>5e-6</ixx><iyy>5e-6</iyy><izz>5e-6</izz></inertia>',
            '      </inertial>',
            f'      <collision name="{iid}_collision">',
            f'        <pose>0 0 {round(0.45 * c_len, 5)} 0 0 0</pose>',
            f'        <geometry><cylinder><radius>{c_rad}</radius><length>{c_len}</length></cylinder></geometry>',
            '        <surface>',
            '          <contact><ode><kp>2600.0</kp><kd>22.0</kd><min_depth>0.0002</min_depth><soft_cfm>0.0035</soft_cfm><soft_erp>0.18</soft_erp></ode></contact>',
            '          <friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction>',
            '        </surface>',
            '      </collision>',
            f'      <visual name="{iid}_visual">',
            f'        <geometry><mesh><uri>{auri}</uri><scale>{sc} {sc} {sc}</scale></mesh></geometry>',
            *_lbl_xml(sem_lbl),
            '      </visual>',
            '    </link>',
            '    <plugin filename="libjasmine_breakable_joint_system.so" name="jasmine_gz_plugins::BreakableJointSystem">',
            f'      <anchor_link>{anchor_link}</anchor_link>',
            f'      <child_link>{child_link}</child_link>',
            f'      <ft_joint>{ft_joint}</ft_joint>',
            f'      <item_id>{iid}</item_id>',
            f'      <item_type>{item["type"]}</item_type>',
            f'      <break_force_n>{bf}</break_force_n>',
            f'      <break_torque_nm>{bt}</break_torque_nm>',
            f'      <plastic_yield_n>{yf}</plastic_yield_n>',
            f'      <fracture_impulse_ns>{fi}</fracture_impulse_ns>',
            f'      <min_hold_ms>{hold_ms}</min_hold_ms>',
            f'      <startup_grace_s>{grace_s}</startup_grace_s>',
            f'      <require_pinch>{req_pinch}</require_pinch>',
            f'      <detach_topic>/jasmine_farm/{topic_ns}/detach/{iid}</detach_topic>',
            '      <status_topic>/jasmine_farm/detached_events</status_topic>',
            '      <pinch_topic>/jasmine_farm/pinch_state</pinch_topic>',
            '    </plugin>',
            f'    <frame name="{iid}_frame" attached_to="{child_link}"><pose>0 0 {round(0.55 * c_len, 5)} 0 0 0</pose></frame>',
            '',
        ])

    lines.extend(['  </model>', '</sdf>'])
    (variant_dir / "model.sdf").write_text("\n".join(lines) + "\n", encoding="utf-8")

    cfg_xml = f"""<?xml version="1.0"?>
<model>
  <name>{variant_name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>Pluckatron Robotics</name></author>
  <description>Field-planted Jasminum sambac bush variant ({variant_name}).</description>
</model>
"""
    (variant_dir / "model.config").write_text(cfg_xml, encoding="utf-8")

    return {
        "variant_name": variant_name,
        "seed": seed,
        "height_m": round(height_m, 4),
        "canopy_width_m": round(canopy_width_m, 4),
        "canopy_depth_m": round(canopy_depth_m, 4),
        "branch_count": n_canes,
        "cluster_count": n_clusters,
        "leaf_count": total_leaves,
        "bud_count": total_buds,
        "flower_count": total_flowers,
        "detachable_count": len(selected_detach),
        "physics_mode": "all_breakable" if with_breakables else "compliant_branches",
    }


def _populate_cyme(
    b_stem: MeshBucket,
    b_calyx: MeshBucket,
    b_tube: MeshBucket,
    b_bud: MeshBucket,
    b_flower: MeshBucket,
    cl_root: np.ndarray,
    cl_link: str,
    tip_pos: np.ndarray,
    tip_dir: np.ndarray,
    rng: np.random.Generator,
    bud_density: float,
    flower_prob: float,
    detach_candidates: List[Dict[str, Any]],
    allow_detachable: bool,
) -> Tuple[int, int]:
    d = tip_dir / np.linalg.norm(tip_dir)
    R = rotation_matrix_from_vectors(np.array([0.0, 0.0, 1.0]), d)
    n_lat = max(2, int(round(rng.integers(3, 5) * bud_density)))
    specs: List[Tuple[np.ndarray, str, float]] = [
        (d, "flower" if rng.random() < (0.18 + flower_prob * 0.7) else "bud", float(rng.uniform(1.02, 1.20)))
    ]
    az0 = float(rng.uniform(0.0, 2.0 * math.pi))
    for i in range(n_lat):
        az = az0 + (2.0 * math.pi * i) / n_lat + float(rng.uniform(-0.28, 0.28))
        spread = float(rng.uniform(0.32, 0.60))
        lat_dir = normalize(R @ np.array([spread * math.cos(az), spread * math.sin(az), 0.88]))
        kind = "flower" if rng.random() < flower_prob else "bud"
        specs.append((lat_dir, kind, float(rng.uniform(0.85, 1.12))))

    nb, nf = 0, 0
    for idx_s, (sub_dir, kind, sc) in enumerate(specs):
        ped_len = float(rng.uniform(0.012, 0.019)) * (1.12 if idx_s == 0 else 1.0)
        p0 = tip_pos
        p1 = tip_pos + d * (0.4 * ped_len) + sub_dir * (0.2 * ped_len)
        p2 = tip_pos + sub_dir * (0.75 * ped_len)
        p3 = tip_pos + sub_dir * ped_len
        ped_pts = cubic_bezier(p0, p1, p2, p3, np.linspace(0.0, 1.0, 3))
        add_swept_tube(
            [MeshBucket("_")], ped_pts, np.linspace(0.0010, 0.0008, 3),
            radial_segs=4, cap_end=False, local_transform=(b_stem, cl_root, None),
        )
        if kind == "flower":
            nf += 1
        else:
            nb += 1

        if allow_detachable and idx_s == 0:
            R_item = rotation_matrix_from_vectors(np.array([0.0, 0.0, 1.0]), sub_dir)
            detach_candidates.append({
                "type": kind,
                "branch_link": cl_link,
                "calyx_local_xyz": rvec(p3 - cl_root),
                "rpy": rot_to_rpy(R_item),
                "scale": round(sc, 4),
                "world_z": float(p3[2]),
            })
        else:
            _add_fast_bud_or_flower(
                kind, b_calyx, b_tube, b_flower if kind == "flower" else b_bud,
                cl_root, p3, sub_dir, sc, rng,
            )
    return nb, nf
