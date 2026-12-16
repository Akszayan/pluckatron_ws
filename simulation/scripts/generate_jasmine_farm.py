#!/usr/bin/env python3
"""Procedural Jasmine Agricultural Farm Generator for Pluckatron Robotics.

Reads `simulation/config/jasmine_farm.yaml`, validates parameters, computes farm
geometry & coordinates, builds terrain, sparse vegetation, peripheral trees, and
reusable field-planted jasmine bush models, and generates the complete Gazebo
Harmonic world (`simulation/worlds/jasmine_farm.sdf`) + manifest.
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import yaml

WS_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from jasmine_bush_builder import (  # noqa: E402
    build_field_jasmine_variant,
    ensure_pluckable_archetypes,
)
from terrain_builder import TerrainField, build_farm_terrain  # noqa: E402
from vegetation_builder import ensure_vegetation_models  # noqa: E402


DEFAULT_CONFIG = WS_ROOT / "simulation" / "config" / "jasmine_farm.yaml"
DEFAULT_WORLD = WS_ROOT / "simulation" / "worlds" / "jasmine_farm.sdf"
MANIFEST_YAML = WS_ROOT / "simulation" / "config" / "generated_farm_manifest.yaml"
MANIFEST_JSON = WS_ROOT / "simulation" / "config" / "generated_farm_manifest.json"


def validate_config(cfg: Dict[str, Any]) -> None:
    """Validate critical farm, plant, terrain, and vegetation configuration fields."""
    if not isinstance(cfg, dict):
        raise ValueError("jasmine_farm.yaml root must be a mapping.")
    farm = cfg.get("farm", {})
    rows = int(farm.get("rows", 0))
    cols = int(farm.get("columns", 0))
    if rows < 1 or cols < 1:
        raise ValueError(f"farm.rows ({rows}) and farm.columns ({cols}) must be >= 1.")
    if float(farm.get("row_spacing_m", 0.0)) <= 0.1:
        raise ValueError("farm.row_spacing_m must be > 0.1 m.")
    if float(farm.get("plant_spacing_m", 0.0)) <= 0.1:
        raise ValueError("farm.plant_spacing_m must be > 0.1 m.")

    pd = cfg.get("plant_defaults", {})
    if float(pd.get("height_m", 0.0)) <= 0.1:
        raise ValueError("plant_defaults.height_m must be > 0.1 m.")
    if float(pd.get("canopy_width_m", 0.0)) <= 0.1:
        raise ValueError("plant_defaults.canopy_width_m must be > 0.1 m.")
    if int(pd.get("variant_pool_size", 1)) < 1:
        raise ValueError("plant_defaults.variant_pool_size must be >= 1.")

    pp = cfg.get("plant_physics", {})
    mode = pp.get("physics_mode", "auto")
    if mode not in ("auto", "all_breakable", "compliant_branches"):
        raise ValueError(f"Invalid plant_physics.physics_mode: {mode}")


def _resolve_overrides(cfg: Dict[str, Any]) -> Tuple[Dict[str, Dict[str, Any]], Dict[Tuple[int, int], Dict[str, Any]]]:
    by_id: Dict[str, Dict[str, Any]] = {}
    by_rc: Dict[Tuple[int, int], Dict[str, Any]] = {}
    raw = cfg.get("plant_overrides") or []
    if isinstance(raw, dict):
        for pid, ov in raw.items():
            by_id[str(pid)] = dict(ov)
    elif isinstance(raw, list):
        for entry in raw:
            if not isinstance(entry, dict):
                continue
            if "plant_id" in entry:
                by_id[str(entry["plant_id"])] = dict(entry)
            elif "row" in entry and "col" in entry:
                by_rc[(int(entry["row"]), int(entry["col"]))] = dict(entry)
    return by_id, by_rc


def _rotate_xy(x: float, y: float, angle_rad: float) -> Tuple[float, float]:
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return (c * x - s * y, s * x + c * y)


def generate_farm(
    cfg_path: Path,
    world_out: Path,
    rows_override: Optional[int] = None,
    cols_override: Optional[int] = None,
    seed_override: Optional[int] = None,
) -> Dict[str, Any]:
    """Run the full pre-launch procedural farm generation pipeline."""
    t0 = time.time()
    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    if rows_override is not None:
        cfg["farm"]["rows"] = int(rows_override)
    if cols_override is not None:
        cfg["farm"]["columns"] = int(cols_override)
    if seed_override is not None:
        cfg["seed"] = int(seed_override)

    validate_config(cfg)

    seed = int(cfg.get("seed", 42))
    rng = np.random.default_rng(seed)

    farm_cfg = cfg["farm"]
    pd = cfg["plant_defaults"]
    pp = cfg["plant_physics"]
    terr_cfg = cfg["terrain"]
    veg_cfg = cfg["vegetation"]
    env_cfg = cfg["environment"]

    rows = int(farm_cfg["rows"])
    cols = int(farm_cfg["columns"])
    row_spacing = float(farm_cfg["row_spacing_m"])
    plant_spacing = float(farm_cfg["plant_spacing_m"])
    headland_len = float(farm_cfg.get("headland_length_m", 1.8))
    headland_wid = float(farm_cfg.get("headland_width_m", 1.6))
    boundary_margin = float(farm_cfg.get("boundary_margin_m", 1.8))
    pathway_width = float(farm_cfg.get("pathway_width_m", 0.55))
    orient_rad = math.radians(float(farm_cfg.get("row_orientation_deg", 0.0)))
    off_x = float(farm_cfg.get("placement_offset_x_m", 0.0))
    off_y = float(farm_cfg.get("placement_offset_y_m", 0.0))
    xy_jitter = float(farm_cfg.get("placement_jitter_m", 0.035))
    yaw_jitter = float(farm_cfg.get("yaw_jitter_rad", math.pi))

    # Auto-calculated cultivated spans + optional explicit minimum farm dimensions
    min_farm_len = (cols - 1) * plant_spacing + 2.0 * headland_len
    min_farm_wid = (rows - 1) * row_spacing + 2.0 * headland_wid
    req_len = farm_cfg.get("farm_length_m")
    req_wid = farm_cfg.get("farm_width_m")
    farm_length = max(min_farm_len, float(req_len)) if req_len is not None else min_farm_len
    farm_width = max(min_farm_wid, float(req_wid)) if req_wid is not None else min_farm_wid

    farm_half_x = 0.5 * farm_length
    farm_half_y = 0.5 * farm_width
    total_length = farm_length + 2.0 * boundary_margin
    total_width = farm_width + 2.0 * boundary_margin

    # Terrain axis-aligned extent covering rotated farm cleanly
    rot_half_x = abs(math.cos(orient_rad)) * (0.5 * total_length) + abs(math.sin(orient_rad)) * (0.5 * total_width)
    rot_half_y = abs(math.sin(orient_rad)) * (0.5 * total_length) + abs(math.cos(orient_rad)) * (0.5 * total_width)
    terrain_half_x = rot_half_x + abs(off_x) + 1.5
    terrain_half_y = rot_half_y + abs(off_y) + 1.5

    row_y_local = [(r - 0.5 * (rows - 1)) * row_spacing for r in range(rows)]
    col_x_local = [(c - 0.5 * (cols - 1)) * plant_spacing for c in range(cols)]

    # 1. Compute plant grid coordinates & resolve overrides
    ov_by_id, ov_by_rc = _resolve_overrides(cfg)
    total_plants = rows * cols
    phys_mode = str(pp.get("physics_mode", "auto"))
    auto_max = int(pp.get("auto_breakable_max_plants", 25))
    zone_count = int(pp.get("interactive_zone_count", 9))

    # Rank plants by distance to plantation center to pick central interactive zone
    grid_records: List[Dict[str, Any]] = []
    for r in range(rows):
        for c in range(cols):
            pid = f"jasmine_r{r:02d}_c{c:02d}"
            lx = col_x_local[c] + float(rng.uniform(-xy_jitter, xy_jitter))
            ly = row_y_local[r] + float(rng.uniform(-xy_jitter, xy_jitter))
            rx, ry = _rotate_xy(lx, ly, orient_rad)
            wx = off_x + rx
            wy = off_y + ry
            dist_center = math.hypot(col_x_local[c], row_y_local[r])
            grid_records.append({
                "plant_id": pid,
                "row": r,
                "col": c,
                "local_x": lx,
                "local_y": ly,
                "x": wx,
                "y": wy,
                "yaw": float(rng.uniform(-yaw_jitter, yaw_jitter)),
                "dist_center": dist_center,
            })

    sorted_by_center = sorted(grid_records, key=lambda rec: rec["dist_center"])
    interactive_ids = set()
    if phys_mode == "all_breakable" or (phys_mode == "auto" and total_plants <= auto_max):
        interactive_ids = {rec["plant_id"] for rec in grid_records}
    elif phys_mode == "auto":
        interactive_ids = {rec["plant_id"] for rec in sorted_by_center[:zone_count]}

    # 2. Build agricultural terrain & query exact terrain heights
    terrain_dir = WS_ROOT / "models" / "farm_terrain"
    plant_xy_list = [(rec["x"], rec["y"]) for rec in grid_records]
    terrain_field: TerrainField = build_farm_terrain(
        out_dir=terrain_dir,
        half_x=terrain_half_x,
        half_y=terrain_half_y,
        farm_half_x=farm_half_x,
        farm_half_y=farm_half_y,
        row_y_local=row_y_local,
        row_spacing=row_spacing,
        pathway_width=pathway_width,
        orientation_rad=orient_rad,
        offset_xy=(off_x, off_y),
        plant_xy=plant_xy_list,
        terrain_cfg=terr_cfg,
        seed=seed,
    )
    for rec in grid_records:
        rec["z"] = round(terrain_field.height_at(rec["x"], rec["y"]), 4)

    # 3. Ensure reusable vegetation & shared pluckable archetypes
    veg_root = WS_ROOT / "models" / "vegetation"
    veg_catalog = ensure_vegetation_models(veg_root, seed=seed)

    field_plant_root = WS_ROOT / "models" / "jasmine_field_plant"
    # Clean stale variant/override folders while keeping meshes/archetypes
    if field_plant_root.is_dir():
        for child in field_plant_root.iterdir():
            if child.is_dir() and (child.name.startswith("variant_") or child.name.startswith("override_")):
                shutil.rmtree(child)
    archetypes = ensure_pluckable_archetypes(field_plant_root, seed=seed)

    # 4. Build reusable morphological plant variant pool (both breakable & compliant tiers if needed)
    pool_size = int(pd.get("variant_pool_size", 6))
    h_base = float(pd["height_m"])
    h_var = float(pd.get("height_variation_frac", 0.09))
    w_base = float(pd["canopy_width_m"])
    d_base = float(pd.get("canopy_depth_m", w_base))
    c_var = float(pd.get("canopy_variation_frac", 0.11))
    b_base = int(pd.get("branch_count", 11))
    b_var = int(pd.get("branch_count_variation", 2))
    b_len_scale = float(pd.get("branch_length_scale", 1.0))
    leaf_dens = float(pd.get("leaf_density", 1.0))
    bud_dens = float(pd.get("bud_density", 1.0))
    fl_dens = float(pd.get("flower_density", 1.0))
    fl_stage = str(pd.get("flower_stage", "harvest_ready"))

    variant_pool_specs: List[Dict[str, Any]] = []
    for vi in range(pool_size):
        v_rng = np.random.default_rng(seed + 500 + vi * 31)
        vh = h_base * (1.0 + float(v_rng.uniform(-h_var, h_var)))
        vw = w_base * (1.0 + float(v_rng.uniform(-c_var, c_var)))
        vd = d_base * (1.0 + float(v_rng.uniform(-c_var, c_var)))
        vb = max(6, b_base + int(v_rng.integers(-b_var, b_var + 1)))
        variant_pool_specs.append({
            "idx": vi + 1,
            "seed": seed + 1000 + vi * 73,
            "height_m": vh,
            "canopy_width_m": vw,
            "canopy_depth_m": vd,
            "branch_count": vb,
            "branch_length_scale": b_len_scale * float(v_rng.uniform(0.94, 1.06)),
            "leaf_density": leaf_dens * float(v_rng.uniform(0.90, 1.12)),
            "bud_density": bud_dens * float(v_rng.uniform(0.90, 1.15)),
            "flower_density": fl_dens * float(v_rng.uniform(0.85, 1.20)),
            "flower_stage": fl_stage,
        })

    built_models: Dict[str, Dict[str, Any]] = {}
    plant_instances: List[Dict[str, Any]] = []

    for idx, rec in enumerate(grid_records):
        pid = rec["plant_id"]
        rc_key = (rec["row"], rec["col"])
        ov = {}
        if rc_key in ov_by_rc:
            ov.update(ov_by_rc[rc_key])
        if pid in ov_by_id:
            ov.update(ov_by_id[pid])

        # Determine physics breakability
        ov_mode = ov.get("physics_mode")
        if ov_mode == "all_breakable":
            with_break = True
        elif ov_mode == "compliant_branches":
            with_break = False
        else:
            with_break = pid in interactive_ids

        has_custom_morph = any(
            k in ov for k in (
                "height_m", "canopy_width_m", "canopy_depth_m", "branch_count",
                "branch_length_scale", "leaf_density", "bud_density", "flower_density",
                "flower_stage", "branch_mass_kg", "branch_stiffness_nm_rad",
                "branch_damping_nms_rad", "seed",
            )
        )

        if has_custom_morph:
            model_name = f"override_{pid}"
            p_phys = dict(pp)
            for pk in ("branch_mass_kg", "branch_stiffness_nm_rad", "branch_damping_nms_rad", "branch_joint_limit_rad"):
                if pk in ov:
                    p_phys[pk] = ov[pk]
            meta = build_field_jasmine_variant(
                variant_dir=field_plant_root / model_name,
                variant_name=model_name,
                seed=int(ov.get("seed", seed + 7000 + idx)),
                height_m=float(ov.get("height_m", h_base)),
                canopy_width_m=float(ov.get("canopy_width_m", w_base)),
                canopy_depth_m=float(ov.get("canopy_depth_m", d_base)),
                branch_count=int(ov.get("branch_count", b_base)),
                branch_length_scale=float(ov.get("branch_length_scale", b_len_scale)),
                leaf_density=float(ov.get("leaf_density", leaf_dens)),
                bud_density=float(ov.get("bud_density", bud_dens)),
                flower_density=float(ov.get("flower_density", fl_dens)),
                flower_stage=str(ov.get("flower_stage", fl_stage)),
                physics_cfg=p_phys,
                archetypes=archetypes,
                with_breakables=with_break,
                plant_label_name=pid,
            )
            built_models[model_name] = meta
        else:
            spec = variant_pool_specs[(rec["row"] * 3 + rec["col"] * 5 + int(rng.integers(0, pool_size))) % pool_size]
            tier_tag = "brk" if with_break else "cmp"
            model_name = f"variant_{spec['idx']:02d}_{tier_tag}"
            if model_name not in built_models:
                built_models[model_name] = build_field_jasmine_variant(
                    variant_dir=field_plant_root / model_name,
                    variant_name=model_name,
                    seed=spec["seed"],
                    height_m=spec["height_m"],
                    canopy_width_m=spec["canopy_width_m"],
                    canopy_depth_m=spec["canopy_depth_m"],
                    branch_count=spec["branch_count"],
                    branch_length_scale=spec["branch_length_scale"],
                    leaf_density=spec["leaf_density"],
                    bud_density=spec["bud_density"],
                    flower_density=spec["flower_density"],
                    flower_stage=spec["flower_stage"],
                    physics_cfg=pp,
                    archetypes=archetypes,
                    with_breakables=with_break,
                    plant_label_name=None,
                )
            meta = built_models[model_name]

        plant_instances.append({
            "plant_id": pid,
            "row": rec["row"],
            "col": rec["col"],
            "model_uri": f"model://{model_name}",
            "model_name": model_name,
            "x": round(rec["x"], 4),
            "y": round(rec["y"], 4),
            "z": round(rec["z"], 4),
            "yaw": round(rec["yaw"], 4),
            "height_m": meta["height_m"],
            "canopy_width_m": meta["canopy_width_m"],
            "canopy_depth_m": meta["canopy_depth_m"],
            "physics_mode": meta["physics_mode"],
            "detachable_count": meta["detachable_count"],
        })

    # 5. Procedurally scatter VERY SPARSE grass tufts & small field weeds
    clear_r = float(terr_cfg.get("soil_base_clear_radius_m", 0.38))
    grass_dens = float(veg_cfg.get("grass_density_per_m2", 0.38))
    weed_dens = float(veg_cfg.get("weed_density_per_m2", 0.15))
    grass_h_min, grass_h_max = [float(v) for v in veg_cfg.get("grass_height_m", [0.04, 0.11])]
    weed_h_min, weed_h_max = [float(v) for v in veg_cfg.get("weed_height_m", [0.05, 0.13])]
    pathway_bias = float(veg_cfg.get("pathway_bias", 0.72))

    cultivated_area = total_length * total_width
    n_grass_target = max(0, int(round(cultivated_area * grass_dens)))
    n_weed_target = max(0, int(round(cultivated_area * weed_dens)))

    plant_xy_arr = np.array(plant_xy_list, dtype=np.float64)

    def _sample_sparse_veg(count: int, models_list: List[str], h_range: Tuple[float, float], kind: str) -> List[Dict[str, Any]]:
        placed = []
        attempts = 0
        max_attempts = max(100, count * 12)
        while len(placed) < count and attempts < max_attempts:
            attempts += 1
            lx = float(rng.uniform(-0.5 * total_length + 0.25, 0.5 * total_length - 0.25))
            ly = float(rng.uniform(-0.5 * total_width + 0.25, 0.5 * total_width - 0.25))
            # Pathway/edge bias so inner cultivated beds stay mostly reddish-brown exposed soil
            if len(row_y_local) >= 2 and abs(ly) < farm_half_y:
                nearest_row_d = min(abs(ly - ry) for ry in row_y_local)
                in_path = nearest_row_d > 0.30 * row_spacing
                if not in_path and rng.random() < pathway_bias:
                    continue
            rx, ry = _rotate_xy(lx, ly, orient_rad)
            wx, wy = off_x + rx, off_y + ry
            # Respect clear soil collar around every jasmine plant base
            d_min = float(np.min(np.hypot(plant_xy_arr[:, 0] - wx, plant_xy_arr[:, 1] - wy)))
            if d_min < clear_r:
                continue
            wz = terrain_field.height_at(wx, wy)
            h_target = float(rng.uniform(h_range[0], h_range[1]))
            sc = round(h_target / 0.10, 3)  # canonical height is 0.10 m
            mname = models_list[int(rng.integers(0, len(models_list)))]
            placed.append({
                "name": f"{kind}_{len(placed) + 1:04d}",
                "model_name": mname,
                "uri": f"model://{mname}",
                "x": round(wx, 4),
                "y": round(wy, 4),
                "z": round(wz, 4),
                "yaw": round(float(rng.uniform(-math.pi, math.pi)), 4),
                "scale": sc,
            })
        return placed

    grass_items = _sample_sparse_veg(n_grass_target, veg_catalog["grass"], (grass_h_min, grass_h_max), "grass")
    weed_items = _sample_sparse_veg(n_weed_target, veg_catalog["weeds"], (weed_h_min, weed_h_max), "weed")

    # 6. Peripheral boundary trees (coconut palms & outer shrubs like Image 1)
    bveg = veg_cfg.get("boundary_vegetation", {})
    boundary_items: List[Dict[str, Any]] = []
    if bveg.get("enabled", True):
        t_space = max(2.0, float(bveg.get("tree_spacing_m", 3.6)))
        ph_min, ph_max = [float(v) for v in bveg.get("palm_height_m", [6.5, 9.5])]
        shrub_d = float(bveg.get("shrub_density", 0.35))

        bx_lim = 0.5 * total_length + 0.65
        by_lim = 0.5 * total_width + 0.65

        # Place palms along all 4 outer perimeter sides (denser along +Y backdrop for natural view)
        perimeter_pts: List[Tuple[float, float, str]] = []
        nx_trees = max(3, int(round((2.0 * bx_lim) / t_space)))
        ny_trees = max(3, int(round((2.0 * by_lim) / t_space)))
        for i in range(nx_trees):
            px_l = -bx_lim + (2.0 * bx_lim) * (i / max(nx_trees - 1, 1))
            perimeter_pts.append((px_l, by_lim + float(rng.uniform(0.1, 0.7)), "palm"))
            if i % 2 == 0:
                perimeter_pts.append((px_l, -by_lim - float(rng.uniform(0.2, 0.9)), "palm"))
        for j in range(1, ny_trees - 1):
            py_l = -by_lim + (2.0 * by_lim) * (j / max(ny_trees - 1, 1))
            perimeter_pts.append((-bx_lim - float(rng.uniform(0.1, 0.7)), py_l, "palm"))
            perimeter_pts.append((bx_lim + float(rng.uniform(0.1, 0.7)), py_l, "palm"))

        for idx_p, (lx, ly, _) in enumerate(perimeter_pts):
            rx, ry = _rotate_xy(lx + float(rng.uniform(-0.35, 0.35)), ly + float(rng.uniform(-0.35, 0.35)), orient_rad)
            wx, wy = off_x + rx, off_y + ry
            wz = terrain_field.height_at(wx, wy)
            mname = veg_catalog["palms"][idx_p % len(veg_catalog["palms"])]
            boundary_items.append({
                "name": f"boundary_palm_{idx_p + 1:03d}",
                "uri": f"model://{mname}",
                "x": round(wx, 4),
                "y": round(wy, 4),
                "z": round(wz, 4),
                "yaw": round(float(rng.uniform(-math.pi, math.pi)), 4),
            })

            if rng.random() < shrub_d:
                slx = lx + float(rng.uniform(-0.8, 0.8))
                sly = ly * 0.95 + float(rng.uniform(-0.4, 0.4))
                srx, sry = _rotate_xy(slx, sly, orient_rad)
                swx, swy = off_x + srx, off_y + sry
                swz = terrain_field.height_at(swx, swy)
                boundary_items.append({
                    "name": f"boundary_shrub_{len(boundary_items) + 1:03d}",
                    "uri": f"model://{veg_catalog['shrubs'][0]}",
                    "x": round(swx, 4),
                    "y": round(swy, 4),
                    "z": round(swz, 4),
                    "yaw": round(float(rng.uniform(-math.pi, math.pi)), 4),
                })

    # 7. Write complete Gazebo Harmonic World SDF
    world_name = str(env_cfg.get("world_name", "jasmine_farm_world"))
    step_sz = float(env_cfg.get("physics_step_size", 0.002))
    rtf = float(env_cfg.get("real_time_factor", 1.0))
    sol_iters = int(env_cfg.get("solver_iters", 60))

    wind_cfg = env_cfg.get("wind", {})
    w_vel = wind_cfg.get("linear_velocity", [1.35, 0.45, 0.0])
    w_scale = float(wind_cfg.get("force_scaling", 0.55))

    light_cfg = env_cfg.get("lighting", {})
    sun_dir = light_cfg.get("sun_direction", [-0.42, 0.34, -0.84])
    sun_diff = light_cfg.get("sun_diffuse_rgba", [1.0, 0.97, 0.90, 1.0])
    amb_rgba = light_cfg.get("ambient_rgba", [0.52, 0.52, 0.49, 1.0])
    sky_rgba = light_cfg.get("sky_rgba", [0.76, 0.84, 0.92, 1.0])
    shadows = "true" if light_cfg.get("shadows", True) else "false"

    sdf_lines = [
        '<?xml version="1.0"?>',
        '<sdf version="1.9">',
        f'  <world name="{world_name}">',
        f'    <physics name="farm_physics" type="ignored">',
        f'      <max_step_size>{step_sz}</max_step_size>',
        f'      <real_time_factor>{rtf}</real_time_factor>',
        '      <ode><solver>',
        f'        <iters>{sol_iters}</iters>',
        '      </solver></ode>',
        '    </physics>',
        '',
        '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics" />',
        '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands" />',
        '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster" />',
        '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">',
        '      <render_engine>ogre2</render_engine>',
        '    </plugin>',
        '    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact" />',
        '    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench" />',
        '',
    ]

    if wind_cfg.get("enabled", True):
        sdf_lines.extend([
            '    <!-- Natural Outdoor Field Breeze -->',
            '    <wind>',
            f'      <linear_velocity>{w_vel[0]} {w_vel[1]} {w_vel[2]}</linear_velocity>',
            '    </wind>',
            '    <plugin filename="gz-sim-wind-effects-system" name="gz::sim::systems::WindEffects">',
            f'      <force_approximation_scaling_factor>{w_scale}</force_approximation_scaling_factor>',
            '      <horizontal>',
            '        <magnitude><time_for_rise>1.5</time_for_rise><sin><amplitude_percent>0.38</amplitude_percent><period>3.2</period></sin></magnitude>',
            '        <direction><time_for_rise>2.2</time_for_rise><sin><amplitude>0.28</amplitude><period>5.0</period></sin></direction>',
            '      </horizontal>',
            '      <vertical><noise type="gaussian"><mean>0.0</mean><stddev>0.05</stddev></noise></vertical>',
            '    </plugin>',
            '',
        ])

    sdf_lines.extend([
        '    <!-- Outdoor Agricultural Daylight & Sky -->',
        '    <scene>',
        f'      <ambient>{amb_rgba[0]} {amb_rgba[1]} {amb_rgba[2]} {amb_rgba[3]}</ambient>',
        f'      <background>{sky_rgba[0]} {sky_rgba[1]} {sky_rgba[2]} {sky_rgba[3]}</background>',
        f'      <shadows>{shadows}</shadows>',
        '    </scene>',
        '    <light type="directional" name="morning_sun">',
        f'      <cast_shadows>{shadows}</cast_shadows>',
        '      <pose>0 0 25 0 0 0</pose>',
        f'      <diffuse>{sun_diff[0]} {sun_diff[1]} {sun_diff[2]} {sun_diff[3]}</diffuse>',
        '      <specular>0.22 0.22 0.20 1.0</specular>',
        f'      <direction>{sun_dir[0]} {sun_dir[1]} {sun_dir[2]}</direction>',
        '    </light>',
        '    <light type="directional" name="sky_fill">',
        '      <cast_shadows>false</cast_shadows>',
        '      <pose>0 0 18 0 0 0</pose>',
        '      <diffuse>0.38 0.42 0.46 1.0</diffuse>',
        '      <specular>0.05 0.05 0.05 1.0</specular>',
        '      <direction>0.35 -0.30 -0.88</direction>',
        '    </light>',
        '',
        '    <!-- Procedural Agricultural Terrain -->',
        '    <include>',
        '      <uri>model://farm_terrain</uri>',
        '      <name>farm_terrain</name>',
        '      <pose>0 0 0 0 0 0</pose>',
        '    </include>',
        '',
        f'    <!-- Jasmine Plantation ({rows} rows x {cols} cols = {total_plants} plants) -->',
    ])

    for pinst in plant_instances:
        sdf_lines.extend([
            '    <include>',
            f'      <uri>{pinst["model_uri"]}</uri>',
            f'      <name>{pinst["plant_id"]}</name>',
            f'      <pose>{pinst["x"]} {pinst["y"]} {pinst["z"]} 0 0 {pinst["yaw"]}</pose>',
            '    </include>',
        ])

    sdf_lines.extend(['', f'    <!-- Sparse Agricultural Grass & Weeds ({len(grass_items)} grass, {len(weed_items)} weeds) -->'])
    for vitem in grass_items + weed_items:
        sc = vitem["scale"]
        sdf_lines.extend([
            f'    <model name="{vitem["name"]}">',
            '      <static>true</static>',
            f'      <pose>{vitem["x"]} {vitem["y"]} {vitem["z"]} 0 0 {vitem["yaw"]}</pose>',
            '      <link name="link">',
            '        <visual name="vis">',
            '          <geometry>',
            f'            <mesh><uri>{vitem["uri"]}/meshes/{vitem["model_name"]}.glb</uri><scale>{sc} {sc} {sc}</scale></mesh>',
            '          </geometry>',
            '        </visual>',
            '      </link>',
            '    </model>',
        ])

    if boundary_items:
        sdf_lines.extend(['', f'    <!-- Peripheral Boundary Trees & Shrubs ({len(boundary_items)} items) -->'])
        for bitem in boundary_items:
            sdf_lines.extend([
                '    <include>',
                f'      <uri>{bitem["uri"]}</uri>',
                f'      <name>{bitem["name"]}</name>',
                f'      <pose>{bitem["x"]} {bitem["y"]} {bitem["z"]} 0 0 {bitem["yaw"]}</pose>',
                '    </include>',
            ])

    # Optional simulation monitoring & validation cameras
    cam_cfg = env_cfg.get("cameras", {})
    c_rate = int(cam_cfg.get("update_rate", 5))
    c_w = int(cam_cfg.get("width", 1280))
    c_h = int(cam_cfg.get("height", 720))

    def _cam_model(cname: str, topic: str, pos: Tuple[float, float, float], target: Tuple[float, float, float], fov: float = 0.95) -> List[str]:
        dx, dy, dz = target[0] - pos[0], target[1] - pos[1], target[2] - pos[2]
        yaw = math.atan2(dy, dx)
        pitch = math.atan2(-dz, math.hypot(dx, dy))
        return [
            f'    <model name="{cname}">',
            '      <static>true</static>',
            f'      <pose>{pos[0]:.3f} {pos[1]:.3f} {pos[2]:.3f} 0 {pitch:.4f} {yaw:.4f}</pose>',
            '      <link name="cam_link">',
            f'        <sensor name="{cname}_sensor" type="camera">',
            '          <always_on>1</always_on>',
            f'          <update_rate>{c_rate}</update_rate>',
            f'          <topic>{topic}</topic>',
            '          <camera>',
            f'            <horizontal_fov>{fov}</horizontal_fov>',
            f'            <image><width>{c_w}</width><height>{c_h}</height><format>R8G8B8</format></image>',
            '            <clip><near>0.1</near><far>80.0</far></clip>',
            '          </camera>',
            '        </sensor>',
            '      </link>',
            '    </model>',
        ]

    if cam_cfg.get("overview_enabled", True):
        ov_pos = (off_x - farm_half_x - 1.15, off_y - farm_half_y - 1.15, 2.75)
        sdf_lines.extend(_cam_model(
            "farm_overview_camera",
            str(cam_cfg.get("overview_topic", "/jasmine_farm/overview_camera")),
            ov_pos, (off_x + 0.5, off_y + 0.5, 0.95), fov=1.18,
        ))
    if cam_cfg.get("row_cam_enabled", True):
        mid_row_y = 0.5 * (row_y_local[0] + row_y_local[min(1, len(row_y_local) - 1)])
        r_pos_l = (-farm_half_x - 1.1, mid_row_y, 1.25)
        r_tgt_l = (farm_half_x * 0.6, mid_row_y, 1.05)
        rp_x, rp_y = _rotate_xy(r_pos_l[0], r_pos_l[1], orient_rad)
        rt_x, rt_y = _rotate_xy(r_tgt_l[0], r_tgt_l[1], orient_rad)
        sdf_lines.extend(_cam_model(
            "farm_row_camera",
            str(cam_cfg.get("row_cam_topic", "/jasmine_farm/row_camera")),
            (off_x + rp_x, off_y + rp_y, r_pos_l[2]),
            (off_x + rt_x, off_y + rt_y, r_tgt_l[2]),
            fov=0.95,
        ))
    if cam_cfg.get("closeup_cam_enabled", True) and plant_instances:
        center_p = sorted_by_center[0]
        cz = terrain_field.height_at(center_p["x"], center_p["y"])
        sdf_lines.extend(_cam_model(
            "farm_closeup_camera",
            str(cam_cfg.get("closeup_cam_topic", "/jasmine_farm/closeup_camera")),
            (center_p["x"] - 0.72, center_p["y"] - 0.65, cz + 1.05),
            (center_p["x"], center_p["y"], cz + 0.52),
            fov=0.82,
        ))

    sdf_lines.extend(['  </world>', '</sdf>'])
    world_out.parent.mkdir(parents=True, exist_ok=True)
    world_out.write_text("\n".join(sdf_lines) + "\n", encoding="utf-8")

    # 8. Write generated farm manifest
    manifest = {
        "seed": seed,
        "world_file": str(world_out),
        "world_name": world_name,
        "layout": {
            "rows": rows,
            "columns": cols,
            "total_plants": total_plants,
            "row_spacing_m": row_spacing,
            "plant_spacing_m": plant_spacing,
            "pathway_width_m": pathway_width,
            "cultivated_length_m": round(farm_length, 3),
            "cultivated_width_m": round(farm_width, 3),
            "total_length_m": round(total_length, 3),
            "total_width_m": round(total_width, 3),
            "row_orientation_deg": float(farm_cfg.get("row_orientation_deg", 0.0)),
        },
        "vegetation_counts": {
            "grass_tufts": len(grass_items),
            "weeds": len(weed_items),
            "boundary_trees_and_shrubs": len(boundary_items),
        },
        "variants_generated": built_models,
        "plants": plant_instances,
        "generation_time_s": round(time.time() - t0, 2),
    }

    MANIFEST_YAML.write_text(yaml.safe_dump(manifest, sort_keys=False), encoding="utf-8")
    MANIFEST_JSON.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return manifest


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Procedurally generate Pluckatron Jasmine Farm Gazebo world.")
    p.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="Path to jasmine_farm.yaml")
    p.add_argument("--output-world", type=Path, default=DEFAULT_WORLD, help="Output SDF world path")
    p.add_argument("--rows", type=int, default=None, help="Override farm.rows")
    p.add_argument("--cols", type=int, default=None, help="Override farm.columns")
    p.add_argument("--seed", type=int, default=None, help="Override random seed")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    manifest = generate_farm(
        cfg_path=args.config,
        world_out=args.output_world,
        rows_override=args.rows,
        cols_override=args.cols,
        seed_override=args.seed,
    )
    lay = manifest["layout"]
    veg = manifest["vegetation_counts"]
    print(
        f"[generate_jasmine_farm] Generated {lay['rows']}x{lay['columns']} ({lay['total_plants']} plants) "
        f"in {manifest['generation_time_s']}s -> {manifest['world_file']}"
    )
    print(
        f"  Cultivated extent: {lay['cultivated_length_m']}m x {lay['cultivated_width_m']}m | "
        f"Vegetation: {veg['grass_tufts']} grass, {veg['weeds']} weeds, {veg['boundary_trees_and_shrubs']} boundary"
    )


if __name__ == "__main__":
    main()
