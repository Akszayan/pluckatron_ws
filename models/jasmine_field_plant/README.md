# Procedurally Generated Field Jasmine Variants (`models/jasmine_field_plant/`)

Holds reusable field-scale jasmine plant variants generated from [`simulation/config/jasmine_farm.yaml`](../../simulation/config/jasmine_farm.yaml) via [`simulation/scripts/jasmine_bush_builder.py`](../../simulation/scripts/jasmine_bush_builder.py).

## Structure
- `archetypes/` — Shared template assets and branch/foliage definitions.
- `variant_01_cmp/`, `variant_02_cmp/`, `variant_03_cmp/`, `variant_04_cmp/` — Compliant spring-damped branch bush variants for farm-scale physics simulation.
- `variant_02_brk/`, `variant_03_brk/`, `variant_04_brk/` — Detachable/breakable bud & flower variants paired with [`BreakableJointSystem`](../../src/jasmine_gz_plugins/src/BreakableJointSystem.cc).

## Notes
Variants are automatically regenerated whenever `generate_jasmine_farm.py` runs before launching Gazebo.
