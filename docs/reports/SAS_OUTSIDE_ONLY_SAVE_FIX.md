# SAS Map Editor — outside-only cleaning + one stable saved map

Date: 2026-12-05  
Scope: SAS Pre-Nav Editor cleaning and save behavior. No changes to the original
PGM/YAML during cleaning, no Nav2 parameter changes.

---

## 1. Why the bottle was deleted

The old one-button **LÀM SẠCH BẢN ĐỒ** called `auto_pipeline`.  That pipeline
runs `_remove_specks()` and internal clean stages before exterior cleanup.
A small occupied component inside a room (e.g. a bottle) can be classified as
noise and removed even though it is real map data.

The old save path also called `_output_dir()` with
`<name>_pre_nav_<timestamp>`, creating a new folder on every save.

---

## 2. New cleaning behavior

The default button is now:

```text
LÀM SẠCH NGOÀI MAP
```

It calls the new `outside_only` operation:

```text
outside_only_clean()
→ clear_outside_walls_preserve_regions(return_mask=True)
→ only cells outside the kept interior become UNKNOWN
→ interior mask is verified byte-identical
```

Properties:

- No `_remove_specks` inside the room.
- No gap filling, wall thinning, vectorization or object-hole filling in the
  interior.
- Small static objects inside the room, including a 3×3 bottle, are preserved.
- The operation is accepted without the generic free-area guardrail because its
  invariant is stronger: `interior_changed_cells == 0`.
- The old deep pipeline remains available as:

```text
LÀM SẠCH SÂU (nội bộ — kiểu cũ)
```

with a clear warning.

### Measured on the current map

```text
Map 340×344 @ 0.0125 m
outside cells changed: 493
interior changed cells: 0
interior preserved: true
```

---

## 3. New save behavior

The editor now saves **one stable map pair**:

```text
map.yaml
map.pgm
```

plus only the runtime sidecars needed by AMCL/Nav2:

```text
virtual_layer_forms.yaml
nav2_cost_profiles.yaml
```

If a keepout mask exists, `map_keepout.pgm/yaml` is also written.

Rules:

- Map opened from a `_pre_nav_*` or `_edited` folder → save in place.
- Map opened from an original SLAM folder → first save uses one fixed
  `<name>_edited` folder; later saves update that same pair.
- No `_pre_nav_<timestamp>` directory is created by normal saves.
- A one-time `map.yaml.bak` / `map.pgm.bak` protects the previous version.
- Normal saves no longer write `map_manifest.json`, `validation_report.json`,
  `project.sasmap.json` or `virtual_shapes.json`.
- Save is disabled when `mapVersion == savedMapVersion`; after any edit it is
  enabled again.

---

## 4. Files changed

```text
src/mecanum_robot/mecanum_robot/map_cleanup.py
  - clear_outside_walls_preserve_regions(return_mask=True)

src/mecanum_robot/mecanum_robot/map_clean_pipeline.py
  - run_outside_clean_pipeline()

src/mecanum_robot/mecanum_robot/pre_nav_api.py
  - CLEAN_OPS += outside_only
  - outside-only guardrail policy
  - save_all(): stable target / in-place write / one-time .bak
  - minimal artifact set

src/mecanum_robot/mecanum_robot/sas_map_editor_web/pre_nav.js
  - LÀM SẠCH NGOÀI MAP + LÀM SẠCH SÂU
  - target_map_yaml
  - savedMapVersion dirty gating
  - one-map save text

src/mecanum_robot/mecanum_robot/sas_map_editor.py
  - save docstring updated

src/mecanum_robot/test/test_sas_clean_pipeline.py
src/mecanum_robot/test/test_sas_pre_nav.py
src/mecanum_robot/test/test_sas_map_editor.py
```

---

## 5. Tests

```text
pytest src/mecanum_robot/test/test_sas_clean_pipeline.py
pytest src/mecanum_robot/test/test_sas_pre_nav.py
pytest src/mecanum_robot/test/test_sas_map_editor.py
```

Covered:

- bottle 3×3 inside room remains byte-identical;
- outside speck becomes UNKNOWN;
- `interior_changed_cells == 0`;
- save twice writes the same `map.yaml`/`map.pgm`;
- no timestamp directory;
- one-time `.bak`;
- no manifest/validation files on normal save;
- JS contains outside-only mode and dirty-gated save.

---

## 6. Caveats

- ROS map format is a YAML+PGM pair; “one map” means one stable folder/pair, not
  a single physical file.
- The user must still verify in the browser that saving an original SLAM map
  creates the intended `_edited` folder before relying on it.
- Deep clean remains destructive for small interior objects by design.
