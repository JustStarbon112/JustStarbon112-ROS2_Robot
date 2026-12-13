# SAS MAP EDITOR → PRE-NAVIGATION MAP EDITOR — KẾ HOẠCH TRIỂN KHAI

**Ngày lập kế hoạch:** 2026-12-01 00:47  
**Trạng thái:** PLAN ONLY — chưa sửa repo, chưa claim, chưa build.  
**Repo:** `/home/minhquan/DoAn_XeTuHanh_ROS2`  

> **Lưu ý lịch sử (2026-12-03):** Kế hoạch này đã được thực thi qua ADR-094/095/096.
> Các mô tả màu trong tài liệu này là **đề xuất ban đầu**, không phải bảng màu
> hiện tại. Bảng màu/band đang chạy đã chốt tại
> [`docs/SAS_COSTMAP_PREVIEW_SPEC.md`](../SAS_COSTMAP_PREVIEW_SPEC.md); không dùng
> mô tả cũ trong file này để sửa `pre_nav_palette.js`/`pre_nav.js`.

**Phạm vi:** nâng cấp SAS Map Editor hiện có thành Pre-Navigation Map Editor cho ROS 2 Humble/Nav2/AMCL/MPPI robot mecanum. Không viết lại editor từ đầu.

---

## 0. TÓM TẮT QUYẾT ĐỊNH KIẾN TRÚC ĐỀ XUẤT

| Quyết định | Chọn | Lý do |
|---|---|---|
| Nền tảng editor | Patch bản SAS đã vendor trong `src/mecanum_robot/mecanum_robot/sas_map_editor_web/`, giữ LICENSE + provenance, thêm `PATCH_NOTES.md`; không fork repo mới | Tận dụng 10 primitive, 4 channel, vector layer, undo/redo, project, export đã có |
| Dữ liệu | Tách 3 domain: `static_map`, `virtual_shapes`, `cost_profiles` + `manifest`; không gộp | Yêu cầu bắt buộc; tránh ghi virtual/dynamic vào PGM |
| Auto cleaning | Gọi lại Python `map_cleanup.py` / `map_cleanup_v2.py` / `map_normalizer.py` qua API localhost của server SAS hiện có | Đã có CCA/Hough/thinning/gap/unknown-preserve; không nhân bản trong JS |
| Save All | Mở rộng `MapEditorServer` thành local JSON API (`/api/clean`, `/api/save-all`, `/api/validate`), vẫn bind `127.0.0.1` | Browser không thể atomic-ghi nhiều file; không thêm dependency/build/CDN |
| Virtual inflation | Patch plugin đang dùng `nav2_virtual_layer::VirtualLayer` trong `src/nav2-virtual-layer/`, thêm chế độ opt-in `independent` có radius/scaling riêng; mặc định giữ hành vi cũ | Yêu cầu "hoạt động thật trong Costmap", không phải chỉ preview |
| Layer order | Mặc định: `static → virtual(legacy) → inflation`; chế độ Independent: `static → inflation → virtual(independent)` rồi max | Tránh double inflation và tránh static inflation áp lên virtual |
| Màu | Static preview: cyan/turquoise core + pink inflation + unknown riêng. Virtual: ADR-074 Distinct + MarkerArray overlay. RViz master costmap không bị giả đổi màu | Master costmap không có provenance; overlay là visualization, không thay cost |
| RViz global path | Gi planner `/plan`; đổi Path display thành `Lines`, xanh `0;220;80`, width ~0.05; cập nhật test cũ | Không đụng planner/MPPI |

---

## 1. AUDIT SOURCE — ĐÃ ĐỌC THẬT / CHƯA ĐỌC

### 1.1 SAS Map Editor (có đủ source)

Đường dẫn: `/home/minhquan/DoAn_XeTuHanh_ROS2/src/mecanum_robot/mecanum_robot/sas_map_editor_web/`

| File | Kích thước | Ghi chú |
|---|---:|---|
| `index.html` | 167.483 B | Editor nguyên bản, SHA256 `7a63fb6b…3726b` |
| `assets/sas-logo.png` | 96.376 B | SHA256 `f7fd8a43…ace9` |
| `LICENSE`, `UPSTREAM.md`, `SHA256SUMS` | — | provenance MIT, upstream commit `39f6bf98…` |

Chức năng đã có (không viết lại):

- 4 channel: `#target-wall`, `#target-erase`, `#target-unscan`, `#target-keepout` (index.html 560–570). `TARGET_INFO` (1663–1673): wall → map `0`, erase → map `255`, unscan → map `205`, keepout → mask `0`.
- 10 primitive trong `#kind-toolbar` (673–683): `freepath`, `line`, `polyline`, `rect`, `rrect`, `polygon`, `circle`, `ellipse`, `arc`, `bezier`.
- Vector store `state.shapes: Map()` (929), `newShapeBase/addShape/deleteSelectedShapes/duplicateSelectedShapes` (1975–2028), `shapeHandles/applyHandleDelta` (2187–2329), `rasterizeShape/rasterPolygonFill` (2331–2449) — non-destructive; bake lúc `flattenSelectedShapes()` hoặc `downloadMap()`.
- Undo/redo: `saveHistory/saveHistoryCoalesced/undo/redo` (1587, 4227–4252), 50 step.
- Project: `saveProject()` 4263, `loadProject()` 4297 (`.sasmap.json`, base64 raster).
- Export: `pgmToBlob()` 1267, `yamlToText()` 1276, `downloadMap()` 4327; keep-out pair `<base>_edited_keepout.yaml/.pgm` (`isKeepout` 1067).
- Bucket fill: `bucketFillAt()` 1852 (4-connected, raster + vector barrier).
- Grid/snap/measure: `opt-snap`, `snap-step`, `opt-grid`, `grid-step`, `handleMeasure*` (2649–2683).
- Origin/rotation: `mapPxToWorld()` 1446, `worldToMapPx()` 1456 (yaw + PGM bottom-left), `setOriginFromMapPx`, `setOriginFrameAngle`, `straightenMapToFrame`, `setMapRotation`, `applyMapRotation` (1562–1654).
- Canvas 3 lớp: `#canvas-map`, `#canvas-mask`, `#canvas-overlay` (638–640) + layer UI (943, 3316).

Chưa có (cần bổ sung): Auto cleaning, cost settings 3 nhóm, virtual-obstacle editor riêng, world-coordinate shape UUID, WKT export, Save All, manifest/validation report, preview 6 chế độ, palette tách nguồn, Nav2 profile riêng static/dynamic/virtual.

### 1.2 Nav2 Humble

Không tìm thấy `navigation2-humble.zip` trong filesystem (đã tìm `/home/minhquan` depth 5). Không được báo đã đọc zip.

Đã truy cập thật:

- `/opt/ros/humble/include/nav2_costmap_2d/nav2_costmap_2d/cost_values.hpp`: `NO_INFORMATION=255`, `LETHAL_OBSTACLE=254`, `INSCRIBED_INFLATED_OBSTACLE=253`, `FREE_SPACE=0`.
- `/opt/ros/humble/include/nav2_costmap_2d/nav2_costmap_2d/layered_costmap.hpp`.
- Cấu hình dự án `src/mecanum_robot/config/nav2_params.yaml` (hash bắt buộc giữ `22bf75ce…64770` ở thời điểm audit):
  - global: `static_layer → inflation_layer`, `inflation_radius 0.34`, `cost_scaling_factor 10.0`, `resolution 0.025`, `track_unknown_space: true`.
  - local: `obstacle_layer → inflation_layer`, `/scan/local`, `rolling_window`, 6×6 m, cùng `0.34/10.0`.
  - MPPI `ObstaclesCritic` `inflation_radius 0.34`, `cost_scaling_factor 10.0`.
  - `virtual_layer` hiện không nằm trong YAML tĩnh; được chèn lúc launch bởi `nav2_virtual.add_virtual_layer()` khi có forms.

Hệ quả: Global static/dynamic không dùng chung một InflationLayer trong cùng một costmap, nhưng profile hiện tại ghi chung một cặp `inflation_radius/cost_scaling_factor` xuống cả global & local (`costmap_profile_loader.py`). Phải tách key trong profile để giao diện độc lập là thật.

### 1.3 Sherif Fathey Virtual Layer

Không tìm thấy `nav2-virtual-layer-main.zip`. Có source thật:

- Upstream: `src/nav2-virtual-layer/` (có `.git`, `readme.md`, `docs/*.gif`, `nav2_virtual_layer/`).
- Fork nội bộ: `src/mecanum_virtual_layer/`.

Plugin đang dùng là upstream `nav2_virtual_layer::VirtualLayer` (`nav2_virtual.py:207`, ADR-056). Cả 2 package đều đã build trong `install/`.

Parser WKT upstream (`virtual_layer.cpp` 333–536):

- `CIRCLE(x y r) [COST:…] [ID:…] [DURATION:…]`.
- `LINESTRING(x1 y1, x2 y2) [COST:…] [THICKNESS:…] [ID:…]` — chỉ đọc 2 điểm đầu (468–471).
- `POLYGON((), x1 y1, …)` → `is_filled=true` (497–513) — cú pháp đặc thù, KHÔNG phải WKT chuẩn.
- `POLYGON(x1 y1, …)` → open polygon, có thickness (512–513).
- `AddPolygon.srv` không có `is_filled`; không giả định service tạo vùng tô đầy.
- Cost levels `254/253/200/50` (`virtual_layer.hpp:61–65`).
- `updateCosts()` (1135–1168): `>=254→LETHAL`, `253→INSCRIBED`, khác giữ raw; `setCost(max(current, final))`.
- Không có `virtual_inflation_radius` / `virtual_cost_scaling_factor` riêng. ADR-060 và ADR-074 từng chốt "không patch C++ / offline only" — kế hoạch này cần ADR-094 supersede có điều kiện (opt-in).

### 1.4 Dự án robot

- `rviz/mecanum_nav2.rviz` 251–278: đã có `rviz_default_plugins/Path` tên `Global plan`, topic `/plan`, `Line Style: Dots`, `Color: 0; 220; 80`, width `0.055`. Chưa đúng dạng đường liên tục theo yêu cầu mới; đổi sang `Lines`.
- `navigation.launch.py` 33–39, 99–115: args `virtual_layer`, `virtual_layer_local`, `virtual_forms`, `costmap_profile`; chèn plugin trước inflation; profile loader áp lúc launch.
- `costmap_profile_loader.py`: whitelist override; `width/height` được ép int (giữ nguyên).
- `nav2_virtual.py`: `publish_forms()` copy sang `~/.config/mecanum_robot/virtual_layer_forms.yaml`, ghi meta `forms` + `costmap_profile`; dashboard auto bật virtual khi `forms_shape_count() > 0` (dashboard 4040–4053). Giữ cơ chế này, nhưng Save All chỉ ghi forms khi người dùng bật.
- `map_cleanup.py` / `map_cleanup_v2.py` / `map_normalizer.py`: đã có `preview_noise_components`, `bridge_wall_gaps`, `straighten_walls`, `reduce_wall_thickness`, `clear_outside_walls/observed`, `_detect_drift`, guardrail unknown. Tái dùng, không viết lại thuật toán trong JS.

---

## 2. KIẾN TRÚC HIỆN TẠI

```
SLAM Toolbox → map.pgm/map.yaml → (SAS: raster + vector shapes + keepout mask)
                                      ↓ download tay
                             ~/maps / Downloads
                                      ↓ dashboard import (validate)
                    AMCL map_server + Nav2 params/profile/forms
                                      ↓
                       RViz costmap + /plan + MPPI
```

Hạn chế hiện tại: SAS là editor ảnh/vector thuần; không có khái niệm provenance, cost profile, virtual-form schema, save-all; dashboard là nơi duy nhất nối sang Nav2.

---

## 3. CHỨC NĂNG SAS ĐÃ CÓ / CÒN THIẾU

### Đã có và giữ nguyên

10 primitive, 4 target, bucket fill, undo/redo, project `.sasmap.json`, PGM/YAML export, keep-out pair, grid/snap, measure, origin yaw, rotation + origin update, non-destructive vector layer, local HTTP server, WSL-aware opener, safe import validator.

### Cần bổ sung

Auto cleaning (7 nút), Costmap Settings (3 group), Virtual Obstacle Editor, world-coordinate shape schema, WKT export, Save All atomic, manifest/report, 6 preview modes + legend, palette tách nguồn, green path RViz, plugin virtual inflation opt-in, tests.

---

## 4. KIẾN TRÚC DỮ LIỆU SAU NÂNG CẤP

### 4.1 `static_map`

- `map.pgm` (P5/P2, 8-bit), `map.yaml` (`image`, `mode`, `resolution`, `origin`, `negate`, thresholds).
- Chỉ chứa occupancy: free/occupied/unknown. Không chứa virtual shape, không ghi dynamic obstacle.
- Mọi auto-clean là phép biến đổi raster có undo, trên bản copy.

### 4.2 `virtual_shapes`

Schema JSON trong project `.sasmap.json` và sidecar `*_virtual_shapes.json`:

```yaml
id: 7                      # int, unique
uuid: 0d7f…                # uuid4
kind: polygon|rect|circle|line|polyline
world_points: [[x,y], …]   # mét, frame map — KHÔNG lưu pixel làm nguồn
pixel_points: [...]        # cache để vẽ, có thể rebuild từ world
cost: 254|253|200|50|1..253
thickness_m: 0.05          # line/open polygon
filled: true|false
enabled: true
layers: [global, local]
duration_s: -1
source: user|auto_candidate
name/locked/visible
```

Xuất WKT theo parser upstream: filled `POLYGON((), …)`, open polygon → nhiều `LINESTRING` 2 điểm, circle/line trực tiếp, tag `[COST] [ID] [THICKNESS] [DURATION]`.

### 4.3 `cost_profiles`

`nav2_cost_profiles.yaml`:

```yaml
static:  { enable: true, inflation_radius_m: 0.34, cost_scaling_factor: 10.0 }
dynamic: { enable: true, inflation_radius_m: 0.34, cost_scaling_factor: 10.0,
           observation_topic: /scan/local, mppi_inflation_radius_m: 0.34 }
virtual: { enable: false, inflation_radius_m: 0.20, cost_scaling_factor: 8.0,
           cost_mode: independent|legacy, default_cost: 200 }
```

`costmap_profile_loader.py` map: `static.*` → global inflation; `dynamic.*` → local inflation + MPPI `ObstaclesCritic`; `virtual.*` → plugin params khi opt-in. Key cũ (`inflation_radius_m`, `cost_scaling_factor`) vẫn đọc được (backward compat).

### 4.4 `manifest.json` / `validation_report.json`

sha256 từng file, kích thước ảnh, resolution/origin, số shape, cost bounds, WKT round-trip, trạng thái PASS/WARN/FAIL, timestamp, tool version.

---

## 5. QUAN HỆ STATIC / DYNAMIC / VIRTUAL

| Loại | Nguồn | Nav2 layer | Ghi vào PGM? | Preview |
|---|---|---|---|---|
| Static | SLAM occupancy | `StaticLayer` + global `InflationLayer` | Có (đã chỉnh) | Cyan core + pink inflation |
| Dynamic | LiDAR `/scan/local`, camera/Voxel | `ObstacleLayer` (+ Voxel) + local `InflationLayer` + MPPI Critic | Không | Config preview + annotation "runtime only" |
| Virtual | Polygon/line/circle do user vẽ | `nav2_virtual_layer::VirtualLayer` (global, tuỳ chọn local) | Không | Virtual Distinct + overlay MarkerArray |

Nguyên tắc: `Dynamic Artifact Candidate` chỉ đánh dấu xem xét, không tự phân loại người/ghế/xe từ một ảnh occupancy.

---

## 6. GIẢI PHÁP HAI BẢNG MÀU

1. Master costmap byte vẫn theo RViz LUT (`costmap_palette.rviz_costmap_byte_rgb()`); không sửa runtime cloud/mesh/canvas.
2. Editor preview có palette riêng:
   - Static core = cyan/turquoise; inflation = pink nhạt; free = nền hiện tại; unknown = màu riêng dễ thấy.
   - Virtual = `VIRTUAL_DISTINCT_ANCHORS` ADR-074 (teal→magenta), khác Static.
3. `owner_mask` trong JS (`static|virtual|both`) chỉ để tô preview/legend; không ghi YAML costmap.
4. RViz muốn phân biệt nguồn thì dùng `MarkerArray` riêng (`/global_costmap/virtual_layer/shape_markers`, đã có trong plugin) — không kỳ vọng RViz tự biết provenance của ô costmap.

---

## 7. TÍCH HỢP VIRTUAL LAYER

### 7.1 Legacy (mặc định, không đổi hành vi)

`static_layer → virtual_layer → inflation_layer`; virtual seed được inflation chung với static theo `0.34/10`. Giữ ADR-051/056.

### 7.2 Independent (opt-in, ADR-094)

- Tham số mới trong `nav2_virtual_layer::VirtualLayer`: `virtual_inflation_radius`, `virtual_cost_scaling_factor`, `virtual_inscribed_radius` (mặc định 0), `cost_mode` (`legacy` mặc định).
- Khi `cost_mode=independent`: `nav2_virtual.add_virtual_layer()` chèn plugin sau `inflation_layer`; `updateBounds()` mở rộng bounds theo radius; `updateCosts()` tính decay riêng theo khoảng cách tới boundary rồi `max(current, virtual_cost)`. Không thêm InflationLayer thứ hai.
- Khi radius=0 hoặc mode=legacy: thuật toán cũ, zero regression.
- Cần backup upstream package trước sửa; ghi diff vào `UPSTREAM_PATCHES.md`, giữ LICENSE. Build `nav2_virtual_layer` + `mecanum_robot`.
- Runtime bật bởi launch arg `virtual_cost_mode:=independent`, mặc định `legacy`.

---

## 8. CẤU TRÚC FILE XUẤT (SAVE ALL)

```
<navigation_map>/
├── map.pgm
├── map.yaml
├── virtual_layer_forms.yaml          # parser Sherif Fathey đọc được
├── virtual_shapes.json              # metadata đầy đủ để load lại
├── nav2_cost_profiles.yaml
├── map_editing_project.sasmap.json  # project SAS tiếp tục edit
├── map_manifest.json
└── validation_report.json
```

`map_editing_project.sasmap.json` mở rộng project hiện tại, không thay field cũ; thêm `pre_nav: { version, shapes, cost_profiles, source_map_sha256 }`.

---

## 9. ĐIỂM XUNG ĐỘT / RỦI RO

1. ADR-093 chốt "vendor index.html nguyên bản" → ADR-094 phải supersede một phần để patch local, kèm `PATCH_NOTES.md`.
2. ADR-060 "không patch C++ upstream" và ADR-074 "offline only" → ADR-094 chỉ mở opt-in runtime; mặc định vẫn cũ.
3. Master costmap không có provenance → không hứa RViz tô 2 bảng màu; dùng overlay.
4. Palette Static theo The Construct khác RViz LUT hiện có → chỉ áp preview editor; ghi rõ trong legend/report.
5. `AddPolygon.srv` thiếu `is_filled`; `LINESTRING` chỉ 2 điểm → export WKT qua `virtual_geometry.py`, có test round-trip.
6. Dynamic không thể nhận diện chắc người/ghế từ occupancy tĩnh → chỉ candidate.
7. Auto rotation phải cập nhật raster + origin/yaw; nếu không, world shape lệch.
8. `--skip-build` sau khi patch C++ sẽ dùng binary cũ → phải rebuild.
9. FULL pytest có thể sửa `~/.config/mecanum_robot/virtual_layer_*`; phải snapshot/restore hash như các lần trước.
10. Không được ghi đè `~/maps`, không commit/push/reset/clean, không goal/`cmd_vel`, không restart stack khi chưa có phép.

---

## 10. DANH SÁCH FILE DỰ KIẾN SỬA

### Web (patch tối thiểu)

- `sas_map_editor_web/index.html` — thêm `<link>/<script>` và 3 điểm hook (toolbar, right panel, status).
- `sas_map_editor_web/pre_nav.css`, `pre_nav.js`, `PATCH_NOTES.md`, cập nhật `SHA256SUMS`.

### Python

- `mecanum_robot/sas_map_editor.py` — handler `do_POST`, route API, giữ bind localhost.
- `mecanum_robot/sas_pre_nav.py` (mới) — clean dispatch, save-all, atomic/backup, manifest.
- `mecanum_robot/sas_nav_export.py` (mới) — WKT/JSON/YAML writers + validation.
- `mecanum_robot/costmap_profile_loader.py` — key static/dynamic/virtual.
- `mecanum_robot/nav2_virtual.py` — params/order cho independent.
- `launch/navigation.launch.py` — args opt-in mới.
- `dashboard.py` — truyền API URL/thông báo Save All vào web (không đổi logic điều khiển).

### C++

- `src/nav2-virtual-layer/nav2_virtual_layer/include/nav2_virtual_layer/virtual_layer.hpp`
- `src/nav2-virtual-layer/nav2_virtual_layer/src/virtual_layer.cpp`
- `src/nav2-virtual-layer/nav2_virtual_layer/UPSTREAM_PATCHES.md` (mới)

### RViz / config / docs / test

- `rviz/mecanum_nav2.rviz`, `test/test_rviz_plan_dots.py`.
- `docs/DECISIONS.md` ADR-094, `docs/CHANGELOG.md`, `docs/STATUS.md`, `docs/CLAIMS.md`, `README.md`, `docs/PROJECT_STATE_AND_RECOVERY.md`.
- `docs/reports/SAS_MAP_EDITOR_IMPLEMENTATION_PLAN.md`, `docs/reports/SAS_MAP_EDITOR_IMPLEMENTATION_REPORT.md` (thư mục báo cáo, tạo ở Build mode).
- Test mới: `test_sas_clean_api.py`, `test_sas_save_all.py`, `test_sas_virtual_wkt.py`, `test_sas_cost_profiles.py`, `test_sas_preview.py`, `src/nav2-virtual-layer/.../test/test_virtual_inflation.cpp`.

---

## 11. LỘ TRÌNH TRIỂN KHAI

| Phase | Việc | Exit criteria |
|---|---|---|
| 0 — Audit/ADR | ADR-094, claim, backup SAS + upstream plugin + docs/config, snapshot hash | Backup tồn tại; claim ghi; hash gốc lưu |
| 1 — Static cleaning | 7 nút + API clean + undo + ROI + unknown guard | Test từng op trên fixture copy; PGM gốc unchanged |
| 2 — Costmap settings | 3 group enable/radius/scaling + profile split + preview | Test độc lập static/dynamic/virtual keys |
| 3 — Virtual editor | Tool group, world coords, UUID, WKT export/import | Round-trip parser upstream; filled/no-entry đúng |
| 4 — Save All | Atomic multi-file, backup, manifest, status UI | Test corrupt/partial rollback; project load lại được |
| 5 — Nav2 integration | Plugin independent opt-in, launch args, RViz green Lines | Build C++ PASS; test order/max/decay PASS; runtime do user |
| 6 — Test/report | FULL pytest, build, docs_check, report PASS/FAIL/NOT TESTED/BLOCKED | 0 fail; docs_check 0 error |

---

## 12. KẾ HOẠCH KIỂM THỬ BẮT BUỘC

### A. Map editing

Fixture map copy trong `/tmp/opencode` (không đụng `~/maps`): load PGM/YAML → noise → thin → straighten → gap → undo/redo → Save/Load project. Assert resolution/origin không đổi ngoài phép align có chủ đích.

### B. Costmap

- Sửa static radius/k → chỉ profile global đổi; dynamic/local không đổi.
- Sửa dynamic radius/k → local + MPPI đổi; global không đổi.
- Sửa virtual radius/k → plugin params/profile virtual đổi; static/dynamic không đổi.
- Test plugin: `cost_mode=legacy` byte cost identical; `independent` decay monotonic, max-merge không hạ cost cũ.

### C. Polygon

Draw polygon/rect/circle/line/polyline → world coords → WKT → load bằng parser upstream/test Python → ID/COST/filled đúng; open polygon tách 2-point LINESTRING.

### D. Save All

8 file tồn tại, sha256 khớp manifest, YAML parse được, project mở lại, backup cũ tồn tại, simulate lỗi giữa chừng → rollback, không file `.tmp` sót.

### E. Nav2/RViz

Build `nav2_virtual_layer`, `mecanum_robot`; offscreen kiểm RViz config `/plan` green Lines. Runtime thật chỉ khi user cho phép: AMCL active → Nav2 active → `/global_costmap/costmap`, `/local_costmap/costmap` có data → RViz `/plan` xanh → planner không đi vào vùng `254`. Không gửi goal/`cmd_vel` trong lượt implement.

### F. Regression dự án

`py_compile`, targeted pytest, FULL pytest (`src/mecanum_robot/test`, `src/mecanum_ai/test`), `colcon build --symlink-install --packages-select mecanum_robot nav2_virtual_layer`, `tools/docs_check.sh --strict`, snapshot/restore `~/.config/mecanum_robot/virtual_layer_*`, verify `nav2_params.yaml` hash `22bf75ce…64770`.

---

## 13. BÁO CÁO CUỐI (sẽ tạo ở Build mode)

`docs/reports/SAS_MAP_EDITOR_IMPLEMENTATION_REPORT.md` với 16 mục đúng yêu cầu, classification rõ PASS / FAIL / NOT TESTED / BLOCKED. Không ghi PASS nếu chỉ đọc code; runtime chưa chạy thì ghi NOT TESTED.

---

## 14. TRẠNG THÁI KẾ HOẠCH HIỆN TẠI

- Đã audit và lập kế hoạch. Chưa sửa file repo, chưa claim, chưa backup, chưa build.
- Cần user switch sang Build agent để: claim → backup → ADR-094 → implement theo Phase 0…6 → test → report.
- Giữ mọi thay đổi uncommitted/unpushed.
