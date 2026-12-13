# SAS_MAP_EDITOR_IMPLEMENTATION_REPORT — ADR-094/095/096

Ngày: 2026-12-01 · Agent: OpenCode · Phạm vi: patch **SAS Map Editor đã vendor** thành Pre-Navigation Map Editor (Phase 1–6).

> Trạng thái dùng trong báo cáo: **PASS** = có bằng chứng chạy thật (unit/build/lệnh),
> **NOT TESTED** = chưa chạy/kiểm bằng mắt/gui/runtime, **BLOCKED** = bị điều kiện/ràng buộc cố tình không làm,
> **FAIL** = chạy nhưng sai. Không ghi PASS nếu chỉ đọc code.

## 1. Kết quả tổng

| Hạng mục | Trạng thái | Bằng chứng |
|---|---|---|
| Backup + claim + ADR trước sửa | PASS | `/home/minhquan/SAS_PRE_NAV_BACKUP/20261201_0055/` (Phase 1–4), `/home/minhquan/SAS_PRE_NAV_BACKUP/20261201_125604/` (Phase 5), `/home/minhquan/SAS_PRE_NAV_PHASE6_BACKUP/20261201_154442/` (Phase 6) có snapshot source; claim đã xoá; ADR-094/095 trong `docs/DECISIONS.md`. |
| Giữ upstream/provenance SAS | PASS | `LICENSE`, `UPSTREAM.md` giữ nguyên hash; thêm `SHA256SUMS.upstream`, `SHA256SUMS`, `PATCH_NOTES.md`. Test `test_vendored_editor_is_complete...` so khớp 10 primitive + 4 target + undo/redo/project/export + hash bản patch. |
| Patch `index.html` (3 hook + CSS order) | PASS | `pre_nav.css` load **sau** inline CSS; `pre_nav.js`, `<div id="pre-nav-root">` có trong HTML; test khẳng định `href="pre_nav.css"`/`src="pre_nav.js"`. Không xoá công cụ upstream. |
| Server localhost + 5 route | PASS | `MapEditorServer` dùng `_PreNavHandler`, bind `127.0.0.1`, POST `/api/clean`, `/api/validate`, `/api/save-all` (`MAX_REQUEST_BYTES=64 MiB`) + GET chỉ đọc `/api/maps`, `/api/map-file`; test HTTP thật POST `/api/validate` + `/api/clean`, GET liệt kê map SLAM/SAS và fetch YAML/PGM; route save-all unit qua `pre_nav_api.save_all()`. GET chặn extension ngoài `.yaml/.yml/.pgm`, traversal/symlink ra ngoài `~/maps`, file >64 MiB. |
| Static Cleaning 7 op (key đúng, preserve unknown, nâng cao) | PASS | `remove_specks`, `fill_unknown`, `close_gaps`, `merge_double_walls`, `thin_walls`, `smooth_contours`, `clear_outside` đi qua Python có sẵn; **key JS `target_wall_thickness_cm` đúng**; thêm input nâng cao (dày speck, cô lập, giảm dày tối đa, tường đặc, lấp unknown, free speck); `_to_gray_preserving()` byte-identical no-op giữ unknown 147; `grayClass()` dùng threshold + mã unknown thật. Unit kiểm no-op map3 `remove_specks` byte-identical. |
| Preview 6 chế độ + toggle + diff overlay | PASS (code/unit) | `pre_nav.js` render Original / Edited Static / Static Cost / Virtual Cost / Dynamic Config / Combined, transform zoom/pan/rotate cùng `redraw()` gốc; cache theo `mapVersion` + profile + shape count. Nút **Hiện/Ẩn costmap** dùng `PN.costmapVisible` (lưu trong `snap.preNav`), ẩn vẫn giữ ROI; Save All tự bật `combined`. **Diff overlay đỏ/xanh/amber/cyan** khi guardrail chặn; panel chi tiết component nhiễu. Không ảnh chụp GUI thật → NOT TESTED. |
| Tách Static/Dynamic/Virtual | PASS | `costmap_profile_loader.read_cost_domains()` + `apply_costmap_profile()` đọc cả profile cũ (flat) và profile 3 domain; dynamic scaling riêng cho local/MPPI; `build_cost_profiles()` trả `writes_pgm=False` cho dynamic. |
| Virtual Editor world frame + outline mặc định | PASS | Shape ảo lưu `points_world`, UUID, cost 254/253/200/50, filled/thickness/duration/enabled; **mặc định `filled=false`, tên `Virtual zone`**; checkbox *Tô kín vùng (No-Entry)* mặc định unchecked; `collectVirtualShapes()` chỉ filled khi `s.filled===true`; `shapes_to_virtual()` không ép rectangle filled. WKT `POLYGON((), …)` (filled), `POLYGON(p1, …, p1) [THICKNESS]` (outline), `CIRCLE`, polyline tách `LINESTRING` 2 điểm; unit round-trip 4 form qua `VirtualShape.parse_form` (drop duplicate trailing point). Shape ảo bị wrapper `rasterizeShape` chặn không ghi vào PGM. |
| Plugin `independent` opt-in | PASS (build) | `virtual_layer.hpp/cpp` thêm `cost_mode`, `virtual_inflation_radius`, `virtual_cost_scaling_factor`, mặc định `legacy`/0; `updateCosts()` independent decay rồi `max(current, cost)`; `nav2_virtual.add_virtual_layer(mode=...)` chèn **sau** inflation khi independent; `colcon build ... nav2_virtual_layer` PASS. Runtime costmap chưa chạy → NOT TESTED. |
| Launch args opt-in | PASS | `navigation.launch.py` có `virtual_cost_mode` (default `legacy`), `virtual_inflation_radius` (0.0), `virtual_cost_scaling` (rỗng → lấy profile). Không bật mặc định. |
| Save All atomic 8 artifact | PASS | `pre_nav_api.save_all()` validate → temp → thư mục MỚI `~/maps/<name>_pre_nav_<ts>` → `os.replace`; unit kiểm đủ 8 file, manifest hash tự khớp, map cũ sentinel không bị ghi đè, `validation_report.json` có `writes_runtime_config=false` + hash nav2. Phase 5 tự refresh danh sách và có nút tải lại artifact vừa lưu. |
| SAS map picker (không file dialog) | PASS | Dashboard có `sas_map_combo` + **Mở SAS với map này** / **Chọn làm AMCL/Nav2**; SAS có panel **MAP TRONG ~/maps**, fetch `/api/maps` + `/api/map-file` rồi `handleFiles()`; dashboard truyền `?load=`. Test HTTP path traversal 400 + test UI từ chối nút import Windows cũ. |
| Bỏ tab `SLAM && Nav2` | PASS | Dashboard không còn method `build_slam_nav2()` hay tab tương ứng; chỉ giữ `load_nav_speed_config()` (đọc robot.yaml lúc init) + publish teleop smoothing từ `MECANUM_SLAM_TELEOP_SMOOTH` (mặc định `0`). Test UI khẳng định tab vắng mặt; test ADR-079/080/084 cập nhật theo opt-in flag/env. |
| `nav2_params.yaml` không đổi | PASS | Hash cuối `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770` — đúng baseline. API chỉ đọc hash; meta/forms `b4381c1f…fd2` / `a00774c5…0ac` cũng không đổi. |
| RViz `/plan` Lines xanh | PASS (config/unit) | `mecanum_nav2.rviz` + `mecanum_mapping.rviz`: `Line Style: Lines`, `Color: 0; 220; 80`, width 0.055, topic `/plan` của Planner Server; test `test_rviz_plan_dots.py` PASS. RViz màn hình thật NOT VERIFIED. |
| py_compile + JS syntax | PASS | `pre_nav_api.py`, `sas_map_editor.py`, `dashboard.py`, `costmap_profile_loader.py`, `nav2_virtual.py` biên dịch OK; `node --check pre_nav.js` OK. |
| Targeted pytest | PASS | Phase 1–4: **39 passed**; Phase 5: **28 passed**; Phase 6 (SAS/virtual mới): **35 passed** (targeted cuối). |
| FULL pytest | PASS | `python3 -m pytest -q --ignore=build --ignore=install --ignore=log`: **745 passed, 3 skipped** (22.45 s; baseline 741 → +4 test mới). |
| Colcon build | PASS | Phase 1–4: `mecanum_robot nav2_virtual_layer` 2 packages finished, 0 failed; Phase 5: `colcon build --symlink-install --packages-select mecanum_robot` PASS; Phase 6: PASS. |
| sha256sum -c SHA256SUMS | PASS | `index.html`, `pre_nav.js`, `pre_nav.css`, `LICENSE`, `assets/sas-logo.png`, `SHA256SUMS.upstream` khớp hash mới. |
| docs_check | PASS | `tools/docs_check.sh --strict`: 0 lỗi, 0 cảnh báo sau khi cập nhật CHANGELOG/STATUS/CLAIMS/DECISIONS/README/PATCH_NOTES/ADR-095/report, xoá claim. |

## 2. Không đạt / chưa kiểm

| Hạng mục | Trạng thái | Lý do / việc cần làm của user |
|---|---|---|
| GUI SAS trên Windows/browser thật | NOT TESTED | Môi trường này không bấm được cửa sổ. User mở lại `app.py` → tab **Bản đồ & Điều hướng** → nhóm SAS: **Tải lại** → chọn map → **Mở SAS với map này** / **Chọn làm AMCL/Nav2**; trong SAS thử panel ~/maps, `?load=`, 6 preview, **Hiện/Ẩn costmap**, Save All rồi **Tải lại map vừa lưu**, tab Inspector, HUD, legend, diff overlay, force override. Chưa có screenshot/log GUI trong lượt này. |
| Import map thật + lưu map thật | NOT TESTED | Chỉ test payload tổng hợp trong unit. Không tự chạm `~/maps` ngoài thư mục mới do test tạo trong `tmp_path`. User tự duyệt artifact do Save All ghi ra. |
| Runtime Nav2 với `cost_mode=independent` | NOT TESTED | Cần restart stack để nạp plugin/dịch vụ. Theo ràng buộc ADR-094/095 **không restart**, không gửi goal, không publish `cmd_vel`. Plugin build PASS nhưng chưa đo costmap thật. |
| Lifecycle Nav2 `active [3]` sau ADR-090 | BLOCKED | Runtime chưa verify; nếu chưa active phải sửa lifecycle trước khi chẩn đoán path. Không tự restart/kích activity. |
| RViz costmap/path nhìn bằng mắt | NOT TESTED | Chỉ kiểm file cấu hình + unit. Không mở RViz thật trong lượt này. |
| KeepoutFilter | BLOCKED | Editor mới chỉ giữ/copy cặp keep-out cạnh map. Bật filter vào global costmap cần ADR riêng + launch arg opt-in; không tự bật. |
| Phân loại động người/ghế/xe | BLOCKED | Dynamic chỉ là cấu hình local/MPPI + candidate annotation; không tự classify, không ghi vào PGM. |
| ZIP `navigation2-humble.zip` / `nav2-virtual-layer-main.zip` | NOT TESTED | Không tìm thấy trên filesystem; kết luận plugin dựa trên source cài đặt/repo đang build, **không** báo đã đọc 2 ZIP đó. |

## 3. Phạm vi an toàn đã giữ

- Không commit/push/reset/clean; mọi thay đổi vẫn uncommitted.
- Không restart AMCL/Nav2/SLAM, không goal, không `cmd_vel`, không SSH/deploy Pi.
- Không đụng motor/STM32/encoder/IMU/EKF/TF/LiDAR driver.
- Không thêm npm/build/CDN; editor vẫn offline, chỉ bind localhost.
- Không normalize map nhập, không tự apply map; Save All ghi thư mục MỚI, không ghi đè map gốc.
- Phase 5/6 không còn `QFileDialog` cho map đã lưu: chỉ chọn từ danh sách `~/maps` qua API localhost; traversal/symlink bị từ chối.
- Tab `SLAM && Nav2` bị xoá hoàn toàn; tốc độ/PWM vẫn đọc từ `robot.yaml` lúc init, teleop smoothing/voxel opt-in theo env (mặc định `0`).
- Mặc định runtime không đổi: `cost_mode=legacy`, radius 0, local virtual layer opt-in, Save All không tự apply.
- `no_guard` API yêu cầu `roi_px`; override tính lại candidate trong ROI + xác nhận, không dùng candidate full-map bị chặn.

## 4. Kết luận

Triển khai ADR-094 (phase 1–5) + ADR-095 (phase 6) đạt mức **offline/unit/build PASS**. Phase 5 bổ sung map picker `~/maps`, toggle costmap, bỏ tab `SLAM && Nav2`. Phase 6 thêm: virtual zone mặc định outline, static cleaning key đúng + preserve unknown gốc, guardrail minh bạch + override an toàn (ROI + no_guard + xác nhận), industrial UI (dark chrome + canvas sáng, tab Inspector, HUD/legend/diff, z-index layers). Các phần cần người dùng thao tác trên máy thật (GUI, map thật, Nav2 runtime, RViz) được ghi rõ **NOT TESTED/BLOCKED**, không tính là PASS. Không có hạng mục **FAIL** trong phạm vi đã chạy.

---

## 5. ADR-096 — Palette costmap tĩnh + virtual band 3 lớp (2026-12-02)

### Đã làm

| Hạng mục | Trạng thái | Bằng chứng |
|---|---|---|
| Token palette tĩnh | PASS | `pre_nav_palette.js`: `0 #FEFEFE`, `1..252` lerp `#EEDCE8→#D8B0C8`, `253 #C8F0F0`, `254 #380C44`, `255 #B0B0A8`; Test A so hex + RGB từng mốc. |
| Gradient inflation liên tục | PASS | Khoảng cách tới `inflNear` giảm đơn điệu cost 1 → 128 → 252 (Test A). Không còn bucket 200/50. |
| Alpha preview | PASS | static 0.88/0.55/0.90/1.0; combined 0.62/0.50/0.85/1.0; virtual free 0 + unknown 0.35; edited 1.0 (Test C). |
| Virtual band vector | PASS | halo `#7048B8` → mid `#E050E8` → center `#78F0F0`; bề rộng theo mét, sàn đã duyệt magenta ≥ 0.16 m / violet ≥ 0.22 m (thickness 0.05 → 0.10/0.16/0.22), sàn hiển thị `2.4/zoom` (Test B). |
| Fill no-entry 36 % | PASS | `rgba(224,80,232,0.36)` chỉ khi `filled=true`, vẽ trước band (Test B). |
| Không đổi semantics cost | PASS | `cost: s.cost || 254`, `filled: s.filled === true`; render path không ghi `s.cost`/`s.filled`; không còn `virtualSeedAndCost` trong `buildPreviewImage` (Test D). |
| Overlay không tô đặc | PASS | Hook 4 trong `drawShapeOverlay()` → `SASPreNav.overlayForVirtual()`; index.html có palette script trước `pre_nav.js` (Test D). |
| Palette thuần, offline | PASS | Module không `fs`/`fetch`/DOM; UMD `module.exports` + `SASPalette` (Test D). |
| Screenshot headless | PASS | Test E: Chrome headless 1280×800 và 1024×768; title `VIZ_READY`, PNG > 40 KB. |
| Regression SAS/virtual | PASS | targeted **59 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **769 passed, 3 skipped** (baseline 745 + 24 test mới). |
| Build + hash | PASS | `colcon build --symlink-install --packages-select mecanum_robot` PASS; `sha256sum -c SHA256SUMS` PASS; `nav2_params.yaml` `22bf75ce…64770` không đổi. |
| Docs sync | PASS | `PATCH_NOTES.md` Phase 7, ADR-096, CHANGELOG, STATUS, report; `tools/docs_check.sh --strict` PASS cuối. |

### Không đạt / chưa kiểm (ADR-096)

| Hạng mục | Trạng thái | Lý do / việc cần làm |
|---|---|---|
| GUI thật trên màn hình người dùng | PASS (user visual, 2026-12-03) | User mở `app.py`, bật SAS và xác nhận phần costmap hiển thị đúng. Không có screenshot/log lưu trong repo; Save All/Nav2/RViz live vẫn NOT TESTED. |
| Save All lên `~/maps` thật | NOT TESTED | Unit test chỉ dùng payload/tmp; không ghi đè map người dùng. |
| Nav2/RViz live với band mới | NOT TESTED | Band là preview browser; plugin/WKT vẫn 254. Cần user mở RViz + chạy Nav2 để đối chiếu. |
| Lifecycle `active [3]`, KeepoutFilter | BLOCKED | Giữ nguyên blocker ADR-090/ADR-095; không tự restart/kích hoạt. |
| ZIP upstream `navigation2-humble.zip` | NOT TESTED | Vẫn không tìm thấy trên filesystem; không tuyên bố đã đọc. |

### Kết luận ADR-096

Đạt **offline/unit/build/screenshot PASS**; phần hiển thị GUI được user xác nhận **PASS (visual, 2026-12-03)**. Không có hạng mục **FAIL** trong phạm vi đã chạy. Save All `~/maps` thật, Nav2/RViz live và lifecycle/KeepoutFilter vẫn **NOT TESTED/BLOCKED**, không tính PASS.

### An toàn đã giữ (ADR-096)

- Không đụng `inflation_radius`, `cost_scaling_factor`, `footprint`/`robot_radius`, cost value, `inflateCosts`, `distanceField`, `collectVirtualShapes()` semantics, WKT, `pre_nav_api.py`, plugin C++, `costmap_palette.py`, PGM/YAML.
- Không thêm npm/build/CDN; API vẫn bind `127.0.0.1`; không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean.

---

## 6. Chốt baseline hiển thị — 2026-12-03

- User xác nhận trên `app.py` rằng “những gì tôi muốn hiển thị trên costmap đã thành
  công”. Đây là xác nhận **visual**, không phải xác nhận Save All/Nav2 runtime.
- Đặc tả canonical được tạo tại
  [`docs/SAS_COSTMAP_PREVIEW_SPEC.md`](../SAS_COSTMAP_PREVIEW_SPEC.md), gồm token
  static, alpha theo mode, band 3 lớp, fill 36 %, z-order, cache/version, checklist
  và quy trình đổi màu có kiểm soát.
- Tài liệu liên quan đã đồng bộ: `README.md`, `docs/PROJECT_STATE_AND_RECOVERY.md`,
  `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md`, `PATCH_NOTES.md`, ADR-096,
  `CHANGELOG.md`, `STATUS.md`.
- Không đổi code, test, PGM/YAML, plugin, `nav2_params.yaml` hay meta/forms trong lượt
  chốt này. Save All `~/maps` thật, Nav2/RViz live, lifecycle `active [3]` và
  KeepoutFilter vẫn **NOT TESTED/BLOCKED**.
