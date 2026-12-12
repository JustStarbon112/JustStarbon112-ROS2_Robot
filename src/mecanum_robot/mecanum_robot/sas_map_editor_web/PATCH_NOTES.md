# Patch notes — SAS Map Editor → Pre-Navigation Map Editor

Gốc: SAS Map Editor, commit `39f6bf98798c26928263bf3b86db4f23dca9f2b6`
(xem `UPSTREAM.md`, `SHA256SUMS.upstream`, `LICENSE`). Không fork editor mới.

## Patch trên `index.html` (tối thiểu)

1. Thêm `<link rel="stylesheet" href="pre_nav.css">` **sau** khối `<style>` upstream
   để theme industrial trong `pre_nav.css` thắng cascade mà không phải sửa CSS gốc.
2. Thêm `<div id="pre-nav-root"></div>` trong right panel (trước `shortcuts`).
3. Thêm `<script src="pre_nav.js"></script>` sau script upstream, trước `</body>`.

Không sửa state/toolbar/project/download/undo/redo/rotation/PGM/YAML/keep-out của upstream.

## File mới

- `pre_nav.js` — patch runtime: 6 preview mode, Static Cleaning (7 op + ROI/no-guard/preview/commit/undo),
  Costmap Settings (static/dynamic/virtual), Virtual Obstacle Editor (world frame `map`, WKT round-trip),
  Save All. Mọi dữ liệu mới nằm trong `snap.preNav` của `.sasmap.json`.
- `pre_nav_palette.js` — ADR-096: token màu + hàm thuần (`staticCostRgb`, `previewAlpha`,
  `bandPlan`, `virtualPathSpec`, `layerOrder`). UMD để test bằng Node, không đọc/ghi file.
- `pre_nav.css` — style preview-only; không đổi theme/LUT/master costmap.
- `SHA256SUMS.upstream` — hash gốc để đối chiếu provenance.

## ADR-094 Phase 5 (map picker + costmap toggle)

- `pre_nav.js` tạo thêm panel **MAP TRONG ~/maps** ngay trong `#pre-nav-root` (không sửa thêm `index.html`):
  combo map, **Tải lại ~/maps**, **Mở map đã chọn**. Dùng 2 route GET chỉ đọc
  `/api/maps` và `/api/map-file` của `sas_map_editor.py`; fetch YAML/PGM rồi gọi lại
  `handleFiles()` upstream. Không còn hộp thoại Windows Downloads.
- Dashboard truyền `?load=<đường dẫn ~/maps>` để mở thẳng map đã chọn; web đọc query này
  một lần lúc boot.
- Nút **Hiện costmap / Ẩn costmap** nằm trong PRE-NAVIGATION PREVIEW. State
  `PN.costmapVisible` được lưu trong `snap.preNav.costmapVisible`. Khi ẩn vẫn giữ outline ROI.
- Sau `SAVE ALL`: tự bật preview `Combined`, refresh danh sách ~/maps, và có nút
  **Tải lại map vừa lưu** để load lại chính artifact trong `output_dir` nhằm đối chiếu.
- `pre_nav.css` chỉ thêm style cho select/button của panel mới. Palette preview không đổi.

## Phase 6 — outline mặc định, cleaning có tác dụng, industrial UI (2026-12-01)

### Virtual zone: outline là mặc định

- `decorateVirtual()` tạo shape mới với `filled = false`, tên `Virtual zone`.
- Checkbox **Tô kín vùng (No-Entry)** mặc định unchecked; `collectVirtualShapes()` chỉ
  gửi `filled: true` khi cờ thật sự bật (`s.filled === true`), không còn `!== false`.
- `pre_nav_api.shapes_to_virtual()` không còn ép `rectangle` thành filled; rectangle
  outline đi qua nhánh `VirtualShape(..., closed=False)`.
- `virtual_geometry.VirtualShape.form()` lặp điểm đầu ở cuối open polygon để plugin
  C++ vẽ đủ cạnh cuối; form filled vẫn dùng `POLYGON((), ...)`.
- Preview cost vẽ open polygon theo chu vi, chỉ tô khi `filled=true`. Legend canvas
  hiển thị 254/253/200/50, unknown và màu diff.

### Static cleaning

- Sửa key JS `wall_thickness_cm` → `target_wall_thickness_cm` (đúng tham số Python
  `reduce_wall_thickness`), nên **Giảm dày tường** không còn im lặng bỏ qua.
- Thêm tham số nâng cao: dày speck tối đa, bán kính cô lập, giảm dày tối đa,
  tường đặc, lấp unknown tối đa, free speck tối đa.
- `_to_gray_preserving()` chỉ đổi pixel có class thay đổi; no-op trả **byte-identical**,
  giữ unknown gốc (ví dụ 147) thay vì đổi toàn bộ sang 205.
- API trả cả `map_data_b64` (accepted) và `proposed_map_data_b64` (candidate), kèm
  `report.proposed_diff`. Khi guardrail chặn, UI vẫn hiển thị candidate + lý do +
  danh sách component nhiễu, thay vì xoá preview.
- Override chỉ mở khi đã chọn ROI **và** bật no_guard; API từ chối `no_guard` không
  có `roi_px`. Nút override **tính lại** candidate trong ROI rồi mới áp dụng, không
  dùng lại candidate full-map đã bị chặn.

### Industrial UI

- `pre_nav.css` được load sau CSS upstream: dark industrial chrome, canvas sáng,
  accent cyan/amber, typography sans (không serif italic cho heading kỹ thuật).
- Inspector phải được tab hoá bởi `buildInspectorTabs()`: Vẽ / Vùng ảo / Làm sạch /
  Costmap / Lưu / Help. Không xoá primitive hay panel upstream.
- Canvas có HUD `LOCAL PREVIEW`, legend costmap/diff và z-index tách lớp map/mask/
  preview/overlay; shape handles luôn nằm trên costmap preview.

## Phase 7 — ADR-096: palette tĩnh theo token + virtual band 3 lớp vector (2026-12-02)

### Bốn patch trên `index.html` (tối thiểu, không fork)

1. `<link rel="stylesheet" href="pre_nav.css">` sau khối `<style>` upstream.
2. `<div id="pre-nav-root"></div>` trong right panel.
3. `<script src="pre_nav_palette.js"></script>` **trước** `<script src="pre_nav.js"></script>`.
4. Hook đầu `drawShapeOverlay()`: shape `target==='virtual'` (hoặc `s.virtual===true`) được
   nhường cho `SASPreNav.overlayForVirtual()` — chỉ ring/handle, không tô đặc đè band.

### Preview static

- Bảng màu cũ (`core` teal, bucket 200/50, free be) thay bằng token tập trung:
  `0 #FEFEFE`, `1..252` lerp `#EEDCE8 → #D8B0C8`, `253 #C8F0F0`, `254 #380C44`,
  `255 #B0B0A8`.
- Ảnh preview giờ ghi alpha thật (static free 0.88 / unknown 0.55 / inflation 0.90 /
  lethal 1.0; combined 0.62 / 0.50 / 0.85 / 1.0) nên map gốc vẫn đọc được.
- Gradient inflation liên tục theo cost, không còn nhảy bucket.

### Preview virtual

- Bỏ raster virtual khỏi render path (`virtualSeedAndCost()` chỉ còn cho test/save);
  `buildPreviewImage()` chỉ dựng static/combined/edited.
- `renderPreview()` vẽ band vector trong cùng transform map-px: halo `#7048B8` →
  mid `#E050E8` → center `#78F0F0`, bề rộng theo mét (cyan = `max(2×thickness,0.06)`,
  magenta = `max(cyan+0.04,0.16)`, violet = `max(cyan+0.08,0.22)`), sàn
  `max(band/res, 2.4/zoom)` map-px, join/cap round, polygon closePath.
- `filled=true` tô `rgba(224,80,232,0.36)` trước band; mặc định outline không tô.
- Cost plugin/WKT/no-entry vẫn là 254 — band chỉ là hiển thị.

### Legend & cache

- Legend lấy màu từ `SASPalette.STATIC`/`VIRTUAL`, thêm 3 dòng band và ghi chú
  “Band là hiển thị; cost plugin virtual vẫn là 254”.
- Cache preview key thêm `PAL.VERSION` + `JSON.stringify(collectVirtualShapes())` để
  không dùng ảnh cũ sau khi đổi token/shape.

### File/test

- Mới `pre_nav_palette.js` (UMD, thuần, không DOM/fs) + `test/test_sas_costmap_palette.py`
  (Test A–E: token, gradient, band, alpha, guardrail, screenshot headless 1280×800 và
  1024×768).
- `SHA256SUMS` cập nhật hash `index.html`, `pre_nav.css`, `pre_nav.js` và thêm
  `pre_nav_palette.js`.

## Baseline hiển thị đã user duyệt — 2026-12-03

- User xác nhận trên `app.py` rằng phần costmap hiển thị đã đúng. **Không** đổi code
  trong lượt chốt này; chỉ ghi đặc tả và đồng bộ tài liệu.
- Đặc tả canonical: `docs/SAS_COSTMAP_PREVIEW_SPEC.md` (token static, alpha theo mode,
  band 3 lớp, fill 36 %, thứ tự lớp, cache/version, checklist và quy trình đổi màu).
- Mọi thay đổi palette/alpha/band sau này phải cập nhật spec + test
  `test_sas_costmap_palette.py`, tăng `SASPalette.VERSION`, cập nhật `SHA256SUMS`,
  `PATCH_NOTES.md`, ADR/CHANGELOG/STATUS. Không thay bằng LUT RViz ADR-091.
- Save All `~/maps` thật, Nav2/RViz live và lifecycle vẫn **NOT TESTED/BLOCKED**.

## Phase 8 — một pipeline làm sạch + preview/undo (2026-12-03)

- Thay 7 nút clean rời bằng một nút **LÀM SẠCH BẢN ĐỒ** gọi `op=auto_pipeline`.
- Backend chạy `run_clean_pipeline()` một lần từ map đã commit (không chain preview),
  trả `pipeline_stages`, stats/diff và guardrail. Thứ tự stage nằm trong
  `mecanum_robot/map_clean_pipeline.py`.
- `clear_outside_walls_preserve_regions()` giữ mọi vùng trống đủ lớn; chỉ xoá đốm nhỏ,
  không xoá phòng tách rời.
- UI thêm `Trước / Sau / Khác biệt`, bảng thống kê stage và `Hoàn tác` snapshot 5 mức.
- Không ghi file; Save All vẫn là thao tác riêng.

## Phase 9 — SAVE gửi thẳng map sang AMCL + Nav2 (2026-12-03)

- Nút `Save` trên toolbar không còn tải `.sasmap.json` về Downloads Windows.
- `pre_nav.js` override `Save` + `Ctrl+S` để gọi `/api/save-all` với
  `apply_to_amcl_nav2: true`; backend ghi 8 artifact vào thư mục mới trong
  `~/maps` và phát callback `map.yaml` sang dashboard Qt.
- Dashboard tự chọn exact `map.yaml` mới trong combo `Bản đồ (AMCL + Nav2)`.
- Nếu AMCL/Nav2 đang chạy: hộp thoại `Chỉ lưu` / `Dừng & nạp map mới`.
  `Dừng & nạp` đưa robot về STOP, dừng Nav2/AMCL, chọn map mới, bật lại AMCL;
  **không tự bật Nav2**.
- `SAVE ALL (backup, không gửi)` vẫn là bản backup thuần, không tự áp dụng.
- `Xuất project (.sasmap.json)` là nút riêng để giữ round-trip upstream.
- `pre_nav_api.save_all()` trả thêm `map_yaml`; HTTP handler trả
  `dashboard_notified` để UI báo nếu dashboard không nhận được callback.

## ADR-114 — Static preview padding ngoài biên (2026-12-04)

- `pre_nav.js` mở rộng **raster preview static/combined** thêm
  `ceil(static inflation_radius / map resolution) + 2` ô mỗi phía.
  Seed gốc được đặt tại offset `(pad,pad)`, padding không seed; distance
  transform/inflation tính trên grid mở rộng.
- Ô ngoài map chỉ vẽ band inflation nếu cost > 0, ngược lại alpha 0;
  unknown/free/obstacle bên trong PGM giữ nguyên logic và palette.
- `drawImage` dùng offset `(-pad,-top)`; `autoFit` cộng padding khi costmap bật.
- Có trần `PREVIEW_MAX_PAD_CELLS=256`, `PREVIEW_MAX_PIXELS=32M` và fallback
  `W×H` nếu dựng padding lỗi; `PN.previewPaddingEnabled=false` là kill switch.
- Không đổi PGM/YAML, `state.map`, `basePayload`, Virtual Layer, Polygon hay
  Nav2 runtime; `SHA256SUMS` cập nhật theo asset web.

## Hành vi cố tình giữ

- `TARGET_INFO` upstream: wall=0, erase=255, unscan=205, keepout mask=0. Target `virtual` chỉ tồn tại trong JS patch, **không rasterize vào PGM**.
- `downloadMap()` vẫn xuất map upstream; shape ảo bị skip qua wrapper `rasterizeShape`.
- Palette preview (theo token ADR-096) **không** đổi RViz master costmap; byte cost/plugin/WKT giữ nguyên.
- Không CDN/npm/build; không gọi ROS/motor/runtime từ browser.
- ADR-137 (2026-12-06): token static đo từ ảnh tham chiếu arXiv "Natural-Language to Nav2" (tường #450949, inscribed #C3FBFD,
  dải inflation hai tông hồng #DEB6C8→#DAB6CC / lavender #CCB5DD→#C8B5E1 tô theo khoảng cách chuẩn hoá, ranh giới 43 %);
  `setInflationParams`/`staticLut`; alpha static free/inflation = 1.0. Byte cost không đổi.
- ADR-138 (2026-12-06): ô chưa biết trong bán kính inflation (phía ngoài tường bao) tô màu dải thay vì xám — chỉ hiển thị;
  alpha inflation chế độ Combined = 1.0 ⇒ dải đậm đều trong và ngoài mép map. Byte cost Nav2 không đổi.
- ADR-139 (2026-12-06): ô chọn bản đồ ~/maps dời lên đầu panel FILES bên trái, nhóm theo map SLAM ([SLAM gốc] / [Đã sửa]),
  chọn là mở; lưu trùng nội dung ⇒ server trả UNCHANGED (không ghi, không tạo bản mới).
- 2026-12-06: đổi thông số Costmap settings ⇒ đánh dấu chưa lưu (nút Lưu & gửi sáng); mở map ⇒ nạp thông số đã lưu qua
  `/api/cost-profile` (cùng file Nav2 đọc). "Làm sạch ngoài map" gọn tường, giữ nguyên vật bên trong (server).
