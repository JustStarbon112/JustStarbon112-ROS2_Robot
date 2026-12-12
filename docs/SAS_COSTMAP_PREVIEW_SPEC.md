# SAS Pre-Nav costmap preview — đặc tả màu/band đã chốt

> **Trạng thái:** USER VISUAL ACCEPTED · 2026-12-03
> **Phạm vi:** chỉ phần **hiển thị costmap trong browser** của SAS Pre-Navigation Map
> Editor (các mode Static / Virtual / Combined / Edited). Không phải costmap runtime
> Nav2, không phải RViz, không phải Costmap Studio.
>
> **Chốt với user:** ngày 2026-12-03 user xác nhận “những gì tôi muốn hiển thị trên
> costmap đã thành công” sau khi mở `app.py` và bật SAS Map Editor. Đây là baseline
> hiển thị cần giữ; mọi thay đổi màu/alpha/band sau này phải là thay đổi có chủ đích,
> có cập nhật spec + test + version + hash, không được vô tình làm mất.

---

## 1. File nguồn chân lý

| Vai trò | File |
|---|---|
| Token màu + hàm thuần | `src/mecanum_robot/mecanum_robot/sas_map_editor_web/pre_nav_palette.js` |
| Render preview / band / overlay / legend | `src/mecanum_robot/mecanum_robot/sas_map_editor_web/pre_nav.js` |
| Script order + hook overlay | `src/mecanum_robot/mecanum_robot/sas_map_editor_web/index.html` |
| Style legend | `src/mecanum_robot/mecanum_robot/sas_map_editor_web/pre_nav.css` |
| Test khóa hành vi | `src/mecanum_robot/test/test_sas_costmap_palette.py` |
| Ghi chú patch vendor | `src/mecanum_robot/mecanum_robot/sas_map_editor_web/PATCH_NOTES.md` |
| Quyết định kiến trúc | `docs/DECISIONS.md` → ADR-096 |
| LUT RViz/dashboard **khác** | `src/mecanum_robot/mecanum_robot/costmap_palette.py` (ADR-091) |

`pre_nav_palette.js` là UMD: browser dùng `window.SASPalette`, Node test dùng
`module.exports`. `index.html` **phải** nạp file này trước `pre_nav.js`.

---

## 2. Bất biến — không được làm mất

1. **Palette chỉ là hiển thị.** Byte cost Nav2 vẫn là nguồn chân lý: `0` free,
   `1..252` inflation, `253` inscribed, `254` lethal/no-entry, `255` unknown.
2. **Không đổi semantics costmap:** `inflation_radius`, `cost_scaling_factor`,
   `footprint`, `robot_radius`, cost value, `inflateCosts`, `distanceField`,
   `collectVirtualShapes()`, WKT, `pre_nav_api.py`, plugin C++, PGM/YAML.
3. **Virtual no-entry vẫn là cost 254.** Band 3 lớp chỉ là preview; không ghi band
   vào PGM/YAML, không đổi cost của shape.
4. **Không raster hoá virtual vào ảnh preview.** Virtual phải đi qua band vector
   trong `drawVirtualShapes()` để có anti-alias và không tô đặc.
5. **Không tô đặc shape virtual bằng overlay.** Hook trong `drawShapeOverlay()` phải
   nhường shape `target==='virtual'` cho `SASPreNav.overlayForVirtual()`; overlay chỉ
   vẽ ring/handle hoặc viền mảnh khi ẩn costmap.
6. **Palette runtime RViz đồng bộ với SAS (ADR-124).** SAS dùng
   `pre_nav_palette.js` (ADR-096); texture/mesh RViz dùng các token SAS tương ứng
   qua `sas_costmap_byte_rgb()`/`render_costmap_lut_texture()`. LUT ADR-091 vẫn giữ
   làm fallback khi đặt `MECANUM_COSTMAP_PALETTE=rviz`.
7. **Không thêm npm/build/CDN.** Editor vẫn offline; API chỉ bind `127.0.0.1`.
8. **Không đổi mặc định outline:** shape virtual mới có `filled = false`; chỉ tô khi
   user bật *Tô kín vùng (No-Entry)*.

---

## 3. Palette static (byte cost → màu)

Nguồn: `SASPalette.STATIC` + `staticCostRgb()`.

| Cost byte | Loại (`costKind`) | Hex | RGB | Ghi chú |
|---:|---|---|---:|---|
| `0` | `free` | `#FEFEFE` | 254,254,254 | free space, gần trắng |
| `1` | `inflation` | `#EEDCE8` | 238,220,232 | mép ngoài inflation, hồng rất nhạt |
| `128` | `inflation` | `#E3C6D8` | 227,198,216 | trung điểm gradient |
| `252` | `inflation` | `#D8B0C8` | 216,176,200 | sát vật cản, hồng đậm hơn |
| `253` | `inflation` | `#C8F0F0` | 200,240,240 | inscribed, cyan nhạt |
| `254` | `lethal` | `#380C44` | 56,12,68 | obstacle core / no-entry, tím rất đậm |
| `255` | `unknown` | `#B0B0A8` | 176,176,168 | no-information, xám vàng nhạt |

Công thức gradient inflation:

```text
t = (cost - 1) / 251          # 0 tại cost 1, 1 tại cost 252
RGB = lerp(#EEDCE8, #D8B0C8, t)
```

Không còn bucket `200`/`50`, không còn màu `core` teal cũ, không còn free màu be.

### 3.1 Alpha theo mode

Nguồn: `SASPalette.ALPHA`. `costKind(253)` là `inflation`, nên 253 dùng alpha
inflation (không có alpha riêng cho inscribed).

| Mode | free (`0`) | unknown (`255`) | inflation (`1..253`) | lethal (`254`) |
|---|---:|---:|---:|---:|
| `static` | 0.88 | 0.55 | 0.90 | 1.00 |
| `combined` | 0.62 | 0.50 | 0.85 | 1.00 |
| `virtual` | 0.00 | 0.35 | 0.00 | 0.00 |
| `edited` | 1.00 | 1.00 | 1.00 | 1.00 |
| `original` | canvas tắt | canvas tắt | canvas tắt | canvas tắt |

Mode `virtual` cố ý chỉ giữ unknown ở alpha 0.35; free/inflation/lethal trong suốt
để map gốc hiện ra và band virtual nổi trên nền.

Mode `edited` dùng màu rút gọn: free trắng, occupied `#380C44`, unknown `#B0B0A8`,
alpha 1.0.

---

## 4. Virtual band 3 lớp

Nguồn: `SASPalette.VIRTUAL`, `bandPlan()`, `virtualPathSpec()`, `drawVirtualShapes()`.

### 4.1 Màu và thứ tự vẽ

| Lớp | Token | Hex | RGB | Vai trò |
|---|---|---|---:|---|
| halo | `VIRTUAL.halo` | `#7048B8` | 112,72,184 | viền ngoài cùng, tím |
| mid | `VIRTUAL.mid` | `#E050E8` | 224,80,232 | dải giữa, magenta |
| center | `VIRTUAL.center` | `#78F0F0` | 120,240,240 | lõi, cyan |

Thứ tự vẽ **bắt buộc**: violet (rộng nhất) → magenta → cyan (hẹp nhất, nằm trên
cùng). `bandPlan()` trả đúng thứ tự này.

### 4.2 Bề rộng

Bề rộng là **tổng bề rộng stroke**, tính bằng mét, quy đổi sang map-px:

```text
cyan_m    = max(2 × thickness_m, 0.06)
magenta_m = max(cyan_m + 0.04, 0.16)
violet_m  = max(cyan_m + 0.08, 0.22)

width_map_px = max(width_m / resolution, 2.4 / zoom)
```

Với `thickness_m = 0.05` (mặc định):

| Lớp | Bề rộng mét | Tại `resolution=0.0125`, `zoom=1` |
|---|---:|---:|
| cyan | 0.10 | 8.0 map-px |
| magenta | 0.16 | 12.8 map-px |
| violet | 0.22 | 17.6 map-px |

Sàn `2.4 / zoom` giữ band không biến mất khi zoom nhỏ. Sàn mét `0.16`/`0.22`
chỉ áp cho magenta/violet; cyan vẫn theo `2 × thickness_m` (tối thiểu 0.06 m) để
stroke bao quanh tâm shape. Band rộng ra khi `thickness_m` tăng, nhưng không làm
thay đổi vùng cấm thật trong costmap.

### 4.3 Hình học và fill

- Hình kín: `polygon`, `rectangle`, `circle` → `closePath()`.
- Hình mở: `line`/polyline → không close.
- `lineJoin = 'round'`, `lineCap = 'round'`.
- Chỉ `polygon`/`rectangle` có `filled === true` mới được tô nội vùng.
- Màu fill: `rgba(224,80,232,0.36)` — alpha 36 %, vẽ **trước** band.
- Outline mặc định (`filled=false`): không tô nội vùng.
- `filled` chỉ đổi cách hiển thị/WKT; cost của shape không bị band làm thay đổi.

### 4.4 Khi nào band xuất hiện

Band chỉ vẽ khi **cả hai** điều kiện đúng:

1. `PN.costmapVisible === true`
2. `PN.previewMode` là `virtual` hoặc `combined`

Các mode khác:

- `static`: raster static hiển thị; virtual chỉ còn viền cyan mảnh để chọn/kéo.
- `edited`: map đã sửa; virtual chỉ còn viền cyan mảnh.
- `original`: canvas costmap tắt.
- `dynamic`: preview vùng cấu hình động; không vẽ band.

Khi costmap bị ẩn, overlay vẫn vẽ viền cyan mảnh (alpha 0.75) cho shape virtual để
không mất khả năng chọn. Khi band đang hiện, overlay chỉ vẽ ring/handle, không vẽ
body đè lên band.

---

## 5. Thứ tự lớp (z-order)

`SASPalette.layerOrder()` trả:

```text
['map', 'static', 'virtual', 'overlay']
```

Trong `renderPreview()`, thứ tự thực tế:

1. Ảnh raster preview (static/combined/edited/virtual-unknown).
2. Band virtual vector (`drawVirtualShapes()`).
3. Diff canvas nếu có preview cleaning bị chặn.
4. Khung dynamic nếu mode `dynamic`.
5. ROI / overlay chọn shape trên canvas overlay riêng.

Legend canvas lấy màu trực tiếp từ token, không hard-code bản sao.

---

## 6. Legend / UI đã chốt

Legend trong `pre_nav.js` có:

```text
STATIC COSTMAP
254 lethal (core)       #380C44
253 inscribed          #C8F0F0
252 inflation (near)   #D8B0C8  → 1
0 free space           #FEFEFE
255 unknown            #B0B0A8

VIRTUAL LAYER
center line            #78F0F0
magenta band           #E050E8
violet halo            #7048B8

Band là hiển thị; cost plugin virtual vẫn là 254.
```

CSS: `.pn-legend-extra` (nhãn phụ `→ 1`) và `.pn-legend-note` (ghi chú band) trong
`pre_nav.css`. Không thay legend bằng palette RViz.

---

## 7. Cache và version

- `SASPalette.VERSION = '1.0.0'`
- `SASPreNav.version = '1.1.0'`
- Cache preview key gồm: mode, `PAL.VERSION`, kích thước map, `mapVersion`, ROI,
  cost profiles, trạng thái pending/live, và `JSON.stringify(collectVirtualShapes())`.
- Nếu **cố ý** đổi token/alpha/band: tăng `SASPalette.VERSION` để không dùng ảnh
  cache cũ, cập nhật test kỳ vọng, `SHA256SUMS`, `PATCH_NOTES.md`, ADR/CHANGELOG/STATUS.
- Không đổi `PN.version` nếu chỉ sửa docs.

---

## 8. Khác biệt có chủ đích với RViz/dashboard

| Bề mặt | File LUT | `0` | `1..252` | `253` | `254` | `255` |
|---|---|---|---|---|---|---|
| SAS browser preview | `pre_nav_palette.js` | `#FEFEFE` | hồng `#EEDCE8→#D8B0C8` | cyan nhạt `#C8F0F0` | tím đậm `#380C44` | xám vàng `#B0B0A8` |
| RViz / dashboard / Costmap Studio | `costmap_palette.py` (ADR-091) | `(232,232,232)` stand-in | `(v,0,255-v)` | cyan `(0,255,255)` | magenta `(255,0,255)` | `(112,137,134)` |

**Không** thay `costmap_palette.py` bằng token SAS và **không** thay
`pre_nav_palette.js` bằng LUT RViz. Hai bề mặt phục vụ hai mục đích khác nhau; đổi
một bên không được kéo bên kia theo.

---

## 9. Checklist nghiệm thu hiển thị

Trước khi coi một thay đổi UI là “không làm mất costmap”, kiểm đủ:

- [ ] `index.html` nạp `pre_nav_palette.js` **trước** `pre_nav.js`.
- [ ] `Static Cost`: free gần trắng, inflation hồng nhạt→đậm liên tục, inscribed
      cyan nhạt, lethal tím đậm, unknown xám vàng.
- [ ] `Combined`: map gốc vẫn đọc được dưới lớp free alpha 0.62.
- [ ] `Virtual Cost` / `Combined`: band 3 lớp đúng thứ tự violet → magenta → cyan.
- [ ] `thickness_m=0.05` cho tổng 0.10 / 0.16 / 0.22 m.
- [ ] Zoom nhỏ band không biến mất; zoom lớn band vẫn bám biên.
- [ ] Polygon filled: ruột hồng 36 %, band nằm trên, không tô đặc.
- [ ] Polygon outline: không tô ruột.
- [ ] Overlay chỉ ring/handle; không có mảng đặc magenta đè band.
- [ ] Legend có 3 dòng band + ghi chú “cost plugin vẫn là 254”.
- [ ] Ẩn costmap vẫn thấy viền cyan mảnh để chọn shape.
- [ ] Không có stale overlay sau khi đổi map/mode/zoom/pan.
- [ ] `collectVirtualShapes()` vẫn gửi cost 254 và `filled` đúng cờ người dùng.
- [ ] PGM/YAML, WKT, plugin và `nav2_params.yaml` không đổi.

Chạy tối thiểu:

```bash
cd /home/minhquan/DoAn_XeTuHanh_ROS2
node --check src/mecanum_robot/mecanum_robot/sas_map_editor_web/pre_nav_palette.js
node --check src/mecanum_robot/mecanum_robot/sas_map_editor_web/pre_nav.js
python3 -m pytest -q src/mecanum_robot/test/test_sas_costmap_palette.py
(cd src/mecanum_robot/mecanum_robot/sas_map_editor_web && sha256sum -c SHA256SUMS)
./tools/docs_check.sh --strict
```

Nếu có Chrome/Windows, chụp headless ở **1280×800** và **1024×768** để kiểm band/
palette; nếu không có Chrome, ghi rõ **NOT TESTED**, không ghi PASS.

---

## 10. Quy trình nếu muốn đổi màu/band

Đây là thay đổi **có chủ đích**, không phải chỉnh lặt vặt:

1. Tạo backup/snapshot file liên quan.
2. Sửa `pre_nav_palette.js` (và `pre_nav.js`/`index.html` nếu cần).
3. Cập nhật chính spec này, test `test_sas_costmap_palette.py`, `PATCH_NOTES.md`.
4. Tăng `SASPalette.VERSION`; cập nhật `SHA256SUMS`.
5. Thêm ADR/CHANGELOG/STATUS; ghi rõ phần nào là hiển thị, phần nào là cost thật.
6. Chạy test + `docs_check.sh --strict` + kiểm pixel/screenshot nếu có.
7. Xác nhận lại với user trước khi coi là baseline mới.

Nếu chỉ đang sửa CSS/layout/legend, **không** đổi token/alpha/band; chạy lại checklist
và giữ nguyên `SASPalette.VERSION`.

---

## 11. Trạng thái xác minh hiện tại

| Hạng mục | Trạng thái | Ghi chú |
|---|---|---|
| Palette/band trên app.py thật | **PASS (user visual, 2026-12-03)** | User xác nhận hiển thị costmap đúng; không có screenshot lưu trong repo. |
| Unit/screenshot headless | **PASS (2026-12-02)** | 24 test palette; Chrome headless 1280×800 + 1024×768. |
| FULL pytest | **PASS (2026-12-02)** | 769 passed, 3 skipped. |
| Build + `SHA256SUMS` | **PASS (2026-12-02)** | `colcon build --symlink-install --packages-select mecanum_robot`; hash patched files khớp. |
| Save All lên `~/maps` thật | **NOT TESTED** | Chưa có bằng chứng artifact thật trong lượt này. |
| Nav2/RViz live với cost 254 | **NOT TESTED** | Band là preview; runtime chưa chạy lại. |
| Lifecycle `active [3]` / KeepoutFilter | **BLOCKED** | Giữ blocker ADR-090/ADR-095. |

Không có hạng mục **FAIL** đã biết trong phạm vi hiển thị.
