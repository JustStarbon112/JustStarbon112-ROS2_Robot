# SAS Static Costmap ↔ ROS 2 Nav2 / RViz — Audit & Fix

Ngày: 2026-12-05  
Phạm vi: SAS Pre-Nav Editor static costmap preview, palette, RViz layer isolation, và
xác minh calibration 4 bánh sau trim.

> Trạng thái: code + unit/headless test đã chạy. Các mục **chưa xác minh live**
> được ghi rõ ở cuối; không tuyên bố live PASS khi chưa chụp/đo.

---

## 1. Pipeline dữ liệu hiện tại

```text
SLAM / map editor
  PGM + YAML (image, resolution, origin, negate, thresholds)
    -> SAS Pre-Nav Editor load map (giữ hướng ảnh, hàng 0 = trên)
    -> buildPreviewImage()
         staticSeedPadded()  (chỉ occupied cells, offset pad)
         distanceField()     (exact Euclidean distance transform)
         inflateCosts()      (Nav2 InflationLayer formula)
         palette SAS         (0 / 1..252 / 253 / 254 / 255)
    -> Save All (PGM/YAML gốc hoặc bản *_pre_nav_*, KHÔNG ghi padding vào map)
    -> ROS 2 map_server
    -> Nav2 global_costmap
         static_layer (254 từ occupied, giữ unknown 255)
         inflation_layer (234..? / 253 / 254)
    -> /global_costmap/costmap + /global_costmap/visual_mesh
    -> RViz (một lớp mesh, không bật native Map/cloud trùng)
```

Map đang dùng trong lần kiểm tra:

```text
/home/minhquan/maps/DoAn_map_normalized_4x_pre_nav_20261204_161430/map.yaml
PGM: 340 × 344
resolution: 0.0125 m/px
origin: (-0.869, -1.790, 0.000)
```

Đặc tả prompt ghi `340 × 434`. Đây là **map tham chiếu khác** hoặc số liệu từ
một snapshot khác. Không có thay đổi PGM/YAML nào để ép map hiện tại thành
340 × 434. Nếu cần đúng map 340 × 434, phải chọn đúng file YAML/PGM trước.

---

## 2. File / function liên quan

| Thành phần | File / function |
|---|---|
| SAS palette | `src/mecanum_robot/mecanum_robot/sas_map_editor_web/pre_nav_palette.js` |
| SAS preview | `src/mecanum_robot/mecanum_robot/sas_map_editor_web/pre_nav.js` — `buildPreviewImage`, `staticSeedPadded`, `previewPadCells` |
| SAS API | `src/mecanum_robot/mecanum_robot/pre_nav_api.py` |
| Nav2 config | `src/mecanum_robot/config/nav2_params.yaml` |
| Runtime palette | `src/mecanum_robot/mecanum_robot/costmap_palette.py` — `sas_costmap_byte_rgb`, `active_costmap_byte_rgb` |
| Runtime texture | `src/mecanum_robot/mecanum_robot/costmap_texture.py` — `render_costmap_lut_texture` |
| Costmap mesh | `src/mecanum_robot/mecanum_robot/costmap_visualizer.py` |
| RViz config | `src/mecanum_robot/rviz/mecanum_mapping.rviz`, `mecanum_nav2.rviz` |
| RViz runtime | `src/mecanum_robot/mecanum_robot/rviz_mode_manager.py` |
| Layer probe | `scripts/rviz_layer_probe.py` |
| Calibration | `scripts/calibrate_mecanum_8_directions.py` |

---

## 3. Thuật toán inflation của SAS (trước và sau)

### Trước

- `distanceField()` dùng **8-neighbour chamfer**.
- Khoảng cách chéo bị ước lượng thành `2` thay vì `sqrt(2)` ở một số bước.
- `inflateCosts()` dùng `253 * exp(-k * (d - inscribed) / (radius - inscribed))`.
- `inscribed` hard-code `max(resolution, 0.14)`.

Hệ quả:

- Dải inflation lệch xa hơn so với Nav2 ở hướng chéo.
- Gradient cost khác Nav2 vì Nav2 không chia cho `(radius - inscribed)`.
- Các vật cản bất quy tắc / tường dài có thể bị “phồng” không đều.

### Sau

- `pre_nav_palette.js` có `distanceField()` dùng **exact squared Euclidean
  distance transform** (Felzenszwalb–Huttenlocher, separable 1-D lower envelope).
- `inflateCosts()` khớp `nav2_costmap_2d/inflation_layer.hpp`:

```text
d == 0                  -> 254 (seed)
d <= inscribed_radius   -> 253
d > inscribed           -> floor(252 * exp(-k * (d - inscribed)))
```

- `inscribed_radius` vẫn lấy 0.14 m theo `nav2_params.yaml` / project radius.
- Không đổi cost value để “làm màu đẹp”.

---

## 4. Thuật toán inflation của Nav2

`nav2_costmap_2d/InflationLayer`:

```text
distance transform (Euclidean, đơn vị cell)
d * resolution <= inscribed_radius        -> 253
d > inscribed                              -> 252 * exp(-k * (d - inscribed))
seed lethal                                -> 254
unknown                                    -> 255 (không inflate nếu không bật inflate_unknown)
```

Cấu hình hiện tại:

```text
resolution: 0.0125 (global map) / 0.025 (costmap)
inflation_radius: 0.34
cost_scaling_factor: 10.0
footprint: [[0.19,0.14],[0.19,-0.14],[-0.19,-0.14],[-0.19,0.14]]
robot_radius / inscribed: 0.14
```

---

## 5. Nguyên nhân chênh lệch

1. **Chamfer distance** của SAS cũ ≠ Euclidean distance của Nav2.
2. **Công thức cost** của SAS cũ chia thêm `(radius - inscribed)`; Nav2 không chia.
3. **Padding** đã có từ ADR-114 (`ceil(radius/resolution) + 2`, display-only).
   Không phải nguyên nhân chính; cần giữ và kiểm tra origin.
4. **RViz red/pink** chủ yếu không phải static inflation:
   - local costmap new-obstacle accent (`#D83D62`, halo `#E85B83`) nằm trong
     `/local_costmap/visual_mesh`;
   - `/perception/new_obstacles_markers` (map-change node);
   - `/map_3d/visual_mesh` (camera/OctoMap, màu hổ phách).
5. **Map dimension mismatch** 340×344 (file đang dùng) vs 340×434 (prompt):
   không được tự sửa map; phải chọn đúng map.

---

## 6. Nguồn các vùng đỏ/hồng trong RViz

Đã trace theo topic:

| Topic | Nguồn | Vai trò |
|---|---|---|
| `/global_costmap/visual_mesh` | `costmap_visualizer.texture_marker` | Static + Inflation, LUT SAS |
| `/local_costmap/visual_mesh` | `costmap_visualizer.new_obstacles_marker` / `mesh_marker` | Local window; new obstacle accent đỏ/hồng |
| `/perception/new_obstacles_markers` | `map_change_node` | Vật cản mới đối chiếu map, màu đỏ |
| `/map_3d/visual_mesh` | map 3D / camera | Vật cản 3D, màu hổ phách |
| `/scan/visual` | LiDAR | Tia quét đỏ |
| `/map/visual_mesh` | laptop controller | Nền map occupancy, không phải inflation |

Các vùng đỏ/hồng **không được xóa** nếu là dynamic obstacle hợp lệ. Cách xử lý:
tách display/profile, không trộn với static inflation.

---

## 7. Kết quả kiểm tra từng display

Đã bổ sung profile runtime:

```bash
MECANUM_RVIZ_LAYER_PROFILE=static | global | local | lidar | camera | nav2 | combined
```

- `static`: map + global static/inflation mesh.
- `global`: map + global mesh.
- `local`: map + local window.
- `lidar`: map + LiDAR.
- `camera`: map + camera 3D.
- `nav2` (mặc định): map + global + local + LiDAR; dynamic/camera **tắt**.
- `combined`: tất cả, gồm dynamic/camera.

Công cụ sinh config kiểm tra:

```bash
python3 scripts/rviz_layer_probe.py --out-dir /tmp/mecanum_rviz_profiles
rviz2 -d /tmp/mecanum_rviz_profiles/mecanum_static.rviz
```

Đã kiểm tra config-level:

```text
static   -> /map/visual_mesh, /global_costmap/visual_mesh
global   -> /map/visual_mesh, /global_costmap/visual_mesh
local    -> /map/visual_mesh, /local_costmap/visual_mesh
lidar    -> /map/visual_mesh, /scan/visual
camera   -> /map/visual_mesh, /map_3d/visual_mesh
nav2     -> map + global + local + scan; dynamic/camera off
combined -> map + global + local + scan + new obstacles + 3D
```

Chưa chụp ảnh RViz live trong lần build này; xem mục 14.

---

## 8. Sai lệch tọa độ / cost value

- Không sửa PGM/YAML gốc.
- `staticSeedPadded()` đặt map tại `(pad, pad)`, `buildPreviewImage()` vẽ tại
  `(-pad, -pad)`; origin map gốc không đổi.
- Padding chỉ nằm trong canvas preview; không ghi vào map, không đưa vào Nav2.
- Vùng ngoài map trong preview: chỉ vẽ inflation nếu có; còn lại alpha 0,
  **không** chuyển thành Free hoặc Unknown.
- Unknown trong map vẫn 255; không bị biến thành Free.
- Cost 254 vẫn là lethal; 253 inscribed; 1..252 inflation; 255 unknown.

---

## 9. Giải pháp đã chọn

1. Thay chamfer bằng exact Euclidean distance transform.
2. Dùng đúng công thức Nav2 (`252 * exp(-k * (d - inscribed))`).
3. Giữ padding display-only; kiểm tra grid padding/origin.
4. Giữ palette SAS làm canonical cho runtime RViz.
5. Tách layer RViz bằng profile; default `nav2` không bật dynamic/camera.
6. Không sửa map gốc, không xóa dynamic obstacle, không đổi controller/planner.

---

## 10. File đã chỉnh sửa

```text
src/mecanum_robot/mecanum_robot/sas_map_editor_web/pre_nav_palette.js
  - VERSION 1.1.0
  - exact distanceField() + inflateCosts() (export cho test)
src/mecanum_robot/mecanum_robot/sas_map_editor_web/pre_nav.js
  - dùng PAL.distanceField/PAL.inflateCosts
  - bỏ chamfer + công thức cũ
src/mecanum_robot/mecanum_robot/rviz_mode_manager.py
  - LAYER_PROFILES, DYNAMIC_TOPICS, apply_layer_profile()
  - default nav2 ẩn dynamic/camera
scripts/rviz_layer_probe.py
  - sinh config A–F
src/mecanum_robot/test/test_sas_costmap_palette.py
  - test exact EDT, Nav2 cost, padding ngoài map
src/mecanum_robot/test/test_rviz_windows.py
  - test profile isolation
src/mecanum_robot/test/test_calibrate_8dir_math.py
  - CPR-normalized spread + PWM balance math
scripts/calibrate_mecanum_8_directions.py
  - max_rpm_verification (60 RPM, closed-loop, actual Nav2 path)
  - max_pwm_verification (PWM 200 + script-side trim, vì PWM4 bỏ qua pwmTrim)
  - spread theo encoder travel/CPR, không dùng raw counts
```

Không chỉnh:

```text
PGM/YAML gốc
nav2_params.yaml
controller/planner
LiDAR/camera driver
STM32 firmware
```

---

## 11. Thay đổi cụ thể

### 11.1. Exact EDT

`distanceField(seed, width, height, maxCells)` chạy 1-D transform theo cột rồi
hàng; trả khoảng cách Euclidean (cell). Không còn sai số chéo kiểu chamfer.

### 11.2. Cost formula

`inflateCosts()` giữ seed 254; `d <= inscribed` => 253; còn lại
`floor(252 * exp(-k * (d - inscribed)))`, clamp 1..253.

### 11.3. RViz profile

`apply_layer_profile()` chỉ bật topic thuộc profile; các topic native Map/cloud
vẫn bị `_sanitize_displays` tắt trên llvmpipe. Dynamic layers chỉ bật ở
`combined`/`camera` (3D) hoặc `combined` (new obstacles).

### 11.4. Calibration

- 35 RPM: kiểm tra trim thường.
- 60 RPM: kiểm tra closed-loop tối đa, đúng đường WHEELRPM mà Nav2 dùng.
- PWM 200: `PWM4` của firmware **bỏ qua pwmTrim**, nên script cộng trim và
  clamp từng bánh về 200; đây là phép đo PWM max thực tế.
- Spread tính bằng `encoder_delta / encoder_cpr`, không dùng raw counts vì 4
  encoder có CPR khác nhau.

---

## 12. Cấu hình giữ nguyên

```text
nav2_params.yaml hash: 22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770
inflation_radius: 0.34
cost_scaling_factor: 10.0
inscribed/robot_radius: 0.14
virtual layer semantics: giữ nguyên
SAS palette tokens: giữ nguyên
```

---

## 13. Kết quả kiểm thử

Đã chạy:

```text
pytest test_sas_costmap_palette.py                 32 passed
pytest test_rviz_windows.py                       15 passed, 1 skipped
pytest targeted costmap/RViz (7 files)            93 passed, 2 skipped
pytest test_vehicle_store + map_tools_and_ai_ui   15 passed
pytest src/mecanum_robot/test                     731 passed, 2 skipped
pytest src/mecanum_ai/test + virtual_layer/test   133 passed, 2 skipped
node --check pre_nav.js / pre_nav_palette.js      PASS
py_compile rviz_mode_manager / layer_probe        PASS
rviz_layer_probe.py                               sinh đủ 7 profile
colcon build --packages-select mecanum_robot      PASS
tools/docs_check.sh                               PASS
```

Calibration:

```text
- 60 RPM closed-loop, 8 hướng, 20 s/hướng, nghỉ 5 s
- trim áp: [10, -20, 15, -10]
- worst spread: 1.284 % tại forward_right (limit 2.00 %)
- 55 RPM (PWM phản hồi ~205–220): 1.534 % tại right
- retry riêng các hướng vượt ngưỡng: có (tối đa 2)
- report: scripts/8dir_max_pwm_2026-12-05.json,
  scripts/8dir_pwm200_equiv_2026-12-05.json
- trim đã lưu: ~/.config/mecanum_robot/wheel_pid.json
```

Lưu ý PWM4:

```text
Firmware PWM4 điều khiển trực tiếp và BỎ QUA pwmTrim.
Đo PWM4=200 với trim [200,180,200,190] cho spread rất lớn (không đạt).
Đây là giới hạn của đường chẩn đoán open-loop, không phải đường Nav2.
Đường thực tế WHEELRPM 60 RPM đã đạt 1.284 % sau retry.
```

Headless screenshot SAS preview: nằm trong test_sas_costmap_palette.py và PASS.

Đo trực tiếp map đang dùng (340×344, res 0.0125, radius 0.34):

```text
padding = 30 cells
padded grid = 400×404
occupied cells = 12,871
exact EDT + inflation = 17 ms
cells outside original map with inflation = 20,102
  inscribed (253) = 3,801
  inflation 1..252 = 16,301
max finite distance = 29.155 cells
```

Kết quả này xác nhận dải inflation phía ngoài tường không bị cắt tại biên
ảnh và padding display-only hoạt động trên map thật.

---

## 14. Chưa thể xác minh trong môi trường hiện tại

- Chưa chụp ảnh RViz live với từng profile A–F trong lần build này.
- Chưa chạy Nav2 goal trên sàn sau thay đổi; calibration đang ở trạng thái bánh kê.
- Chưa xác minh map 340×434 (prompt) vì file đang dùng là 340×344.
- Chưa xác minh PWM 100 trên cả 8 hướng.
- Chưa có phép đo PWM4=200 open-loop đạt ≤2 %; firmware PWM4 bỏ qua pwmTrim.
  Đường WHEELRPM 60 RPM (Nav2 thực tế) đã đạt 1.284 %.
- Trim bánh kê vẫn là provisional cho đến khi test trên sàn.
