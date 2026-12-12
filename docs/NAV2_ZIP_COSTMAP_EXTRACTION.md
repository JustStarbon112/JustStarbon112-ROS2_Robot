# Trích xuất cấu hình/màu từ 3 nguồn bên ngoài (2026-11-27)

> Tài liệu **bằng chứng trích xuất**, không vendor source vào repo. Runtime Nav2 vẫn **NOT VERIFIED**.
>
> **Phạm vi màu:** tài liệu này mô tả LUT RViz/zip và Costmap Studio (ADR-091), **không**
> phải palette SAS Pre-Nav. SAS browser preview dùng bảng riêng đã chốt tại
> [`docs/SAS_COSTMAP_PREVIEW_SPEC.md`](SAS_COSTMAP_PREVIEW_SPEC.md); hai bảng màu cố ý
> khác nhau và không được copy lẫn nhau.

## 1. `navigation2-humble.zip`

### 1.1 Global costmap — `nav2_bringup/params/nav2_params.yaml`

Trích dòng 226–259 (plugin order và inflation):

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 1.0
      publish_frequency: 1.0
      global_frame: map
      robot_base_frame: base_link
      use_sim_time: True
      robot_radius: 0.22
      resolution: 0.05
      track_unknown_space: true
      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 3.0
          obstacle_max_range: 2.5
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.55
```

### 1.2 Màu RViz

`nav2_bringup/rviz/nav2_default_view.rviz` có `Color Scheme: costmap` cho cả
`Global Costmap` và `Local Costmap`. Zip này **không chứa định nghĩa RGB** của scheme
(định nghĩa nằm ở plugin RViz ngoài zip), nên Studio không tự bịa màu từ zip này.

## 2. `AMR-Mastery-…zip`

`mechabot_ws/src/mechabot_navigation/config/costmap.yaml`:

```yaml
update_frequency: 1.0
publish_frequency: 1.0
global_frame: map
robot_base_frame: base_footprint
robot_radius: 0.165
resolution: 0.05
track_unknown_space: true
plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
inflation_layer:
  cost_scaling_factor: 15.0
  inflation_radius: 0.20
```

`mechabot_localization/rviz/global_localization.rviz` cũng dùng `Color Scheme: costmap`.

## 3. `nav2-virtual-layer-main`

Thư mục: `/mnt/c/Users/Admin/Downloads/nav2-virtual-layer-main/nav2-virtual-layer-main/`.

- `readme.md` ghi mức cost `254` lethal, `253` inscribed, `200` high, `128` medium, `1–50` low;
  ảnh demo mô tả “cyan and magenta boundaries”.
- `nav2_virtual_layer/src/virtual_layer.cpp` chỉ đặt màu **chữ marker** qua `text_color_r/g/b/a`
  (mặc định đen). **Không có hằng số RGB cho polygon** trong C++.
- Màu polygon lấy từ `docs/virtual_layer.gif` + `docs/virtual_layer_diff_cost.gif`.
  Sample màu chủ đạo (GIF bị lượng tử hoá nên là giá trị gần đúng):
  magenta `(180, 72, 170)`, cyan `(72, 252, 255)`, vàng `(252, 252, 170)`,
  xanh lá `(72, 252, 170)`, xanh dương `(36, 252, 255)`.

## 4. Quyết định áp vào Studio (offline)

1. Preset mặc định mới **`Zip Hybrid (k=3.0, r=0.34)`**: giữ cấu trúc
   `static → obstacle → inflation` của cả 2 zip, virtual layer do launch riêng chèn
   sau `static_layer`; giữ `k=3.0 / r=0.34 / inscribed=0.14` đã chốt của dự án.
2. `resolution` **không copy 0.05** của zip mà lấy theo map đang mở
   (`0.0125` với `room_map_normalized_4x.yaml`).
3. `nav2_param_template` trong `profile.py` phản ánh cấu trúc zip để kiểm thử;
   **không ghi** `nav2_params.yaml` khi chưa có phép riêng.
4. Bảng màu Virtual Layer chỉ áp cho **polygon khép kín** trên canvas của Studio.
   Line/circle/polygon mở giữ LUT dùng chung hiện có. Riêng **ô costmap trong cửa sổ
   Xem trước** dùng **duy nhất** `rviz_costmap_byte_rgb()` theo ADR-072; user đã xác nhận
   đây là bảng màu đúng với file zip. Dashboard/cloud/RViz vẫn dùng `costmap_byte_rgb()` cũ.

## 5. LUT Xem trước Studio — chỉ RViz costmap (ADR-072)

User báo tường tĩnh trong preview hiện magenta/cyan giống chi phí ảo. Nguyên nhân ban đầu:
`CostmapPreviewDialog.set_image()` dùng `costmap_byte_rgb()` cũ (`254 #932d9d`, `253 #9aeff8`),
trùng tông với palette polygon vừa thêm. Đã kiểm tra source để không đoán màu:

- `ros-navigation/navigation2` humble `nav2_costmap_2d/src/costmap_2d_publisher.cpp`:
  `cost 0→OGrid 0`, `1..252→1+(97*(c-1))/251`, `253→99`, `254→100`, `255→-1`.
- `ros2/rviz` humble `rviz_default_plugins/src/.../palette_builder.cpp`,
  `makeCostmapPalette()`: `1..98 → (v, 0, 255-v)` với `v=255*i/100`,
  `99 = (0,255,255)` cyan, `100 = (255,0,255)` purple, `-1 = (112,137,134)`.

Các thử nghiệm trước đó (ADR-069/070/071) thêm LUT custom và chế độ phân biệt nguồn, nhưng user
chốt **`RViz costmap (khớp file zip)` là đúng** và chọn **“Chỉ giữ RViz”**. ADR-072 gỡ combo
`Bảng màu` cùng hai chế độ kia; preview giờ là một ảnh LUT duy nhất:

| Cost byte | RGB | Ghi chú |
|---|---|---|
| `0` | `(232,232,232)` | RViz để alpha=0; RGB preview dùng nền xám thay thế |
| `1..252` | `(v,0,255-v)`, `v=255*level/100`, `level=1+(97*(c-1))/251` | xanh→đỏ qua purple |
| `253` | `(0,255,255)` | level 99 — cyan |
| `254` | `(255,0,255)` | level 100 — purple |
| `255` | `(112,137,134)` | level -1 |

`costmap_byte_rgb()` dùng chung bởi dashboard, cloud payload và RViz **không đổi**.
Từ ADR-074, `virtual_polygon_rgb()` là alias của `virtual_distinct_rgb()` và được dùng cho
**mọi hình ảo trên canvas**; preview tra theo nguồn nên tường tĩnh `254` vẫn `(255,0,255)` còn
polygon ảo `254` là `(225,35,160)`. Đây là lựa chọn hiển thị của Studio, không đổi byte cost
hay màu RViz runtime.

### 5.1. Virtual Distinct — mặc định từ ADR-073/074

Palette gốc Sherif Fathey bị trùng RViz (CIE76 nhỏ nhất `1.8`; `79/254` cost có `dE < 10`).
Palette **Virtual Distinct** đổi các mốc sang teal/ngọc/lime/hổ phách/cam/magenta-pink; đo lại
mọi cost virtual cách mọi màu RViz `dE >= 25.1`, các mốc cách nhau `>= 46.5`:

| Cost ảo | RGB | Ghi chú |
|---:|---|---|
| `254` | `(225,35,160)` | seed lethal duy nhất được inflation |
| `253` | `(255,120,0)` | overlay cố định |
| `200` | `(255,205,60)` | overlay cố định |
| `128` | `(100,230,60)` | overlay cố định |
| `50` | `(0,215,150)` | overlay cố định |

Static + inflation tĩnh vẫn dùng bảng RViz ở mục 5. Từ ADR-074 `preview_color_mode:
static_rviz_virtual_distinct` là **mặc định** (profile cũ không có khóa cũng dùng palette kép);
`rviz_only` chỉ còn để đối chiếu zip. Mask nguồn dùng `CostmapSources`/
`build_cost_grid_with_sources()` nhưng vẫn một phép tính cost; hòa `254/254` ưu tiên static,
vùng chồng lấp có hatch trắng. Studio có 2 nhóm chỉnh riêng: `inflation_radius_m` +
`cost_scaling_factor` cho static, `virtual_inflation_radius_m` +
`virtual_cost_scaling_factor` cho lớp ảo. Demo:
`~/maps/static_virtual_author_demo_20261127/` (không ghi đè atlas). Runtime không đổi.

## 6. Trạng thái

- Đã trích xuất và áp offline: preset + template + palette RViz cho static + Virtual Distinct
  làm mặc định cho canvas/preview (ADR-072/073/074) và **hai nhóm điều khiển inflation riêng**.
- **Chưa** đổi runtime Nav2, **chưa** restart AMCL/Nav2, **chưa** xác minh RViz thật.
- Hash `src/mecanum_robot/config/nav2_params.yaml` trước/sau giữ nguyên:
  `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`.

## 7. ADR-086 — 5 chế độ Route Tool dùng chung LUT zip

- `nav2_route_tool/main_window.py` đưa combo 5 chế độ (`Occupancy Map`, `Virtual Layer Only`,
  `Static + Inflation`, `Combined Costmap`, `Inflation Contribution`) lên trang `BẢN ĐỒ CHI PHÍ`.
- Nút `HIỆN COSTMAP` chỉ bật/tắt; bỏ nhánh `render_source_preview()` có màu cyan/magenta riêng.
  Cả 5 mode render qua `render_costmap_target() → cost_rgb() → rviz_costmap_byte_rgb()`.
- Vì cả 2 `.rviz` trong zip chỉ khai báo `Color Scheme: costmap` và không chứa RGB, đây là cách
  "đúng bản zip": bảng mục 5 của tài liệu này là nguồn màu duy nhất cho Route Tool preview.
- Dashboard/cloud/RViz runtime vẫn dùng `costmap_byte_rgb()` pastel cũ; không đổi byte cost,
  không restart Nav2. Hash hiện tại của `nav2_params.yaml` vẫn
  `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`.
