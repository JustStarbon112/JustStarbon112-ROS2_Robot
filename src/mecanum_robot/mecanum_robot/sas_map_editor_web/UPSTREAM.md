# SAS Map Editor — bản vendor trong dự án

Đây là bản copy **nguyên vẹn** của SAS Map Editor, không chỉnh sửa `index.html`,
không thêm/bớt công cụ. Dashboard chỉ mở bản này qua HTTP server localhost.

| Trường | Giá trị |
|---|---|
| Upstream | https://github.com/andrei-staicu/sas-map-editor |
| Commit | `39f6bf98798c26928263bf3b86db4f23dca9f2b6` |
| Nhánh | `main` |
| Ngày vendor | 2026-11-30 |
| Giấy phép | MIT — xem `LICENSE` |
| Tác giả | STAICU Andrei-Alexandru |
| Live demo upstream | https://andrei-staicu.github.io/sas-map-editor/ |

## Kiểm tra toàn vẹn

```bash
cd src/mecanum_robot/mecanum_robot/sas_map_editor_web
sha256sum -c SHA256SUMS
```

## Công cụ có sẵn (đầy đủ như upstream)

- Vector editing không phá raster: mọi nét vẽ là shape, sửa/xoá/đổi kích thước được tới lúc export.
- 10 primitive: brush, line, polyline, rectangle, rotated rectangle, polygon, circle, ellipse, arc, bezier.
- 4 kênh: **Wall**, **Erase**, **Un-scan**, **Keep-out**.
- Bucket fill, map rotation (1°/0.1°/15°), origin frame rotation, straighten map.
- Metric grid + snap-to-grid, đo khoảng cách m/ft/px.
- Undo/redo 50 bước, project `.sasmap.json` lưu/mở lại (shape, raster, mask, origin, history).
- Dark/light theme lưu trong localStorage.
- Xuất `<tên>_edited.yaml` + `<tên>_edited.pgm` chuẩn Nav2 `map_server`.
- Xuất thêm `<tên>_edited_keepout.yaml/.pgm` khi có vùng keep-out.

Không có build step, không CDN, không npm, không upload; mọi xử lý chạy trong trình duyệt.

## Keep-out

Editor xuất keep-out đầy đủ. Dashboard sao chép cặp keep-out cạnh map khi có,
nhưng Nav2 hiện chưa cấu hình `KeepoutFilter`; dùng keep-out trong Nav2 cần ADR riêng.
