# CLAIMS — khoá mềm chống 2 agent sửa cùng một khu vực

> Không có cơ chế khoá thật giữa Codex và OpenCode. File này là thoả thuận:
> **claim trước khi sửa, xoá claim sau khi xong.**

## Luật

1. Trước khi sửa, thêm **một dòng** vào bảng dưới: khu vực file + tên agent + giờ.
2. Claim mặc định hết hạn sau **2 giờ**. Muốn giữ tiếp thì tự cập nhật giờ.
3. Thấy khu vực đã bị agent khác claim còn hạn → **dừng, báo user**, không tự phá.
4. Sửa xong (đã ghi CHANGELOG + STATUS) → **xoá dòng của mình**.
5. Khu vực càng hẹp càng tốt: ghi `src/mecanum_ai/**` thay vì `src/**`.

## Đang claim

| Khu vực | Agent | Bắt đầu | Hết hạn | Việc |
|---|---|---|---|---|
| _(trống)_ | — | — | — | — |

## Lịch sử claim (tuỳ chọn, giữ 20 dòng gần nhất)

| Khu vực | Agent | Từ | Đến | Kết quả |
|---|---|---|---|---|
| `AGENTS.md`, `docs/**`, `tools/docs_check.sh`, `COORDINATION.md`, `.gitignore` | OpenCode | 2026-11-10 14:55 | 2026-11-10 15:08 | Xong — bộ tài liệu phối hợp đã tạo, `docs_check.sh` PASS |
| `docs/**` (chẩn đoán camera + STATUS) | OpenCode | 2026-11-10 15:30 | 2026-11-10 16:10 | Xong — thêm `docs/CAMERA_DIAGNOSIS.md`, viết lại STATUS, cập nhật CHANGELOG |
