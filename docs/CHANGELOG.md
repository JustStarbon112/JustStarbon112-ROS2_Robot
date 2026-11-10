# CHANGELOG — nhật ký thay đổi & bàn giao giữa các agent

> **Append-only.** Mỗi lần sửa code (kể cả sửa tài liệu) thêm **một** entry mới lên đầu.
> Không sửa/xoá entry cũ. Đây là kênh bàn giao chính giữa Codex và OpenCode.

## Template (copy nguyên khối, điền vào)

```markdown
## YYYY-MM-DD HH:MM · <TênAgent>
**Phase:** <số phase> — <tên việc>
**Đổi:** <file 1> · <file 2> (mới/sửa/xoá)
**Vì sao:** <lý do 1 dòng>
**Test:** <lệnh đã chạy> → <kết quả>
**Kết quả:** ĐẠT / CHƯA ĐẠT <tiêu chí nào>
**Tiếp theo:** <việc kế tiếp cụ thể>
**Rủi ro / chưa làm:** <nếu có>
```

Ghi chú:
- "Đổi" phải liệt kê **đường dẫn thật**, không ghi chung chung.
- Nếu chưa test được, ghi rõ `chưa test` + lý do — **không được bỏ trống**.
- Nếu revert, vẫn thêm entry mới mô tả việc revert.

---

## 2026-11-10 16:10 · OpenCode
**Phase:** 0 — chẩn đoán camera + khôi phục LiDAR/DDS
**Đổi:** `docs/CAMERA_DIAGNOSIS.md` (mới) · `docs/STATUS.md` (viết lại) ·
`docs/CHANGELOG.md` (entry này). **Không sửa mã nguồn.**
Thay đổi runtime trên Pi (không sửa file): `date -u -s` (đặt lại giờ),
`docker restart mecanum_hardware_gateway`.
**Vì sao:** camera không ra frame; đồng hồ Pi lệch 6 ngày; LiDAR ngừng publish.
**Test:**
- `v4l2-ctl --stream-mmap --stream-to` ở 6 độ phân giải × MJPG/YUYV → **0 byte** mọi trường hợp.
- `usbmon` bus 1, dev camera: isoc-IN `ep 0x84` trả header UVC 12 byte, payload 0.
  → loại trừ DDS/tunnel/driver/autosuspend/audio/enumerate; kết luận lỗi phía thiết bị.
- Sau khi đặt giờ + restart container: `ros2 node list` thấy 6 node Pi; log có
  `First LiDAR scan received: samples=720`; ESP32/STM32/ICM-20948 khởi tạo OK.
- `ros2 topic list` vẫn rỗng (SEDP không qua discovery server) — **chưa đạt**.
**Kết quả:** CHƯA ĐẠT — camera chờ thao tác vật lý; DDS topic graph còn lỗi.
**Tiếp theo:** user thử camera ở cổng USB3 trực tiếp / laptop Windows / hub có nguồn;
chốt hướng sửa DDS (discovery server vs `initialPeers`).
**Rủi ro / chưa làm:** giờ Pi chưa bền (không NTP, không RTC); chưa prune Docker;
chưa bỏ route `/32`.

## 2026-11-10 15:05 · OpenCode
**Phase:** 0 — chuẩn bị (tài liệu, chưa sửa code)
**Đổi:** `AGENTS.md` (mới) · `docs/GOAL.md` (mới) · `docs/STATUS.md` (mới) ·
`docs/CHANGELOG.md` (mới) · `docs/DECISIONS.md` (mới) · `docs/CLAIMS.md` (mới) ·
`docs/PLAN_CAMERA_LIDAR_AI.md` (mới) · `tools/docs_check.sh` (mới) ·
`COORDINATION.md` (viết lại thành pointer) · `README.md` + `PROJECT_STATE_AND_RECOVERY.md`
(thêm khối link đầu file) · `.gitignore` (thêm build firmware, .codex)
**Vì sao:** hai agent (Codex + OpenCode) cần một nguồn sự thật chung về mục tiêu,
trạng thái và lịch sử thay đổi; trước đó repo không có `AGENTS.md` và không có git.
**Test:** `tools/docs_check.sh` → xem kết quả lần chạy đầu.
**Kết quả:** ĐẠT — bộ tài liệu phối hợp đã có.
**Tiếp theo:** Phase 0 — làm camera ra frame (`ffmpeg` MJPG/YUYV + kiểm tra nguồn USB),
sau đó LiDAR và DDS.
**Rủi ro / chưa làm:** chưa thực thi thay đổi nào trên robot; toàn bộ số đo trong
`docs/STATUS.md` là từ audit read-only.
