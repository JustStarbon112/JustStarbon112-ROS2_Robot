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

## Lịch sử claim (tuỳ chọn, giữ 20 dòng gần nhất)

| Khu vực | Agent | Từ | Đến | Kết quả |
|---|---|---|---|---|
| `laptop_controller.py`, `control_logic.py`, `robot.yaml`, tests, docs | Claude | 2026-11-14 03:55 | 2026-11-14 04:10 | Xong: ADR-016, `nav_min_wheel_rpm` 16, 243 passed |
| `scripts/calibrate_mecanum_8_directions.py`, `wheel_pid_store.py`, `wheel_pid.json`, docs | Claude | 2026-11-14 02:55 | 2026-11-14 03:25 | Xong: PID 0.5/2.0, trim 0 (ADR-015); 8 hướng 60 RPM 0 bất thường; sửa lỗi derive_trim |
| tests (gamepad/control_logic/kinematics/tf_tree/app_probes), `app.py`, `dashboard.py`, `labview_tcp_sender.py`, docs | Claude | 2026-11-14 01:40 | 2026-11-14 02:00 | Xong: 239 passed / 0 failed; probe không còn restart gateway khi timeout; Ctrl+C thoát sạch |
| dashboard (bỏ UI hiệu chuẩn), `config/camera_*.yaml`, docs | Claude | 2026-11-14 01:00 | 2026-11-14 01:20 | Xong: hiệu chuẩn từ số đo người dùng + mẫu thật (ADR-014), f 627 px, tx 0.0738, yaw +8.26° |
| `tools/fastdds/**`, `pi/{run_gateway.sh,compose.yaml}`, camera calibration (`camera_lidar_autocal.py`, dashboard, scripts), `docs/**`, README, TUNNEL, AGENTS, CLAUDE | Claude | 2026-11-14 00:20 | 2026-11-14 00:50 | Xong: DDS về Discovery Server (ADR-012, cảm biến ONLINE); hiệu chuẩn 3 tư thế (ADR-013), 16 test mới PASS |
| `tools/fastdds/**`, `pi/run_gateway.sh`, `pi/compose.yaml`, `app.py`, … | OpenCode | 2026-11-12 23:45 | 2026-11-13 01:45 | Hết hạn, dở dang: Pi đã bỏ Discovery Server nhưng laptop chưa → mọi cảm biến OFFLINE; Claude huỷ migration 2026-11-14 |
| `scripts/calibrate_camera_lidar.py`, `config/camera_*.yaml`, `urdf/mecanum_robot.urdf.xacro`, `test/test_tf_tree.py`, `docs/{CHANGELOG,STATUS,DECISIONS,CLAIMS}.md` | OpenCode | 2026-11-12 22:10 | 2026-11-12 23:17 | Xong — hiệu chuẩn sơ bộ `f=673 px`, extrinsic `[0.1548, 0.0950, 0.1801]`, sửa bug optical 180°, overlay khớp |
| `AGENTS.md`, `docs/**`, `tools/docs_check.sh`, `COORDINATION.md`, `.gitignore` | OpenCode | 2026-11-10 14:55 | 2026-11-10 15:08 | Xong — bộ tài liệu phối hợp đã tạo, `docs_check.sh` PASS |
| `docs/**` (chẩn đoán camera + STATUS) | OpenCode | 2026-11-10 15:30 | 2026-11-10 16:10 | Xong — thêm `docs/CAMERA_DIAGNOSIS.md`, viết lại STATUS, cập nhật CHANGELOG |
| `dashboard.py`, `ros_bridge.py`, `http_mjpeg_camera.py`, media service, installer và tunnel health scripts | Codex | 2026-11-10 15:50 | 2026-11-10 16:15 | Xong phần source; runtime Pi/WSL chưa cài |
| `dashboard.py`, `docs/STATUS.md`, `docs/CHANGELOG.md` | Codex | 2026-11-10 16:16 | 2026-11-10 16:16 | Bỏ nút kết nối; tự mở camera khi app khởi chạy |
| `scripts/install_camera_media.sh`, `pi/install_mecanum_media.sh` | Codex | 2026-11-10 16:34 | 2026-11-10 16:34 | Tải gói ARM64 qua laptop để cài khi Pi không có Internet |
| `scripts/install_camera_media.sh`, `pi/install_mecanum_media.sh` | Codex | 2026-11-10 16:37 | 2026-11-10 16:37 | Decode tên gói và staging dưới `/tmp`; cài bằng APT `--no-download` |
| `pi/install_mecanum_media.sh` | Codex | 2026-11-10 16:40 | 2026-11-10 16:40 | Cài `.deb` trực tiếp bằng dpkg thay vì để APT phân giải lại qua mạng |
| `dashboard.py`, `pi/mecanum-media.service`, `pi/install_mecanum_media.sh`, `scripts/install_camera_media.sh`, `tools/windows/install_camera_portproxy.ps1`, `tools/systemd/pi-tunnel-run.sh`, camera docs | Codex | 2026-11-10 16:43 | 2026-11-10 16:43 | Runtime cần cài lại: SSH qua tun0, HTTP qua portproxy; preflight snapshot và tự build dashboard đã thêm |
| `scripts/install_camera_media.sh`, `docs/STATUS.md`, `tools/TUNNEL.md` | Codex | 2026-11-10 21:03 | 2026-11-10 21:15 | Sửa source ROS dưới `set -u`; chẩn đoán xác nhận ICM khởi tạo tại Pi nhưng laptop không thấy DDS publisher; runtime chưa phục hồi |
| `src/mecanum_robot/mecanum_robot/app.py`, `scripts/install_camera_media.sh`, `docs/**`, `tools/TUNNEL.md` | Codex | 2026-11-10 21:25 | 2026-11-10 21:25 | Đổi SSH quản trị mặc định sang tunnel `10.200.0.2`, cài tunnel trước Windows media proxy; build PASS, runtime chờ restart app |
| `docs/STATUS.md`, `docs/CHANGELOG.md`, `docs/CLAIMS.md` | Codex | 2026-11-10 21:42 | 2026-11-10 21:50 | Xác nhận HTTP proxy hoạt động nhưng Pi trả multipart frame và snapshot với Content-Length 0; camera vật lý/USB chưa phát payload |
| `src/mecanum_robot/mecanum_robot/imu_timestamp_sync.py`, `src/mecanum_robot/mecanum_robot/laptop_controller.py`, `docs/STATUS.md`, `docs/CHANGELOG.md`, `docs/PLAN_CAMERA_LIDAR_AI.md` | Codex | 2026-11-10 23:14 | 2026-11-10 23:15 | Sửa nhãn delta timestamp IMU; tăng backdate chỉ scan RViz lên 200 ms; chưa build/runtime |
| `src/mecanum_robot/mecanum_robot/camera_lidar_fusion.py`, `http_mjpeg_camera.py`, `dashboard.py`, `ros_bridge.py`, `app.py`, `launch/**`, `urdf/**`, `config/**`, `scripts/calibrate_camera_intrinsics.py`, `test/**`, `docs/**` | Codex | 2026-11-10 23:56 | 2026-11-11 00:27 | Xong phần nền geometric overlay + TF tùy chọn mặc định tắt; tests/build/docs check PASS; nghiệm thu vật lý còn chờ calibration |
| `dashboard.py`, `camera_lidar_fusion.py`, `launch/{desktop,laptop,display,core}.launch.py`, test và docs liên quan | Codex | 2026-11-11 00:35 | 2026-11-11 00:37 | Sửa calibration path; sửa ParameterValue để launch không parse Xacro XML thành YAML; syntax, 8 tests và build PASS |
| `tools/fastdds/**`, `pi/compose.yaml`, `pi/run_gateway.sh`, `app.py`, `src/mecanum_robot/mecanum_robot/app.py` | OpenCode | 2026-11-10 16:30 | 2026-11-10 18:30 | Claim hết hạn, đã bỏ khỏi danh sách đang khóa |
