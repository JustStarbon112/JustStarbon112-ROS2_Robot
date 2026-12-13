# AGENTS.md — ĐỌC FILE NÀY TRƯỚC KHI SỬA BẤT CỨ THỨ GÌ

Repo: `DoAn_XeTuHanh_ROS2` · ROS 2 Humble · robot mecanum 4 bánh.
Đây là **cửa ngõ chung cho mọi agent** (Codex, OpenCode, Claude, người mới). Không tạo
bản riêng cho từng agent — mọi thứ nằm ở đây và trỏ tới `docs/`.

---

## 0. Định hướng 30 giây

- **Pi 4 8GB (`quan@192.168.137.67`)** = gateway thuần: ESP32 (USB), STM32 (UART GPIO),
  IMU ICM-20948, LiDAR SLAMTEC C1, camera USB. **Không chạy AI, không chạy thuật toán nặng.**
- **Laptop (WSL2, i7-13650HX + RTX 4050 6GB)** = bộ não: odometry, Madgwick + EKF,
  SLAM Toolbox/AMCL, Nav2 (MPPI), RViz2, dashboard PyQt5, **và toàn bộ AI**.
- Hai máy nối qua Wi-Fi; ROS 2 DDS đi qua tunnel `tun0` (`10.200.0.1` ⇄ `10.200.0.2`),
  `ROS_DOMAIN_ID=17`, discovery server `10.200.0.1:11812`.
- Mã nguồn sửa **trên laptop**. Pi chỉ là bản deploy (`scripts/deploy_to_pi.sh`).

---

## 1. Đọc theo thứ tự (bắt buộc)

| # | File | Nội dung |
|---|---|---|
| 1 | `docs/GOAL.md` | Mục tiêu cuối cùng + định nghĩa HOÀN THÀNH. Không được đảo ngược. |
| 2 | `docs/STATUS.md` | Đang ở phase nào, ai đang làm gì, số đo mới nhất, blocker. |
| 3 | `docs/DECISIONS.md` | Các quyết định kiến trúc đã chốt (ADR). |
| 4 | `docs/CHANGELOG.md` | Các entry gần nhất — biết agent trước đã làm gì. |
| 5 | `docs/PLAN_CAMERA_LIDAR_AI.md` | Kế hoạch kỹ thuật đầy đủ + số đo audit 2026-11-10. |
| 6 | `docs/CAMERA_DIAGNOSIS.md` | Bằng chứng camera hỏng ở tầng thiết bị + cách kiểm tra. |

Chỉ mở `README.md` / `docs/PROJECT_STATE_AND_RECOVERY.md` khi cần chi tiết sâu.

---

## 2. Luật bất biến (vi phạm = sai hướng dự án)

1. **Pi là gateway.** Không thêm AI, model, YOLO, LLM… lên Pi.
2. **Ảnh không đi qua DDS và không đi qua tunnel.** Video dùng HTTP thẳng (`:8080`).
3. **AI không gửi lệnh thẳng xuống serial.** Mọi lệnh đi qua `laptop_controller`
   (`/robot/command`, mode arbiter). Lệnh NL dùng `/cmd_vel_nl` + mode `NL`.
4. **Mọi tính năng mới mặc định TẮT** (launch arg / param `default=false`).
   Không bật thì robot phải chạy y hệt hiện trạng.
5. **Không đổi cơ chế an toàn** (arbiter mode, motion guard, watchdog, stale-check,
   giới hạn tốc độ, chiều encoder, trim bánh) nếu không có ADR mới trong `DECISIONS.md`.
6. **Chỉ một chủ sở hữu `map→odom`** tại một thời điểm (một SLAM hoặc một AMCL).

---

## 3. Quy trình bắt buộc mỗi lần sửa code

**Trước khi sửa**

1. Đọc 5 file ở mục 1.
2. Ghi claim vào `docs/CLAIMS.md`: khu vực file + tên agent + giờ bắt đầu/hết hạn.
3. Nếu khu vực đã bị agent khác claim còn hạn → **dừng, báo user**, không tự phá.

**Sau khi sửa**

4. Chạy test tối thiểu (mục 6).
5. Append 1 entry vào `docs/CHANGELOG.md` theo template.
6. Cập nhật `docs/STATUS.md` (phase, số đo, việc tiếp theo, blocker).
7. Cập nhật tài liệu Tier 2 nếu có đổi hành vi/kiến trúc (bảng mục 4).
8. Xoá claim của mình trong `docs/CLAIMS.md`.
9. Chạy `tools/docs_check.sh` — phải PASS.

> Sửa code xong mà không cập nhật `CHANGELOG.md` + `STATUS.md` bị coi là **chưa hoàn thành**.

---

## 4. Cập nhật tài liệu theo tầng

| Tier | File | Khi nào |
|---|---|---|
| 0 | `docs/GOAL.md` | gần như không; chỉ khi user đổi mục tiêu |
| 1 | `docs/CHANGELOG.md`, `docs/STATUS.md`, `docs/CLAIMS.md` | **mỗi lần sửa code** |
| 2 | `README.md`, `docs/PROTOCOL.md`, `tools/TUNNEL.md`, `docs/PLAN_*.md` | đổi hành vi / protocol / topic / kiến trúc |
| 2 | `docs/PROJECT_STATE_AND_RECOVERY.md` | đổi an toàn, PID, arbiter, watchdog, TF tree |
| 3 | `docs/DECISIONS.md` | có quyết định kiến trúc mới |
| 4 | md chuyên đề: `src/mecanum_robot/TF_AUDIT_*`, `ODOMETRY_CALIBRATION_*`, `WHEEL_NOISE_FIX_*`, `LIDAR_ORIENTATION_*`, `docs/hardware/CHECKPOINT_esp32_fix.md`, `firmware/README.md` | chỉ khi làm đúng chủ đề đó |

---

## 5. Tham chiếu nhanh

| Thứ | Giá trị |
|---|---|
| Pi | `quan@192.168.137.67` (user `quan`) |
| Container ROS trên Pi | `mecanum_hardware_gateway` — image `mecanum-robot-humble:local`, network host |
| Config Pi | `src/mecanum_robot/config/robot.yaml` → mount `/robot_config/robot.yaml` |
| Launch trên Pi | `ros2 launch mecanum_robot robot.launch.py camera:=false lidar:=true` |
| Chạy toàn hệ trên laptop | `python3 app.py` (dashboard + RViz) |
| Build | `colcon build --packages-select mecanum_robot` |
| Deploy Pi | `scripts/deploy_to_pi.sh` |
| Log Pi | `docker logs mecanum_hardware_gateway` · `journalctl -u mecanum-media` |

### Topic chính

| Topic | Chiều | Ý nghĩa |
|---|---|---|
| `/robot/bridge/esp32/rx` `/tx` | 2 chiều | JSON tới/từ ESP32 |
| `/robot/bridge/stm32/rx` `/tx` | 2 chiều | JSON tới/từ STM32 |
| `/robot/hardware/status` | Pi → laptop | trạng thái cổng nối |
| `/scan_full` → `/scan` → `/scan/local` | Pi → laptop | LiDAR thô → throttle → re-stamp |
| `/imu/data_raw` → `/imu/data_raw_local` | Pi → laptop | IMU thô → re-stamp theo đồng hồ laptop |
| `/odom`, `/odom_raw`, `/joint_states` | laptop | odometry |
| `/amcl_pose`, `/map` | laptop | định vị & bản đồ |
| `/robot/command` | UI → controller | lệnh JSON (`target`, `command`) |
| `/robot/slam_teleop_smoothing` | dashboard → controller | Bool latched opt-in ADR-084: giảm dần lệnh tay `0.15…0.30 s` rồi vẫn dừng cứng theo ADR-050; mặc định `false` |
| `/camera/points_3d` | laptop (`mecanum_ai/depth_3d`) | đám mây 3D thưa camera+LiDAR, base_link (ADR-017, chỉ khi `MECANUM_CAMERA_3D=1`) |
| `/camera/depth_3d/status` | laptop | JSON trạng thái depth (fps, RMS, GPU/CPU) |
| `/map_3d_obstacles` | laptop (octomap / map_server_3d) | vật cản 3D chiếu 2D cho global costmap (tuỳ chọn) |
| `/cmd_vel_nl` | `mecanum_ai/ai_assistant` → controller | Twist trợ lý AI, chỉ nhận ở mode `NL` (ADR-030, cùng cổng an toàn MANUAL; tốc độ theo thanh kéo PWM — ADR-035; không giới hạn quãng, gặp vật cản LiDAR thì dừng — ADR-037) |
| `/ai/enabled` `/ai/request` `/ai/reply` `/ai/action` | dashboard ⇄ ai_assistant | bật/tắt AI (nút AI / nút đỏ), câu hỏi, trả lời, nhờ dashboard (goto, đồng bộ STOP) |
| `/ai/context` | dashboard → ai_assistant | bản đồ đang dùng + điểm đến (latched, ADR-031) |
| `/robot/rviz_goal_pose` | RViz 2D Goal Pose → dashboard | goal RViz đi qua một chủ (không dùng `/goal_pose` — bt_navigator tự nghe ⇒ goal trùng, ADR-031) |
| `/ai/voice/enable` `/ai/voice/tts` `/ai/voice/state` `/ai/voice/transcript` `/ai/voice/level` `/ai/busy` | dashboard ⇄ voice_node, ai_assistant → scene_perception | micro luôn nghe khi bật, đọc trả lời bằng MỘT giọng Microsoft HoaiMy (ADR-038); hỏi/trò chuyện phải gọi "robot …", lệnh ngắn rõ ràng không cần, câu ngoài miền robot bị bỏ (ADR-141), trạng thái/câu nhận dạng, mức âm cho biểu đồ sóng (`Float32MultiArray` [nguồn 0 bạn/1 AI, mức 0..1], không phải âm thanh); AI đang suy nghĩ ⇒ YOLO hạ tần số |
| `/ai/map/request` `/ai/map/reply` | tool chỉnh bản đồ ⇄ ai_assistant | AI xem map SLAM (ảnh qua file cục bộ `~/.cache/mecanum_robot/ai_map.png`, không qua DDS) + số liệu ⇒ nhận xét + thông số làm sạch; giữ tương thích runtime, sau ADR-092 không còn UI trong repo gọi topic này (ADR-036) |
| `/perception/new_obstacles_map` `/perception/path_status` `/perception/new_obstacles_markers` | `mecanum_ai/map_change` → Nav2 global costmap / AI / RViz | vật cản MỚI (không có trong map) đã xác nhận bằng LiDAR + camera đối chiếu bản đồ; lộ trình 3 m còn trống? (ADR-048, `map_change:=true` khi PERCEPTION) |
| `/global_costmap/virtual_layer/reload_shapes` `/global_costmap/virtual_layer/clear_all` (std_srvs/Trigger) | cấu hình bản đồ → plugin upstream `nav2_virtual_layer::VirtualLayer` | nạp lại / xoá vùng cấm + vùng chi phí từ bản copy ổn định `~/.config/mecanum_robot/virtual_layer_forms.yaml` (nguồn cạnh map `<map>_virtual_forms.yaml`). WKT dùng `CIRCLE` / `LINESTRING` **2 điểm** (polyline dài được tách) / `POLYGON((), …)` tô đầy; **không** sinh polygon mở có `THICKNESS` vì plugin bỏ qua (ADR-051/056/060). Chỉ có service khi Nav2 chạy với `virtual_layer:=true`; sau ADR-092 service vẫn giữ cho runtime, không còn UI Route Tool gọi |
| `/scene/obstacles` | `scene_perception` → Nav2 voxel_layer (LOCAL, khi camera_3d — ADR-048) | PointCloud2 base_link: vật YOLO đã có vị trí 3D ⇒ vật cản cho planner/MPPI (ADR-041); `/scene.person_near` ⇒ controller giới hạn Nav2 40 % khi `MECANUM_NAV_PERSON_SLOW=1` |
| `/scene` | laptop (`mecanum_ai/scene_perception`) | JSON vật phía trước: nhãn, khoảng cách, góc, kích thước + `lidar`/`lidar_summary` (chấm LiDAR trong khung, khoảng cách tới mũi xe) (ADR-027/037, chỉ khi `MECANUM_PERCEPTION=1`); `/scene/markers` cho RViz 3D; ảnh đầu vào YOLO cho tab AI qua HTTP `127.0.0.1:8092/yolo` (không DDS, ADR-037) |

---

## 6. Test tối thiểu trước khi ghi CHANGELOG

- Python: `python3 -m py_compile <file>` (và `pytest` nếu file có test).
- ROS node: launch được, `ros2 topic hz` đúng tần số, không traceback trong 60 s.
- Pi: `docker logs` không lỗi, `vcgencmd get_throttled` = `0x0`.
- Đụng network/tunnel: đo lại `ping` + `/proc/net/dev`, ghi số vào `STATUS.md`.

---

## 7. Trạng thái hiện tại

Xem `docs/STATUS.md`. Tóm tắt 2026-11-14 00:45:
- ✅ Pi đã flash lại thẻ nhớ và khôi phục (runbook: `tools/TUNNEL.md` cuối file).
- ✅ **LiDAR / ESP32 / STM32 / IMU / camera đều chạy**; DDS giữ Discovery Server (ADR-012) —
  lệnh `ros2` CLI phải có `ROS_SUPER_CLIENT=TRUE`.
- ✅ Giờ Pi bền: `systemd-timesyncd` lấy giờ laptop `10.200.0.1` mỗi lần boot.
- ✅ Camera↔LiDAR đã hiệu chuẩn bằng số đo thật (ADR-014: f 627 px, camera 7.38 cm trước LiDAR,
  yaw +8.3°); dashboard không còn nút hiệu chuẩn.
- ✅ `pytest test/` 239 passed, 0 failed (12 test lỗi thời đã cập nhật 2026-11-14).
- ✅ 4 bánh quay đều: PID Kp 0.5 / Ki 2.0, trim 0 (ADR-015) — 8 hướng 60 RPM lệch ≤ 1.6 %.
Chi tiết + số đo: `docs/PLAN_CAMERA_LIDAR_AI.md`, `docs/STATUS.md`.
