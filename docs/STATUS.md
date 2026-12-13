# TRẠNG THÁI HIỆN TẠI

> Cập nhật: **2026-12-13 · OpenCode** — sắp xếp lại cấu trúc repository công khai: tài liệu chuyên sâu vào `docs/`, báo cáo SAS/Nav2 vào `docs/reports/`, tài liệu phần cứng vào `docs/hardware/`, App Inventor và sơ đồ vào `reference/`, script vận hành vào `scripts/`. Không thay đổi mã nguồn hoặc hành vi runtime.

> Cập nhật: **2026-12-12 · OpenCode** — chuẩn bị phát hành toàn bộ snapshot mã nguồn lên repository public `JustStarbon112/ROS2_Robot`; đã loại build/install/log/cache và artifact sinh tự động khỏi phạm vi upload. Các giới hạn runtime Nav2/Pi nêu bên dưới vẫn giữ nguyên.

> Cập nhật: **2026-12-06 18:07 · OpenCode** (ADR-145: rollback ADR-144, khôi phục dashboard Claude đã chạy; build/test PASS; runtime Nav2 chưa xác minh; ⚠ Pi sụt áp; gateway STM32-health chưa deploy)

## Cập nhật 2026-12-06 20:30 — ADR-153: deadman Pi + giảm tốc Nav2 khi link xấu (Claude)
- Gốc tông tường: tunnel đứng ⇒ STM32 chạy tiếp lệnh bánh cuối (watchdog bị RPM4/SAFETY của Pi làm mới). Pi giờ gửi `SAFETY,1` khi
  > 0.45 s không có lệnh/HB laptop. Nav2 tự giảm còn 60 %/40 % khi scan trễ/encoder stale dồn dập.
- ⚠ Code Pi **chưa deploy**: cần `./scripts/deploy_to_pi.sh` + restart gateway khi robot đứng yên. Gốc phần cứng: Pi sụt áp — thay nguồn.

## Cập nhật 2026-12-06 20:16 — ADR-152: discovery cục bộ cho Nav2/AMCL/SLAM (Claude)
- Nav2/AMCL/map_server/SLAM discover qua `127.0.0.1:11813` (server riêng của app, mới mỗi lần mở) — không còn bị server chung
  nghẹt/tunnel nghẽn làm lifecycle timeout. Không cần sudo. Runtime chưa xác minh trên robot.
- ⚠ Tunnel Pi vẫn nghẽn (scan trễ bị bỏ, telemetry stale) — Pi sụt áp `0x50005`: thay nguồn 5 V/3 A.

## Cập nhật 2026-12-06 20:03 — ADR-151: làm mới Discovery Server khi mở app (Claude)
- Gốc Nav2 lên chậm/hỏng dần: `fast-discovery-server` tích participant cũ (120 % CPU, 11 654 lỗi từ 15:11).
- App/`--stop` giờ tự restart server nếu đã chạy ≥ 10 phút; cần cài quyền một lần: `sudo ./tools/systemd/install_laptop_units.sh`.

## Cập nhật 2026-12-06 19:52 — ADR-150: bỏ scan trễ, range dynamic SAS, nút xoá tất cả điểm đến (Claude)
- Chấm đỏ ma ở vùng trống do scan bị tunnel giữ ~1 s được đóng dấu như mới; nay scan trễ > 0,35 s không vào SLAM/AMCL/Nav2.
- Local costmap giờ theo `obstacle_range_m 2,5 / raytrace 3,0` của SAS (trước vẫn 4,5/5,0). Tab Bản đồ có nút "Xóa tất cả điểm đến".

## Cập nhật 2026-12-06 19:32 — ADR-149: recovery Nav2 chỉ cứu node lỗi + nhãn tiến độ (Claude)
- Lượt 19:23: lifecycle manager kẹt ở `smoother_server`; recovery đã lên 7/8 node, `collision_monitor` configure xong thì Nav2 bị tắt.
- Nhãn Nav2 giờ báo "k/8 phần … đợi" và "sẵn sàng (8/8)"; lượt cứu sau chỉ đụng node còn lỗi. Pi vẫn sụt áp (`0x50005`).

## Cập nhật 2026-12-06 19:21 — ADR-148: recovery lifecycle Nav2 làm xong 8 node (Claude)
- Lần 19:15 lifecycle manager kẹt ở `collision_monitor` (mất phản hồi DDS), recovery chỉ lên 3/8 node ⇒ `bt_navigator` inactive ⇒ goal bị từ chối.
- Recovery giờ có hạn theo số node (80 s cho Nav2) và cứu lại ở 150/240 s nếu còn node lỗi. Pi vẫn đang sụt áp (`0x50005`).

## Cập nhật 2026-12-06 19:13 — ADR-147: Pi tự khởi động lại ⇒ app.py chờ đồng hồ Pi đồng bộ; probe AMCL 20/40 s (Claude)
- Nav2 không lên lúc 19:06 vì Pi vừa tự reboot 19:03 (nguồn), đồng hồ Pi lệch 90 s, tunnel/DDS chập chờn — không phải do ADR-146.
- `app.py` in uptime/throttled/độ lệch đồng hồ Pi và chờ tối đa 60 s cho Pi đồng bộ. Dashboard không còn gửi lifecycle sớm 5 s.

## Cập nhật 2026-12-06 18:56 — ADR-146: robot tới được đích trong vòng lặp + ẩn mũi tên /odom RViz (Claude)
- Lệnh tiếp cận cuối của MPPI không còn bị controller xoá (chỉ xoá nhiễu < 0.008 m/s và < 0.03 rad/s); dung sai đích 0.12 m,
  planner 0.10 m. Goal RViz chen vào ⇒ vòng lặp dừng. RViz 2D không còn mũi tên Odometry xanh.
- Không đụng progress checker / MPPI batch / lifecycle (những chỗ ADR-142 gây kẹt). Runtime 3 điểm × 2 vòng: **chưa chạy**.

## Cập nhật 2026-12-06 18:07 — ADR-145: rollback ADR-144 về dashboard Claude đã chạy
- **Hiện tượng:** sau ADR-144, bật Nav2 vẫn không lên; người dùng xác nhận bản Claude trước đó robot chạy được.
- **Bằng chứng:** log 17:14 `lifecycle_manager_navigation` kẹt `Configuring waypoint_follower`;
  `waypoint_follower` báo `failed to send response to /waypoint_follower/change_state (timeout)`. ADR-144 đã bỏ
  auto-recovery nên manager không tự vượt qua timeout DDS. 5/6 file runtime trùng byte backup Claude `20261206_1606`;
  chỉ `dashboard.py` khác.
- **Đã làm:** khôi phục `dashboard.py` từ `/home/minhquan/NAV2_ADR144_BACKUP/20261206_1654/dashboard.py`
  (SHA-256 `5efeecdd…39b5a`, trùng byte bản 1606) và test lifecycle cũ; đánh dấu ADR-144 **SUPERSEDED by ADR-145**.
  Giữ ADR-143 (chưa áp lại ADR-142), `nav2_params.yaml`, hai RViz 2D, `ros_bridge.py`, `rviz_mode_manager.py`.
- **Test:** targeted lifecycle/SAS **13 passed**; robot **773 passed, 2 skipped**; build `mecanum_robot` PASS; `py_compile` PASS.
- **Chưa xác minh:** runtime Nav2/costmap/waypoint sau rollback. Cần chạy `./run_robot.sh --lite`, bật Nav2 và chờ
  đủ 90–120 s; xác nhận lifecycle `active`, `/global_costmap/costmap`, `/local_costmap/costmap`, `/cmd_vel_safe`.
- **Backup:** trạng thái ADR-144 trước rollback tại `/home/minhquan/ADR144_ROLLBACK_BACKUP/20261206_1806/`.
- **Tiếp theo:** chỉ sau khi Nav2 chạy lại mới sửa gốc race DDS/lifecycle bằng ADR mới (một owner, không CLI fallback,
  restart cả nhóm navigation nếu manager kẹt), rồi mới áp lại ADR-142 từng bước.

## Cập nhật 2026-12-06 17:05 — ADR-144: navigation chỉ quan sát lifecycle, khôi phục thủ công
- **Đã làm:** bỏ 3 timer tự gọi `change_state` (`QTimer.singleShot(60/90/120 s)`) và `_check_navigation_health`.
  `start_nav2()` tăng `_navigation_generation`, chỉ chạy một timer quan sát sau 90 s; `_report_navigation_health` chỉ đọc
  state 8 node qua rclpy và phát signal, không configure/activate. Thêm nút **“Khôi phục Nav2 (thủ công)”** với xác nhận,
  tuổi ≥ 90 s, generation token, tối đa 1 configure + 2 activate/node, deadline 18 s. Stop/restart tăng generation, hủy timer,
  xóa attempts/reported và bỏ kết quả recovery của phiên cũ. Localization fallback ADR-088 giữ nguyên.
- **Vì sao:** ADR-088 gửi `activate` lặp 5 lần trong lúc manager configure `controller_server`, gây
  `failed to send response to /controller_server/change_state (timeout)`; timer cũ không bị hủy khi stop/restart.
- **Test:** targeted ADR-087/144 **15 passed**; robot **778 passed, 2 skipped**; build `mecanum_robot` PASS; `py_compile` PASS.
- **Chưa xác minh:** bật Nav2 trên robot thật sau ADR-144 — cần xác nhận lifecycle `active`, `/global_costmap/costmap`,
  `/local_costmap/costmap`, waypoint/NavigateToPose và không còn dòng `[ADR-088] navigation ... activate` tự động.
  Sau khi Nav2 ổn định mới áp lại ẩn `/odom` RViz rồi tuning loop từng bước.
- **Blocker live:** `/scan/local` từng mất 8–10 s, tunnel/gateway chập chờn, Pi `get_throttled=0x50000`.

## Cập nhật 2026-12-06 16:35 — ADR-143: rollback ADR-142, đưa Nav2 về bản trước thay đổi loop
- **Hiện tượng:** sau ADR-142, bật Nav2 thì dashboard có cảm giác đơ, costmap trống, waypoint không dùng được.
- **Bằng chứng log:** `map_server`/`amcl` ACTIVE, map nạp đúng; `controller_server` load plugin bình thường nhưng
  `lifecycle_manager_navigation` kẹt `Configuring controller_server`; có `failed to send response to
  /controller_server/change_state (timeout)` và ADR-088 gửi `activate ... (inactive)` lặp 5 lần. Costmap/waypoint
  không có vì Nav2 chưa active, không phải lỗi RViz hay `/odom`.
- **Đã làm:** khôi phục 6 file từ `/home/minhquan/NAV2_DELIVERY_LOOP_BACKUP/20261206_1606/` (Nav2 params, 2 RViz 2D,
  dashboard, ros_bridge, rviz_mode_manager); gỡ test/assert ADR-142. Backup trạng thái ADR-142 tại
  `/home/minhquan/NAV2_DELIVERY_LOOP_ROLLBACK_BACKUP/20261206_1632/`.
- **Test:** robot **773 passed, 2 skipped**; build `mecanum_robot` PASS; `py_compile` PASS.
- **Chưa xác minh:** bật Nav2 + costmap + waypoint sau rollback trên robot thật. Mũi tên `/odom` RViz 2D quay lại.
  Nếu vẫn kẹt lifecycle, xử lý race ADR-122/123/128 (timer recovery cũ) trước khi áp lại ADR-142 từng bước.

## Cập nhật 2026-12-06 16:20 — ADR-142 (đã rollback bởi ADR-143): vòng lặp delivery tin cậy + bỏ mũi tên odom xanh RViz
- **Nguyên nhân dừng loop:** `GridBased.tolerance 0.15` > `xy_goal_tolerance 0.08` ⇒ planner kết thúc xa goal, Nav2 không báo tới;
  `use_final_approach_orientation false` ⇒ hướng cuối không khớp hướng A/B/C; `SimpleProgressChecker` chỉ tính tịnh tiến ⇒ quay căn hướng
  bị coi là không tiến bộ sau 20 s. Dashboard lại không có watchdog, dừng ngay khi một mẫu pose cũ, và không hủy goal khi `/scan/local` cũ.
- **Đã sửa Nav2:** tolerance 0.05, bật final approach orientation, `PoseProgressChecker` 0.05 m / 0.15 rad / 25 s; MPPI `batch_size 300`
  (fallback ADR-075), giữ 20 Hz và mọi giới hạn/critic/smoother; goal checker giữ 0.08 / 0.2.
- **Đã sửa dashboard:** watchdog 30 s không tiến bộ + timeout tổng 45–240 s; chờ pose/scan tối đa 5 s; scan cũ > 5 s ⇒ hủy goal,
  không ghi va chạm; cho phép pose map cũ ≤ 30 s khi odom xác nhận robot đứng yên; goal RViz phát `external_goal` để dừng loop
  nhưng không hủy goal mới.
- **RViz:** `Odometry (/odom)` tắt mặc định ở `mecanum_mapping.rviz` và `mecanum_nav2.rviz`; vẫn bật lại được để debug. Mũi tên cam 3D giữ nguyên.
  Đây là odom thô trong frame `odom`, lệch trước robot sau khi AMCL sửa `map→odom`, **không phải** đường đi Nav2.
- **Test:** robot **779 passed, 2 skipped**; build `mecanum_robot` PASS; `py_compile` PASS.
- **Chưa xác minh:** 3 điểm × 3 vòng trên sàn. `/scan/local` từng mất 8–10 s, tunnel/gateway chập chờn, Pi `get_throttled=0x50000`.
  Nếu tolerance 0.05 làm planner lỗi, nâng 0.06–0.07 trước khi đổi goal checker.

## Cập nhật 2026-12-06 14:52 — vòng lặp đúng N lần/điểm + báo cáo (Claude)
- **Tìm vật tổng quát:** `search_targets.py` map tên tiếng Việt → nhãn model (`quả bóng`→`sports_ball`, `chai`→`bottle`, `ghế`→`chair`, `điện thoại`→`cell_phone`…). Vật ngoài vocabulary báo “chưa nhận diện”, không chạy.
- **Search state machine:** quay quét 360° → tiến thăm dò 0,35 m nếu LiDAR/depth trống → quét lại; tối đa 60 s; thấy target 2 khung ⇒ dừng và báo khoảng cách/hướng.
- **Sensor fusion:** `motion_blocked()` nhận `depth_front` + YOLO 3D; phía trước lấy min(LiDAR, depth, camera); IMU/odom EKF giữ hướng/đếm 360°.
- **Lọc giọng:** `MECANUM_VOICE_DOMAIN_FILTER=1` trong `--free-ai`; lệnh ngắn vẫn nhận, chat ngoài robot bị bỏ trước `/ai/request`.
- **Test SITL:** fake scan/odom/scene “robot tìm quả bóng” ⇒ “Mình thấy quả bóng cách 1.25 m phía trước. Đã dừng tìm.”; “tìm chìa khóa” ⇒ báo model chưa nhận diện, không chạy.
- **Test voice domain (TTS loopback):** “robot thời tiết hôm nay thế nào” ⇒ `ASR bỏ vì ngoài miền robot`; “robot phía trước có gì” ⇒ vào AI và trả lời.
- **Chưa xác minh:** camera/YOLO + bóng thật; lúc test live tunnel mất `/scan` nên search từ chối an toàn. Target ngoài vocabulary cần YOLOE rộng/YOLO-World.
- **Test tĩnh:** AI **146 passed, 2 skipped**; robot **746 passed, 2 skipped**; build 2 package PASS.

## Cập nhật 2026-12-05 — ADR-135: sửa AI không nghe + lệnh giọng nói an toàn (OpenCode)
- **Nguyên nhân log:** Silero chỉ `0–35%` nhưng cổng cũ đòi `45%` ⇒ bỏ trước ASR; assistant tự bật nhưng controller vẫn `STOP`; ASR nghe “tiến” thành “tiếng”; Qwen 0.5B từng đổi “hai mươi cm” thành **20 m**.
- **Sửa:** `MECANUM_MIN_SPEECH_RATIO` mặc định `0.30`; vùng `0.20–0.30` vẫn ASR nhưng chỉ nhận lệnh/dừng; chuẩn hóa `tiếng <số>` ⇒ `tiến <số>`, `xăng ti mét` ⇒ `cm`; lệnh đơn giản đi qua `parse_simple_command` tất định (không để LLM đổi đơn vị); câu hỏi kiểu “quay trái có gì?” không bị biến thành lệnh.
- **Free-ai:** bỏ ép `MECANUM_AI_ALWAYS_LISTEN=1`; assistant/voice node vẫn chạy nhưng chờ **nút AI** rồi mới chuyển `NL` + bật micro/TTS. Thêm `MECANUM_MIC_LOOPBACK=1` chỉ để test TTS vòng lặp; `MECANUM_WAKE_WORD=robot` mặc định trong free-ai.
- **Chống tiếng nền:** lệnh trực tiếp (`tiến/lùi/quay/dừng`) nhận không cần wake word; chat phải có “robot …”, nếu không bị bỏ. ASR nào bắt đầu trước TTS nhưng kết thúc sau khi TTS bật cũng bị bỏ.
- **Test phần mềm (TTS → Monitor RDP Sink → voice_node → AI):** “tiến 20 cm” ⇒ ASR “tiến hai mươi cm” ⇒ `/ai/request` ⇒ `/cmd_vel_nl` `x=0.12566 m/s`; AI “Xong” sau 0.2 m odom giả lập. “dừng lại” ⇒ Twist 0 + AI `stopped`. “yêu robot” ⇒ trả lời “Mình cũng yêu bạn…”. Câu rác “đỗ má ổn tường…” bị bỏ vì thiếu wake word.
- **Test phần cứng thật (Pi online, bánh kê cao):** `--free-ai` chạy; bấm **AI** ⇒ `NL`, micro/TTS bật. TTS “tiến 20 cm” ⇒ ASR ⇒ `/cmd_vel_nl` được controller nhận; log STM32 `PWM 165/169/179/169`, measured RPM `27.0/27.0/26.4/26.2`; bánh quay. AI timeout sau 5 s vì checkbox “Chặn odometry khi bánh quay nhưng thân xe đứng yên” giữ odom đứng yên — đúng với robot kê cao. “dừng lại” ⇒ Twist 0, STM32 PWM `0/0/0/0`, AI `stopped`.
- **Chưa xác minh:** micro `RDP Source` thật với giọng người; khi phát TTS qua loa, Silero chỉ `7–9%` nên bị bỏ (không đại diện giọng trực tiếp). Cần người dùng nói thử.
- **Test tĩnh:** AI **140 passed, 2 skipped**; robot **746 passed, 2 skipped**; build 2 package PASS; `py_compile`, `bash -n` PASS.

## Cập nhật 2026-12-05 — ADR-134: `--free-ai` — nút AI + giọng nói trong free-drive (OpenCode)
- **Đã thêm:** `./run_robot.sh --free-ai` giữ nguyên free-drive (không AMCL/Nav2/SLAM/RViz) nhưng bật `MECANUM_AI=1`, assistant + `voice_node`, YOLO/depth; `MECANUM_AI_ALWAYS_LISTEN=1` (đã đổi thành `0` ở ADR-135), `MECANUM_AI_TTS=1`.
- **Nút AI:** trong `--free-ai`, bấm **AI** chuyển controller sang `NL`; AI nói/lái trực tiếp qua `/cmd_vel_nl` (tiến/lùi/trái/phải/chéo/quay/dừng). Trong `--free` (không AI) nút AI chỉ hiện hướng dẫn chạy lại bằng `--free-ai`, không chuyển NL vô ích.
- **Chặn goto:** AI assistant ở free-drive từ chối lệnh “đi tới điểm đến” vì không có map/AMCL/Nav2; chỉ hỗ trợ lệnh di chuyển trực tiếp và hội thoại.
- **Giữ:** `--free` vẫn nhẹ, không AI/voice; `--free-ai` là opt-in nặng hơn.
- **Test:** robot **746 passed, 2 skipped**; AI **133 passed, 2 skipped**; build `mecanum_robot` + `mecanum_ai` PASS; `bash -n`, `py_compile` PASS.
- **Chưa xác minh:** live micro/ASR/TTS + AI điều khiển `/cmd_vel_nl` trong `--free-ai`.

## Cập nhật 2026-12-05 — ADR-133: mode `--free` lái tự do + YOLO, không Nav2/AMCL (OpenCode)
- **Đã thêm:** `./run_robot.sh --free` → `free_drive.launch.py` chỉ chạy controller, EKF/IMU, robot_state_publisher, gamepad; `state_estimation` có cờ `visualizer:=false` nên bỏ `costmap_visualizer`.
- **Giữ YOLO:** `MECANUM_CAMERA_3D=1`, `MECANUM_PERCEPTION=1`; tắt `MECANUM_AI=0`, mapping/OctoMap, SLAM voxel, Nav2 person slowdown.
- **Chặn nhầm:** dashboard ở free mode chặn `start_slam/start_amcl/start_nav2`; không có AMCL/Nav2/SLAM/RViz.
- **Test:** robot **744 passed, 2 skipped**; AI + virtual **133 passed, 2 skipped**; build `mecanum_robot` PASS; `bash -n run_robot.sh`, `free_drive --show-args` PASS.
- **Chưa xác minh:** live camera/YOLO + gamepad trong mode free.

## Cập nhật 2026-12-05 — ADR-132: bản đồ AMCL hiện sớm + vòng lặp điểm đến (OpenCode)
- **Bản đồ chuẩn hóa:** `start_amcl()` nạp ngay `load_overview_map` + `load_overview_destinations`, hiện route map trước khi Nav2 active và trước khi có pose; combo AMCL/Nav2 không còn chặn hiển thị.
- **Motion test:** thêm `Số vòng` 1–99 và nút **BẮT ĐẦU VÒNG LẶP**; mỗi vòng đi qua tất cả điểm theo thứ tự. Nút kiểm thử riêng vẫn dùng cột “Số lần thử” từng điểm; loop không ghi đè cột này.
- **An toàn:** dùng chung kiểm tra Nav2/AMCL/safety, xác nhận tổng goal, dừng khi đổi map/điểm hoặc safety stop.
- **Test:** robot **739 passed, 2 skipped**; AI + virtual **133 passed, 2 skipped**; build `mecanum_robot` PASS; docs check PASS.
- **Chưa xác minh:** chạy loop thực trên robot/Nav2.

## Cập nhật 2026-12-05 — ADR-131: một thanh PWM duy nhất cho Nav2 (OpenCode)
- **Đã sửa GUI:** ẩn thanh “Tốc độ chung”; chỉ còn **Tốc độ tối đa Nav2 (PWM) 100–200**. `nav_speed_scale` cố định 100%, nên PWM là nguồn duy nhất điều chỉnh dải tốc độ Nav2.
- **Mapping:** PWM 200 → 100% → ~60 RPM / ~0.251 m/s; 150 → 75% → ~45 RPM / ~0.188 m/s; 100 → 50% → ~30 RPM / ~0.126 m/s. Đây là **trần tốc độ**, Nav2 tự giảm khi cua/gần vật cản/gần đích. Đường thẳng dài có thể đạt gần mức đặt.
- **Lưu ý:** closed-loop vẫn có thể xuất PWM thực tế >200 để đạt RPM; `vx_min=-0.08` nên lùi tối đa chỉ ~0.08 m/s.
- **Test:** robot **737 passed, 2 skipped**; `py_compile` PASS. Không đổi `nav2_params.yaml`, PGM/YAML, motor/firmware, safety.
- **Chưa xác minh live:** chạy goal đường thẳng dài để đo `/cmd_vel_safe` và PWM telemetry.

## Cập nhật 2026-12-05 — ADR-130: xác minh 8 hướng ở 20/35 RPM (OpenCode)
- **Đã chạy thực, bánh kê, 20 s/hướng, nghỉ 5 s, app/controller tắt.**
- **35 RPM:** đạt, worst spread **1.967%** tại `left`; report `scripts/8dir_verify_35rpm.json`.
- **20 RPM:** không đạt với trim hiện tại `[10,-20,15,-10]` — 12.221% tại `left`; thử trim `[9,-17,14,-9]` còn 4.398%, `[9,-13,14,-9]` còn 3.700%, vẫn >2%. Không lưu candidate lỗi; trim hiện tại giữ nguyên.
- **Kết luận:** calibration hiện tại hỗ trợ Nav2 ở 35 RPM; 20 RPM cần trim theo dải tốc độ hoặc test trên sàn có tải.
 - **Report:** `docs/reports/8DIR_LOW_SPEED_VERIFICATION_2026-12-05.md`; RViz 3D/bridge đã đóng sau test.
- **Giữ:** `nav2_params.yaml`, PGM/YAML, controller/planner, motor/firmware, safety không đổi.

## Cập nhật 2026-12-05 — ADR-129: SAS chỉ làm sạch ngoài map + lưu một map ổn định (OpenCode)
- **Nguyên nhân mất chai nước:** nút LÀM SẠCH BẢN ĐỒ cũ chạy `auto_pipeline`, trong đó `_remove_specks()` xóa component nhỏ trên toàn map trước khi dọn ngoài tường.
- **Đã sửa:** thêm operation `outside_only`; mặc định nút chính chỉ đổi ô ngoài map thành UNKNOWN, giữ nguyên tuyệt đối ô nội bộ (có kiểm tra `interior_changed_cells == 0`). Nút LÀM SẠCH SÂU kiểu cũ để riêng, có cảnh báo.
- **Save:** bỏ thư mục timestamp; lưu đè một cặp `map.yaml` + `map.pgm` trong thư mục đang mở; map SLAM gốc lần đầu dùng một thư mục `_edited` cố định; tạo `.bak` một lần; bỏ manifest/validation/project khỏi Save thường. Nút Save khóa khi `mapVersion == savedMapVersion`.
- **Đo map thật 340×344:** outside-only đổi 493 ô, **0 ô nội bộ**, giữ nguyên chai/vật cản nhỏ.
- **Test:** robot **735 passed, 2 skipped**; AI + virtual **133 passed, 2 skipped**; build `mecanum_robot` PASS; báo cáo `docs/reports/SAS_OUTSIDE_ONLY_SAVE_FIX.md`.
- **Chưa xác minh:** thao tác Save/clean trực tiếp trên trình duyệt với map thật; cần xác nhận thư mục `_edited` đúng ý.
- **Giữ:** PGM/YAML gốc, `nav2_params.yaml`, controller/planner, motor/firmware, safety không đổi.

## Cập nhật 2026-12-05 — ADR-128: một lifecycle owner cho Nav2 + costmap blank (OpenCode)
- **Nguyên nhân:** `collision_monitor` có lifecycle manager riêng, đồng thời dashboard ADR-088 gửi `activate` khi `controller_server` còn `inactive` trong lúc manager đang configure; `change_state` timeout, Nav2 không active nên `costmap_visualizer` không có costmap để vẽ. `/scan/local` cũng trễ vài giây đầu do TF odom→laser.
- **Đã sửa:** gộp `collision_monitor` vào `lifecycle_manager_navigation`, bỏ manager riêng; dashboard fallback chỉ chạy sau 60 s (60/90/120 s), tối đa một lần, không activate khi manager còn configure; log rõ khi `/scan/local` bắt đầu phát.
- **Live test thủ công:** `controller_server`, `smoother_server`, `planner_server`, `bt_navigator`, `collision_monitor` đều `active [3]`; `/scan/local` ~7 Hz; `/global_costmap/costmap` ~1 Hz; sau lệnh show, `/global_costmap/visual_mesh` có `mesh_resource` file `.dae`, `/local_costmap/visual_mesh` có marker.
- **Test:** robot **732 passed, 2 skipped**; build `mecanum_robot` PASS; `py_compile` PASS. Chi tiết: `docs/reports/NAV2_LIFECYCLE_COSTMAP_FIX.md`.
- **Chưa xác minh:** click nút costmap trên dashboard trong phiên app thật; Nav2 goal trên sàn; Pi `get_throttled=0x50005` vẫn là lỗi nguồn.
- **Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; PGM/YAML, controller/planner, motor/firmware, safety không đổi.

## Cập nhật 2026-12-05 — ADR-127: exact EDT + RViz layer profiles + max-speed trim (OpenCode)
- **Đã sửa:** `pre_nav_palette.js` dùng **exact Euclidean distance transform** (thay chamfer 8 hướng) và công thức cost Nav2 `floor(252*exp(-k*(d-inscribed)))`; `pre_nav.js` gọi helper palette. Thêm `scripts/rviz_layer_probe.py` + `MECANUM_RVIZ_LAYER_PROFILE` (`static/global/local/lidar/camera/nav2/combined`); mặc định `nav2` tắt dynamic/camera để vùng đỏ/hồng không bị nhầm là static inflation.
- **Calibration sau trim:** 8 hướng × 20 s, nghỉ 5 s, bánh kê. **60 RPM** (đường WHEELRPM/Nav2 thật) đạt spread **1.284 %** tại `forward_right`; **55 RPM** đạt **1.534 %** tại `right`; có retry riêng hướng xấu. Trim lưu **FL/FR/RL/RR = [10, -20, 15, -10]**, PID giữ `[0.5,2.0,0.0]`.
- **PWM4 200:** firmware bỏ qua `pwmTrim`; đo open-loop với trim cho spread lớn, không dùng làm nghiệm thu. Report: `scripts/8dir_max_pwm_2026-12-05.json`, `scripts/8dir_pwm200_equiv_2026-12-05.json`; báo cáo audit `docs/reports/SAS_STATIC_COSTMAP_RVIZ_FIX.md`.
- **Test:** robot **731 passed, 2 skipped**; AI + virtual layer **133 passed, 2 skipped**; build `mecanum_robot` PASS; `node --check`/`py_compile` PASS. RViz 3D + bridge đã đóng sau test.
- **Chưa xác minh:** RViz live A–F bằng ảnh; Nav2 goal trên sàn; map 340×434 (đang dùng 340×344); PWM4 open-loop ≤2 %.
- **Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; PGM/YAML gốc, TF/EKF, motor/firmware, safety không đổi.

## Cập nhật 2026-12-05 — ADR-126: bỏ nút AMCL trùng trong SAS + calibrate 8 hướng (OpenCode)
- **Đã sửa:** bỏ nút `Chọn làm AMCL/Nav2` khỏi SAS (chỉ chọn map, không bật AMCL; trùng với nút Bật AMCL); thêm bridge encoder→`/joint_states` để RViz 3D quay bánh khi calibration; sửa script calibration stagger PIDW/TRIM.
- **Đã test thực (robot kê bánh, app/controller tắt):** 8 hướng × 20 s, nghỉ 5 s; PWM max 200, cân PWM 180, verify 35 RPM. Trim lưu **FL/FR/RL/RR = [5,-10,9,-5]**, PID `[0.5,2.0,0]`. Chênh quãng đường encoder giữa bánh active ≤ **1,61%**; RPM verify 34,4–36,5.
- **Report:** `scripts/8dir_calibration_2026-12-05.json`; RViz 3D đã mở trong lúc test và đóng sau test.
- **Test:** robot **724 passed, 2 skipped**; AI **133 passed, 2 skipped**; build 2 package PASS; `py_compile` PASS.
- **Chưa xác minh:** chạy lại trên sàn có tải; trim bánh rời sàn là provisional.
- **Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; TF/EKF, motor/firmware, safety, AI/YOLO không đổi.

## Cập nhật 2026-12-05 — ADR-125: Collision Monitor kẹt làm robot không chạy (OpenCode)
- **Nguyên nhân:** `bt_navigator` nhận goal, planner/smoother tạo path, nhưng `collision_monitor` kẹt ở `Configuring` do `change_state` response timeout; không có `/cmd_vel_safe`, nên controller_server báo `Failed to make progress`. Dashboard bỏ qua recovery vì `nav2_action_ready=True`.
- **Đã sửa:** bỏ early-return đó; recovery Nav2 25/35/50/65 s luôn kiểm tra đủ cả `collision_monitor`.
- **Test:** robot **724 passed, 2 skipped**; AI **133 passed, 2 skipped** (tổng **857 passed, 4 skipped**); build 2 package PASS; `py_compile` PASS.
- **Chưa xác minh:** live sau restart; cần `collision_monitor active` và `/cmd_vel_safe`.
- **Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; TF/EKF, motor/STM32, safety không đổi.

## Cập nhật 2026-12-05 — ADR-124: Waypoint trở lại, palette SAS, 2D Goal tự NAV (OpenCode)
- **Đã sửa:** khôi phục panel `Navigation 2` để có nút Waypoint (có env `MECANUM_RVIZ_NO_NAV2_PANEL=1` nếu driver WSLg không ổn định); texture/mesh RViz dùng đúng palette SAS (`free/unknown/lethal/inscribed/inflation` từ `pre_nav_palette.js`), fallback `MECANUM_COSTMAP_PALETTE=rviz`; goal RViz/external tự chuyển mode `NAV` trước khi controller chạy.
- **Test:** `pytest src/mecanum_robot/test` **723 passed, 2 skipped**; `pytest src/mecanum_ai/test` **133 passed, 2 skipped** (tổng **856 passed, 4 skipped**); build 2 package PASS; `py_compile` PASS; RViz smoke panel Navigation 2 8 s không crash; test parity Python↔JS palette.
- **Chưa xác minh:** live goal/Waypoint + robot chạy; cần không gian an toàn.
- **Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; TF/EKF, motor/STM32, safety, AI/YOLO không đổi.

## Cập nhật 2026-12-05 — ADR-123: dọn lifecycle manager Nav2 mồ côi + giảm tải RViz (OpenCode)
- **Nguyên nhân:** `_stop_launch()` bỏ qua process group khi leader `ros2 launch` đã thoát. Các node con sống tiếp; lần bật Nav2 sau tạo thêm bộ lifecycle manager. Log live có 2 `lifecycle_manager_navigation` và 2 `collision_monitor_lifecycle_manager` cùng gọi `change_state`; `smoother_server`/`collision_monitor` timeout, `controller_server` kẹt `inactive`, nên 2D Pose Goal không có `NavigateToPose`.
- **Đã sửa:** thêm `process_groups.stop_named()`; `_stop_launch()` luôn dừng group theo registry `dashboard:<role>` kể cả leader đã chết; xóa entry registry. RViz llvmpipe tắt thêm AMCL particles, `/robot/odom_path`, `/robot/path`.
- **Test:** `pytest src/mecanum_robot/test` **720 passed, 2 skipped**; `pytest src/mecanum_ai/test` **133 passed, 2 skipped** (tổng **853 passed, 4 skipped**); build 2 package PASS; `py_compile` PASS. Test mới mô phỏng leader thoát nhưng child còn sống.
- **Chưa xác minh:** live sạch sau `./run_robot.sh --stop` → `./run_robot.sh --lite`; cần xác nhận 1 lifecycle manager, `controller_server` active, 2D Goal chạy.
- **Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; TF/EKF, motor/STM32, safety, AI/YOLO không đổi.

## Cập nhật 2026-12-05 — ADR-122: sửa RViz đơ khi bật costmap + race lifecycle Nav2 (OpenCode)
- **Vì sao:** log cho thấy bấm hiện costmap khi Nav2 chưa active đã làm RViz đơ; `controller_server` không lên active, `smoother_server`/`collision_monitor` báo `failed to send response ... timeout`; `ekf_node` trễ update rate. Dashboard recovery 6 s chạy chồng lên lifecycle manager đang configure.
- **Đã làm:** bỏ panel `Navigation 2` khỏi `mecanum_mapping.rviz`; chỉ giữ một lớp costmap MarkerArray mesh; tắt Map display/PointCloud2/visual_markers trùng; `rviz_mode_manager` tự sanitize config temp/cũ và hạ Frame Rate còn 5 trên llvmpipe; bỏ display đường dài xanh `Nav2 Global Plan (/plan_visual)`; đổi recovery Nav2 sang 25/35/50/65 s và bỏ qua khi `nav2_action_ready`.
- **Test:** `pytest src/mecanum_robot/test` **717 passed, 2 skipped**; `pytest src/mecanum_ai/test` **133 passed, 2 skipped** (tổng **850 passed, 4 skipped**); build `mecanum_robot` + `mecanum_ai` PASS; `py_compile` PASS; test config/sanitizer mới PASS.
- **Chưa xác minh:** live RViz + Nav2 trên robot; cần xác nhận RViz vẫn phản hồi khi bật costmap và lifecycle Nav2 active.
- **Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; TF/EKF, motor/STM32, safety, Qwen/Whisper/TTS/YOLO không đổi.

## Cập nhật 2026-12-05 — ADR-121: gỡ LabVIEW + tab Kiểm thử chuyển động (OpenCode)
- **Vì sao:** người dùng cần tab đo thực nghiệm Nav2 trên bản đồ chuẩn hóa (lần thử/hoàn thành/va chạm/tỷ lệ, sai số X/Y/theta/điểm cuối, mean/max/std, odom drift, tránh vật cản) để chụp báo cáo; không dùng AI và không cần LabVIEW.
- **Đã làm:** gỡ toàn bộ LabVIEW khỏi dashboard/ROS bridge/launch/entry point/Pi/tools/docs; thêm `motion_test.py` thuần Python; thêm tab **Kiểm thử chuyển động** tự đồng bộ `<map>_destinations.json`, chạy tuần tự `NavigateToPose`, hiển thị KPI + bảng + biểu đồ QPainter; thêm `latest_odom_pose`, đọc `safety_stop` STM32 để đếm sự kiện dừng do vật cản.
- **An toàn:** chỉ chạy khi Nav2 action server/AMCL pose sẵn sàng và bản đồ khớp; xác nhận trước khi chạy; rời NAV/DỪNG hủy goal; safety-stop dừng test ngay; 2 goal lỗi liên tiếp dừng.
- **Giới hạn số liệu:** “va chạm” là safety-stop khi LiDAR đồng thời thấy vật cản ≤ 0.35 m trong lúc chạy, không phải cảm biến chạm vật lý; safety-stop do mất link mà LiDAR trống không bị tính là va chạm. Sai số dùng pose AMCL so với đích Nav2, không phải ground truth ngoài.
- **Test:** `pytest src/mecanum_robot/test` **714 passed, 2 skipped**; `pytest src/mecanum_ai/test` **133 passed, 2 skipped** (tổng **847 passed, 4 skipped**); build `mecanum_robot` + `mecanum_ai` PASS; `py_compile` PASS.
- **Chưa xác minh:** chạy A/B/C trên robot/Nav2 thật; hiệu chỉnh ngưỡng va chạm theo thực địa; screenshot báo cáo với dữ liệu thật.
- **Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; Qwen/Faster-Whisper/TTS/YOLO/Nav2/TF/EKF/motor/Pi không đổi.

## Cập nhật 2026-12-05 — ADR-120: audit YOLO preprocessing, giữ pipeline hiện tại (OpenCode)
- **Vì sao:** cần rà soát toàn bộ camera→YOLO và loại bỏ bước dư thừa trước khi thêm bất kỳ filter/ROI/tracker nào.
- **Đã làm:** tạo `docs/YOLO_PREPROCESSING_OPTIMIZATION_REVIEW.md`; xác định luồng Pi `ustreamer 640×480@6 MJPEG` → `camera_hub` latest-frame → `scene_perception` (JPEG decode → frame_stats/quality gate → gamma có điều kiện → letterbox 640 → BGR→RGB một lần → YOLO11n fp16 CUDA → NMS/lọc) → `/scene`.
- **Quyết định:** giữ nguyên pipeline; không thêm ROI, CLAHE, blur, sharpen, super-resolution, ByteTrack/SORT; không đổi camera FPS/YOLO model/input/threshold. `camera_node.py`/`usb_camera` là legacy ngoài pipeline, giữ và đánh dấu deprecated.
- **Đo snapshot:** decode 1.8–4.6 ms; frame_stats 1.9–6.1 ms; letterbox 0.2–0.4 ms; BGR→RGB 1.1–3.5 ms; YOLO fp16 8.8–16.6 ms; post 2.1–4.1 ms. Chưa đo end-to-end capture latency/precision-recall.
- **Test:** không sửa code pipeline; full `pytest src/mecanum_robot/test src/mecanum_ai/test` **839 passed, 4 skipped**; build `mecanum_robot` + `mecanum_ai` PASS; `py_compile` PASS.
- **Giữ:** `nav2_params.yaml` `22bf75ce…64770`; Qwen/Faster-Whisper/TTS/Pi/STM32/TF/EKF không đổi.

## Cập nhật 2026-12-05 — ADR-119: Qwen2.5:0.5B text-only, YOLO fp16, dọn artifact (OpenCode)
- **Vì sao:** Local LLM đã chốt `qwen2.5:0.5b` nhưng app còn mặc định `bonsai-2:9b` và gửi ảnh; Qwen chỉ có `completion/tools`, không vision, gửi ảnh trả HTTP 400. Build/install còn stale `dashboard_patch*`/`ground_plot`; log/cache/artifact lớn.
- **Đã làm:**
  - `ai_assistant_node.py`: default `qwen2.5:0.5b`; `MECANUM_AI_VISION=0`; không gửi `images`; `look` trả lời từ `/scene` + LiDAR; map AI dùng `stats_text`.
  - `ai_intent.py`: identity Qwen2.5 0.5B; `run_robot.sh`: kiểm `MECANUM_AI_MODEL` (mặc định qwen).
  - `scene_perception.yaml`: `yolo11n_fp16.onnx`; `rate_hz_nav=2.0` khi controller NAV; đo snapshot fp32 ~8.27 ms, fp16 ~6.43 ms, cùng detection; fp32 rollback.
  - `app.py`: `map_change` không còn tự bật theo YOLO; chỉ bật khi `MECANUM_MAP_CHANGE=1`.
  - Dọn `build/`, `install/`, `log/`, `src/mecanum_robot/build/`, `debug_out/`, `.pytest_cache/`, `__pycache__/`, stale patch/ground_plot; xóa `~/.cache/pip` (~3.1 GB), `~/.ros/log/*`, temp RViz; kill 2 process `python3 -` treo.
  - Tạo `docs/AI_COMPONENTS_VERSION_REVIEW.md`.
- **Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **839 passed, 4 skipped**; build `mecanum_robot` + `mecanum_ai` PASS; `py_compile`/`bash -n` PASS; docs_check chạy cuối.
- **Live smoke Qwen:** `run_robot.sh --check` thấy `Ollama + qwen2.5:0.5b`; node AI nhận lệnh “đi thẳng 50 cm” → JSON/refused đúng vì controller STOP; “nhìn camera giúp mình” → trả lời từ `/scene`+LiDAR, không gửi ảnh, không HTTP 400. Qwen VRAM đo 483.6 MB @ ctx 4096; text-only.
- **Chưa xác minh:** sweep YOLO fp16 50–100 khung; app AI + Nav2 live đầy đủ; TTS vẫn edge-tts online.
- **Giữ:** `nav2_params.yaml` `22bf75ce…64770`; TF/EKF, controller/planner, motor, map/PGM, Pi gateway không đổi. Ổ đĩa còn 918 GB; lag không do đĩa.

## Cập nhật 2026-12-05 — ADR-118: Pi Edge-Lite, camera 6 FPS + lọc scan trước tunnel (OpenCode)
- **Vì sao:** Full app AI/YOLO/Nav2 làm laptop lag; Pi có 7.2 GB RAM trống nhưng `get_throttled=0x50005`, nên chỉ chuyển preprocessing nhẹ, không chuyển AI/Nav2.
- **Đã làm:**
  - `pi/mecanum-media.service`: 640×480, `desired-fps=6` (trước 10); giữ saturation/sharpness/power-line.
  - `scan_throttle.py`: thêm `prepare_scan_ranges()` pure + params `filter_enabled` (mặc định TẮT), `filter_speckle_distance_m=0.30`, `filter_speckle_window=2`; lọc range/speckle trước decimate; log `scan_filter` mỗi 5 s.
  - `hardware_bridge.py`: safety interlock đọc `/scan_full` thô 360 tia, không đọc `/scan` đã lọc/decimate.
  - `robot.yaml`: thêm 3 param scan filter; `rate_hz=7`, `decimate=2` giữ nguyên.
  - Test mới `test_scan_throttle_pi.py`; FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **839 passed, 4 skipped**; build `mecanum_robot` PASS; `py_compile` PASS.
- **Live Pi (2026-12-05 00:33–00:40):** deploy `mecanum_robot` + gateway image mới; `mecanum-media.service` chạy `desired-fps=6`, `captured_fps=6`, snapshot 200. `/scan_full` ~9.7–10.1 Hz / 720 tia; `/scan` ~6.9–7.2 Hz / 360 tia; `/imu/data_raw` ~24.6 Hz; `/robot/hardware/status` ~5 Hz. Bật filter tạm thời: log `scan_throttle ... filter=on`, `scan_filter ... out_hz=6.00/7.00`, `/scan` vẫn 360 tia; sau test đã trả `filter_enabled=false` và restart gateway. Pi RAM ~519 MB used / 7.1 GB available, temp 43.8°C; **`get_throttled=0x50005` vẫn còn undervoltage** (lỗi nguồn, không phải RAM).
- **Live laptop:** mở `./run_robot.sh --lite --skip-build`; `/scan` ~7 Hz, `/scan/local` ~5.45 Hz, `/imu/data` ~24.8 Hz, `/odom` ~10 Hz; không traceback. App đã dừng, Pi gateway vẫn chạy.
- **Chưa xác minh:** test vật cản 20–30 cm/người đi qua trên Pi thật, bật filter lâu dài, CPU/nhiệt/throttle sau khi có nguồn mới; chưa test full AI/Nav2 live trong phiên này.
- **Giữ:** `nav2_params.yaml` `22bf75ce…64770`; map/PGM/YAML, TF/EKF, controller/planner, motor, SAS palette không đổi.
- **Tiếp theo:** xử lý nguồn Pi (5.1 V/3 A, cáp ngắn, không chung motor), rồi test safety với filter bật; nếu đạt mới chuyển sang laptop phase.

## Cập nhật 2026-12-04 — ADR-117: FastDDS profile động có IP WSL, lifecycle Nav2 service hoạt động (OpenCode)
- **Vì sao:** Log live cuối 2026-12-04 cho thấy `lifecycle_manager_navigation` chờ `controller_server/get_state`, `collision_monitor`/`smoother_server` báo `failed to send response ... (timeout)`, rồi `collision_monitor` không bond được sau 15 s. Topic cảm biến vẫn có dữ liệu nên lỗi nằm ở endpoint **service** DDS, không phải phần cứng hay Nav2 params.
- **Root cause:** `tools/fastdds/laptop.xml` whitelist chỉ `10.200.0.1` (tun0) + `127.0.0.1`; WSL `eth0` hiện `172.30.66.16/20` không được phép. Service response không tới được client, dù topic dùng SHM.
- **Đã làm:** `dds_health.ensure_fastdds_profile()` sinh profile runtime `$XDG_RUNTIME_DIR/mecanum_robot/fastdds/laptop.xml`, union whitelist tĩnh + IPv4 interface thật (bỏ `lo`) + loopback, ghi atomic. `sanitized_dds_env()`, root `app.py`, package `app.py` dùng profile này. Có fallback template/runtime-dir lỗi.
- **Gia cố lifecycle:** `dashboard.py`/`ros_bridge.py` tăng timeout đọc state 2→4 s và `change_state` 4→10 s; recovery vẫn retry 6/15/30/45/60 s, phù hợp khi app full + RViz llvmpipe làm response DDS trễ.
- **Bằng chứng live (app `--lite --skip-build` + profile sinh động, không còn node trùng):** `map_server`, `amcl`, `controller_server`, `planner_server`, `smoother_server`, `behavior_server`, `bt_navigator`, `waypoint_follower`, `velocity_smoother` = `active [3]`; `/global_costmap/costmap` ~0.8 Hz, `/local_costmap/costmap` ~1.6 Hz, `/robot/rviz_costmap_visibility` bật thì `/local_costmap/visual_mesh` phát ~2–3 Hz. `collision_monitor` có một lần `change_state` timeout rồi kẹt `inactive`; gọi `ChangeState(ACTIVATE)` trực tiếp qua rclpy trả `success=True` và state `active` — nên recovery dashboard có thể xử lý. Đây là lỗi transient DDS dưới tải, không phải thiếu profile.
- **Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **833 passed, 4 skipped**; targeted profile/probe **23 passed**; `py_compile` PASS; `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS sau khi xoá claim.
- **Chưa xác minh:** mắt người trong RViz thật sau khi bật costmap; `collision_monitor` tự lên active bằng retry dashboard mà không cần gọi tay. Nếu IP WSL đổi giữa phiên phải restart app.
- **Giữ:** `nav2_params.yaml` `22bf75ce…64770`; map/PGM/YAML, TF/EKF, controller/planner, motor, SAS palette không đổi. Hash user config: meta `fc72ebf7…8325`, forms `3c29d0e9…566e`, last-saved `9f91b87d…72ef` (không đổi trong lần sửa này).

## Cập nhật 2026-12-04 — ADR-116: chẩn đoán/retry costmap Nav2 khi RViz không hiện (OpenCode)
- **Vì sao:** Log live cho thấy `map_server` đã nạp map SAS `DoAn_map_normalized_4x_pre_nav_20261204_161439`, nhưng `controller_server` kẹt `inactive`; `costmap_visualizer` không nhận `/global_costmap/costmap` hoặc `/local_costmap/costmap`, nên bật nút RViz chỉ đổi cờ hiển thị, không có dữ liệu để vẽ. `laptop_controller` lại báo “đã bật” ngay cả khi không có costmap.
- **Đã làm:**
  - `dashboard.py`: `start_nav2` retry lifecycle recovery ở 6/15/30/45/60 s thay vì chỉ 6/15 s; recovery vẫn idempotent.
  - `laptop_controller.py`: khi bật costmap, kiểm tra freshness global/local; gửi `show_pending` nếu chưa có costmap, chỉ gửi `show` khi đã có dữ liệu; log cảnh báo lifecycle.
  - `costmap_visualizer.py`: hiểu `show`/`show_pending`; cảnh báo một lần nếu chưa có layer costmap mới; reset cảnh báo khi dữ liệu tới.
  - `dashboard.py`: timeout message nêu rõ cần costmap topic + TF `odom → base_footprint`, không báo thành công giả.
  - Không đổi `nav2_params.yaml`, controller/planner, map/PGM, màu costmap.
- **Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **832 passed, 4 skipped**; targeted lifecycle/ros bridge **14 passed**; build 2 package PASS.
- **Chưa xác minh:** Nav2 lifecycle live sau retry, costmap hiện trong RViz thật **NOT TESTED**. Nếu `controller_server/planner_server` vẫn inactive, cần log lifecycle/DDS; code không tự restart node.
- **Giữ:** `nav2_params.yaml` `22bf75ce…64770`; map đã lưu không đổi. `virtual_layer_meta.json`/forms hiện đã trỏ map user lưu ngày 2026-12-04 16:14:39 (`DoAn_map_normalized_4x_pre_nav_20261204_161439`) — thay đổi hợp lệ do thao tác save/load, không phải test.

## Cập nhật 2026-12-04 — ADR-115: nhớ map SAS vừa lưu, không đổi runtime khi “Chỉ lưu” (OpenCode)
- **Vì sao:** Map đã lưu vẫn còn (`~/maps/map3_map_normalized_4x_pre_nav_20261203_030612/map.yaml`, PGM khác bản gốc), nhưng `virtual_layer_meta.json` vẫn trỏ map cũ từ 2026-11-28. Khởi động lại app → dashboard chọn map cũ → SAS mở map gốc.
- **Đã làm:**
  - `nav2_virtual.py`: thêm `sas_last_saved.json` + `remember_last_saved_map()`/`read_last_saved()` ghi atomic; **không đụng** `virtual_layer_meta.json`.
  - `sas_map_editor.py`: sau mỗi `/api/save-all` thành công (kể cả backup) ghi con trỏ last-saved.
  - `dashboard.py`: `_preferred_saved_map_path` ưu tiên last-saved → runtime meta → migration pre_nav mới nhất có `map_manifest.json` → normalized; `_on_sas_map_saved` không active thì publish forms/profile + chọn exact; active “Chỉ lưu” chỉ refresh `sas_map_combo`; “Dừng & nạp” publish forms/profile rồi reload; `open_sas_map_editor` mặc định lấy map đang chọn/ưu tiên.
  - Tests: pointer preserve runtime meta, atomic/unknown keys, preferred pointer, migration newest pre_nav, route ghi pointer.
- **Kiểm tra thực tế:** `Dashboard._preferred_saved_map_path()` hiện trả `~/maps/map3_map_normalized_4x_pre_nav_20261203_030612/map.yaml` (map đã chỉnh sửa). Hash `virtual_layer_meta.json` vẫn `b4381c1f…fd2`; forms `a00774c5…0ac`; không tạo `sas_last_saved.json` thật trong lúc test.
- **Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **832 passed, 4 skipped**; targeted SAS/save **35 passed**; build 2 package PASS.
- **Chưa xác minh:** GUI thật restart app → mở SAS; hộp thoại “Chỉ lưu/Dừng & nạp” live **NOT TESTED**.
- **Giữ:** nav2_params `22bf75ce…64770`; PGM/YAML đã lưu không đổi; không sửa Nav2/controller.

## Cập nhật 2026-12-04 — ADR-114: Static Costmap Preview mở rộng padding ngoài biên (OpenCode)
- **Vì sao:** Tường sát biên PGM bị mất band cyan/hồng phía ngoài. Root cause: `buildPreviewImage`/`distanceField`/`staticSeed`/`drawImage` đều giới hạn đúng `W×H`; canvas không cắt mà grid không có ô ngoài biên.
- **Đã làm:**
  - `pre_nav.js`: static/combined dựng grid mở rộng thêm `ceil(inflation_radius / resolution) + 2` ô mỗi phía; seed gốc đặt offset; distance transform + inflation trên grid mở rộng; padding chỉ vẽ band nếu cost > 0, còn lại alpha 0.
  - `drawImage` offset `(-pad,-top)`; cache key thêm resolution/pad; có `PREVIEW_MAX_PAD_CELLS=256`, `PREVIEW_MAX_PIXELS=32M` và fallback W×H nếu lỗi; kill switch `PN.previewPaddingEnabled`.
  - `pre_nav_palette.js`: thêm `previewPaddingCells()` thuần; **không đổi token màu/alpha**.
  - `index.html`: `autoFit` tính padding khi costmap bật, transform map↔world giữ nguyên.
  - Tests: synthetic 120×80 wall 4 biên + unknown; headless Chrome samples pixel core/cyan/hồng/free/unknown, map sum unchanged; cập nhật `SHA256SUMS` web.
- **Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **828 passed, 4 skipped**; `test_sas_costmap_palette.py` **28 passed** gồm headless synthetic padding; `node --check` PASS; `sha256sum -c SHA256SUMS` PASS.
- **Chưa xác minh:** GUI thật trên browser/Windows, zoom/pan/fit bằng mắt, Nav2 runtime **NOT TESTED**.
- **Giữ:** màu `#380C44/#C8F0F0/#D8B0C8/#FEFEFE/#B0B0A8`, Virtual Layer/Polygon, PGM/YAML, `nav2_params.yaml` `22bf75ce…64770`, meta/forms `b4381c1f…fd2` / `a00774c5…0ac`.

## Cập nhật 2026-12-04 — ADR-113: đăng ký giọng có hướng dẫn + test nhanh + chọn ngưỡng từ đo thật (OpenCode)
- **Vì sao:** `enroll_speaker.py --seconds 40` cắt VAD ra 4 đoạn ~10 s ⇒ báo “chỉ có 4 câu, cần ≥ 6”. Người dùng không biết cách thử giọng; cần cơ chế từng câu + đo score ngay.
- **Đã làm:**
  - `voice_record.py` (mới): `record_fixed`, `trim_silence`, `speech_stats`, `select_microphone` — thu/cắt im lặng dùng chung.
  - `enroll_speaker.py --guided`: từng câu một (Enter để ghi, `--samples 8 --sample-seconds 3`), tự cắt im lặng, bỏ mẫu quá nhỏ và yêu cầu nói lại (`--max-tries 3`); chế độ cũ `--seconds` giữ nhưng `max_s` 6 s.
  - `test_speaker.py` (mới): ghi 1 câu, in `score` + CHẤP NHẬN/TỪ CHỐI, `--repeat N`, `--wav`; không gọi AI/TTS/robot.
  - `measure_noise_floor.py` (mới): đo nhiễu nền và score của nhiễu nền so với profile nền.
  - `calibrate_speaker.py` (mới): đo nhiễu nền + giọng người khác → ngưỡng đề xuất = max(mẫu khác) + 0.07; `--save` ghi ngưỡng vào profile.
  - `voice_speaker.py`: `profile_threshold()` / `set_profile_threshold()` — ngưỡng calibration nằm trong profile, `voice_node` tự đọc (biến `MECANUM_SPEAKER_THRESHOLD` vẫn ưu tiên).
- **Live smoke (micro thật RDP Source):**
  ```text
  enroll --guided --samples 3 --sample-seconds 2 → 3/3 mẫu OK, consistency mean=0.858 min=0.841
  test_speaker --repeat 2 → score 0.682 / 0.657 (profile test, không phải giọng thật)
  measure_noise_floor (5 train/5 test) → score nhiễu nền mean=0.728 min=0.653 max=0.772
  calibrate --noise 4 --save → ngưỡng đề xuất 0.85, đã lưu vào profile
  voice_node → "Speaker ID: BẬT | threshold=0.85 | dim=192" (đọc từ profile)
  ```
- **Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **824 passed, 4 skipped**; build 2 package PASS; `py_compile`/`bash -n` PASS; test mới `test_voice_record.py`, `test_voice_enroll_flow.py` (micro giả).
- **Chưa xác minh:** đăng ký GIỌNG THẬT của user, FAR/FRR thật, ngưỡng cuối **NOT TESTED** (profile hiện trong `~/.config` chưa có — user phải đăng ký).
- **Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac`.

## Cập nhật 2026-12-04 — ADR-112: speaker verification local, chỉ nhận giọng đã đăng ký (OpenCode)
- **Vì sao:** Log thật `Silero: 66–79%` rồi ASR nhận câu vô nghĩa từ giọng nền/TV. Silero chỉ biết “có tiếng người”, không biết ai; VAD/gain không lọc được người nói khác.
- **Đã làm:**
  - `voice_speaker.py`: cosine + `SpeakerEmbedder`/`SpeakerVerifier` dùng model ONNX sherpa-onnx CPU; profile chỉ lưu embedding (không lưu audio), quyền `0600`.
  - `voice_node.py`: `MECANUM_SPEAKER_ID=auto|1|0`, threshold/min-s; chặn trước ASR nếu sai giọng; câu quá ngắn chỉ cho lệnh dừng; transcript/state có `speaker_score`; lỗi model/profile fallback tắt, không làm chết voice.
  - `scripts/enroll_speaker.py`: đăng ký 6+ câu từ micro hoặc WAV; `capture_voice_dataset.py`; `eval_voice_params.py` đo VAD/Silero/speaker score, xuất CSV/JSON/Markdown.
  - `install_voice.sh`: cài `sherpa-onnx==1.13.8` + model speaker 27 MB; `run_robot.sh` báo đã/chưa có voiceprint.
  - Dashboard: hiển thị `speaker ON/OFF` và `giọng chủ <score>` khi nhận câu.
- **Live smoke:** profile test (không phải giọng thật) + model ONNX:
  ```text
  Speaker ID: BẬT ... threshold=0.50 min=0.50s dim=192
  VAD MỞ: rms=0.0095
  Speaker: BỎ giọng lạ score=0.341 < 0.500
  ```
  App/voice node đã dừng; không gửi cmd_vel/Nav2.
- **Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **813 passed, 4 skipped**; model speaker smoke bằng venv PASS; `py_compile`/`bash -n` PASS; build 2 package PASS; `sherpa-onnx` model `dim=192`.
- **Chưa xác minh:** đăng ký giọng thật, FAR/FRR, ngưỡng tối ưu, TV/người khác live, mic headset **NOT TESTED**.
- **Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac`; không sửa Nav2/controller/motor/TF.

## Cập nhật 2026-12-04 — ADR-111: hiệu chỉnh YOLO theo tầng + ngưỡng an toàn riêng + script dataset (OpenCode)
- **Vì sao:** Live log có `raw=1–2`, `objects=0`; YOLO 25–38 ms, ảnh mới, nhưng filter/confirm làm rơi detection. Không thể biết rơi ở prefilter hay temporal confirm vì status chỉ có raw/objects.
- **Đã làm:**
  - `scene_geometry.py`: `filter_reason()` + `prefilter_with_reason()`; `TemporalConfirm.update_with_debug()`; `person_near(..., min_score=)`; `objects_to_obstacle_points(..., min_score=)`; đồng bộ `FilterConfig` với YAML.
  - `scene_perception_node.py`: `/scene` + `/scene/status` có `prefilter_detections`, `confirmed_detections`, `certain_objects`, `filter_reasons`, `best_raw`, `pending_confirmation`, `ai_busy`; `/scene/obstacles` dùng `obstacle_min_score`.
  - Config baseline: `detect.conf=0.20`; AI label `conf_person=0.40`, `conf_small=0.45`, `conf_default=0.32`, `min_box_px=20`, `confirm=2/3`, `match_iou=0.20`; Nav2 obstacle `min_score=0.45`.
  - Scripts mới: `capture_yolo_dataset.py` (snapshot + meta sequence), `eval_yolo_params.py` (cache theo IoU, sweep offline, CSV/JSON/Markdown).
  - `ui_widgets.py`: chip `N raw → N pre → N xác nhận → N vật`; caption nêu lý do lọc.
  - AI log status có raw/pre/confirm/best; `scene_status_context()` có stage counts.
- **Live smoke:** chạy `./run_robot.sh --no-ai --skip-build`; `/scene/status` thực tế:
  ```text
  raw=1 pre=1 confirm=1 objects=1 certain=1 best=clock:0.604
  model_ms=26.2 frame_age=0.086 luma=173 sharpness=959 image_quality=tốt
  ```
  App đã dừng bằng `./run_robot.sh --stop`; không gửi cmd_vel/Nav2.
- **Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **809 passed, 3 skipped**; `colcon build --packages-select mecanum_robot mecanum_ai` **2 packages finished**; `py_compile` scripts PASS; capture 2 ảnh snapshot PASS; eval smoke PASS; `docs_check --strict` chạy cuối.
- **Chưa xác minh:** sweep với dataset vật thật có nhãn, false positive/phút, YOLOE A/B, AI live sau tune, Nav2 obstacle false-positive **NOT TESTED**.
- **Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac`; không sửa Nav2/controller/motor/TF.

## Cập nhật 2026-12-04 — ADR-110: YOLO là mắt nhãn phía trước, status thô + wake word tuỳ chọn (OpenCode)
- **Vì sao:** Log thật cho thấy AI trả lời “Camera/YOLO chưa gọi được tên vật” dù YOLO có thể đã detection; `sensor_answer()` cũ bỏ object khi thiếu `x_m`, còn AI không đọc `/scene/status` nên không phân biệt “không thấy” với “có detection nhưng bị lọc”.
- **Đã làm:**
  - `scene_perception_node.py`: `/scene` và `/scene/status` thêm `raw_detections`; ảnh tối/nhòe trả `raw_detections=0`, `objects=0`.
  - `ai_assistant_node.py`: subscribe `/scene/status` BEST_EFFORT, log khi raw/error đổi; `sensor_answer()` coi **mọi box YOLO là vật phía trước**, vẫn báo nhãn khi thiếu 3D/distance; chỉ dùng LiDAR để báo khoảng cách và nói rõ “chưa chắc cùng một vật”; LiDAR không gọi tên; `raw=0` mới nói không phát hiện, `raw>0/objects=0` là có detection chưa xác nhận.
  - `ai_intent.py`: `scene_status_context()`; `scene_context()` cũng phân biệt raw=0 / raw>0 bị lọc; câu hỏi “camera/YOLO thấy gì” đi đường tất định, câu kỹ thuật “camera của bạn là gì” vẫn là chat.
  - Prompt JSON thêm quy tắc YOLO/LiDAR; `lidar_text()` chỉ đưa nhãn `certain`.
  - `ui_widgets.py`: chip `N detection → M vật`; caption phân biệt không detection / detection bị lọc.
  - `voice_vad.contains_wake_word()` + `MECANUM_WAKE_WORD` tuỳ chọn (mặc định rỗng = nói trực tiếp như cũ).
- **Giữ:** model/Nav2/costmap/controller/motor/TF; `nav2_params.yaml` vẫn `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; meta/forms vẫn `b4381c1f…fd2` / `a00774c5…0ac`.
- **Test:** full `pytest src/mecanum_robot/test src/mecanum_ai/test` **806 passed, 3 skipped**; build `mecanum_robot` + `mecanum_ai` **2 packages finished**; targeted AI/sensor/UI/voice pass.
- **Chưa xác minh:** camera/YOLO live với vật thật, status raw trên robot, wake word bằng giọng thật **NOT TESTED**.

## Cập nhật 2026-12-03 — ADR-109: warm TTS + không gọi tên vật YOLO chưa chắc (OpenCode)
- **Vì sao:** TTS synth xong nhưng phát trễ; YOLO `certain=false` vẫn bị gọi tên.
- **Đã làm:** `preload_tts()` warm TTS server + WindowsPlayer + cache “Xin chào.”; ASR beam 5; `sensor_answer()` chỉ nói “vật chưa xác nhận loại” khi YOLO chưa chắc.
- **Giữ:** voice-only, answer-only, model/Nav2/costmap.
- **Test:** FULL `pytest` **797 passed, 3 skipped**; targeted PASS; build 2 package PASS.
- **Chưa xác minh:** TTS warm live, vật thật uncertain **NOT TESTED**.

## Cập nhật 2026-12-03 — ADR-108: trả lời vật cản theo mode, camera/YOLO + LiDAR (OpenCode)
- **Vì sao:** AI hỏi khoảng cách nhưng trả lời vị trí cũ; `/camera/depth_3d/status` QoS lệch RELIABLE/BEST_EFFORT nên AI không đọc fusion. Camera chỉ thấy phía trước; LiDAR 360° biết vật/khoảng cách nhưng không biết tên.
- **Đã làm:** QoS BEST_EFFORT; `nav_state()` NAV2/FREE/STOP/UNKNOWN; `sensor_answer()` trả lời vật cản tất định từ `/scene` + LiDAR, prefix mode; camera/YOLO chỉ nhãn phía trước, LiDAR không bịa tên/hình dạng; thêm keyword “cách robot/bao nhiêu cm/xung quanh/bên trái/phải/sau”.
- **Giữ:** voice-only, answer-only, không tự cảnh báo, model/Nav2/costmap.
- **Test:** FULL `pytest` **796 passed, 3 skipped**; targeted AI/sensor PASS; build 2 package PASS.
- **Chưa xác minh:** vật thật ngoài camera, mode live, camera/LiDAR live **NOT TESTED**.

## Cập nhật 2026-12-03 — ADR-106/107: chat tự nhiên tách action, phủ định cảm biến, AI đọc fusion (OpenCode)
- **Vì sao:** câu “không phải hỏi vật cản phía trước” vẫn bị chèn LiDAR do keyword thô; mọi câu bị ép JSON nên AI trả lời như báo cáo; AI chưa đọc được chất lượng fusion 3D.
- **Đã làm:** chat thường đi LLM tự nhiên (không JSON/cảm biến); `needs_action`; chặn phủ định; bỏ “cái gì” khỏi vision; LiDAR chỉ khi hỏi vật cản; `fusion_quality.py` tóm tắt `/camera/depth_3d/status` (points/anchors/inliers/RMS/pair_delta/leveling) cho AI khi hỏi 3D/calibration.
- **Giữ:** voice-only, answer-only, model bonsai-2:9b, Nav2/costmap; không gửi raw cloud/map/ảnh lên Internet.
- **Test:** FULL `pytest` **792 passed, 3 skipped**; targeted PASS; build 2 package PASS.
- **Chưa xác minh:** hội thoại live, câu chat thật, fusion live **NOT TESTED**.

## Cập nhật 2026-12-03 — ADR-105: xã giao trả lời ngay, ASR chặt hơn trong phòng ồn (OpenCode)
- **Vì sao:** log thật cho thấy ASR nhận tiếng ồn/giọng nền thành “sữa chua…”, “xỉn dào xỉn dào…”; “xin chào” có thể bị đưa vào LLM và trả lời máy móc.
- **Đã làm:** `fast_reply()` cho xin chào/bạn là ai/cảm ơn/tạm biệt trả lời ngay, không cảm biến; spectral gate mềm trong `voice_audio`; ASR beam 5 + compression 2.0 + temperature 0 + no_speech 0.5 + logprob -0.6 + initial prompt; accept transcript siết và loại câu lặp.
- **Giữ:** voice-only, answer-only, model bonsai-2:9b, Nav2/costmap.
- **Test:** FULL `pytest` **789 passed, 3 skipped**; targeted PASS; build 2 package PASS.
- **Chưa xác minh:** phòng ồn thật + giọng thật **NOT TESTED**; không bật `MECANUM_SKIP_SILERO` khi vận hành.

## Cập nhật 2026-12-03 — ADR-104: chống ồn voice, Silero strict, chặn echo TTS (OpenCode)
- **Vì sao:** log với `MECANUM_SKIP_SILERO=1`, gain 4 cho thấy tiếng ồn bị ASR “bịa” thành câu dài; TTS synth xong nhưng phát trễ, VAD/ASR vẫn xử lý tiếng ồn/echo.
- **Đã làm:** `voice_audio.py` band-pass 80–7000 Hz + notch 50/60; Silero strict 0.45; VAD min 0.004; gain 2.0; ASR beam 3 + initial_prompt + no_speech/logprob; `accept_transcript` nsp ≤0.4/logprob ≥-0.8; chặn ASR từ lúc bắt đầu synth TTS, xả queue, `speaking_until` trước synth.
- **Giữ:** voice-only, answer-only, bonsai-2:9b, Nav2/costmap.
- **Test:** FULL `pytest` **788 passed, 3 skipped**; targeted voice PASS; build 2 package PASS.
- **Chưa xác minh:** phòng ồn thật + giọng thật **NOT TESTED**. Chạy bình thường **không** đặt `MECANUM_SKIP_SILERO=1`.

## Cập nhật 2026-12-03 — ADR-103: assistant tự bật, log rõ VAD/ASR/TTS (OpenCode)
- **Vì sao:** app log `ai_assistant ... chờ nút AI`; nếu dashboard không gửi `/ai/enabled=true`, AI trả `off` nên voice node không đọc, người dùng chỉ thấy “đang nghe”.
- **Đã làm:** `MECANUM_AI=1` ⇒ assistant tự bật/nạp model; request khi chưa bật tự bật lại (trừ sau DỪNG KHẨN/`/ai/enabled=false`); log VAD `rms/threshold/gain/mic`, Silero %, ASR text/lỗi, TTS synth/play, AI request/reply.
- **Giữ:** voice-only, answer-only, model bonsai-2:9b, Nav2/costmap không đổi.
- **Test:** FULL `pytest` **786 passed, 3 skipped**; targeted PASS; build 2 package PASS; chạy assistant thấy `tự bật (MECANUM_AI=1)`.
- **Bổ sung:** log khởi động `mecanum_robot/app.py` đổi sang “assistant tự nạp model và micro tự lắng nghe”, không còn bảo bấm nút AI.
- **Chưa xác minh:** nói thật → ASR → AI → loa **NOT TESTED**.

## Cập nhật 2026-12-03 — ADR-102: chẩn đoán mic/VAD/TTS, gain voice-only (OpenCode)
- **Vì sao:** tab AI đã voice-only nhưng không đáp bằng âm thanh. Mic máy chỉ có `RDP Source`, RMS ~0.005; VAD cũ có thể không mở. TTS synth OK ~1.08 s nhưng chưa rõ phát loa.
- **Đã làm:** `MECANUM_MIC_GAIN` mặc định 2.0; `MECANUM_VAD_MIN_RMS=0.0025`; `MECANUM_VAD_RATIO=2.5`; `/ai/voice/state` thêm rms/threshold/vad/mic/gain; UI hiện mic level + TTS ready/error; không báo “đã đọc” trước khi voice node `speaking`.
- **Giữ:** model AI, Nav2/costmap, answer-only, không chat.
- **Test:** FULL `pytest` **786 passed, 3 skipped**; targeted voice/dashboard PASS; build 2 package PASS.
- **Chẩn đoán thêm:** UI hiện detail `ignored` (Silero), `tts_ready`, `error`; `MECANUM_MIN_SPEECH_RATIO=0.3`, `MECANUM_SKIP_SILERO=1` để thử bỏ cổng Silero.
- **Chưa xác minh:** nói thật → ASR → AI → loa **NOT TESTED**; TTS vẫn phụ thuộc edge-tts/Internet, chưa có fallback local.

## Cập nhật 2026-12-03 — ADR-101: tab AI voice-only, bỏ chat; chọn micro/gain (OpenCode)
- **Vì sao:** ChatView/ô nhập vẫn hiện câu trả lời nên AI có vẻ chỉ chat; `soundcard.default_microphone()` có thể chọn nhầm và mức mic WSLg thấp. Máy hiện chỉ có `RDP Source` (RMS ~0.005 trong 3 s).
- **Đã làm:** xoá chat/ô nhập/nút gửi/Telex/lịch sử khỏi tab AI; chỉ còn trạng thái nghe, sóng âm, câu vừa nghe, micro/TTS, YOLO/map bên phải. `on_ai_reply` không vẽ chat, chỉ cập nhật chip/trạng thái; voice vẫn đọc `/ai/reply`.
- **Mic:** chọn `MECANUM_MIC_DEVICE` hoặc `MECANUM_MIC_INDEX`, fallback default; `MECANUM_MIC_GAIN` 0.1–20; lỗi micro phát `/ai/voice/state`.
- **Giữ:** answer-only, không tự chào/cảnh báo; model bonsai-2:9b; Nav2/costmap không đổi.
- **Test:** FULL `pytest` **786 passed, 3 skipped**; build `mecanum_robot` + `mecanum_ai` PASS.
- **Chưa xác minh:** micro thật → ASR → TTS/loa thật **NOT TESTED**; cần khởi động lại app.

## Cập nhật 2026-12-03 — ADR-100: AI trả lời bằng giọng nói, không tự chào/cảnh báo (OpenCode)
- **Vì sao:** `/ai/voice/tts` có thể chưa bật nên AI chỉ hiện chat; AI luôn đưa LiDAR/map vào prompt và tự chào/tự phát `say_nav_events` nên trả lời kèm cảnh báo vật cản ngoài câu hỏi.
- **Đã làm:** voice node mặc định TTS bật + preload khi `MECANUM_AI=1`; dashboard gửi lại `/ai/voice/tts` khi bật AI; bỏ câu chào khi nạp model; context gating chỉ thêm LiDAR/scene khi hỏi vật cản/thị giác, chỉ thêm map/pose khi hỏi vị trí/đường đi; prompt answer-only; `say_nav_events` mặc định tắt (`MECANUM_AI_NAV_ALERTS=0`).
- **Không đổi:** model bonsai-2:9b, `nav2_params.yaml`, controller/planner, costmap, motor/TF.
- **Test:** FULL `pytest` **786 passed, 3 skipped**; targeted AI/voice/perception PASS; build `mecanum_robot` + `mecanum_ai` PASS; docs/hash chạy cuối.
- **Chưa xác minh:** tiếng thật qua loa Windows, edge-tts/Internet, mic WSLg, việc không tự cảnh báo trên runtime thật **NOT TESTED**. Chưa có fallback TTS local; nếu HoaiMy lỗi mạng vẫn chỉ hiện chữ.

## Cập nhật 2026-12-03 — ADR-099: AI Robot Mecanum luôn trực, nhanh hơn, xác minh người/ghế (OpenCode)
- **Vì sao:** AI chỉ nghe sau khi bấm micro; mỗi câu hỏi gửi ảnh 448×336 (~1.6 s) và chờ LLM `stream:false`; ASR CPU 4 thread, endpoint 0.6 s. YOLO top-1 dễ báo ghế thành người.
- **Đã làm:** `MECANUM_AI=1` tự bật AI + micro (3 lần thử) nhưng **không tự chuyển mode NL**; `DỪNG KHẨN` tắt/huỷ auto. Voice tự lắng nghe, endpoint 0.4 s, ASR CPU 8 thread. Assistant chỉ gửi ảnh cho câu hỏi thị giác, history 2 lượt, prompt ưu tiên nhãn YOLO đã xác nhận. YOLO top-2 + `ambiguous`; person phải đúng hình dạng/kích thước, cloud height ≥ 1.10 m; temporal 3/5; uncertain không kích hoạt `person_near`.
- **Không đổi:** `nav2_params.yaml`, controller/planner, motor, TF/EKF, map/costmap; không cloud AI.
- **Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **784 passed, 3 skipped**; targeted AI/voice/perception **53 passed**; build 2 package PASS.
- **Chưa xác minh:** always-on thật trên micro WSLg, latency thật bonsai-2:9b, YOLO/ghế trên camera thật, barge-in/TTS **NOT TESTED**.

## Cập nhật 2026-12-03 — ADR-098: SAVE trong SAS gửi thẳng map sang AMCL + Nav2 (OpenCode)
- **Vì sao:** nút `Save` upstream tải `.sasmap.json` về Downloads Windows; `SAVE ALL` đã ghi map vào `~/maps` nhưng dashboard Qt không được thông báo nên phải bấm `Tải lại`.
- **Đã làm:** `pre_nav.js` override `Save`/`Ctrl+S` → `/api/save-all` với `apply_to_amcl_nav2: true`; `MapEditorServer` phát callback `map.yaml`; `dashboard.py` nhận signal và chọn exact map. Nếu AMCL/Nav2 đang chạy, hỏi `Chỉ lưu` / `Dừng & nạp map mới`; nạp lại thì STOP + dừng Nav2/AMCL + bật lại AMCL, **không tự bật Nav2**. `SAVE ALL` là backup không gửi; `Xuất project (.sasmap.json)` là nút riêng.
- **Không đổi:** map gốc, `nav2_params.yaml` (`22bf75ce…64770`), meta/forms, costmap/controller/planner. Map mới vẫn là thư mục mới, không overwrite.
- **Nếu callback lỗi:** map vẫn nằm trong `~/maps`; UI báo `dashboard_notified=false` và yêu cầu `Tải lại`.
- **Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **782 passed, 3 skipped**; targeted SAS **20 passed**; `node --check`/`py_compile` PASS; build/docs/hash chạy cuối.
- **Chưa xác minh:** click SAVE trên Chrome/WSL thật, hộp thoại `Dừng & nạp map mới`, dashboard nhận callback khi app đang chạy, AMCL/Nav2 restart thật **NOT TESTED**; không commit/push/reset/clean.

## Cập nhật 2026-12-03 — ADR-097: một pipeline làm sạch SAS + dynamic local costmap + RViz path/odom thật (OpenCode)
- **Vì sao:** 7 nút clean rời không có thứ tự, `clear_outside` có thể xoá phòng hợp lệ; RViz trỏ `/local_plan` không tồn tại; local costmap mới chỉ có accent cam/cache thiếu global+TF; path `/plan` ở `z=0` bị map/costmap đục che; `/odom` chưa có display riêng.
- **Đã làm:** thêm `map_clean_pipeline.py` + op `auto_pipeline` một lần từ map commit (stages, stats, diff, guardrail); `clear_outside_walls_preserve_regions()` giữ vùng trống lớn/phòng tách rời; UI một nút `LÀM SẠCH BẢN ĐỒ`, `Trước/Sau/Khác biệt`, bảng stage, `Hoàn tác` snapshot 5 mức. Local costmap dùng đúng 6 m, solid `#D83D62`, halo `#E85B83` từ dữ liệu local thật, cache gồm global/TF, stale mesh+grid. RViz bỏ `/local_plan`, dùng `/transformed_global_plan_visual` + `/trajectories` + `/odom`; `costmap_visualizer` z-lift `/plan_visual`/`/transformed_global_plan_visual` (không đổi path thật). MPPI `visualize` bật bằng launch overlay, không sửa `nav2_params.yaml`.
- **Verification:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **779 passed, 3 skipped**; `colcon build --symlink-install --packages-select mecanum_robot` PASS; `node --check pre_nav.js` + `py_compile` PASS; `docs_check`/`sha256sum -c` chạy cuối. `nav2_params.yaml` vẫn `22bf75ce…64770`.
- **Bổ sung cuối:** `costmap_visualizer` thanh lý stale **local plan** sau 2.5 s (Path rỗng; `/plan` one-shot được giữ), `local_view_m=6.0`, cache local gồm global+TF, halo `#E85B83` chỉ lấy ô inflation mềm `<99` quanh seed mới (tường static giữ palette tĩnh). `mppi_visualize` là launch overlay, không ghi vào `nav2_params.yaml`. RViz 3D cũng dùng `/plan_visual` xanh `0;220;80`, `/transformed_global_plan_visual`, `/trajectories`, `/odom`; arrow `/odom` dùng kích thước nhỏ (0.08/0.008/0.03/0.015) để không che map.
- **Chưa xác minh:** GUI real, Save All `~/maps` thật, Nav2 lifecycle `active [3]`, `/plan_visual`/`/transformed_global_plan_visual`/`/trajectories` live, dynamic marking/clearing **NOT TESTED/BLOCKED**. Không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean.

## Cập nhật 2026-12-03 00:52 — Chốt baseline hiển thị costmap SAS (OpenCode)
- **Vì sao:** User xác nhận trên `app.py` rằng phần costmap hiển thị đã đúng. Cần khóa đặc tả palette/alpha/band hiện tại vào tài liệu để các lần chỉnh UI sau không vô tình làm mất toàn bộ bảng màu/band đang chạy.
- **Đã làm:** Thêm `docs/SAS_COSTMAP_PREVIEW_SPEC.md` làm nguồn chân lý cho token static, alpha theo mode, band 3 lớp, fill 36 %, z-order, cache/version, checklist và quy trình đổi màu. Đồng bộ `README.md`, `docs/PROJECT_STATE_AND_RECOVERY.md`, `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md`, `PATCH_NOTES.md`, ADR-096, `docs/reports/SAS_MAP_EDITOR_IMPLEMENTATION_REPORT.md`, CHANGELOG/STATUS. Không đổi code, test, PGM/YAML, plugin hay runtime.
- **Không đổi:** `nav2_params.yaml` `22bf75ce…64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac`; `SASPalette.VERSION=1.0.0`; `SASPreNav.version=1.1.0`; `SHA256SUMS` của web assets.
- **Verification:** User visual **PASS 2026-12-03** (chỉ phần hiển thị costmap). Docs-only: `tools/docs_check.sh --strict` PASS; `sha256sum -c SHA256SUMS` PASS; không chạy lại FULL pytest/build vì không đổi code.
- **Chưa xác minh / tiếp theo:** Save All `~/maps` thật, Nav2/RViz live, lifecycle `active [3]` và KeepoutFilter vẫn **NOT TESTED/BLOCKED**. Không commit/push/reset/clean, không restart stack, không goal/`cmd_vel`.

## Cập nhật 2026-12-02 00:10 — ADR-096: palette costmap tĩnh + virtual band 3 lớp (OpenCode)
- **Vì sao:** Preview costmap khó đọc — tĩnh dùng core teal, gộp bucket 200/50, free be, alpha 255 che map; vùng ảo bị raster 254 magenta đặc + overlay fill 100 % + không anti-alias. User đã duyệt spec màu/alpha/band.
- **Đã sửa:**
  1. **Token tập trung:** file mới `pre_nav_palette.js` (UMD, thuần): `0 #FEFEFE`, `1..252` lerp `#EEDCE8→#D8B0C8`, `253 #C8F0F0`, `254 #380C44`, `255 #B0B0A8`; virtual `#78F0F0/#E050E8/#7048B8`; alpha theo mode; band mét + sàn screen-px.
  2. **Static preview:** `buildPreviewImage()` ghi alpha thật (static 0.88/0.55/0.90/1.0; combined 0.62/0.50/0.85/1.0), gradient inflation liên tục, map gốc vẫn đọc được.
  3. **Virtual vector:** bỏ raster virtual khỏi render path; band halo→mid→center vẽ trong `renderPreview()` theo mét (cyan = `max(2×thickness,0.06)`, magenta = `max(cyan+0.04,0.16)`, violet = `max(cyan+0.08,0.22)`), `filled` tô 36 % trước band; cost/WKT/no-entry vẫn 254.
  4. **Overlay:** hook thứ 4 trong `drawShapeOverlay()` nhường shape `virtual` cho `overlayForVirtual()` — ring/handle, không tô đặc; legend lấy token + 3 dòng band + ghi chú “band là hiển thị”.
  5. **Cache:** key thêm `PAL.VERSION` + virtual shape JSON.
  6. **Test E ổn định:** harness phục vụ qua `python3 -m http.server` nền; Chrome trên Windows dùng IP WSL (không phụ thuộc localhost-forwarding) và profile/screenshot trong `C:\Users\Public`, còn Linux/CI dùng `127.0.0.1` + `tmp_path`.
  7. **Giới hạn:** `nav2_params.yaml` `22bf75ce…64770` không đổi; không đụng `costmap_palette.py`, `pre_nav_api.py`, plugin C++, PGM/YAML, motor/STM32/encoder/IMU/EKF/TF/LiDAR, gateway Pi; không restart stack, không goal/`cmd_vel`, không commit/push.
- **Số đo verification:** `node --check` 2 file PASS; `test_sas_costmap_palette.py` **24 passed** (A–E, screenshot headless 1280×800 + 1024×768); targeted SAS/virtual **59 passed**; FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **769 passed, 3 skipped** (baseline 745 + 24); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `sha256sum -c SHA256SUMS` PASS; `tools/docs_check.sh --strict` PASS cuối. Hash `nav2_params.yaml` vẫn `22bf75ce…64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi.
- **Chưa xác minh / tiếp theo:** GUI/browser thật và Save All `~/maps` thật **NOT TESTED** (chỉ screenshot headless); Nav2/RViz live, lifecycle `active [3]`, KeepoutFilter **BLOCKED**. Không commit/push/reset/clean.


## Cập nhật 2026-12-01 15:50 — ADR-095: Virtual zone outline mặc định + static cleaning thực sự + industrial UI (OpenCode)
- **Vì sao:** User báo polygon/rectangle ảo mới bị tô kín mặc định (chỉ muốn đường viền); Lọc nhiễu báo 0 ô dù có component nhỏ; Giảm dày tường gửi sai key; no-op remove_specks vẫn đổi unknown 147→205; preview edited hard-code unknown 205; guardrail chặn xoá diff thay vì giải thích; yêu cầu redesign industrial.
- **Đã sửa:**
  1. **Outline mặc định:** `decorateVirtual()` đặt `filled=false`, checkbox *Tô kín vùng (No-Entry)* mặc định tắt; `collectVirtualShapes()` chỉ gửi `filled:true` khi cờ thật sự bật; `shapes_to_virtual()` không ép rectangle thành filled.
  2. **WKT outline:** `VirtualShape.form()` lặp điểm đầu cho open polygon; `parse_form()` bỏ điểm lặp khi đọc lại.
  3. **Static cleaning đúng tham số:** JS gửi `target_wall_thickness_cm`; thêm input nâng cao (dày speck, cô lập, giảm dày tối đa, tường đặc, lấp unknown, free speck); UI hiển thị component nhiễu + lý do.
  4. **Preserve unknown gốc:** `_to_gray_preserving()` chỉ đổi pixel class thay đổi; no-op byte-identical giữ unknown 147; `grayClass()` theo threshold + mã unknown thật.
  5. **Guardrail minh bạch:** API trả candidate + proposed_diff; UI vẽ diff đỏ/xanh/amber/cyan khi bị chặn. `no_guard` API từ chối nếu không `roi_px`; nút override tính lại candidate trong ROI.
  6. **Industrial UI:** `pre_nav.css` load sau CSS upstream; dark chrome + canvas sáng, accent cyan/amber, heading sans. Inspector tab hoá **Vẽ / Vùng ảo / Làm sạch / Costmap / Lưu / Help**. Canvas HUD + legend + z-index tách lớp.
  7. **Giới hạn:** `nav2_params.yaml` hash `22bf75ce…64770` không đổi; không restart stack, không goal/cmd_vel, không đụng motor/STM32/encoder/IMU/EKF/TF/LiDAR, không SSH/deploy Pi, không ghi đè `~/maps`, không commit/push.
- **Số đo verification:** Snapshot `/home/minhquan/SAS_PRE_NAV_PHASE6_BACKUP/20261201_154442/`. `py_compile` PASS; `node --check pre_nav.js` PASS; targeted SAS/virtual **35 passed**; FULL `pytest -q --ignore=build --ignore=install --ignore=log` **745 passed, 3 skipped** (22.45 s; baseline 741 + 4 test mới). Hash `nav2_params.yaml` vẫn `22bf75ce…64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi. `colcon build --symlink-install --packages-select mecanum_robot` PASS; `sha256sum -c SHA256SUMS` PASS.
- **Chưa xác minh / tiếp theo:** GUI/browser thật, Save All `~/maps` thật, Nav2/RViz live **NOT TESTED/BLOCKED** (user chưa có robot để SSH, phiên này không mở trình duyệt đồ hoạ). Runtime lifecycle `active [3]` sau ADR-090 chưa verify: **BLOCKED**. KeepoutFilter **BLOCKED**. Dynamic phân loại người/ghế/xe **giới hạn có chủ đích**. Không commit/push/reset/clean.

## Cập nhật 2026-11-30 23:55 — ADR-093 hotfix: nút SAS hiện lại trên dashboard (OpenCode)
- **Vì sao:** User mở `run_robot.sh --lite --skip-build` nhưng không thấy nút SAS. Code/build có nút; nguyên nhân là cột trái tab Bản đồ bị các nhóm dưới ép, nhóm SAS cao 25 px và nút `height=0`.
- **Đã sửa:** Bọc cột trái bằng `QScrollArea` (`sas_nav_left_scroll`, widgetResizable, không scroll ngang). Thêm test hồi quy đo chiều cao/visibility. Đo lại offscreen: nút `31 px`, nhóm SAS `190 px`, `visible=True`. Không đụng logic SAS/import/Nav2/map.
- **Số đo verification:** `py_compile` PASS; targeted **18 passed**; FULL **732 passed, 3 skipped** (22.15 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; backup `/home/minhquan/SAS_MAP_EDITOR_LAYOUT_BACKUP/20261130_2354/`; `nav2_params.yaml` `22bf75ce…64770`, meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi; `tools/docs_check.sh --strict` PASS cuối.
- **Chưa xác minh / tiếp theo:** User đóng app hiện tại và mở lại sau build rồi bấm thử **Mở SAS Map Editor** trên màn hình thật. Runtime Nav2 vẫn chờ log ADR-090. Không commit/push/reset/clean, không goal/`cmd_vel`.

## Cập nhật 2026-11-30 22:46 — ADR-093: SAS Map Editor chỉnh map sau SLAM (OpenCode)
- **Vì sao:** User chọn SAS Map Editor với yêu cầu đầy đủ công cụ chỉnh sửa; ADR-092 đã gỡ Route Tool.
- **Đã làm:** Vendor nguyên bản upstream commit `39f6bf9…` (MIT, `SHA256SUMS` khớp, đủ 10 primitive/4 kênh/undo/project/export); thêm `sas_map_editor.py` (server localhost lazy + opener WSL-aware + import map an toàn) và 2 nút trong tab **Bản đồ & Điều hướng**, dọn server lúc đóng app; `setup.py` đóng gói assets; 2 file test mới. Không fork/sửa editor, không CDN/npm/build, không tự nạp map đang chạy, không dùng keep-out trong Nav2 ở giai đoạn 1.
- **Số đo verification:** `py_compile` PASS; targeted **21 passed**; FULL **731 passed, 3 skipped** (20.12 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; backup `/home/minhquan/SAS_MAP_EDITOR_BACKUP/20261130_2239/`; `nav2_params.yaml` `22bf75ce…64770`, meta/forms `b4381c1f…fd2` / `a00774c5…0ac` và `~/maps` không đổi; `tools/docs_check.sh --strict` PASS cuối.
- **Chưa xác minh / tiếp theo:** GUI/browser WSL và runtime Nav2 **NOT VERIFIED**. User mở `app.py`, bấm **Mở SAS Map Editor**, kéo `.yaml`/`.pgm` từ `~/maps`, chỉnh bằng đầy đủ tool, Download Map, bấm **Nhập map đã chỉnh sửa**, kiểm tra hash map gốc; dừng AMCL/Nav2 rồi mới chọn map mới. Vẫn chờ log lifecycle/topic của ADR-090. Không commit/push/reset/clean, không goal/`cmd_vel`.

## Cập nhật 2026-11-30 09:37 — ADR-092: gỡ Nav2 Route Tool (OpenCode)
- **Vì sao:** User dùng công cụ bản đồ khác để chỉnh map trước khi đưa vào Nav2; Route Tool không còn được hỗ trợ. ADR-078/081/085/086/089 SUPERSEDED.
- **Đã làm:** Xóa package `nav2_route_tool/`, entry point `route_tool`, cờ `--route-tool`/`--screenshot` trên 2 launcher + `run_robot.sh`, nút/callback/state Route Tool trong `dashboard.py`, 16 test lỗi thời. Dọn comment runtime; giữ Costmap Studio, virtual layer/costmap profile, LUT RViz ADR-091 và `nav2_params.yaml` nguyên hash. Archive manifest + scratch cache.
- **Số đo verification:** `py_compile`/`bash -n` PASS; targeted **48 passed**; FULL **720 passed, 3 skipped** (19.34 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; backup `/home/minhquan/NAV2_ROUTE_TOOL_REMOVAL_BACKUP/20261130_0937/`. Meta/forms hashes `b4381c1f…fd2` / `a00774c5…0ac`, `nav2_params.yaml` `22bf75ce…64770` không đổi; `tools/docs_check.sh --strict` PASS cuối.
- **Chưa xác minh / tiếp theo:** Runtime **NOT VERIFIED**. Vẫn chờ user restart stack bản build mới và gửi log lifecycle/topic theo ADR-090 (`ros2 lifecycle get`, `ros2 topic hz` cho `/global_costmap/costmap`, `/local_costmap/costmap`, `/plan`, `/smoothed_path`, `/local_plan`). Không tự deploy Pi, không goal/`cmd_vel`, không commit/push/reset/clean.

## Cập nhật 2026-11-28 21:16 — ADR-091: một LUT zip/RViz cho mọi màu costmap (OpenCode)
- **Vì sao:** User chọn màu LUT zip/RViz làm chuẩn. Preview/legend Route Tool đã đúng từ ADR-086; runtime cloud/mesh/canvas/texture vẫn dùng palette pastel `costmap_byte_rgb()` ⇒ cùng ô cost cho màu khác nhau trong RViz.
- **Đã sửa:** `costmap_cost_rgb()`/`costmap_level_rgb()` alias sang `rviz_costmap_byte_rgb()`; `mesh_marker()` default `rviz` (`demo` opt-in); `TextureStyle` anchor theo LUT; 2 legend Route Tool gọi trực tiếp canonical function; canvas dashboard cùng LUT. `costmap_byte_rgb()` pastel chỉ giữ regression ADR-072/083. Không đụng `nav2_params.yaml`, flag/env, lifecycle, map hay goal/`cmd_vel`.
- **Số đo verification:** `py_compile` PASS; targeted **65 passed, 1 skipped**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **810 passed, 7 skipped** (32.63 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS ở bước cuối. Backup `/home/minhquan/NAV2_LUT_UNIFY_BACKUP/20261128_2116/`; snapshot meta/forms trước FULL pytest đã khôi phục đúng hash. Hash `nav2_params.yaml` vẫn `22bf75ce…64770`.
- **Chưa xác minh / tiếp theo:** Runtime **NOT VERIFIED**. Vẫn chờ user restart stack bản build mới sau ADR-090 và gửi log `ros2 lifecycle get` + `ros2 topic hz` (`/global_costmap/costmap`, `/local_costmap/costmap`, `/plan`, `/smoothed_path`, `/local_plan`). Nếu 10 node chưa `active [3]` → sửa lifecycle trước; nếu active mà `/plan`/`/local_plan` mất → mới chẩn đoán config path kèm ADR mới. Không commit/push/reset/clean.

## Cập nhật 2026-11-28 20:53 — ADR-090: fallback lifecycle qua client rclpy của dashboard (OpenCode)
- **Chẩn đoán log runtime 20:24:** Hotfix int có hiệu lực (`controller_server` không còn `InvalidParameterTypeException`, đã configure xong), nhưng nav manager kẹt ở `Configuring smoother_server` vì `failed to send response to /smoother_server/change_state (timeout)`; `collision_monitor_lifecycle_manager` kẹt ở `Configuring collision_monitor`. State CLI lúc đó: `controller_server/smoother_server inactive`, `planner/behavior/bt_navigator unconfigured`. CLI `ros2 lifecycle get/set --no-daemon --spin-time 2..10` trả `Node not found` dù `ros2 node list` có tên node ⇒ fallback ADR-088 không cứu được. Hệ quả `/global_costmap/costmap`, `/local_costmap/costmap` không publish ⇒ bật costmap RViz trống; `navigate_to_pose` unavailable ⇒ goal không đi.
- **Đã sửa:** Dashboard pre-create client `GetState`/`ChangeState` cho 10 node trên participant rclpy sống suốt app; `lifecycle_state_id()`/`lifecycle_transition()` poll future từ worker ADR-088; fallback đọc state + configure/activate qua rclpy trước, CLI giữ làm lớp cuối. Log bắt đầu recover đổi thành `rclpy-first, CLI fallback, deadline 18s`. Thêm `collision_monitor` vào danh sách fallback navigation. Không đổi launch/autostart, bond, một chủ `map→odom`, `nav2_params.yaml`, flag hay `~/maps`.
- **Số đo verification:** `py_compile` PASS; targeted **8 passed** (bộ rộng liên quan **33 passed**); FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **804 passed, 7 skipped** (32.58 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS ở bước cuối. Backup config `*.bak-20261128_205333`; meta/forms sau FULL pytest khôi phục map3, forms rỗng. Hash `nav2_params.yaml` vẫn `22bf75ce…64770`.
- **Chưa xác minh / tiếp theo:** Runtime **NOT VERIFIED** — user restart stack bản build mới, bật AMCL rồi Nav2, kỳ vọng 10 node lifecycle `active [3]`, costmap topics có dữ liệu, RViz hiện costmap và goal đi được. Nếu vẫn kẹt response thì mới chuyển plan B (`autostart:=false` + `manage_nodes`) kèm ADR mới. Không commit/push/reset/clean, không goal/`cmd_vel`.

## Cập nhật 2026-11-28 20:19 — ADR-089 hotfix: giữ kiểu int cho `width/height` (OpenCode)
- **Chẩn đoán log runtime 20:12:** ADR-088 chạy tốt ở localization (`map_server`/`amcl` active lúc 20:12:07, bond connected, `map→odom` có). Lỗi thật là `controller_server` chết ngay lúc tạo `local_costmap`: `InvalidParameterTypeException — parameter {height} is of type {integer}, setting it to {double}`. File profile sau `LƯU BẢN ĐỒ` ghi `width/height: 6.0`; loader cũ ép numeric thành float; Nav2 Humble khai báo 2 param này là int (`nav2_params.yaml` gốc dùng `6`). Navigation lifecycle manager vì thế chờ `controller_server/get_state` vô hạn; `navigate_to_pose unavailable` chỉ là hệ quả.
- **Đã sửa:** `costmap_profile_loader._get()` + type-preserving override (int giữ int, float giữ float). UI Route Tool: `width/height` chỉ nhận số nguyên, snapshot ghi `int`, default `6`. Không đụng `nav2_params.yaml`, không đổi flag/lifecycle mechanism, không ghi đè `~/maps`.
- **Số đo verification:** `py_compile` PASS; targeted **32 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **803 passed, 7 skipped** (32.10 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS. Backup `/home/minhquan/NAV2_COSTMAP_TYPE_BACKUP/20261128_201856/`. Hash `nav2_params.yaml` vẫn `22bf75ce…64770`; config meta/forms sau FULL pytest đã khôi phục về map3, forms rỗng.
- **Chưa xác minh / tiếp theo:** Runtime vẫn **NOT VERIFIED**. User restart stack bản build mới, bật AMCL → Nav2 và soi 7 node `active [3]` + Global Status hết lỗi. Lỗi phụ `collision_monitor ... unable to be reached after 15.00s by bond` (có thể do trễ DDS tunnel) chưa xử lý; sẽ điều tra riêng nếu còn sau khi controller_server sống. Không commit/push/reset/clean, không goal/`cmd_vel`.

## Cập nhật 2026-11-28 20:07 — ADR-089: một nút LƯU gom mọi tab; profile/RViz theo map hiện tại (OpenCode)
- **Đã làm:** Route Tool có `_collect_settings_overrides()` dùng chung; `_write_costmap_profile()` lưu đúng giá trị đang thấy ở tab global/local và cập nhật meta qua `remember_costmap_profile()`. `save_all_route_tool()` ghi profile sau cùng, lưu route graph cả khi xóa sạch node, manifest liệt kê đủ artifacts. `preferred_costmap_profile_path()` ưu tiên sidecar của map hiện tại; `dashboard._start_launch()` dùng `localization_map`/combo thay vì `self.map_yaml` không tồn tại. `costmap_visualizer` lấy bán kính từ costmap runtime (`estimate_costmap_radii()`), fallback profile → YAML gốc; không còn vẽ dải inflation `0.34` cũ.
- **Số đo verification:** `py_compile` PASS; targeted **34 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **802 passed, 7 skipped** (30.49 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS. Backup `/home/minhquan/NAV2_ROUTE_TOOL_ONESAVE_BACKUP/20261128_200213/`; `nav2_params.yaml` vẫn hash `22bf75ce…64770`. Sau FULL pytest, config meta/forms dính path pytest đã được backup và khôi phục về map3; không ghi đè `~/maps`.
- **Chưa xác minh / tiếp theo:** GUI thật + runtime AMCL/Nav2 **NOT VERIFIED** — không tự restart stack, không gửi goal/`cmd_vel`. User mở app bản build mới, chỉnh mọi tab Route Tool, bấm một nút **LƯU BẢN ĐỒ**, bấm **Apply/Reload**, rồi bật AMCL + Nav2; soi Global Status không còn `Error`, log `[ADR-088]`, `map_server`/`amcl active [3]`, `map→odom`, `/map` và costmap RViz khớp app.py. Không commit/push/reset/clean.

## Cập nhật 2026-11-28 19:45 — ADR-088: harden fallback lifecycle (OpenCode)
- **Đã làm:** Theo phương án A user chọn: mọi lệnh `ros2 lifecycle` giờ `--no-daemon --spin-time 2`; `_recover_lifecycle_nodes()` poll 18 s, chờ state chuyển tiếp, log `[ADR-088]` từng bước, chỉ báo recovered khi node thực sự đổi trạng thái. Thêm worker async + signal Qt `lifecycle_recovery_done` (AutoConnection, không dùng `QTimer.singleShot` từ thread nền), dời timer ngay sau `_start_launch()` (localization 5 s + 15 s, navigation 6 s + 15 s). Cả 2 stack launch trì hoãn `lifecycle_manager` 3 s bằng `TimerAction`; giữ `autostart`, bond params, node list. Không flag opt-in mới; không restart tiến trình, goal/`cmd_vel`; không đụng một chủ `map→odom`.
- **Số đo verification:** `py_compile` PASS; targeted **26 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **797 passed, 7 skipped** (30.71 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS ở bước cuối. Backup `/home/minhquan/NAV2_LIFECYCLE_HARDEN_BACKUP/20261128_1936/`; `nav2_params.yaml` vẫn hash `22bf75ce…64770`.
- **Config sau FULL pytest:** Đã snapshot trước rồi khôi phục `~/.config/mecanum_robot/virtual_layer_meta.json` và `virtual_layer_forms.yaml` về map3 (`~/maps/map3_map_normalized_4x*.yaml`, forms rỗng). Không ghi đè file nào trong `~/maps`.
- **Chưa xác minh / tiếp theo:** Runtime fallback **NOT VERIFIED** — tổng stack đang dừng (map_server/amcl/manager `Node not found` khi kiểm tra `--no-daemon`). User mở lại dashboard bản build mới, bật AMCL, chờ 8–12 s, soi terminal `[ADR-088]`: kỳ vọng `map_server`/`amcl` `active [3]`, `map→odom`, `/map` trong RViz, rồi mới bật Nav2. Nếu vẫn kẹt `Configuring map_server/amcl`, chuyển phương án B (`autostart:=false` + `manage_nodes`). Route Tool 5 mode ADR-086 vẫn chờ user duyệt GUI thật. Không commit/push/reset/clean.

## Cập nhật 2026-11-28 19:22 — ADR-087: fallback lifecycle AMCL/Nav2 (OpenCode)
- **Đã làm:** Bỏ param `service_timeout` vô hiệu khỏi 2 file stack launch (Humble không khai báo). Dashboard có helper `_ros2_lifecycle()` / `_lifecycle_state()` / `_recover_lifecycle_nodes()`: đọc state, nếu `unconfigured` → `configure`, `inactive` → `activate`, bỏ qua `active`; chỉ chạy khi launch còn sống + bản đồ khớp + không có recover khác đang chạy. `_check_localization_health()` fallback cho `map_server`/`amcl`; `start_nav2()` thêm timer 6 s fallback cho 7 node navigation. Không restart tiến trình, không goal/`cmd_vel`, không đụng cơ chế một chủ `map→odom` (chỉ chạy sau AMCL đã stop SLAM hoặc sau Nav2 khi localization còn sống).
- **Số đo verification:** `py_compile` PASS; targeted **23 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **796 passed, 7 skipped** (38.40 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh` PASS ở bước cuối. Backup `/home/minhquan/NAV2_LIFECYCLE_RECOVERY_BACKUP/20261128_1917/`; `nav2_params.yaml` vẫn hash `22bf75ce…64770`.
- **Config sau FULL pytest:** `~/.config/mecanum_robot/virtual_layer_meta.json` và `virtual_layer_forms.yaml` bị test ghi path `/tmp/pytest-of-...` cùng một polygon mẫu; đã backup `.bak-20261128_1924` rồi khôi phục `map_yaml`/`costmap_profile` về `~/maps/map3_map_normalized_4x*.yaml` và forms rỗng theo `~/maps/map3_map_normalized_4x_virtual_forms.yaml`. Không ghi đè file nào trong `~/maps`.
- **Chưa xác minh / tiếp theo:** Đường tự fallback **NOT VERIFIED** — app đang chạy bản cũ, chưa restart. User mở lại dashboard bản build mới, bật AMCL → Nav2 và soi log/status: nếu không còn kẹt `Configuring map_server`, `map_server/amcl` lên `active [3]` là xong. Trạng thái runtime hiện tại đã hồi phục nhờ activate tay: `/map_server active [3]`, `/amcl active [3]`, `map→odom`/`map→laser` có transform, `/map`, `/amcl_pose`, `/scan/visual ~7 Hz`. Nav2 chưa được bật lại. ADR-086 5 mode Route Tool vẫn chờ user duyệt GUI thật. Không commit/push/reset/clean.

## Cập nhật 2026-11-28 18:59 — ADR-086: Route Tool có lại 5 chế độ xem trước, màu zip RViz (OpenCode)
- **Đã làm:** Trang `BẢN ĐỒ CHI PHÍ` hiển thị combo **Chế độ xem trước** với đủ 5 mode (`Occupancy Map`, `Virtual Layer Only`, `Static + Inflation`, `Combined Costmap`, `Inflation Contribution`). Nút `HIỆN COSTMAP` chỉ bật/tắt preview, không ép `Combined Costmap`; đổi mode là preview đổi ngay. Bỏ `render_source_preview()` và đoạn hạ mode; cả 5 mode dùng chung LUT `rviz_costmap_byte_rgb()` của file zip. Cập nhật `help/user_guide.py` mục 4 theo 5 mode + màu zip. Giữ HMI 4 khu vực, Save disk-only, Apply có xác nhận, ADR-081/082/083/085. Dashboard/cloud/RViz runtime không đổi màu.
- **Số đo verification:** `py_compile` PASS; targeted **54 passed, 1 skipped**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **790 passed, 7 skipped** (45.28 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; smoke offscreen chụp `/tmp/opencode/route_tool_five_preview/route_tool.png` (74 KB), log chỉ warning Qt `raise()`. Backup `/home/minhquan/NAV2_ROUTE_TOOL_FIVE_PREVIEW_BACKUP/20261128_1856/`; `nav2_params.yaml` vẫn hash `22bf75ce…64770`; `tools/docs_check.sh` PASS ở bước cuối.
- **Chưa xác minh / tiếp theo:** GUI màn hình thật và Nav2 runtime **NOT VERIFIED** — user tự mở Route Tool standalone, vào `BẢN ĐỒ CHI PHÍ`, đổi từng mode và soi màu `253` cyan / `254` magenta / `255` xám xanh. Không restart Nav2, không goal/`cmd_vel`, không auto-apply/reload, không commit/push/reset/clean.

## Cập nhật 2026-11-28 18:36 — ADR-085: Route Tool standalone, không cần app.py (OpenCode)
- **Đã làm:** Route Tool có cửa vào riêng `ros2 run mecanum_robot route_tool --map <map.yaml>` (console script mới), mở thẳng `RouteGraphDialog` bằng `QApplication`, không `app.py`, không dashboard, không rclpy/launch/Nav2/Pi. Cờ cũ `python3 app.py --route-tool <map>` / `./run_robot.sh --route-tool <map>` vẫn dùng được nhưng giờ gọi thẳng console script `route_tool` thay vì `dashboard --route-tool`; package `app.py` cũng uỷ quyền cho cùng module. Nút trong dashboard vẫn mở chung một dialog. ADR-081 bản nháp, ADR-082 normalize, ADR-083 palette giữ nguyên.
- **Số đo verification:** `py_compile` PASS; targeted **28 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **785 passed, 7 skipped** (30.13 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `--help` đúng. Smoke offscreen console script và qua `python3 app.py --route-tool` đều chụp PNG **1280×800** (`/tmp/opencode/route_tool_adr085/`), log không traceback; launcher gốc dọn sạch nhóm con. Backup `/home/minhquan/NAV2_ROUTE_TOOL_STANDALONE_BACKUP/20261128_1836/`; `nav2_params.yaml` vẫn hash `22bf75ce…64770`; `tools/docs_check.sh` PASS ở bước cuối.
- **Chưa xác minh / tiếp theo:** GUI màn hình thật và Nav2 runtime vẫn **NOT VERIFIED** — user tự chạy lệnh standalone hoặc cờ cũ rồi duyệt Save/Apply; không tự restart Nav2, không goal/`cmd_vel`, không auto-apply/reload, không commit/push/reset/clean. ADR-078 chỉ bị supersede một phần ở đường launcher, các phần còn lại giữ nguyên.

## Cập nhật 2026-11-28 18:30 — ADR-084: opt-in làm mượt tay cầm khi SLAM (OpenCode)
- **Đã làm:** Thêm đường giảm tốc độ tay cầm/NL trước ngưỡng dừng encoder ADR-050: `slam_teleop_smooth_factor()` giảm tuyến tính `0.15 s → 0.30 s`, tại/kể từ `0.30 s` vẫn ép twist về `0` như cũ. Chỉ chạy khi mode `MANUAL`/`NL`, PID bật, đã có encoder và user tick checkbox **Lái tay mượt khi SLAM (ADR-084)** trong tab `SLAM & Nav2` (mặc định TẮT). Trạng thái đi qua param `slam_teleop_smoothing` / env `MECANUM_SLAM_TELEOP_SMOOTH=1` và Bool latched `/robot/slam_teleop_smoothing`; dashboard publish runtime không cần restart controller. Nav2/MIT/PID off/chưa có encoder ⇒ y hệt hiện trạng; không nới cửa sổ chạy mù, không đổi arbiter/watchdog/PWM cap SLAM 130/trim/`nav2_params.yaml`.
- **Số đo verification:** `py_compile` PASS; targeted **11 passed** (5 ADR-084 + 6 smoke dashboard, cần `source install/setup.bash`); FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **779 passed, 7 skipped** (29.49 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**. Unit kiểm factor `0.05→1.0`, `0.225→0.5`, `0.30→0`, `0.53→0`; ramp nằm trước hard-stop; checkbox dashboard mặc định `False`. Backup `/home/minhquan/NAV2_SLAM_TELEOP_SMOOTH_BACKUP/20261128_1818/`; `tools/docs_check.sh` PASS ở bước cuối.
- **Chưa xác minh / tiếp theo:** Giật tay cầm lúc SLAM runtime **NOT VERIFIED** — không publish `cmd_vel`, không restart stack. User tự tick checkbox rồi chạy SLAM bằng tay cầm; soi log `ADR-084: encoder trễ …` trước dòng `Encoder ESP32 trễ …`, đồng thời vẫn đo max gap encoder/IMU/EKF và `ssh quan@10.200.0.2 'vcgencmd get_throttled'` (`0x50000` vẫn là nguồn/cáp Prioritised). Nếu hết giật nhưng map nhòe, bỏ tick; không tự đổi ngưỡng an toàn. Không commit/push/reset/clean.

## Cập nhật 2026-11-28 17:55 — ADR-082/083: normalize theo SLAM gốc + canvas zip RViz (OpenCode)
- **Đã làm:** Chuẩn hóa 2D giờ tự tìm map SLAM nguồn (metadata `_normalized_4x`), resample về grid hiện tại, khôi phục ô vật cản gốc và bảo vệ vật đặc compact; ô đã quan sát nằm xa thân map → `UNKNOWN`; hình học ảo ngoài map bị xoá / cắt theo vùng observed. Chỉ Douglas–Peucker, `snap_deg=0` (giữ mọi hướng thật), tường target 3 cm nhưng auto nâng lên `2×resolution` (0.05 m ⇒ 10 cm); guardrail vẫn chặn mất topology/narrow gap và giữ nét vẽ tay không có trong nguồn. Canvas Route Tool dùng LUT zip RViz (`254` tím, `253` cyan, `255` xám unknown); palette pastel cloud/RViz runtime đúng ADR-072 không đổi.
- **Số đo verification:** `py_compile` PASS; targeted **149 passed, 1 skipped**; FULL `src/mecanum_robot/test` **683 passed, 6 skipped** + `src/mecanum_ai/test` **91 passed, 1 skipped** = **774 passed, 7 skipped**; `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**. Unit kiểm chứng: resample 4×, restore 25 ô vật cản gốc, outside → UNKNOWN, protected không bị làm mỏng, wall 3 ô @0.05 m thinned 14 ô, `cost_rgb(254)=(255,0,255)`, `costmap_byte_rgb(254)` vẫn `(147,45,157)`, clip line `0.1…0.9 → 0.25…0.75`, meta `map_yaml` đúng path đã lưu/không `_preclean`. Backup `/home/minhquan/NAV2_NORMALIZE_SLAM_COLOR_BACKUP/20261128_1735/`; `tools/docs_check.sh` PASS ở bước cuối.
- **Chưa xác minh / tiếp theo:** Runtime SLAM/AMCL/Nav2 và GUI màn hình thật vẫn **NOT VERIFIED** — không restart Nav2, không goal/`cmd_vel`, không auto-apply/reload, không commit/push/reset/clean. User tự Chuẩn hóa → Lưu → bật AMCL + Nav2 và soi log `map_server` + RViz. Các flag ADR-079/080 và `nav2_params.yaml` giữ nguyên.

## Cập nhật 2026-11-28 17:12 — ADR-081: Route Tool mở được khi chưa có map (OpenCode)
- **Đã làm:** Nút `Mở Nav2 Route Tool` trong dashboard không còn bị chặn bởi `Chưa chọn bản đồ`. Module mới `nav2_route_tool/scratch_map.py` tạo bản nháp trắng 20×20 m @0.05 m, origin `[-10,-10,0]` tại `~/.cache/mecanum_robot/route_tool_scratch/` (chỉ tạo khi thiếu/hỏng, giữ nét vẽ cũ). `RouteGraphDialog(..., scratch=True)` có cờ `is_scratch_map`: tiêu đề `— bản nháp`, header `(cache)`, nút Apply/Reload Nav2 bị disable; bấm **Chọn map** sang map đã lưu thì Apply bật lại. Dashboard chặn không cho bản nháp đổi map AMCL/Nav2, refresh combo, load preview hay đẩy graph RViz. CLI `--route-tool <map.yaml>` vẫn như ADR-078.
- **Số đo verification:** `py_compile` PASS; targeted **9 passed** (4 ADR-081 + 5 ADR-078); FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **766 passed, 7 skipped** (28.03 s, `source install/setup.bash` để ament thấy package); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed** (1.46 s). GUI offscreen thật: tiêu đề `NAV2 ROUTE TOOL — bản nháp (chưa có map đã lưu)`, `apply_enabled=False`, PNG `/tmp/opencode/route_tool_scratch_adr081/scratch.png` 106601 byte, không traceback. Backup `/home/minhquan/NAV2_ROUTE_SCRATCH_BACKUP/20261128_1700/`; `tools/docs_check.sh` PASS ở bước cuối.
- **Chưa xác minh / tiếp theo:** GUI trên màn hình thật vẫn **NOT VERIFIED** — user tự bấm nút lúc combo map rỗng, vẽ thử, rồi bấm **Chọn map** sang `~/maps/room_map_normalized_4x.yaml` để kiểm Apply sáng lại. Không auto-load bản nháp vào AMCL/Nav2, không goal/`cmd_vel`, không commit/push/reset/clean. Các flag ADR-079/080 và runtime Nav2 vẫn giữ nguyên trạng thái bên dưới.

## Cập nhật 2026-11-28 16:34 — ADR-080: global VoxelLayer từ cloud ADR-079 (OpenCode)
- **Đã làm:** `SlamVoxelFusion` giữ voxel grid 3D thật (`0…0.60 m`, bin 0.05 m, LiDAR ở 0.20 m, mask người mọi bin). Chiếu 2D lấy cột có voxel xác nhận, không dilation; cloud `/slam/voxel_projected_cloud` phát tâm voxel có z theo bin, `base_link`, ≤2 m, cap 2000 điểm. Thêm `add_global_voxel_layer()` ⇒ global `static_layer → voxel_layer → inflation_layer`, `combination_method=1`, `mark_threshold=2`, cloud đã xác nhận (không raw depth). Opt-in riêng qua `voxel_global:=false`, `--voxel-global` / `MECANUM_NAV_GLOBAL_VOXEL=1` + checkbox; không gộp vào `--slam-voxel`, không sửa `nav2_params.yaml` trên đĩa, không autoload map.
- **Số đo verification:** `py_compile` + `bash -n run_robot.sh` PASS; targeted **19 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **762 passed, 7 skipped** (42.24 s); `colcon build --packages-select mecanum_robot mecanum_ai` **2 packages finished, 0 failed**; `--show-args` thấy `voxel_global` default `false`; smoke ROS nhận `/slam/voxel_projected_cloud` 1 điểm `base_link`, z=0.325 đúng bin; smoke YAML thực cho thứ tự plugin đúng. Unit hộp `0.40×0.30×0.25 m` ⇒ footprint sai ≤ 1 ô, z không quá bin 0.25 m. Backup `/home/minhquan/NAV2_GLOBAL_VOXEL_BACKUP/20261128_1621/`; `tools/docs_check.sh` PASS ở bước cuối.
- **Chưa xác minh / tiếp theo:** Runtime SLAM/Nav2 và GUI màn hình thật vẫn **NOT VERIFIED** — không restart Nav2, không goal/`cmd_vel`, không commit/push. User chạy `./run_robot.sh --slam-voxel --voxel-global --mapping`, đo thử hộp có thước, soi footprint trong map/costmap và đảm bảo path không vỡ thành nhiều mảnh như ADR-048. Không bật flag ⇒ app y hệt hiện trạng.

## Cập nhật 2026-11-28 16:07 — ADR-079: gộp vật cản 3D camera+LiDAR vào map SLAM (OpenCode)
- **Đã làm:** Thêm module fusion numpy + node ROS `slam_voxel_fusion`, config `slam_voxel.yaml` và launch arg `slam_voxel:=false`. Node lấy `/map` từ SLAM, `/scan/local`, `/camera/points_3d`, `/scene`, `/imu/data`, `/odom`, TF `map→base_link`; publish `/slam/voxel_projected_map` + markers. Dashboard có checkbox mặc định TẮT trong tab `SLAM & Nav2`; `--slam-voxel` / `MECANUM_SLAM_VOXEL=1` luồn từ launcher qua app. Khi tick, Lưu ghi file MỚI `<name>_voxel.yaml/.pgm` rồi normalize; map gốc, ADR-048 costmap, `nav2_params.yaml`, topic điều khiển giữ nguyên.
- **Số đo verification:** `py_compile` PASS; targeted **12 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **755 passed, 7 skipped** (25.49 s); `colcon build --packages-select mecanum_robot mecanum_ai` **2 packages finished, 0 failed** (2.58 s); `bash -n run_robot.sh` PASS, `--help` có flag, `--slam-voxel --no-3d` exit 2; `--show-args` default `false`; smoke ROS phát đúng 1600 ô. Backup `/home/minhquan/NAV2_SLAM_VOXEL_BACKUP/20261128_1556/`; `tools/docs_check.sh` PASS.
- **Chưa xác minh / tiếp theo:** SLAM/Nav2 runtime và GUI màn hình thật vẫn **NOT VERIFIED** — không tự restart AMCL/Nav2, không goal/`cmd_vel`, không commit/push. User chạy `./run_robot.sh --slam-voxel --mapping`, vẽ map, tick checkbox rồi Lưu; mở `<name>_voxel_normalized_4x.yaml` bằng Route Tool để soi. Không bật flag thì app chạy y hệt hiện trạng.

## Cập nhật 2026-11-28 01:52 — Hoàn thiện ADR-078: GUI offscreen + thoát gọn (OpenCode)
- **Đã làm:** `run_robot.sh` nhận `--route-tool`/`--screenshot=` và forward sang `app.py`; launcher gốc truyền đúng `--screenshot=<path>` một token, thoát vòng đợi ngay khi có lệnh dừng và dọn cả nhóm theo PGID; package app cài `SIGINT/SIGTERM → app.quit()`. Thêm test thứ 5 cho ADR-078 (chặn `rclpy.init`, kiểm handler/parser/pass-through). Cập nhật ADR-078 mục 6, README, PROJECT_STATE.
- **Bằng chứng GUI offscreen:** chạy thật package và launcher gốc với map `~/maps/room_map_normalized_4x.yaml`, ảnh chụp **1280×800** có nội dung bản đồ, log không `Traceback`/`ERROR` (chỉ warning Qt offscreen `This plugin does not support raise()` — bình thường). Sau sửa lỗi dừng, `timeout 10s` đóng sạch, `pgrep` không còn `dashboard --route-tool`.
- **Số đo verification:** `py_compile` PASS; ADR-078 targeted **5 passed**; FULL `src/mecanum_robot/test` **658 passed, 6 skipped** (25.66 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed** (0.82 s); `bash -n run_robot.sh` PASS, `--help` đúng, thiếu map exit 2. Backup `/home/minhquan/NAV2_ROUTE_TOOL_FINISH_BACKUP/20261128_0152/`; `tools/docs_check.sh` PASS.
- **Chưa xác minh / tiếp theo:** Nav2 runtime và GUI trên màn hình thật vẫn **NOT VERIFIED** — không tự bật Navigation, không goal/`cmd_vel`, không commit/push. User chạy `python3 app.py --route-tool ~/maps/room_map_normalized_4x.yaml` hoặc `./run_robot.sh --route-tool ~/maps/room_map_normalized_4x.yaml`, và bấm nút trong dashboard để duyệt.

## Cập nhật 2026-11-28 01:36 — Khôi phục Nav2 Route Tool (ADR-078, OpenCode)
- **Đã làm:** Route Tool cũ trở lại với `--route-tool <map.yaml>` trên `app.py` gốc và `mecanum_robot/app.py`, cộng nút `Mở Nav2 Route Tool (chuẩn hóa map / chỉnh tuyến)` trong dashboard. Launcher flag chạy offline, không đợi Pi/discovery, không mở RViz/camera/AI. Package lấy từ backup `20261127_removed_gui` nhưng dùng chung `dashboard_map.RouteMapView` (một canvas, màu ADR-074), không copy `common.py`/`map_view.py`. Save vẫn disk-only; Apply/Reload vẫn hỏi xác nhận, code không tự restart AMCL/Nav2.
- **Giữ nguyên:** ADR-067 Costmap Studio, ADR-074 palette, `nav2_params.yaml` (hash `22bf75ce…64770`), launch/topic/arbiter/watchdog, `~/maps`, chế độ app thường. ADR-066 chỉ bị supersede ở phần gỡ package/flag/nút/test.
- **Số đo verification:** `py_compile` 6 file PASS; Route Tool targeted **67 passed, 4 skipped**; ADR-078 test **4 passed**; FULL `src/mecanum_robot/test` **657 passed, 6 skipped** (31.06 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; bản cài có `nav2_route_tool`, `RouteMapView is dashboard_map.RouteMapView`, 4 signal đủ, CLI map lỗi trả exit 2. Backup `/home/minhquan/NAV2_ROUTE_TOOL_RESTORE_BACKUP/20261128_0136/`. `tools/docs_check.sh` PASS.
- **Chưa xác minh / tiếp theo:** GUI runtime và Nav2 vẫn **NOT VERIFIED** — không tự bật Navigation, không goal/`cmd_vel`, không commit/push. User chạy `python3 app.py --route-tool ~/maps/room_map_normalized_4x.yaml` và bấm nút trong dashboard để duyệt; nếu lỗi GUI thì gửi log để lập ADR mới.

## Cập nhật 2026-11-28 01:09 — Hết chatter person-slow + watchdog startup (ADR-076/077, OpenCode)
- **Đã làm:** `NAV_PERSON_HOLD_S 2.0 → 3.5` (control_logic) để `/scene` 2 Hz lúc AI busy không làm speed limit nhảy `40 % ↔ 100 %` mỗi ~2 s; giữ 40 %, giữ nguyên “chỉ giảm”. `tunnel_watchdog` bỏ restart `imu_filter` lúc xác nhận outage nếu chưa từng có `/imu/data` (ADR-077), nhưng vẫn restart ngay khi đã có mẫu và vẫn force-restart sau recovery nếu topic im lặng. Không đổi `nav2_params.yaml` (hash ADR-075 `22bf75ce…64770`), topic, launch, arbiter, limit, EKF hay re-stamp.
- **Bằng chứng log:** app full lúc 01:02:49–55 lặp 40 %↔100 %; 01:02:38 watchdog restart filter dù Madgwick còn `Still waiting for data`. SSH Pi: timesync offset `+6.284 ms`, stratum 10 ⇒ `delta timestamp +1.028 s` là trễ DDS/tunnel, không phải lệch giờ; Pi vẫn `throttled=0x50005` ⇒ cần kiểm nguồn/cáp riêng.
- **Số đo verification:** `py_compile` 5 file đổi PASS; targeted **11 passed**; FULL `src/mecanum_robot/test` **589 passed, 2 skipped** (16.48 s); `colcon build --packages-select mecanum_robot` **1 package finished [2.89s], 0 failed**; bản cài trả `hold=3.5` và ADR-077 có trong `tick`. Backup `/home/minhquan/NAV2_PERSON_WATCHDOG_BACKUP/20261128_0109/`. `tools/docs_check.sh` PASS ở bước cuối.
- **Chưa xác minh / tiếp theo:** Runtime Nav2/IMU **NOT VERIFIED** — không tự restart app/Nav2, không goal/`cmd_vel`. ADR-076 cần **app full** `./run_robot.sh --stop && ./run_robot.sh` (person-slow bật) rồi theo dõi 2 phút: hết chatter 40↔100. ADR-077 kiểm được ở `--lite` hoặc full: hết `Restart imu_filter` lúc startup; `--lite` tắt person-slow nên không dùng để kiểm chatter. Nếu vẫn chatter, lập ADR hysteresis mới; nếu IMU vẫn trễ, đo DDS/tunnel riêng. Không commit/push.

## Cập nhật 2026-11-28 00:22 — MPPI 20 Hz với tải thấp (ADR-075, OpenCode)
- **Đã làm:** `controller_frequency 10.0 → 20.0` để khớp `velocity_smoother.smoothing_frequency: 20.0`; `batch_size 500 → 400`. Giữ nguyên `model_dt 0.1`, `time_steps 20` (horizon 2.0 s), sampling std, `temperature/gamma`, 9 critic hiện tại, mọi giới hạn vận tốc, goal checker `0.08/0.2`, smoother và footprint/inflation. Không copy DOCX `2000×56×0.05`, không đổi sang `CostCritic`, không thêm `ax/ay/az`/`publish_optimal_trajectory`/`mode`.
- **Đo trước / quyết định:** laptop i7-13650HX 20 luồng, `loadavg 0.21` gần rảnh nhưng Nav2 không chạy nên **không có mẫu CPU controller_server trực tiếp**. Pi qua SSH `quan@10.200.0.2` báo `throttled=0x50005` (đang undervoltage/freq cap); LiDAR 10 Hz, IMU calibration xong ⇒ phải sửa nguồn Pi riêng để loại trừ jitter cảm biến. Log cũ ghi `control loop missed` ở `10 Hz × 1000 × 20 = 200k` điểm/s; cấu hình mới `20 Hz × 400 × 20 = 160k` điểm/s thấp hơn ngưỡng đó.
- **Số đo verification:** parse YAML PASS (`controller_frequency=20.0`, `batch_size=400`, workload `160000`); `py_compile` test PASS; FULL `src/mecanum_robot/test` **586 passed, 2 skipped** (14.94 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**. Hash mới `src/mecanum_robot/config/nav2_params.yaml` = `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; backup trước sửa tại `/home/minhquan/NAV2_MPPI_BACKUP/20261128_0019_adr075/`.
- **Chưa xác minh / tiếp theo:** Runtime Nav2 vẫn **NOT VERIFIED**: không restart Nav2, không gửi goal, không publish `cmd_vel`. Khi bấm Navigation trong dashboard, phải theo dõi log `controller_server` để确认 không có `Control loop missed 20Hz`; nếu có, fallback `batch_size: 300`, rồi `controller_frequency: 15.0`. Không commit/push.

## Cập nhật 2026-11-27 15:45 — Tách điều khiển Inflation tĩnh / Lớp chi phí ảo (OpenCode)
- **Đã làm:** ADR-074 đáp lại ý user: RViz costmap đã duyệt là màu của **static + inflation tĩnh sau SLAM** và giữ nguyên; Lớp chi phí ảo Sherif Fathey là lớp riêng cho viền/halo quanh polygon/line/circle do người dùng vẽ. Tab costmap có 2 `QGroupBox` tiếng Việt: `LỚP INFLATION TĨNH — SAU SLAM (RViz)` (`inscribed_radius_m`, `inflation_radius_m`, `cost_scaling_factor`, local/MPPI ở phần nâng cao) và `LỚP CHI PHÍ ẢO + INFLATION — SHERIF FATHEY` (`virtual_inflation_radius_m`, `virtual_cost_scaling_factor`). Spin ảo là widget mới, không còn bị gán theo `global_inflation_spin`; 4 giá trị đọc/ghi độc lập.
- **Màu & phạm vi:** `preview_color_mode` mặc định là `static_rviz_virtual_distinct`; profile không có khóa cũng tách màu, `rviz_only` vẫn dùng được để đối chiếu zip. `virtual_polygon_rgb()` là alias của `virtual_distinct_rgb()` và được dùng cho **mọi** hình trên canvas, kể cả line/circle/polygon mở. Static giữ `(255,0,255)`, `(0,255,255)`, `(v,0,255-v)`, `(112,137,134)`; virtual giữ `dE >= 25.1` so với RViz.
- **Preview:** legend ghi rõ số ô `Static + Inflation (RViz)`, `Lớp chi phí ảo + Inflation (Sherif Fathey)` và chồng lấp; thanh trạng thái hiện `static k/r`, `virtual k/r`, khe hở sau inflation. `source_mask_stats()` chỉ đếm ô; `_build_cost_grid_impl()` vẫn là một nguồn tính cost, byte cost/hatch/quy tắc chỉ `254` inflate không đổi.
- **Số đo:** `py_compile` PASS; targeted **24 passed**; FULL `src/mecanum_robot/test` **586 passed, 2 skipped** (10.77 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối. Backup `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1537_virtual_inflation_split/`. GUI demo mở lại PID `21616`, log `/tmp/opencode/costmap_studio_adr074.log` rỗng. Hash `nav2_params.yaml` vẫn `a8d6ea...ef3ce6424eed344568f0d3290`.
- **Chưa xác minh / tiếp theo:** Runtime Nav2 **NOT VERIFIED**. Không đổi launch/plugin/service/RViz thật, không goal/`cmd_vel`, không restart AMCL/Nav2, không commit/push. Muốn tách inflation runtime thật cần ADR mới + quyền riêng vì Nav2 stock chỉ có một `inflation_layer` cho mọi seed `254` (sẽ phình cả tường lẫn polygon nếu chỉ thêm plugin thứ hai).

## Cập nhật 2026-11-27 14:41 — Map demo Static RViz + Virtual Distinct (OpenCode)
- **Đã làm:** Theo yêu cầu map riêng để phân biệt tĩnh/ảo, ADR-073 tạo thư mục MỚI
  `~/maps/static_virtual_author_demo_20261127/` (`.yaml/.pgm` 1000×700 @0.01 m,
  `_virtual_forms.yaml`, `_costmap_profile.yaml`, `_LEGEND.md`). Map có tường bao, tường dọc +
  nhánh ngang, khối đặc, cột nhỏ, vùng unknown, 5 polygon khép kín `254/253/200/128/50`
  và một polygon `254` sát tường để tạo chồng lấp. Profile demo bật
  `preview_color_mode: static_rviz_virtual_distinct`; mọi map khác vẫn mặc định `rviz_only`.
- **Palette:** Static giữ đúng RViz (`254 (255,0,255)`, `253 (0,255,255)`, `1..252 (v,0,255-v)`,
  `255 (112,137,134)`, `0` nền xám). Virtual dùng **Virtual Distinct** lấy cảm hứng
  Sherif Fathey nhưng dịch mốc trùng RViz: `254 (225,35,160)`, `253 (255,120,0)`,
  `200 (255,205,60)`, `128 (100,230,60)`, `50 (0,215,150)`, `1 (0,170,190)`. CIE76 đo được
  `dE >= 25.1` so với mọi màu RViz, `dE >= 46.5` giữa các mốc. Palette `virtual_polygon_rgb()`
  cũ vẫn dùng cho canvas cho tới khi user duyệt demo.
- **Ngữ nghĩa:** Chỉ seed `254` sinh inflation (cả tĩnh và ảo); `253/200/128/50` là overlay cố định.
  `CostmapSources` + `build_cost_grid_with_sources()` tái dùng cho mask nguồn, nhưng
  `_build_cost_grid_impl()` là một nguồn tính cost duy nhất; `build_cost_grid()` giữ API/hành vi cũ.
  Hòa `254/254` ưu tiên static, vùng chồng lấp có hatch trắng, byte cost vẫn lấy `max`.
- **Số đo demo:** GUI offscreen với đúng map/profile/forms chứa `(255,0,255)`, `(0,255,255)`,
  `(112,137,134)`, đủ 5 màu virtual và hatch `(255,255,255)`. Mask: static seed `41912`,
  static inflation `284872`, virtual raw `36526`, virtual seed `10282`, inflation ảo `36570`,
  overlap `9648`. `py_compile` PASS; targeted **22 passed**; FULL `src/mecanum_robot/test`
  **584 passed, 2 skipped** (11.53 s); `colcon build --packages-select mecanum_robot`
  **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối.
- **Giữ lại:** Launch/plugin, mọi file cũ trong `~/maps`, dashboard/cloud/RViz thật và runtime
  `nav2_params.yaml` (hash `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`)
  không đổi. Không goal/`cmd_vel`, không service reload, không restart AMCL/Nav2, checkbox ghi
  runtime luôn TẮT. Backup trước sửa `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1432_virtual_distinct_demo/`.
- **Chưa xác minh / tiếp theo:** Runtime Nav2 vẫn **NOT VERIFIED**. Chờ user mở map demo,
  bấm **Nạp profile/forms có sẵn cạnh map** rồi `Ctrl+P` ở `Combined Costmap` để duyệt. Nếu đạt,
  bước sau mới đổi default/canvas toàn Studio sang Virtual Distinct; đổi runtime cần ADR + phép
  riêng. GUI X11 trước đó bị `The X11 connection broke`; đã kiểm tra offscreen đầy đủ màu/legend.

## Cập nhật 2026-11-27 14:16 — Preview Costmap Studio chỉ giữ RViz (OpenCode)
- **Đã làm:** Sau khi user xác nhận `RViz costmap (khớp file zip)` là đúng và chọn **“Chỉ giữ RViz”**, ADR-072 gỡ combo `Bảng màu`, chế độ `Tách polygon (custom)` và `Phân biệt nguồn (Static/Virtual)` khỏi `XEM TRƯỚC COSTMAP`. `CostmapPreviewDialog` luôn dùng `rviz_costmap_byte_rgb()`; bỏ `source_preview_rgb()`, `source_legend_html()`, legend nguồn, `CostmapSources` / `build_cost_grid_with_sources()` và LUT custom `studio_costmap_byte_rgb()` / `lighten_rgb()`. `build_cost_grid()` lại là builder duy nhất. Giữ `costmap_byte_rgb()` cho dashboard/cloud/RViz và `virtual_polygon_rgb()` cho polygon khép kín trên canvas. ADR-069/070/071 đánh dấu superseded; extraction doc, README và LEGEND atlas cập nhật theo.
- **Kết luận đo được trên atlas:** Tường `(100,133)` và polygon `(425,105)` đều `254 → (255,0,255)` purple trong preview — đúng byte cost đơn nhất của RViz/runtime, không phải lỗi. `253 → (0,255,255)`, `255 → (112,137,134)`, `1..252 → (v,0,255-v)`, cost `0` dùng nền xám `(232,232,232)` trong ảnh RGB. Trên canvas polygon `254` vẫn magenta `(180,72,170)`, tường là PGM đen. Số ô cost giữ nguyên (`0`:543054 · `50`:11102 · `128`:8281 · `200`:14071 · `253`:39667 · `254`:24572 · `255`:6400).
- **Giữ lại:** Launch/plugin, mọi file trong `~/maps` và runtime `nav2_params.yaml` (hash `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`) không đổi. Không vendor source zip, không ghi config ổn định mới, không sinh service reload/goal/`cmd_vel`.
- **Số đo:** `py_compile` PASS; targeted **12 passed**; FULL `src/mecanum_robot/test` **579 passed, 2 skipped** (10.35 s, offscreen sau `source install/setup.bash` với `PYTHONPATH` ưu tiên source); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối.
- **An toàn:** Backup `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1411_rviz_only/`. GUI cũ PID `11267/11285/11286` đã đóng để rebuild; không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không git reset/clean, không commit/push, không ghi đè `~/maps`. Checkbox ghi runtime luôn TẮT.
- **Chưa xác minh / tiếp theo:** Runtime Nav2 vẫn **NOT VERIFIED**. GUI atlas mới đang mở từ bản build ADR-072, log không traceback. User bấm **Nạp profile/forms có sẵn cạnh map**, `Ctrl+P`, chỉ còn một ảnh RViz để duyệt. Muốn đổi màu dashboard/RViz thật hoặc áp runtime cần phép riêng + ADR mới.

## Cập nhật 2026-11-27 14:02 — Phân biệt nguồn Static/Virtual trong preview (OpenCode)
- **Đã làm:** Thêm mask nguồn trong `costmap_preview.py` (`build_cost_grid_with_sources()`; `build_cost_grid()` giữ API cũ) và lựa chọn thứ ba `Phân biệt nguồn (Static/Virtual)` trong combo `Bảng màu` của `XEM TRƯỚC COSTMAP`. Mặc định vẫn là `RViz costmap (khớp file zip)`; đổi sang chế độ nguồn sẽ tô ô tĩnh đỏ/xanh, polygon khép kín đúng palette Virtual Layer, inflation của polygon cùng hue nhưng nhạt hơn, vùng chồng lấp có vạch trắng và legend số ô. Chỉ polygon `254` inflate; `200/120/60/128/50` vẫn overlay cố định. ADR-071 ghi quyết định.
- **Bằng chứng đo được trên atlas:** tường tĩnh `254` `(col,row)=(100,133)` → `(220,38,38)`, polygon `254` `(425,105)` → `(180,72,170)` (khác nhau rõ); polygon `253/200/128/50` → `(72,252,255)/(252,252,170)/(72,252,170)/(36,252,255)`. Số ô: tĩnh seed `11350`, tĩnh inflation `73206`, virtual `54919` (trong đó polygon khép kín `46346`), virtual seed `13222`, virtual inflation `42230`, overlap `6132`, unknown `6400`. Circle `50` và line/polygon mở `200` giữ LUT chung `(123,75,156)/(162,83,115)`, không lấy palette polygon.
- **Giữ lại:** `costmap_byte_rgb()` dùng chung, dashboard/cloud/RViz thật, launch/plugin, mọi file trong `~/maps` và runtime `nav2_params.yaml` (hash `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`) không đổi. Không vendor source zip, không ghi config ổn định mới.
- **Số đo:** `py_compile` PASS; targeted **16 passed**; FULL `src/mecanum_robot/test` **583 passed, 2 skipped** (10.33 s, offscreen sau `source install/setup.bash` với `PYTHONPATH` ưu tiên source); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối.
- **An toàn:** Backup `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1356_source_preview/`. Không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không git reset/clean, không commit/push, không ghi đè `~/maps`. Checkbox ghi runtime luôn TẮT.
- **Chưa xác minh / tiếp theo:** Runtime Nav2 vẫn **NOT VERIFIED**. GUI atlas cũ PID `9594/9611/9612` đã đóng; GUI mới đang mở PID wrapper `11267` / ros2 `11285` / app `11286`, log `/tmp/opencode/costmap_studio_source_preview.log` rỗng. User bấm **Nạp profile/forms có sẵn cạnh map**, `Ctrl+P`, chọn `Phân biệt nguồn (Static/Virtual)` để duyệt trực quan. Muốn đổi màu dashboard/RViz thật hoặc áp runtime cần phép riêng + ADR mới.

## Cập nhật 2026-11-27 13:47 — Atlas màu offline trong Costmap Studio (OpenCode)
- **Đã làm:** Tạo thư mục MỚI `~/maps/costmap_color_atlas_20261127/` với map giả tưởng `costmap_color_atlas.yaml/.pgm`, forms (`costmap_color_atlas_virtual_forms.yaml`), profile `Zip Hybrid` (`costmap_color_atlas_costmap_profile.yaml`) và `costmap_color_atlas_LEGEND.md`. Có tường tĩnh + inflation, polygon khép kín `254/253/200/128/50`, circle/line/polygon mở để kiểm soát, và polygon `254` đặt sát tường. **Không đổi code/module nào.**
- **Kết luận đo được:** Preview tra màu theo byte cost, không theo nguồn; tường `254` và polygon `254` cho RGB giống hệt ở cả 2 chế độ (`RViz (255,0,255)`, `Custom (220,38,38)` → `True/True`). Palette `nav2-virtual-layer-main` chỉ dùng trên canvas cho polygon khép kín. Grid `(700,1000)`; số ô `0`:543054 · `50`:11102 · `128`:8281 · `200`:14071 · `253`:39667 · `254`:24572 · `255`:6400. Bảng mẫu chi tiết nằm trong LEGEND cạnh map.
- **Giữ lại:** Mọi code, runtime Nav2/launch/`nav2_params.yaml` (hash `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`), dashboard/RViz và file cũ trong `~/maps` không đổi. Không ghi config ổn định `~/.config/mecanum_robot/...`.
- **Số đo/an toàn:** Không chạy lại pytest/py_compile vì không đổi code; `tools/docs_check.sh` PASS ở bước cuối. Backup docs `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1345_color_atlas/`. Không goal/`cmd_vel`, không service reload, không restart AMCL/Nav2, không git reset/clean, không commit/push. Runtime Nav2 vẫn **NOT VERIFIED**.
- **Tiếp theo:** Mở `ros2 run mecanum_robot costmap_studio --map ~/maps/costmap_color_atlas_20261127/costmap_color_atlas.yaml`, bấm **Nạp profile/forms có sẵn cạnh map**, `Ctrl+P`, so `RViz costmap` ↔ `Tách polygon (custom)` và nhìn canvas cho polygon palette. Muốn preview phân biệt nguồn static/virtual bằng màu cần ADR mới + sửa code.

## Cập nhật 2026-11-27 13:32 — Toggle 2 bảng màu trong Xem trước Costmap Studio (OpenCode)
- **Đã làm:** Thêm `rviz_costmap_byte_rgb()` tái tạo `Color Scheme: costmap` của RViz Humble theo source trong 2 zip. Cửa sổ `XEM TRƯỚC COSTMAP` có combo `Bảng màu`: `RViz costmap (khớp file zip)` mặc định (`253` cyan, `254` purple, gradient xanh→đỏ qua purple) và `Tách polygon (custom)` giữ LUT đỏ/xanh của ADR-069. Đổi combo vẽ lại ngay và cập nhật status bar. ADR-070 + `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md` mục 5 ghi cả 2 bảng; cost `0` alpha=0 của RViz được thay bằng nền xám trong preview RGB.
- **Giữ lại:** `costmap_byte_rgb()` dùng chung bởi dashboard/cloud/RViz và `virtual_polygon_rgb()` cho polygon khép kín không đổi. Runtime Nav2/launch/`nav2_params.yaml` (hash `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`), preset Zip Hybrid, Clean/Normalize, mọi file trong `~/maps` giữ nguyên. Không vendor source zip.
- **Số đo:** `py_compile` PASS; targeted **36 passed, 1 skipped**; FULL `src/mecanum_robot/test` **580 passed, 2 skipped** (10.47 s, offscreen sau `source install/setup.bash` với `PYTHONPATH` ưu tiên source); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối.
- **An toàn:** Backup `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1315_preview_palette_toggle/`. GUI cũ đã đóng để rebuild; không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không git reset/clean, không commit/push. Checkbox ghi runtime luôn TẮT.
- **Chưa xác minh / tiếp theo:** Runtime Nav2 vẫn **NOT VERIFIED**. Mở lại `ros2 run mecanum_robot costmap_studio --map ~/maps/room_map_normalized_4x.yaml`, bấm `Ctrl+P` để so sánh 2 chế độ. Muốn đổi màu dashboard/RViz thật cần phép riêng + ADR mới.

## Cập nhật 2026-11-27 13:11 — Tách LUT preview Studio khỏi màu polygon (OpenCode)
- **Đã làm:** Thêm `studio_costmap_byte_rgb()` chỉ dùng trong `CostmapPreviewDialog.set_image()`: tường tĩnh/inflation `254` đỏ đậm, `253` xanh dương đậm, `1..252` xanh nhạt → trung tính → đỏ; `0`/`255` giữ cũ. `costmap_byte_rgb()` dùng chung bởi dashboard/cloud/RViz và `virtual_polygon_rgb()` cho polygon khép kín đều giữ nguyên. ADR-069 + `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md` mục 5 ghi source `costmap_2d_publisher.cpp` / `palette_builder.cpp` làm bằng chứng (RViz `costmap` chuẩn vẫn cyan/purple nên không dùng).
- **Giữ lại:** Runtime Nav2/launch/`nav2_params.yaml` (hash `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`), dashboard/RViz, cloud/mesh, mọi file trong `~/maps`, preset Zip Hybrid và hành vi Clean/Normalize từ 12:58 giữ nguyên. Không vendor source zip.
- **Số đo:** `py_compile` PASS; targeted **30 passed, 1 skipped**; FULL `src/mecanum_robot/test` **579 passed, 2 skipped** (10.60 s, offscreen sau `source install/setup.bash` với `PYTHONPATH` ưu tiên source); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối.
- **An toàn:** Backup `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1305_costmap_palette_split/`. GUI cũ đã đóng để rebuild; không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không git reset/clean, không commit/push. Checkbox ghi runtime luôn TẮT.
- **Chưa xác minh / tiếp theo:** Runtime Nav2 vẫn **NOT VERIFIED**. Mở lại `ros2 run mecanum_robot costmap_studio --map ~/maps/room_map_normalized_4x.yaml` để user duyệt màu tường đỏ/xanh vs polygon magenta/cyan. Muốn đổi màu dashboard/RViz thật cần phép riêng + ADR mới.

## Cập nhật 2026-11-27 12:58 — Áp spec zip, palette polygon, Clean ngoài map, Normalize tường mảnh (OpenCode)
- **Đã làm:** Đổi preset mặc định Costmap Studio thành `Zip Hybrid (k=3.0, r=0.34)`: cấu trúc global `static → obstacle → inflation` trích từ Nav2 Humble + AMR-Mastery, virtual layer do launch riêng chèn sau static. Giữ `k=3.0 / r=0.34 / inscribed=0.14` của dự án, `resolution` lấy theo map đang mở (không copy `0.05` của zip). `nav2_param_template` phản ánh cấu trúc zip (`/scan/local`, `track_unknown_space`, tần số 1 Hz global). Thêm `virtual_polygon_rgb()` chỉ áp cho **polygon khép kín** trong `RouteMapView`; line/circle/polygon mở và ô costmap giữ LUT cũ. Nút Làm sạch gọi thêm `clear_outside_walls()` (checkbox `Xóa chi tiết ngoài map khi làm sạch` mặc định BẬT) và báo số ô; nút Chuẩn hóa 2D dùng `normalize_working_map()` với `target_thickness_cm=3.0`, `max_reduction_pct=45` chỉnh được trong UI, giữ guardrail và resolution. ADR-068 + `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md` ghi bằng chứng trích xuất.
- **Giữ lại:** Route Tool đã gỡ (ADR-066) không khôi phục; runtime Nav2/launch/`nav2_params.yaml` (hash `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`), plugin `nav2_virtual_layer`, dashboard/RViz, mọi module dùng chung và backup giữ nguyên. Không thêm nút vào dashboard. Không vendor zip/source vào repo.
- **Số đo:** `py_compile` PASS; targeted **10 passed** (5 test mới `test_nav2_costmap_studio_extras.py` + 5 test Studio cũ); FULL `src/mecanum_robot/test` **577 passed, 2 skipped** (10.23 s, offscreen sau `source install/setup.bash` với `PYTHONPATH` ưu tiên source); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối.
- **An toàn:** Backup trước sửa `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1254_zip_palette_clean_normalize/`. Save mặc định vào `~/.config/mecanum_robot/nav2_costmap_studio/<tên_map>/`, không ghi đè `~/maps`. Không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không git reset/clean, không commit/push. Checkbox ghi runtime luôn TẮT; khi bật cần hộp thoại xác nhận + backup.
- **Chưa xác minh / tiếp theo:** Runtime Nav2 vẫn **NOT VERIFIED**. Cần mở `ros2 run mecanum_robot costmap_studio --map ~/maps/room_map_normalized_4x.yaml` để user duyệt trực quan màu polygon, Clean và Normalize. Muốn đưa preset/profile lên runtime cần phép riêng + ADR mới.

## Cập nhật 2026-11-27 12:40 — Nav2 Costmap Studio offline (OpenCode)
- **Đã làm:** Thêm module/rt entry point mới `costmap_studio` (`src/mecanum_robot/mecanum_robot/nav2_costmap_studio/`) với 4 nhóm: chỉnh sửa map, vùng chi phí ảo, Inflation Layer global/local/MPPI, Save bản mới + xem trước `Ctrl+P`. Mặc định preset `k=3.0`, `inflation_radius=0.34`, `inscribed=0.14`; cost 254 là vùng cấm được inflation, cost 200/120/60 là overlay cố định. Dùng lại canvas/module hiện có; global costmap lấy spec từ 2 zip (Nav2 Humble + AMR-Mastery) nhưng không vendor source vào repo. ADR-067 ghi nhận quyết định.
- **Giữ lại:** Route Tool đã gỡ (ADR-066) không khôi phục; runtime Nav2/launch/`nav2_params.yaml` (hash `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`), plugin `nav2_virtual_layer`, dashboard/RViz, mọi module dùng chung và backup giữ nguyên. Không thêm nút vào dashboard.
- **Số đo:** `py_compile` PASS; targeted **5 passed**; FULL `src/mecanum_robot/test` **572 passed, 2 skipped** (10.00 s, offscreen sau `source install/setup.bash`); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối.
- **An toàn:** Backup `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_initial/` (setup.py, egg-info, docs). Save mặc định vào `~/.config/mecanum_robot/nav2_costmap_studio/<tên_map>/`, không ghi đè `~/maps`. Không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không git reset/clean, không commit/push. Checkbox ghi runtime luôn TẮT; khi bật cần hộp thoại xác nhận + backup.
- **Chưa xác minh / tiếp theo:** Runtime Nav2 vẫn **NOT VERIFIED**. User cần mở `ros2 run mecanum_robot costmap_studio --map <map.yaml>` để duyệt trực quan; mọi áp dụng runtime/profile cần phép riêng + ADR mới.

## Cập nhật 2026-11-27 03:01 — Gỡ GUI Nav2 Route Tool (OpenCode)
- **Đã làm:** Xoá package `nav2_route_tool/`, entry point `--route-tool`, nút/handler Route Tool trong dashboard, 12 test riêng và 7 báo cáo chuyên đề. Canvas `RouteMapView` được chuyển sang `mecanum_robot/dashboard_map/` để dashboard chính vẫn hiển thị map và gửi goal; `RouteGraphDialog` không còn được import/re-export. Dọn stale package trong `install/` và `build/lib/` sau build. Thông báo DDS trong script gốc `app.py` cũng đổi từ “trong Route Tool” sang “trong dashboard”. ADR-066 ghi nhận quyết định; các ADR trước giữ nguyên làm lịch sử.
- **Giữ lại:** runtime Nav2/launch/`nav2_params.yaml` (hash `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`), plugin `nav2_virtual_layer`, `nav2_virtual.py`, `costmap_profile_loader.py`, `map_cleanup/normalizer`, `costmap_preview.py` (preset k=3.0 vẫn còn nhưng không còn GUI để chọn), mọi backup.
- **Số đo:** `py_compile` PASS; FULL `src/mecanum_robot/test` **567 passed, 2 skipped** (10.40 s, `QT_QPA_PLATFORM=offscreen` sau `source install/setup.bash`); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối.
- **An toàn:** Backup `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261127_removed_gui/` (gồm `stale_install/`, `stale_build/`). Không còn tiến trình `dashboard --route-tool`; không goal/`cmd_vel`, không restart AMCL/Nav2, không ghi đè `~/maps`, không git reset/clean, không commit/push.
- **Chưa xác minh / tiếp theo:** Runtime Nav2 vẫn **NOT VERIFIED**. Chờ user đưa kế hoạch mới; mọi khôi phục Route Tool hoặc đổi runtime cần ADR riêng và khôi phục từ backup.

## Cập nhật 2026-11-27 02:45 — Preset Global Inflation k=3.0 cho Route Tool (OpenCode)
- **Đã làm:** Thêm preset `Bảo thủ (Robot & Chisel, k=3.0)` vào `costmap_preview.COSTMAP_PRESETS`: `inscribed=0.14 m`, `inflation=0.34 m`, `cost_scaling_factor=3.0`. Đổi UI Costmap thành `Inflation Layer — global costmap (toàn cục) / ảo (offline)` với label/tooltip tiếng Việt; preset được ghi vào profile và luôn available sau khi nạp profile.
- **Nguồn/nhận định:** Bài Robot & Chisel Navigation in ROS2 dùng `cost_scaling_factor=3.0`, `robot_radius=0.2413` cho **local** costmap UBR-1. Theo user chốt: lấy `k=3.0`, giữ `inflation=0.34` và `robot=0.14` của dự án; chỉ áp offline preview/profile.
- **Số đo:** `py_compile` PASS; targeted **6 passed** (gồm click combo trên widget offscreen); subset **41 passed**; FULL **637 passed, 6 skipped** (29.00 s, sau `source install/setup.bash`); `colcon build --packages-select mecanum_robot` **0 failed**; `tools/docs_check.sh` chạy ở bước cuối. Hash `nav2_params.yaml` vẫn `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`.
- **An toàn:** Backup `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261127_global_inflation_k3/`; không git reset/clean, không commit/push, không ghi đè `~/maps`, không goal/`cmd_vel`, không restart AMCL/Nav2. Không mở GUI khi chưa có yêu cầu duyệt trực quan.
- **Chưa xác minh / tiếp theo:** Runtime Nav2 global costmap vẫn **NOT VERIFIED** và vẫn dùng `k=10.0`. Muốn runtime theo `k=3.0` cần xin phép riêng + ADR; hiện chỉ kiểm chứng offline preview/profile.

## Cập nhật 2026-11-27 02:17 — Hoàn tác nâng cấp A–E, trở về baseline 2026-11-26 (OpenCode)
- **Lý do:** User xác nhận bản nâng cấp A–E vừa triển khai “sai hoàn toàn những gì tôi yêu cầu”. Mình dừng GUI đang mở, không tranh luận, và khôi phục code/docs về trạng thái trước nâng cấp.
- **Đã khôi phục:** 15 file từ `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261127_upgrade/`; thêm `test_costmap_preview.py`, `test_costmap_visual.py` (backup `20261125_src/tests_backup`) và `test_route_tool_function_fix.py` (backup `20261126_rnd_clean_normalize`). Xoá `test_route_tool_upgrade_20261127.py`. ADR-065, entry CHANGELOG/STATUS cũ và 6 ảnh/báo cáo A–E không còn trong repo/Downloads; bản sai được lưu ở `/home/minhquan/NAV2_ROUTE_TOOL_UPGRADE_UNDONE_20261127_0215/`.
- **Số đo sau revert:** `py_compile` PASS; FULL **631 passed, 6 skipped** (19.82 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` **PASS**.
- **An toàn:** Không git reset/clean, không ghi đè `~/maps`, không commit/push, không goal/`cmd_vel`, không restart AMCL/Nav2. Không còn tiến trình Route Tool nào chạy.
- **Blocker / việc tiếp theo:** **Chờ user cung cấp lại spec đúng hoặc ảnh chuẩn cho A–E.** Không tự ý làm lại theo bảng màu/ADR-065 đã bị từ chối. Khi có spec, bắt đầu từ baseline hiện tại.

## Cập nhật 2026-11-26 23:33 — Sửa nút Hoàn tác/Làm lại Route Tool (OpenCode)
- **Bằng chứng:** script offscreen bấm `LÀM SẠCH BẢN ĐỒ` xong `undo stack=1`, nhưng `header_undo_btn.isEnabled()=False`; `.click()` không gọi handler, trong khi gọi trực tiếp handler thì undo đúng. Nguyên nhân `_refresh_route_header()` (chỗ set enabled cho 2 nút) không chạy sau `map_edited`.
- **Đã sửa:** `_on_working_map_edited()` gọi `_refresh_route_header()` sau mọi thay đổi working map, kể cả Undo/Redo; `clean source` được reset đúng theo trạng thái hiện tại. Thêm test click thật vào `header_undo_btn`/`header_redo_btn`.
- **Số đo:** `py_compile` PASS; targeted **7 passed**; FULL **631 passed, 6 skipped** (18.82 s); `colcon build --packages-select mecanum_robot` **0 failed**; `tools/docs_check.sh` PASS.
- **GUI:** GUI cũ `7131`/`7135`/`7157` đã đóng; hiện mở đúng một cửa sổ `NAV2 ROUTE TOOL` 1280×800: ros2 `8239`, dashboard `8262`; log `/tmp/opencode/nav2_route_tool_undo_redo_gui.log` không traceback. Không bật Navigation/RViz/goal/`cmd_vel`, không restart AMCL/Nav2; không commit/push.
- **Việc tiếp theo:** user bấm Clean → Hoàn tác → Làm lại trên GUI đang mở để duyệt trực quan. Runtime Nav2/green path trong RViz vẫn **NOT VERIFIED**, nằm ngoài phạm vi.

## Cập nhật 2026-11-25 23:30 — Sửa traceback normalize GUI (OpenCode)
- **Bằng chứng:** GUI tinh giản `9102`/`9119`/`9120` đã đóng; log `/tmp/opencode/nav2_route_tool_simplified_gui.log` có 2 traceback khi user bấm `CHUẨN HÓA BẢN ĐỒ 2D` trên `room_map_normalized_4x.yaml`. Backend `map_normalizer.py` từ chối đúng (map đã normalized); lỗi do UI không bắt `ValueError`.
- **Đã sửa:** `_normalize_map_from_quick_action()` báo “đã là bản chuẩn hóa / không chuẩn hóa được” trên status bar + `cleanup_report`; không traceback, không modal ẩn. Thêm 1 test click với backend giả lỗi.
- **Số đo:** `py_compile` PASS; targeted **47 passed**; FULL `src/mecanum_robot/test` **616 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**.
- **GUI:** GUI cũ `9102`/`9119`/`9120` đã đóng (log có traceback). Hiện mở đúng **một** cửa sổ Route Tool đã fix: wrapper `10504`, ros2 `10521`, dashboard `10522`. Screenshot `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_SIMPLIFIED_FIXED_1280x800.png` (69K); log `/tmp/opencode/nav2_route_tool_simplified_fixed_gui.log` chỉ có cảnh báo `vblank_mode` + dòng screenshot, **không traceback**. Assistant không tự đọc nội dung PNG — chờ user duyệt. Runtime Nav2 vẫn **NOT VERIFIED**; không commit/push.

## Cập nhật 2026-11-25 23:24 — Route Tool tinh giản 4 khu vực (ADR-062, OpenCode)
- **Đã làm:** Route Tool giờ chỉ có đúng 4 mục `CHỈNH SỬA BẢN ĐỒ`, `VÙNG CẤM & VÙNG TRÁNH`, `BẢN ĐỒ CHI PHÍ`, `HƯỚNG DẪN`, mở đầu ở mục 1. Canvas dùng chung; Virtual vẽ/sửa trên canvas; costmap preview + toggle lớp + 2 tab; User Guide 6 bước; một nút `LƯU BẢN ĐỒ` với trạng thái `Đã lưu`/`Chưa lưu`/`Lưu chưa đầy đủ`. Ẩn (giữ backend/API) Route/GeoJSON/DDS/AI/Autotune/Apply/Runtime/menu thừa. Không đụng dashboard/RViz/launch/topics/Nav2/BT/URDF/TF/EKF/motor/gateway/model/key. Backup: `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261125_cleanup/simplify_pre/`.
- **Số đo:** `py_compile` PASS; targeted **46 passed**; FULL `src/mecanum_robot/test` **615 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `UiLagProbe` p95 < 120 ms ở 1280×800 và 1024×768; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**.
- **GUI:** GUI HMI v2 cũ (`3609`/`3626`/`3627`) đã không còn chạy; hiện mở đúng **một** cửa sổ Route Tool tinh giản: wrapper `9102`, ros2 `9119`, dashboard `9120`. Screenshot `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_SIMPLIFIED_1280x800.png` (70K); kiểm tra co giãn 1024×768 bằng offscreen test (không tràn). Log `/tmp/opencode/nav2_route_tool_simplified_gui.log` chỉ có cảnh báo `vblank_mode` vô hại + dòng screenshot, không traceback. Assistant không tự đọc nội dung PNG — chờ user duyệt trực quan.
- **Còn lại:** runtime Nav2 (`/map`, lifecycle ACTIVE, `/plan` green, forbidden `254` chặn planner, tick-rate, Pi throttled) vẫn **NOT VERIFIED** theo giới hạn prompt. Yêu cầu “Global Planner path màu Green trong RViz” bảo lưu, chờ phạm vi/runtime riêng. Không commit/push. Việc tiếp theo: user xem GUI và duyệt hoặc yêu cầu chỉnh tiếp.

## Cập nhật 2026-11-25 22:24 — Route Tool HMI v2 ISA-101 sáng/card (OpenCode)
- **Đã làm (ADR-061):** đổi bố cục Route Tool thật — header 56 px + chip, rail icon 104 px, CommandBar card, `AdvancedDrawer` ẩn mặc định, canvas card, route slide-over ẩn, inspector 220–260 px, status chip; 5 trang phụ dùng `PageHeader` + card. Thêm `nav2_route_tool/theme.py` (chỉ `dialog.setStyleSheet`, không app-wide) và `nav2_route_tool/widgets/hmi.py` (`Card`, `PageHeader`, `AdvancedDrawer`, `StatusChip`, `HmiIcons`, `icon_button`) — module thật, không package rỗng. Giữ attribute/signal/object name, entry point, Save/Apply tách riêng; không đụng dashboard/RViz/Nav2/backend/launch/topics/BT.
- **Số đo:** `py_compile` PASS; targeted **42 passed, 4 skipped**; FULL `src/mecanum_robot/test` **604 passed, 6 skipped** (thêm 5 test HMI v2); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; import bản cài trả `RouteGraphDialog`, `RouteMapView`, `install_route_tool_theme` + 22 `<h3>` guide. `UiLagProbe` offscreen p95 < 120 ms; `tools/docs_check.sh` 0 lỗi/0 cảnh báo. Backup trước sửa: `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261125_cleanup/main_window_before_hmi_v2.py`.
- **GUI:** GUI cũ (`16060`/`16061`) đã không còn chạy; hiện mở đúng **một** cửa sổ Route Tool mới: wrapper `3609`, ros2 `3626`, dashboard `3627`. Screenshot thị giác: `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_HMI_V2_1280x800.png` (1280×800, 67K) và `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_HMI_V2_1024x768.png` (1024×768, 65K, capture offscreen riêng để kiểm tra co giãn). Log `/tmp/opencode/nav2_route_tool_hmi_v2_gui.log` chỉ có cảnh báo `vblank_mode` vô hại + dòng screenshot; không traceback. Assistant không tự đọc nội dung PNG — chờ user duyệt.
- **Còn lại:** runtime Nav2 (`/map`, lifecycle ACTIVE, `/plan` green, forbidden `254` chặn planner, tick-rate, Pi throttled) vẫn **NOT VERIFIED** theo đúng giới hạn prompt. Không commit/push, không đổi gateway/OpenCode config. Việc tiếp theo: user xem 2 ảnh và duyệt hoặc yêu cầu chỉnh tiếp.

## Cập nhật 2026-11-25 20:25 — Hoàn tất tách module Route Tool (OpenCode)
- **Đã làm:** tách `nav2_route_tool/main_window.py` thành `common.py` (import/helper/probe dùng chung, một bản), `map_view.py` (`RouteMapView`), `help/user_guide.py` (22 mục) và `main_window.py` (`RouteGraphDialog` + delegate guide). `__init__.py` re-export public API. `dashboard.py`/`app.py` giữ nguyên entry point.
- **Dọn artifact:** xóa 6 package rỗng stale trong `install/.../nav2_route_tool/` (`costmap`, `history`, `map_workspace`, `map_editing`, `virtual_layer`, `widgets`) kèm `__pycache__` của chúng. Không xóa wholesale `build/`/`install/`/`log/`.
- **Số đo:** `py_compile` PASS; targeted **37 passed, 4 skipped**; FULL `src/mecanum_robot/test` **599 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; import bản cài trả `RouteGraphDialog`, `RouteMapView`, `user_guide_html()` với 22 `<h3>`; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**. Lệnh test ưu tiên source như các entry trước.
- **GUI:** PID `14552`/`14553` đã đóng; hiện mở đúng một cửa sổ mới wrapper `16060`, dashboard `16061`; screenshot `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_FINAL_UI.png` (112K), log `/tmp/opencode/nav2_route_tool_split_gui.log` không traceback. Không bật Navigation/gửi goal/điều khiển robot.
- **Còn lại:** runtime Nav2 (`/map`, lifecycle ACTIVE, `/plan` green, forbidden 254 chặn planner, tick-rate, Pi throttled) vẫn **NOT VERIFIED** theo đúng giới hạn prompt. Không commit/push, không đổi gateway/OpenCode config.

## Cập nhật 2026-11-25 20:18 — Dọn legacy thật + User Guide 22 mục + GUI cuối (OpenCode)
- **Bằng chứng audit:** 3 script patch (`dashboard.py.patch.py`, `dashboard_patch.py`, `dashboard_patch2.py`) nằm trong package source nhưng **không có runtime import** (chỉ docs/SOURCES.txt nhắc); 3 file `.pyc` stale; 3 bản copy `build/lib`; 8 `__init__.py` 0 byte; User Guide cũ chỉ 20 mục; 3 file `.bak` nằm trong package source dù không ai import.
- **Đã làm:** backup đích danh tại `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261125_cleanup/` (git status, patch scripts, SOURCES.txt, main_window.py trước sửa, danh sách file, 3 `.bak`); xóa patch scripts + pyc + build copies + 3 dòng SOURCES.txt; xóa 8 package rỗng bằng `find -delete`/`rmdir` từng thư mục; `nav2_route_tool/__init__.py` có docstring; viết lại `_user_guide_html()` thành đúng 22 heading 1..22; thêm `test/test_route_tool_user_guide.py`; cập nhật manifest/report.
- **Số đo:** `py_compile` PASS; targeted **36 passed, 4 skipped**; FULL `src/mecanum_robot/test` **599 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; GUI cuối có screenshot `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_FINAL_UI.png` (112K), log `/tmp/opencode/nav2_route_tool_final_gui.log` không traceback/import error. Chạy pytest ưu tiên source: `source /opt/ros/humble/setup.bash && source install/setup.bash && export PYTHONPATH=$PWD/src/mecanum_robot:$PYTHONPATH && QT_QPA_PLATFORM=offscreen python3 -m pytest src/mecanum_robot/test -q`.
- **Kiểm tra xung đột:** grep runtime không còn `dashboard_patch`/`dashboard.py.patch`; source đang chạy chỉ có `class RouteMapView`/`RouteGraphDialog` trong `nav2_route_tool/main_window.py`. Các `.bak` cũ đã chuyển ra backup ngoài package (không xóa); `config/nav2_params.yaml.bak` giữ nguyên.
- **GUI:** PID cũ `12862`/`12863` đã đóng; hiện mở đúng một cửa sổ mới wrapper `14552`, dashboard `14553` với map `/home/minhquan/maps/room_map_normalized_4x.yaml`. Không bật Navigation, không gửi goal, không điều khiển robot.
- **Cần user verify runtime:** trên GUI đang mở kiểm tra 8 nhóm navigation + User Guide 22 mục + LƯU/PARTIAL + Apply/Reload có chủ đích; runtime Nav2 (`/map`, ACTIVE, `/plan` green, forbidden 254 chặn planner, tick-rate, Pi throttled) vẫn **NOT VERIFIED**.
- **Chưa làm / PARTIAL:** không tách tiếp `main_window.py` thành module con; không commit/push; không xóa wholesale build/install/log; không đổi gateway/OpenCode config.

## Cập nhật 2026-11-25 20:02 — Route Tool chính thức thay implementation cũ trong dashboard (OpenCode)
- **Bằng chứng:** audit class boundaries此前 `dashboard.py` chứa `RouteMapView` (~355) và `RouteGraphDialog` (~1292); `app.py:~559` import Route Tool từ `.dashboard`; `build/lib/.../dashboard.py` vẫn là bản copy cũ. Không có active claim khác trong `docs/CLAIMS.md`.
- **Đã sửa:** UI Route Tool chuyển sang `src/mecanum_robot/mecanum_robot/nav2_route_tool/main_window.py` (implementation duy nhất); `dashboard.py` chỉ re-export `RouteGraphDialog`/`RouteMapView`/`rviz_window_geometry`; `app.py --route-tool` import trực tiếp module mới; relative import được đổi sang `mecanum_robot.*`; test source-level trỏ module mới hoặc kiểm re-export/Dashboard. Không xoá map/YAML/PGM/backup/launch/plugin/backend; không đụng URDF/TF/EKF/motor/topics/Navigation.
- **Số đo:** `py_compile` PASS; targeted **34 passed, 4 skipped**; FULL `src/mecanum_robot/test` **598 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; smoke offscreen bằng bản cài có screenshot `/tmp/opencode/nav2_route_tool_replacement_smoke.png` (120K), log `[app.py] Route Tool screenshot: ...`, không traceback (exit 124 do timeout giữ cửa sổ); `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**. Chạy pytest phải ưu tiên source: `source /opt/ros/humble/setup.bash && source install/setup.bash && export PYTHONPATH=$PWD/src/mecanum_robot:$PYTHONPATH && QT_QPA_PLATFORM=offscreen python3 -m pytest src/mecanum_robot/test -q`.
- **Tài liệu mới:** `docs/NAV2_ROUTE_TOOL_LEGACY_REMOVAL_MANIFEST.md` (audit dependency + DELETE/MIGRATE/KEEP) và `docs/NAV2_ROUTE_TOOL_REPLACEMENT_REPORT.md` (10 bước INSPECT→LAUNCH, classification theo `IMPLEMENTED/PARTIAL/NOT VERIFIED`). Backup ngoài package: `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261125_src/`; copy implementation mới: `/home/minhquan/.route_tool_backup_20261125/main_window_new_official.py`.
- **GUI:** PID cũ `8565` đã không còn chạy. Đã mở lại đúng **một** dashboard bằng implementation mới: wrapper `12862`, dashboard `12863`; screenshot `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_OFFICIAL_UI.png` (112K), log `/tmp/opencode/nav2_route_tool_official_gui.log` không traceback/import error (chỉ cảnh báo `vblank_mode` vô hại). Không giữ process smoke `timeout 12` nào khác.
- **Cần user verify runtime:** trên GUI đang mở → Route Tool hiện HMI mới → bấm LƯU (disk-only) → Apply/Reload Nav2 khi có chủ đích → log map_server đúng map, Nav2 ACTIVE, `/plan` green, vùng cấm 254 chặn planner. Chưa tự bật Navigation/gửi goal/điều khiển robot.
- **Chưa làm / PARTIAL:** chưa tách tiếp `main_window.py` thành các module con dù skeleton thư mục đã có; runtime end-to-end vẫn **NOT VERIFIED**. Không commit/push, không xoá cache/build wholesale, không đổi gateway/OpenCode config.

## Cập nhật 2026-11-25 01:15 — Nav2/EKF hết quá tải nhịp realtime (OpenCode)
- **Bằng chứng:** log 01:07 user xác nhận `lifecycle_manager_navigation: Managed nodes are active`, `bt_navigator: Begin navigating from (0.35,-0.03) to (2.65,1.08)`, `controller_server: Received a goal` — nghĩa là map/lifecycle/profile 00:29 + 00:40 đã ĐẠT. Còn lại `BehaviorTreeEngine: tick rate 50.00 exceeded` (nhiều lần/0.1 s), `controller_server: Control loop missed 10.0000Hz`, `ekf_node: Failed to meet update rate` 0.051–0.078 s.
- **Đã sửa:** `nav2_params.yaml`: `bt_loop_duration` 20 → 40 ms (25 Hz), MPPI `batch_size` 1000 → 500; giữ `controller_frequency: 10.0` theo ADR-041, giữ `model_dt=0.1`/`time_steps=20`/9 critic/`vx_max=0.25`/`vy_max=0.18`/`wz_max=1.1`/`collision_margin_distance=0.03`/`critical_weight=10.0` (ADR-025/044). `ekf.yaml`: `frequency` 20 → 10 Hz, `print_diagnostics: false`; giữ `predict_to_current_time: true`, `sensor_timeout: 0.25`, `two_d_mode: true`. Sửa 2 doc cũ còn ghi EKF 20 Hz (`docs/PROJECT_STATE_AND_RECOVERY.md`, `docs/PLAN_CAMERA_LIDAR_AI.md`). Không đụng limits/tốc độ/arbiter/watchdog, không ADR mới, không commit/push, không xoá map/backup.
- **Số đo:** `py_compile` + YAML parse PASS; targeted **18 passed**; FULL **590 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; bản cài có `bt_loop_duration: 40`, `batch_size: 500`, `frequency: 10.0`, `print_diagnostics: false`; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**. Pytest ưu tiên source: `source /opt/ros/humble/setup.bash && source install/setup.bash && export PYTHONPATH=$PWD/src/mecanum_robot:$PYTHONPATH && QT_QPA_PLATFORM=offscreen python3 -m pytest src/mecanum_robot/test -q`.
- **Cần user verify runtime:** restart `./run_robot.sh --stop && ./run_robot.sh --lite --skip-build` → bật AMCL/Nav2 → gửi goal. Kỳ vọng log không còn `tick rate 50.00 exceeded`, `Control loop missed 10Hz`, `EKF Failed to meet update rate`. Nếu vẫn miss: đo riêng CPU/DDS/`/scan/local` rồi mới đề xuất ADR hạ controller 5 Hz — không tự đổi.
- **Không làm:** không commit/push, không xoá map/backup, không viết ADR mới.

## Cập nhật 2026-11-25 00:40 — Localization lên ACTIVE; map mặc định theo meta (OpenCode)
- **Bằng chứng:** log 00:35 `map_io`: load `/home/minhquan/maps/room_map_normalized_4x.pgm` 420×332 @0.0125 ⇒ map/profile 00:29 đã đúng. Nhưng `map_server/change_state` (`1795541659.894`) và `amcl/change_state` (`1795541693.748`) đều timeout 5 s ⇒ lifecycle abort ⇒ `/map` không publish, RViz trống. AMCL cũng drop scan `timestamp earlier than all data in transform cache` (trễ ~1.1 s > tolerance 1.0).
- **Đã sửa:** thêm `localization_stack.launch.py` (copy tối giản stack Humble, giữ node list/remap) với `bond_timeout=15s`, `service_timeout=10s`; `localization.launch.py` dùng stack này và lấy map mặc định từ `virtual_layer_meta.json` (fallback occupancy map mới nhất, lọc `is_occupancy_map_yaml`) — `--show-args` giờ trỏ `room_map_normalized_4x.yaml`, không còn `_virtual_forms.yaml`/`_preclean.yaml`. AMCL `transform_tolerance` 1.0 → 2.0. Không đổi RViz queue, tốc độ hay safety.
- **Số đo:** `py_compile` PASS; targeted **14 passed**; FULL **586 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; `ros2 launch mecanum_robot localization.launch.py --show-args` PASS; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**. Pytest ưu tiên source: `source /opt/ros/humble/setup.bash && source install/setup.bash && export PYTHONPATH=$PWD/src/mecanum_robot:$PYTHONPATH && QT_QPA_PLATFORM=offscreen python3 -m pytest src/mecanum_robot/test -q`.
- **Cần user verify runtime:** restart app (`./run_robot.sh --stop && ./run_robot.sh --lite --skip-build`) → bật AMCL: log không còn `change_state timeout`, `/map` lên, RViz hiện đúng bản 4x → bật Nav2: không còn bond timeout, `navigate_to_pose` có sẵn. Nếu laser vẫn drop, đo riêng độ trễ `/scan/local` vs TF trước khi chỉnh queue/tần số.
- **Không làm:** không commit/push, không xoá map/backup, không ADR mới.

## Cập nhật 2026-11-25 00:29 — LƯU áp dụng thẳng profile vào Nav2; sửa lifecycle abort (OpenCode)
- **Bằng chứng mới:** user chỉnh chi phí ảo/static+inflation rồi báo Nav2 costmap vẫn không khớp bản đã sửa; log `1795540564.077` collision_monitor bond timeout 4.00s, `1795540564.994` smoother `change_state` timeout, `1795540589`/`1795540602` `navigate_to_pose action server is not available`. Ảnh user gửi **không đọc được** (model không nhận image input) ⇒ chẩn đoán bằng log/code, không đoán theo ảnh.
- **Nguyên nhân:** `LƯU` (`dashboard.py:4145`) gọi `save_map()` → `_write_costmap_profile()` nhưng không gọi `save_costmap_params()`; checkbox/nút Apply mặc định TẮT và `_start_launch()` không truyền `costmap_profile`. Thêm nữa `_write_costmap_profile()` ghi preset auto-recommend (`Gọn (mặc định)`), **không ghi số spinbox user chọn**. Nav2 chưa ACTIVE vì lifecycle manager mặc định dùng `bond_timeout=4s`/`service_timeout=5s` trong khi DDS tunnel + CPU đang ép.
- **Đã sửa:** `LƯU` ghi profile `preset_selected: Custom` với đúng 3 inflation + scaling + inscribed + footprint từ UI; `publish_forms()` lưu thêm `costmap_profile` vào `virtual_layer_meta.json`; `_start_launch("navigation")` luôn truyền `costmap_profile:=…`; loader merge vào global/local/MPPI/preview (có footprint). Bỏ checkbox **Apply**, nút **Lưu profile / Apply** và `QFileDialog` Save As của normalization preview. Thêm `navigation_stack.launch.py` (copy tối giản stack Humble, giữ node list/remapping) với `bond_timeout=15s`, `service_timeout=10s`; dùng cho cả navigation manager và collision manager. Không ghi `nav2_params.yaml`, không gọi runtime, không chọn bản lưu.
- **Số đo:** `py_compile` PASS; targeted **26 passed**; FULL `src/mecanum_robot/test` **585 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; `ros2 launch mecanum_robot navigation.launch.py --show-args` PASS; bản cài chứa đúng chuỗi mới; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**. Chạy pytest phải ưu tiên source: `source /opt/ros/humble/setup.bash && source install/setup.bash && export PYTHONPATH=$PWD/src/mecanum_robot:$PYTHONPATH && QT_QPA_PLATFORM=offscreen python3 -m pytest src/mecanum_robot/test -q`.
- **Cần user verify runtime:** `./run_robot.sh --stop && ./run_robot.sh --lite --skip-build` → Route Tool không còn Apply/Save As → chỉnh thông số → bấm **LƯU** → bật AMCL/Nav2. Kiểm tra profile có `preset_selected: Custom` và giá trị đúng, log lifecycle không còn bond timeout, RViz costmap khớp map đã lưu, `navigate_to_pose` có sẵn.
- **Không làm:** không commit/push, không xoá map/backup, không đụng limits/tốc độ/safety, không viết ADR mới (timeout khởi động không đổi cơ chế an toàn). Nếu vẫn timeout thì đo DDS/CPU riêng.

## Cập nhật 2026-11-25 00:11 — Bỏ runtime Route Tool; LƯU xong bật AMCL/Nav2 ra đúng map (OpenCode)
- **Bằng chứng mới:** sau khi user chỉnh lúc 23:57–23:59, `room_map_normalized_4x_preclean.pgm` đổi lúc 23:59, `virtual_layer_meta.json` ghi `_preclean` lúc 00:00:34, và log `map_server_28360_1795539659540.log` 00:01 load `/home/minhquan/maps/room_map_normalized_4x_preclean.yaml` (420×332 @0.0125). Bản `room_map_normalized_4x` vẫn là nội dung cũ ⇒ RViz hiện map không khớp bản vừa chỉnh.
- **Nguyên nhân:** bản fix 23:50 chỉ sửa `RouteGraphDialog` giữ `self.map_yaml` do dashboard truyền. Dashboard khởi động lại gọi `refresh_saved_maps()` không preferred; `map_files.py:121` ưu tiên `_normalized_4x_preclean` ⇒ combo chính chọn preclean ⇒ Route Tool mở preclean ⇒ `LƯU` ghi preclean. Không phải lỗi `map_server`.
- **Đã sửa:** bỏ nút **Áp dụng cho Nav2**, handler `_apply_virtual_nav2`, tooltip/service `reload_shapes` và các status "runtime" khỏi Route Tool. `LƯU` vẫn gọi `_save_virtual_local_core()` ⇒ tự ghi forms cạnh map + bản copy ổn định + `virtual_layer_meta.json`. Thông báo `save_local` đổi thành "Có hiệu lực khi bật lại AMCL/Nav2". Dashboard thêm `_preferred_saved_map_path()` (đọc meta, fallback `normalized_4x` mới nhất, bỏ `_preclean`) dùng lúc khởi động; `refresh_saved_maps()` giữ đúng file đang chọn khi bấm "Tải lại".
- **Đã migrate:** copy PGM 23:59 từ `_preclean` sang `room_map_normalized_4x.pgm` (md5 `1c5b4f78…` giống hệt), backup đích suffix `.bak-20261125_0006`; rewrite costmap profile/forms/meta sang tên bản 4x, giữ preset `Gọn (mặc định)`. File `_preclean` và mọi backup giữ nguyên.
- **Số đo:** `py_compile` PASS; targeted **22 passed**; FULL `src/mecanum_robot/test` **582 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; smoke bằng bản cài: `preferred`, `combo`, `after reload` đều `room_map_normalized_4x.yaml`. Chạy pytest phải ưu tiên source: `source /opt/ros/humble/setup.bash && source install/setup.bash && export PYTHONPATH=$PWD/src/mecanum_robot:$PYTHONPATH && QT_QPA_PLATFORM=offscreen python3 -m pytest src/mecanum_robot/test -q`; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**.
- **Cần user verify runtime:** `./run_robot.sh --stop && ./run_robot.sh --lite --skip-build` → combo đã hiện `room_map_normalized_4x.yaml` từ lúc mở app (không cần chọn tay) → chỉnh thông số như ảnh → bấm **LƯU** → bật AMCL+Nav2 → log `map_server` phải load `room_map_normalized_4x.yaml`, RViz hiện đúng bản vừa chỉnh.
- **Không làm:** không commit/push, không xoá map/backup, không đụng limits/tốc độ/safety, không viết ADR mới. Nhóm CPU/TF/scan và path visualization vẫn chờ ADR/số đo riêng.

## Cập nhật 2026-11-24 23:50 — Route Tool giữ đúng map đang mở, migrate ảnh 23:00 (OpenCode)
- **Bằng chứng runtime mới:** log `map_server` tải `/home/minhquan/maps/room_map_normalized_4x_preclean.yaml`; `virtual_layer_meta.json` (23:00:28) và `start_poses.json` (23:01:04) đều mang key `_preclean`. `room_map_normalized_4x_preclean.pgm` bị ghi lúc 23:00, `room_map_normalized_4x.pgm` vẫn 16:03 và hai ảnh khác nội dung.
- **Nguyên nhân thật:** `RouteGraphDialog.refresh_saved_map_list()` gọi `list_logical_maps()` không `preferred_path` ⇒ combo nội bộ Route Tool tự chọn `_preclean` dù dashboard mở map khác. `LƯU` ghi tại `self.map_yaml` = preclean rồi emit path đó; dashboard `refresh_saved_maps(exact=True)` chọn đúng cái nó nhận. Fix: truyền `preferred_path=self.map_yaml` và `findData(current)` trước fallback.
- **Đã migrate:** copy PGM 23:00 sang `room_map_normalized_4x.pgm` (byte-identical), backup đích với suffix `.bak-20261124_2300migrate`. Costmap profile rewrite `map_yaml/map_pgm` + sha256, giữ preset `Giống tác giả`; virtual forms đổi header sang bản 4x. Metadata `virtual_layer_meta.json` trỏ bản 4x, `start_poses.json` thêm key `room_map_normalized_4x`. File `_preclean` và mọi backup giữ nguyên.
- **Số đo:** `py_compile` PASS; targeted `test_route_tool_layout.py` **11 passed**; FULL `src/mecanum_robot/test` **581 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; bản cài có dòng `preferred_path=self.map_yaml`. Kiểm chứng bằng bản cài với map thật: mở `room_map_normalized_4x.yaml` ⇒ combo nội bộ `room_map_normalized_4x.yaml`; mở `room_map.yaml` ⇒ combo `room_map.yaml` (không nhảy `_preclean`). Chạy pytest phải ưu tiên source: `source /opt/ros/humble/setup.bash && source install/setup.bash && export PYTHONPATH=$PWD/src/mecanum_robot:$PYTHONPATH && QT_QPA_PLATFORM=offscreen python3 -m pytest src/mecanum_robot/test -q` — nếu không, test import bản `install/` cũ sẽ fail 1 case; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**.
- **Cần user verify runtime:** chạy app bản build mới → chọn map `room_map.yaml` hoặc `room_map_normalized_4x.yaml` trong combo dashboard → mở Route Tool (combo nội bộ phải hiện đúng tên đó, KHÔNG `_preclean`) → bấm `LƯU` → combo `Bản đồ dùng cho AMCL + Nav2` và log `map_server` đều là `room_map_normalized_4x.yaml`. Lưu ý: combo dashboard lúc khởi động vẫn dùng ưu tiên cũ `_preclean` nếu chưa chọn tay — chưa đổi hành vi startup trong lượt này.
- **Không làm:** không đụng limits/tốc độ/safety (`nav_min_wheel_rpm`, PWM floor, collision monitor), không viết ADR mới, không commit/push, không xoá map/backup. Các vấn đề CPU/TF/scan (`EKF Failed to meet update rate`, `/scan/local` stale, AMCL drop scan) và path visualization (`/local_plan` do `visualize: false`) vẫn là nhóm tiếp theo, chưa sửa.

## Cập nhật 2026-11-24 23:25 — Route Tool tối giản, lưu xong nạp đúng map (OpenCode)
- **Lỗi user báo lại:** mở `room_map.yaml`, chỉnh Route Tool rồi bấm `LƯU TẤT CẢ`, nhưng RViz/Nav2 không thấy map đổi. Nguyên nhân: `save_map()` ghi `room_map_normalized_4x.yaml`, rồi `on_route_map_saved()` resolve lại theo base `room_map`; `map_files.py` ưu tiên `room_map_normalized_4x_preclean.yaml` ⇒ AMCL nạp bản cũ.
- **Đã sửa:** `resolve_logical_map_path()`/`list_logical_maps()` nhận `preferred_path`; `refresh_saved_maps(..., exact=True)` dùng sau save/select map (và sau SLAM save) ⇒ combo trỏ đúng file vừa ghi. Sửa luôn lỗi ẩn `map_combo or amcl_map_combo`: `QComboBox` rỗng có `bool()=False` nên hàm trả về sớm, danh sách map không nạp lúc khởi động. Nút chính đổi thành `LƯU`; lưu riêng + Virtual Editor gộp vào `Nâng cao ▾`; bỏ modal thông báo sau save (nghi ngờ gây cảm giác đơ Qt). Thêm `⛔ Vẽ vùng cấm` trên toolbar Route Tool: tự chọn polygon kín cost 254, vẽ trên canvas, ghi chung bằng `LƯU`. Ẩn 3 ô `Tịnh tiến XY / Đi ngang / Quay tại chỗ`, giữ field nội bộ đọc từ `robot.yaml` nhưng ngắt connect ghi limits Nav2.
- **Số đo:** `py_compile` PASS; targeted map/layout **16 passed**; FULL `src/mecanum_robot/test` **580 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; `tools/docs_check.sh`: **0 lỗi, 0 cảnh báo**.
- **Cần user verify runtime:** `./run_robot.sh --stop && ./run_robot.sh --lite --skip-build` → mở `room_map.yaml` → bấm `LƯU` → combo `Bản đồ dùng cho AMCL + Nav2` phải hiện `room_map_normalized_4x.yaml` (KHÔNG phải `_preclean`) → bật AMCL/Nav2, xác nhận RViz đổi map. Chưa tự nghiệm thu AMCL/RViz; Pi vẫn `get_throttled=0x50005`. Không commit/push, không xoá map/backups.

## Cập nhật 2026-11-24 18:45 — Sửa workspace sai khi dashboard chạy từ `install/` (OpenCode)
- **Lỗi user gặp lại:** `thiếu profile FastDDS .../install/mecanum_robot/lib/tools/fastdds/laptop.xml`. Nguyên nhân: root launcher dùng `ros2 run` ⇒ package `app.py` là bản cài trong `install/mecanum_robot/lib/python3.10/site-packages/mecanum_robot/`; `parents[3]` trỏ `install/mecanum_robot/lib`. Dashboard con bị bỏ `FASTRTPS_DEFAULT_PROFILES_FILE`, nguy cơ mất Pi qua tunnel.
- **Đã sửa:** `resolve_workspace()` dùng chung trong `dds_health.py` (ưu tiên `MECANUM_WORKSPACE`, duyệt parents tìm repo root có `install/setup.bash` + `tools/fastdds/laptop.xml`); package `app.py` và `portproxy_check.py` không còn dùng `parents[3]`; root `app.py` export `MECANUM_WORKSPACE` xuống child; 3 probe Pi dùng `sanitized_dds_env()` (probe STM32 vẫn regular client).
- **Số đo:** targeted **18 passed**; FULL `src/mecanum_robot/test` **577 passed, 6 skipped**; build PASS. Import bản cài cho `WORKSPACE` = repo root và profile tồn tại; chạy thử `ros2 run mecanum_robot dashboard` 10 s **không còn dòng thiếu profile**.
- **Cần user chạy lại:** `./run_robot.sh --stop && ./run_robot.sh --lite --skip-build`, xác nhận dashboard thấy `ESP32/STM32`, `LiDAR`, `IMU` và không còn cảnh báo profile. Runtime AMCL/RViz vẫn **chưa tự nghiệm thu**; Pi vẫn `get_throttled=0x50005`. Không commit/push.

## Cập nhật 2026-11-24 18:10 — Hoàn thiện Route Tool / DDS / Nav2 config (OpenCode)
- **Đã làm:** một nút `LƯU TẤT CẢ` (map occupancy + normalized + virtual + route graph + costmap profile + destinations), individual saves trong `Lưu riêng ▾`; normalization idempotent + guardrail (`0.01 m/ô`, 2M ô, lọc derived map). Một combo chung `Bản đồ dùng cho AMCL + Nav2` hiện tên logic `room_map`, file thật là `room_map_normalized_4x_preclean.yaml` (`0.0125 m/ô`).
- **Đã sửa lỗi:**
  - `nav2_params.yaml` crash do block scalar ở top-level ⇒ `mecanum_costmap_preview` nằm dưới `ros__parameters` (có fallback reader/writer + test guard).
  - `global_costmap.inflation_radius` lệch `0.18` ⇒ đồng bộ `0.34` với local/MPPI/metadata (ADR-025/050).
  - `[XMLPARSER Error] realpath failed ... loadDefaultXMLFile` ⇒ Fast DDS C++ (RViz) nhận profile path không tồn tại; helper `sanitized_dds_env()` kiểm tra file trước khi spawn `rviz2`. Thử nghiệm có profile ⇒ hết lỗi; profile giả mất ⇒ tái hiện đúng lỗi.
  - `run_robot.sh`: `warn()` định nghĩa trước khi dùng; `--lite` tắt AI/YOLO/3D/mapping/person-slow.
  - Checkbox apply/ghi cấu hình mặc định TẮT; bỏ hộp thoại modal làm treo Route Tool/test.
- **Số đo kiểm chứng:** targeted config/map/DDS **27 passed**; targeted UI/route/costmap **59 passed, 1 skipped**; FULL `src/mecanum_robot/test` **574 passed, 6 skipped** (13.41 s, offscreen); `colcon build --packages-select mecanum_robot` PASS; `py_compile`/`bash -n` PASS; `tools/docs_check.sh` chạy sau khi xoá claim. Launch thử `desktop.launch.py` 10 s với env DDS thật: **không còn XMLPARSER**, không crash parser; lỗi GLX `Invalid parentWindowHandle` chỉ xuất hiện vì chạy `QT_QPA_PLATFORM=offscreen` trong lần kiểm, không phải lỗi cấu hình (WSLg thật dùng `stable_graphics_actions()`).
- **Chưa xác minh runtime (KHÔNG ghi PASS):** chưa tự khởi động stack robot/AMCL/Nav2, chưa nhìn RViz map display, chưa đo `/scan/local`, TF `odom → laser` hay lag UI trên robot thật. Cần user chạy `./run_robot.sh --lite --skip-build`, bật AMCL từ dashboard, rồi đối chiếu combo map/status.
- **Blocker phần cứng:** Pi vẫn `get_throttled=0x50005` (undervoltage/throttling) — cần nguồn 5 V/cáp/hub đúng + reboot, mục tiêu `0x0` trước khi nghiệm thu lag-free Nav2.
- **Không làm:** không commit/push; không xoá/ghi đè map hay backup; không đụng EKF/TF khi chưa có bằng chứng runtime.

## Cập nhật 2026-11-24 16:xx — Nav2 Route Tool Phase 2 (OpenCode)
- **Đã làm (offline):** Validation hình học chặt (`ValidationIssue`, `validate_geometry`, block save/apply/import invalid, `from_yaml_report`); C++ WKT thickness thống nhất default 0.05 m + helper `wkt_tags.hpp` + gtest 5/5; polygon mở hỗ trợ THICKNESS; normalization preview/Save As không ghi đè map gốc; costmap preview 5 chế độ offline gồm Inflation Contribution; dashboard thêm header OFFLINE/SAVED, cursor/pixel/cell/cost status; save costmap profile an toàn (profile file + xác nhận Apply nav2_params.yaml với .bak).
- **Kiểm chứng:** pytest targeted 76 passed, 1 skipped; colcon build `nav2_virtual_layer mecanum_robot` PASS; gtest `test_wkt_tags` 5/5; offscreen smoke/screenshots PASS. Report: `~/Downloads/NAV2_ROUTE_TOOL_PHASE2_REPORT.md`.
- **Chưa xác minh runtime:** plugin load/reload_shapes, `/global_costmap/costmap`, `/plan`, sensor/robot. **PARTIAL:** HMI redesign chưa full mọi panel; Nav2 config chưa có full Load/Restore/Compare UI; magnify/layer visibility/clearance analysis panel còn partial.


## Cập nhật 2026-11-23 15:55 — Sửa crash StopIteration khi launch (OpenCode)
- **Nguyên nhân gốc:** `src/mecanum_robot/mecanum_robot.egg-info/entry_points.txt` (tracked, cũ từ 2026-10-30) thiếu `costmap_visualizer`, `imu_timestamp_sync`, `labview_tcp_sender`, `mit_control_server`. Khi `PYTHONPATH` có `src/mecanum_robot` trước metadata install (đúng tình huống run_robot.sh/log user), wrapper easy-install trong `install/lib/mecanum_robot/*` không tìm thấy entry point ⇒ `StopIteration` exit 1; launch respawn gây flood log; `imu_filter_madgwick` chờ `/imu/data_raw_local` nên cảnh báo.
- **Đã sửa:** cập nhật `src/mecanum_robot/mecanum_robot.egg-info/entry_points.txt` đủ 15 console_scripts; thêm `test/test_console_scripts_metadata.py` guard `setup.py` ↔ `egg-info` ↔ executable launch. `run_robot.sh` (untracked) giờ cảnh báo và `unset PYTHONPATH` trước source/build/launch.
- **Xác nhận:** metadata resolve ra `install/...egg-info` có đủ 15 scripts; với PYTHONPATH source+install, `src/...egg-info` cũng đủ 15 scripts. Test mới 2 passed. **Chưa chạy full suite/launch thật trong phiên này.**
- **Chưa xong/cần user:** Pi còn `get_throttled=0x50005` trong log — kiểm nguồn 5 V/cáp/hub có nguồn, reboot Pi, xác nhận `vcgencmd get_throttled=0x0` (AGENTS.md mục 6). Không commit/push.

## Cập nhật 2026-11-23 13:18 — Nav2 Route Tool nâng cấp (ADR-060, OpenCode)
- **Phase 3 — Route Tool/offline toolchain.** Đã đổi nút thành **“Chuẩn hóa bản đồ mới”**: chỉ chạy `clean_nav2_map_v2()` ở chế độ xem trước, có Original/Preview/Result/diff, báo cáo chất lượng, guardrail, backup, Undo/Redo/Restore; supersampling 4× tách nút `normalize_saved_map()`. Không tự ghi đè map SLAM, không bỏ guardrail.
- Virtual Layer Editor giờ mở cửa sổ riêng từ nút “Virtual Editor” (trước đó nằm trong `QScrollArea` ẩn ⇒ vô hình): Circle / Line(LineString) / Filled Polygon / Rectangle, select + move + sửa đỉnh + resize + delete + clear all + undo/redo + import/export YAML. WKT tương thích plugin upstream: `LINESTRING` 2 điểm, `POLYGON((), …)` tô đầy, không còn polygon mở `THICKNESS`; `254` lethal, `200/128/50` soft, không đánh đồng.
- Costmap preview là **offline simulation**, 4 chế độ Occupancy / Virtual Only / Inflation / Combined dùng chung `build_preview_grid()`; có Legend/Zoom/Pan/toggle/highlight/snapshot, luôn gắn nhãn `Offline Simulation — chưa xác minh với Nav2 Runtime`. Không gọi service/runtime để vẽ preview, không cộng dồn inflation.
- Tách cấu hình: inflation **global/local/MPPI** lưu riêng trong `nav2_params.yaml`; validator chỉ cảnh báo `map 0.0125` vs `global_costmap 0.025` và các mismatch khác, **không tự đổi map/footprint/inflation**. Thêm Map Quality Inspector, Map Coordinate Inspector (tâm ô, origin yaw), Costmap Parameter Validator; export tách riêng map/forms/profile/report/preview snapshot.
- Tách luồng lưu: **Lưu cục bộ** ghi YAML cạnh map + bản copy ổn định, **không** gọi ROS; **Áp dụng cho Nav2** chỉ báo đã áp dụng khi có service `reload_shapes`. Thêm flag opt-in `--route-tool <map>` vào package launcher: mở thẳng `NAV2 ROUTE TOOL` 1280×800, không rclpy, không launch, không SSH Pi. Dùng map mẫu `~/maps/fake_preview_seed42.yaml` khi smoke test; map SLAM `~/maps/quan_normalized.yaml` không bị đụng.
- Panel Inspector có thêm **Legend 0 · 50 · 128 · 200 · 253 · 254** lấy từ LUT palette chung, áp dụng cho cả 4 chế độ; 50/128/200 là chi phí mềm, 253 inscribed, 254 lethal.
- **Bằng chứng:** py_compile PASS; targeted 51 pass (riêng inspector/layout/cleanup 19 pass sau khi thêm Legend); full `src/mecanum_robot/test` **551 passed, 6 skipped** với lệnh `source /opt/ros/humble/setup.bash && source install/setup.bash && export PYTHONPATH=$PWD/src/mecanum_robot:$PYTHONPATH && QT_QPA_PLATFORM=offscreen python3 -m pytest src/mecanum_robot/test -q`; `colcon build --packages-select mecanum_robot` PASS; smoke launcher offscreen rc=0, title/window size đúng; map sai rc=2. Đây là **Code-level verified + Offline-test verified**, **chưa Runtime verified** với Nav2/plugin thật và chưa mở GUI màn hình thật. (Nếu chạy pytest ngay sau build mà không ưu tiên `PYTHONPATH` source, 2 test môi trường cũ sẽ fail do import bản `install/`.)
- Tiếp theo (khi user cho phép và có stack Nav2): khởi động Nav2 với `virtual_layer:=true`, bấm “Áp dụng cho Nav2”, đối chiếu WKT đã nạp/`/global_costmap/costmap` với preview và kiểm tra `/plan` không bị chặn. S5/S6 IMU vẫn defer; Pi vẫn cần `vcgencmd get_throttled=0x0`. Không commit/push; không restart app/Nav2/Pi trong lượt này.
## Cập nhật 2026-11-23 00:50 — Kiểm config mặc định & sửa nhãn status leveling (OpenCode)
- Đã dựng stack tạm **không dùng override** để đọc config install sau ADR-059: `/robot/gateway/status` báo `scan_deskew_enabled=true`, `ros2 param get /map_change imu_weighting_enabled` = `True`, `depth_3d` có subscriber `/imu/data` và log báo ADR-058. Như vậy cả 3 cờ mặc định mới đã nạp đúng khi khởi động node.
- Phát hiện `/camera/depth_3d/status` in `level_reason=disabled` lúc chưa có cloud đầu tiên dù leveling đang bật. Đã đổi giá trị khởi tạo `last_level_info` thành `"waiting" if self.leveling_enabled else "disabled"`. Chạy thử lại với config install: status là `leveled=false`, `level_reason=waiting`. Không đổi thuật toán/ngưỡng/fallback/topic/TF/cờ.
- Test: py_compile PASS; targeted 35 pass; build cả 2 package PASS. Full suite hiện có 2–3 fail do môi trường `sys.path`/ament index khi cây `install/` tồn tại (các test `test_workspace_points_to_repo_root`, `test_windows_installer_is_ascii_only`, đôi khi dashboard smoke); không phải hồi quy từ dòng sửa này. Stack tạm đã tắt, node list về đúng 6 node Pi; app/Nav2/dashboard/Pi không bị restart. Chưa commit/push.
- Cập nhật `~/imu_fusion_handoff.md` theo trạng thái ADR-059 (bỏ nội dung cũ nói cờ vẫn `false`). Tiếp theo: user mở lại app, xoay tay nhanh hơn `0.08 rad/s` rồi chạy `~/imu_fusion_check.sh`. Pi vẫn cần `vcgencmd get_throttled=0x0`. S5/S6 defer.

## Cập nhật 2026-11-23 00:30 — Bật mặc định 3 lớp IMU fusion (ADR-059, OpenCode)
- Theo yêu cầu user sau A/B thật đạt, đã đổi 3 config về mặc định bật: `robot.yaml` `scan_deskew_enabled: true`, `depth_3d.yaml` `leveling.enabled: true`, `map_change.yaml` `imu_weighting_enabled: true`. `install/` đã rebuild để copy config mới; grep xác nhận cả 3 file install đều `true`.
- Thêm **ADR-059** ghi rõ đây là ngoại lệ có chủ đích cho nguyên tắc “mặc định tắt” của AGENTS.md, được biện minh bằng số liệu A/B thật (`gyro_z -0.312…+0.388 rad/s`; deskew 14/64 `ok`, yaw span `~0.0245`, valid ratio `~0.908`; leveling 5/5 `ok`; weighting `motion_quality 0.702…1.0`, `camera_scale 0.777…1.0`). Rollback = đổi 3 dòng về `false`.
- Cập nhật `docs/PLAN_CAMERA_LIDAR_AI.md` mục 16 theo trạng thái mới. Giữ nguyên mọi ngưỡng, `min_camera_scale=0.25`, fallback scan/cloud gốc, chủ `map→odom`, topic/TF, Pi, watchdog/arbiter, safety path.
- Test: full suite `617 passed, 7 skipped, 1 warning`; `colcon build --packages-select mecanum_robot mecanum_ai` PASS. Không khởi động lại app/stack; node list chỉ còn 6 node Pi. Chưa commit/push; Pi vẫn cần `vcgencmd get_throttled=0x0`. S5/S6 vẫn defer.

## Cập nhật 2026-11-23 00:25 — A/B thật với gyro ICM-20948: cả 3 lớp đạt (OpenCode)
- Sau khi user đổi ý cho phép, đã tạm dừng app, dựng lại stack tạm với 3 cờ bật qua override `/tmp/opencode/imu_test/`, activate map_server (`~/maps/quan_normalized.yaml`), thêm TF tĩnh `map→odom`, và tạm đặt `bias_adapt_rate=0`, `stationary_gyro_dps=0.05`, `gyro_deadband_dps=0` để gyro nhạy với cú xoay tay. Các tham số IMU đã trả lại mặc định (`0.002 / 0.35 / 0.15`); stack tạm đã tắt, node list về đúng 6 node Pi; app của user không bị khởi động lại.
- Gyro thật đo được `gyro_z ∈ [-0.312, +0.388] rad/s` trong lúc xoay tay ⇒ xác nhận lần cuối cảm biến tốt, chỉ bị adaptation hấp thụ ở tốc độ chậm.
- Kết quả A/B thật (subscribe 14 s, QoS đúng):
  1. Deskew: `scan_deskew_applied=true` 14/64 mẫu, `reason=ok`, `yaw_span≈0.0245 rad`, `valid_ratio≈0.908`; các mẫu còn lại `reason=stationary` đúng lúc dừng tay.
  2. Leveling: `leveled=true` 5/5 mẫu, `reason=ok`, roll `-0.46…-0.18°`, pitch `0.90…1.67°` (xoay quanh trục dọc nên nghiêng nhỏ; vẫn chứng tỏ cloud đang dùng orientation IMU).
  3. Weighting: `imu_weighting=true`, `motion_quality 0.702…1.0`, `camera_scale 0.777…1.0`, `localized=true` nhờ TF tĩnh. Trọng số giảm đúng khi gyro tăng; không về `0.25` vì tốc độ xoay chưa tới ngưỡng bão hoà `0.8 rad/s` của cấu hình.
- Kết luận: cả 3 lớp đã có bằng chứng runtime với **gyro thật**, không chỉ IMU giả. Giữ nguyên cờ mặc định TẮT trong repo như ADR-058; user có thể bật có chủ đích sau khi duyệt số liệu. S5/S6 vẫn defer. Không commit/push; Pi vẫn cần `vcgencmd get_throttled=0x0`.

## Cập nhật 2026-11-23 00:10 — A/B runtime IMU fusion: code đạt, gyro bị adaptation triệt tiêu (OpenCode)
- Đã dựng stack tạm trên laptop với 3 cờ bật qua override `/tmp/opencode/imu_test/` (không sửa config repo, không đụng Nav2/dashboard/Pi): `scan_deskew_enabled=true`, `leveling.enabled=true`, `imu_weighting_enabled=true`. Các node `/robot_controller`, `/depth_3d`, `/map_change`, Madgwick, EKF, `robot_state_publisher`, map_server, camera_hub đều lên; sau test đã tắt sạch stack tạm, giữ nguyên stack do user mở.
- **IMU thật — kết luận đã sửa:** lúc đầu gyro gần zero (|Z|≤0.004 rad/s) nên em từng nghi ngờ phần cứng. Thử đặt tạm `bias_adapt_rate=0`, `stationary_gyro_dps=0.05`, `gyro_deadband_dps=0` trên `/icm20948` rồi xoay tay: gyro Z lên `±0.42–0.43 rad/s` (~25 deg/s) ⇒ **cảm biến vẫn tốt**; nguyên nhân là cơ chế tự hiệu chuẩn bias của driver (`bias_adapt_rate=0.002`, ngưỡng `stationary_gyro_dps=0.35 deg/s`) triệt tiêu chuyển động chậm. Các tham số đã được trả về mặc định. Để nghiệm thu bằng tay cần xoay nhanh hơn ngưỡng deskew `0.08 rad/s` (~4.6 deg/s) hoặc tạm giảm `bias_adapt_rate`.
- **A/B bằng IMU giả** (`angular_velocity.z=±0.5 rad/s`, roll/pitch ±8°/±5°, tạm dừng Madgwick, thêm TF tĩnh `map→odom` và map_server activate): cả 3 lớp phản ứng đúng:
  1. Deskew: `scan_deskew_applied=true` 56/75 mẫu, `reason=ok`, `yaw_span≈0.049–0.051 rad`, `valid_ratio≈0.892–0.906`; hết phát IMU giả thì `reason=imu_stale` → fallback scan gốc.
  2. Leveling: `leveled=true` 5/6 mẫu, `reason=ok`, roll `-7.83…7.92°`, pitch `-4.98…3.10°`; hết IMU thì `imu_stale` → cloud gốc.
  3. Weighting: `imu_weighting=true`, `motion_quality 0…0.462`, `camera_scale 0.25…0.596`; đối chứng gyro bị adaptation triệt tiêu `motion_quality=1.0`, `camera_scale=1.0`. Lưu ý: `map_change` chỉ làm mới trọng số khi có định vị `map→base_footprint` **và** có depth/YOLO; nếu `localized=false` thì status vẫn in nhưng giá trị giữ nguyên 1.0.
- Kết luận: logic/fallback đúng, không crash. Giữ tất cả cờ mặc định TẮT như ADR-058; S5/S6 vẫn defer. Không cần thay IMU; cần A/B với tốc độ xoay đủ lớn (hoặc chỉnh `bias_adapt_rate` theo ADR mới) trước khi bật mặc định. Pi vẫn cần `vcgencmd get_throttled=0x0`. Không commit/push.

## Cập nhật 2026-11-23 01:00 — IMU fusion perception, mặc định TẮT (OpenCode)
- Đã thêm ADR-058 + 3 lớp fusion **không cần hiệu chuẩn lại camera–LiDAR**, tất cả mặc định TẮT:
  1. `laptop_controller`: deskew `/scan/local` bằng gyro Z (`/imu/data`) + body twist `/odom`, re-bin về đúng lưới góc cũ; IMU cũ/vượt ngưỡng/lỗi ⇒ scan gốc. Safety sector/watchdog vẫn dùng range thô.
  2. `depth_3d`: bỏ roll/pitch khỏi `/camera/points_3d` bằng orientation `/imu/data` (Madgwick) + TF tĩnh `base_link←imu_link`; giữ yaw; thiếu IMU/TF/quaternion xấu ⇒ cloud gốc.
  3. `map_change`: `motion_quality` từ gyro, tốc độ `/odom`, tuổi IMU; chỉ giảm trọng số camera/YOLO (hit + tia clear; `min_camera_scale=0.25`, đã kẹp 0..1), **không** giảm LiDAR.
- Không đổi `camera_intrinsics.yaml`, `camera_lidar_extrinsics.yaml`, TF `imu_link`, topic gốc, Pi, watchdog/arbiter, hay chủ `map→odom`.
- Trả lời Madgwick: orientation level lấy từ output `/imu/data`; gyro deskew là `angular_velocity` filter chuyển tiếp từ IMU thô. `use_mag=False` ⇒ yaw không tuyệt đối, không dùng làm heading toàn cục.
- Test: py_compile PASS; targeted 35 pass; full suite `617 passed, 7 skipped`; `colcon build --packages-select mecanum_robot mecanum_ai` PASS; docs_check chạy sau. **Chưa có runtime/A-B trên robot.**
- Tiếp theo: bật từng lớp bằng param/config, đo (a) tường thẳng khi quay tại chỗ, (b) mặt sàn/vật thấp khi cloud nghiêng, (c) 2 vật cản trước mặt với camera+YOLO. Chỉ bật mặc định sau khi số đo tốt; S5/S6 để sau.
- Blocked: robot/Nav2 chưa chạy trong phiên này; Pi vẫn cần xử lý nguồn 5 V + reboot để `vcgencmd get_throttled=0x0`. Không commit/push; không restart Nav2/dashboard/Pi.

## Cập nhật 2026-11-22 22:45 — Phân tích log chạy 21:44 (OpenCode)
- `./run_robot.sh --stop && ./run_robot.sh --skip-build`: startup OK, mọi node bật (camera/AI/depth/YOLO/DDS/LiDAR/IMU), Ctrl-C tắt sạch từng process; **không crash, không traceback**. Lần này không có warning “Camera hub chưa có frame”.
- Giờ Pi đã tốt: `timesync-status` Offset `+21.887 ms`, Delay `53.024 ms`, Jitter `12.673 ms` — hết lệch `-3.009 s` cũ. IMU delta `+0.277…0.283 s` là **trễ DDS/tunnel**, không phải clock skew; `imu_timestamp_sync` vẫn đóng dấu giờ laptop, giữ `/imu/data_raw`.
- **Blocker phần cứng:** `vcgencmd get_throttled=0x50000` = bit16 *Undervoltage has occurred* + bit18 *Throttling has occurred*. 16 bit thấp bằng 0 ⇒ hiện không đang under-voltage/throttle. `AGENTS.md` mục 6 yêu cầu `0x0` ⇒ cần kiểm tra nguồn 5 V/cáp/hub có nguồn, `dmesg | grep -i under-voltage`, reboot Pi rồi đo lại. Chưa tự restart Pi.
- Warning DDS trong log là probe `ros2 topic echo --once` với freshness `esp32<3 s`, `stm32<2 s`; lúc đầu mọi topic đều có data, `docker logs mecanum_hardware_gateway` sạch. Đổi wording thành “probe chưa thấy mẫu mới” để tránh hiểu nhầm mất dữ liệu; giữ nguyên ngưỡng và logic.
- Dòng “Pi gateway đã được khởi động sau tunnel” thực chất chỉ là SSH thành công (remote shell báo giữ nguyên gateway) ⇒ đổi thành “Đã xác nhận Pi gateway qua tunnel.” Nhánh healthy cũng in thêm `get_throttled` để log lần sau không cần SSH thủ công.
- `ekf_node: Failed to meet update rate (0.0607 s)` và TF warm-up của scan là transient lúc startup; `vblank_mode`/`Stereo is NOT SUPPORTED`/`llvmpipe` là informational. Không đổi EKF/tần số.
- Test: targeted 7 pass; full suite `519 passed, 6 skipped`; build PASS; docs_check chạy sau. Chưa commit/push.

## Cập nhật 2026-11-22 22:00 — Route Tool theo ADR-057 (OpenCode)
- Thêm `virtual_auto.py`: nút “Vùng ảo theo vật cản” trong Route Tool sinh 9 viền `cost=200` từ map giả (dày 0.015 m lấy từ resolution 0.05 + clearance p10 0.20). Dùng `RETR_LIST` để không bỏ sót vật cản nằm trong tường bao; ID ≥ 10000 để thay thế có chọn lọc; backup `_virtual_forms.yaml.bak`.
- Route Tool: thêm minimize/maximize/close hint; ẩn 2 tab “Làm sạch & vẽ”/“Route Nav2” (giữ `QScrollArea` ẩn); canvas rộng; vẫn giữ Hoàn tác/Làm lại/Khôi phục/Lưu occupancy map/Xuất YAML/Tự chọn ở thanh trên.
- Map giả `~/maps/fake_preview_seed42.*` tạo lại seed 42: chỉ còn pixel `{0,255}`, bỏ 3 vùng unknown + đĩa tròn ngẫu nhiên ⇒ hết chấm đen. Bản cũ có `.bak`/`.bak2`.
- RViz `mecanum_nav2.rviz` + `mecanum_mapping.rviz`: `/plan` → `Dots`, `0;200;255`, width 0.055; giữ ADR-031 `/robot/rviz_goal_pose`.
- Bổ sung: truyền `shape_id=shape.id` khi ghi lại hình tự sinh ⇒ WKT giữ ID `10001..10009` qua lần reload; test offscreen “first/reloaded/second = 9” PASS (không nhân đôi hình cũ).
- Test: targeted 9 pass; full suite `517 passed, 6 skipped`; build PASS; offscreen smoke PASS. Chưa commit/push; không restart Nav2/dashboard.
- Blocked: chưa kiểm `/plan` dots trên RViz thật; chưa chạy Nav2 runtime với form tự sinh và map SLAM thật; ảnh tác giả không đọc được nên chưa khớp pixel màu/độ dày.

## Cập nhật 2026-11-22 21:35 — Demo costmap map giả (OpenCode)
- Tạo `~/maps/fake_preview_seed42.yaml` + `.pgm` (240×160 ô, 0.05 m/ô, seed 42): tường biên, chướng ngại ngẫu nhiên, khe hẹp 0.30 m và vùng chưa biết. File mới, không ghi đè map cũ.
- Sửa `_autotune_costmap()` trong `dashboard.py`: tính `_autotune_hash` **sau** khi áp preset “Gọn (mặc định)” ⇒ hết cảnh báo “tự chọn đã cũ” ngay lần đầu xem trước.
- Kiểm offscreen: `_autotune_hash == _last_cost_hash`; preview `240×160`; map giả được Route Tool liệt kê.
- Test: 6 targeted pass; full suite `509 passed, 6 skipped`; build PASS; docs_check chạy sau.
- Mở Route Tool độc lập bằng script tạm `/tmp/opencode/show_fake_costmap.py` (không `app.py`, không launch Nav2). Checkbox costmap ON, vùng ảo OFF. Chưa commit/push.

## Cập nhật 2026-11-22 21:05 — Startup/log diagnostics (OpenCode)
- Đã xử lý log build và log chạy robot lần 1/lần 2: build không lỗi; warning colcon do package đã build trong underlay.
- `app.py` chờ tunnel `10.200.0.2` tối đa `MECANUM_PI_TUNNEL_WAIT_S=15 s`, retry SSH 1 lần, in log rõ khi tunnel chưa sẵn thay vì `SSH exit 255` ngay lập tức.
- Gateway Pi vẫn tự recreate đúng khi USB re-enumerate; log giờ có `device_epoch`, `container_epoch` và `vcgencmd get_throttled`; không recreate 2 lần trong cùng một lần mở app.
- `imu_timestamp_sync.py` chỉ chỉ lệnh kiểm tra giờ Pi (`timedatectl timesync-status --no-pager`) khi delta > 0.25 s; giữ nguyên logic map timestamp, ngưỡng cảnh báo và topic gốc.
- `run_robot.sh` thêm `--allow-overriding mecanum_robot mecanum_ai` để hết warning build underlay; không đổi trình tự launch.
- Test: `test_startup_diagnostics.py` 5 pass; full suite `508 passed, 6 skipped`; py_compile + colcon build PASS.
- Chưa xác nhận runtime sau sửa; cần user mở lại app và kiểm tra Pi: `timedatectl timesync-status`, `vcgencmd get_throttled`, `docker logs mecanum_hardware_gateway`. Nếu `get_throttled` có undervoltage ⇒ blocker nguồn; nếu Pi vẫn có telemetry mà laptop mất ESP32 rx ⇒ tiếp tục kiểm tra DDS reader. Không đổi safety timeout/zero-odometry. Chưa commit/push.

## Cập nhật 2026-11-22 20:40 — Costmap v2 implementation S1–S6 (OpenCode)
- S2: `_after_map_loaded()` gọi `costmap_invalidate()`; thêm test `test_reload_saved_map_invalidates_costmap`.
- S3: vector hóa tường snap cạnh dài; guardrail an toàn theo robot reachable; test map cleanup PASS.
- S4: UI hiển thị đồng thời `cost==0` và `cost<253`, thêm preset costmap, mặc định "Gọn" `0.24/14.35`.
- S5: cảnh báo lệch `nav2_params.yaml`; tạo `debug_out/nav2_params.proposed_gon.yaml`, không đổi YAML thật.
- S6: báo cáo chẩn đoán robot giật `debug_out/v2_diagnosis_c.md`.
- Evidence: `debug_out/v2_baseline_metrics.json`, `v2_wall_deviations.csv`, `v2_baseline_hashes.txt`, `v2_nav2_params_diff.txt`, `v2_diagnosis_c.md`.
- Test: full suite `501 passed, 1 skipped`; targeted costmap preview/cleanup PASS; build PASS; docs_check PASS sau cập nhật STATUS.
- Không commit/push; không restart Nav2/dashboard; YAML thật giữ nguyên hash.

## Cập nhật 2026-11-22 20:15 — Compact virtual layer, cảnh báo vùng 254 lớn (OpenCode)
- UI mặc định vẽ vùng chi phí `200`, thickness `0.015 m`; preset vẫn đủ `254/253/200/128/50`.
- Polygon kín cost `254` lớn hơn `0.01 m²` sẽ cảnh báo và đề xuất hạ xuống `200`.
- `_refresh_virtual_list()` hiển thị diện tích và cảnh báo vùng 254.
- `map_calibration.py` gợi ý thickness `0.005–0.020 m`, cost mặc định `200`.
- Plugin fallback `line_thickness=0.015`.
- Tam giác 0.3 m / 254 cũ chỉ còn trong `.bak`; file hiện tại vẫn `forms: []`.
- Test full `500 passed, 1 skipped`; build PASS.

## Cập nhật 2026-11-22 19:30 — Upstream nav2_virtual_layer + map-aware virtual params (OpenCode)
- Source tác giả đã chuyển vào `src/nav2-virtual-layer/`; build `nav2_virtual_layer` + `mecanum_robot` PASS.
- Plugin runtime đổi sang `nav2_virtual_layer::VirtualLayer`; `add_virtual_layer()` chèn global sau `static_layer`, trước `inflation_layer`; local trước `inflation_layer`.
- Thông số plugin mặc định an toàn: `default_cost_level=200`, `line_thickness=0.03`, `enable_visualization=false`; preset UI `254/253/200/128/50` và nút `-10/-1/+1/+10` cho cost hình ảo.
- `map_files.py` chỉ hiện map có gốc SLAM; map bị xoá khỏi SLAM list thì ẩn khỏi Route Tool/AMCL/Nav2. `delete_selected_map()` xoá cả artifact dẫn xuất.
- `save_map()` lưu xong tạo/cập nhật `_normalized.yaml` và emit đường dẫn normalized; AMCL/combo đồng bộ.
- Thêm `map_calibration.py` đo đặc trưng map và gợi ý thickness/cost; UI có nút "Gợi ý theo map này".
- Test: full suite `500 passed, 1 skipped`; build PASS; docs_check sẽ chạy sau khi cập nhật docs.
- Route Tool chưa được mở tự động trong lượt này; người dùng có thể bấm mở để xem preview.
- Chưa commit/push.

## Cập nhật 2026-11-22 — Bước 1B grid hiện hành cho costmap
- `active_costmap_classes()` là nguồn grid duy nhất cho costmap/readouts.
- Làm sạch Nav2 lấy grid đang hiện, không PGM/cache.
- `_set_classes()` emit `map_edited`; invalidate tự refresh costmap.
- lethal mask == occupied grid hiệu dụng.
- Test `test_costmap_grid_source.py`: 3 pass.
- Evidence: `debug_out/before_clean_costmap.png`, `after_clean_costmap.png`, `diff.png`, `step1b_grid_source.md`.

## Cập nhật kiểm tra 2026-11-22 17:58 — full suite 495 pass, 1 skip; build PASS; docs_check PASS.

## 0. Cap nhat 2026-11-22 18:30 — Costmap preview hoàn thiện theo prompt Claude (OpenCode)

- **Bước 1:** `_fill_small_components()` không còn lấp phòng. Cost thực: free `14763`, inscribed `19288`, gradient `26367`, lethal `7523`, unknown `51451`; occupied ⊆ lethal.
- **Bước 2:** `render_costmap_target()` render trực tiếp từ cost grid qua LUT; cloud/mesh dùng cùng LUT pastel.
- **Bước 3:** `inscribed=0.14` giữ nguyên; `inflation 0.30 → 0.34`; scaling giữ `10.0` (quét k=3..10, k=10 outer gần ảnh phóng to nhất).
- **Bước 4:** harness chạy trên map thật; a–f PASS, real-map checks PASS; direct compare phụ thuộc hình học map đã bỏ khỏi PASS.
- **Virtual:** 254 inflate, <254 không inflate, overlap max; checkbox mặc định TẮT.
- **Kiểm tra:** py_compile PASS; `test_costmap_preview.py` 9 pass; full suite sẽ chạy sau; build PASS; docs_check PASS.
- **Ảnh:** `debug_out/step1_hist_before.txt`, `step1_hist_after.txt`, `step2_render.png`, `step2_corner_1to1.png`, `step3_k_sweep.txt`, `iter_1_*`.

## 0. Cap nhat 2026-11-22 05:10 — Sửa DDS WORKSPACE trỏ nhầm `/src` (OpenCode)

- **Lỗi:** `dds_health.py` dùng `Path(__file__).resolve().parents[2]`, trỏ `/src` thay vì repo root; `app.py` ghi đè `WORKSPACE` bằng giá trị sai, nên launcher báo thiếu `install/setup.bash` dù build thành công.
- **Sửa:** `dds_health.py` dùng `parents[3]`; `app.py` giữ `WORKSPACE` gốc. Thêm test regression.
- **Kiểm tra:** py_compile PASS; `test_app_hardware_probe.py` 12 pass; full suite 492 pass, 1 skip; build PASS.
- **Runtime:** launcher/dashboard DDS probe dùng đúng repo root.

## 0. Cap nhat 2026-11-22 04:15 — DDS auto-restart disabled + ADR-053 (OpenCode)

- **DDS:** `app.py` watchdog không còn restart dashboard; chỉ cảnh báo rate-limit 60 s. Probe DDS chuyển vào `mecanum_robot.dds_health`, dùng chung cho launcher và dashboard.
- **Dashboard:** thêm `DDS Pi: ...` và nút "Kiểm tra lại DDS" (probe ESP32/STM32, LiDAR, IMU qua Discovery Server), không restart app.
- **ADR:** thêm ADR-053.
- **Test:** `test_app_hardware_probe.py` 19 pass; full suite sẽ chạy sau.
- **Costmap:** direct CIELAB/HSV vẫn `False`; không thay palette để giả đạt.

## 0. Cap nhat 2026-11-22 03:45 — Costmap Preview Nav2 theo author (OpenCode)

- **Bước 0:** đã đọc Discourse/GitHub Nav2 virtual layer, docs Inflation Layer, params dự án và đo lại ảnh mục tiêu; ghi `debug_out/author_notes.md`.
- **Code:** `costmap_preview.py` dùng `scipy.ndimage.distance_transform_edt`, đúng 4 nhánh Nav2; LUT pastel mới; fill hole component nhỏ; virtual chỉ cộng khi checkbox (mặc định TẮT); preview ăn grid sau ⚡; auto scaling hint + cảnh báo khe hẹp/diện tích.
- **UI:** thêm checkbox "Hiện vùng ảo trong costmap", chế độ thực tế/thử nghiệm, hint scaling. `Xoá tất cả` backup `.bak` trước khi xoá.
- **Params:** `CostmapParams` mặc định `0.14 / 0.30 / 10.0`; `nav2_params.yaml` global/local/MPPI đổi `0.30 / 10.0` (giữ `.bak`).
- **Harness:** `tools/nav2_costmap_iterate.py` cập nhật prototype màu mới; vòng 1 đạt a–f (`0.14/0.30/10.0`), direct CIELAB/HSV vẫn `False` (`sharpness_close`, `color_share_close`) do khác biệt render/ảnh mục tiêu 3D.
- **Test/build:** targeted 23 pass; full suite **491 passed, 1 skipped**; colcon build PASS; docs_check chạy sau.

## 0. Cap nhat 2026-11-22 02:35 — Route Tool bang khung RViz (OpenCode)

- **Camera:** user xac nhan da xuat hinh va hoat dong tot sau khi chay installer PowerShell admin; blocker portproxy cua muc 01:55 da resolved. Khong doi gi them o tang camera/DDS/tunnel.
- **Do X truoc/sau:** `xwininfo -root -tree` thay Route Tool `3195x1882+38+59`, RViz `1280x800+38+59`. Nguyen nhan: `minimumSizeHint()` lon hon `resize(1200,760)` do toolbar/hang nut mot hang + panel khong cuon.
- **Da sua (`dashboard.py`):** `rviz_window_geometry()` doc geometry RViz dang mo qua `xwininfo`; fallback `1280x800` hoac env `MECANUM_ROUTE_TOOL_SIZE=WxH`. Toolbar thanh 2 hang, nut sua map 3 hang, hang trang thai 2 hang; cac tab cot phai boc `QScrollArea` + `QSizePolicy.Ignored`. Giu nguyen cot tab 300-380 px va view toi thieu 600x420.
- **Do sau:** Route Tool that tren X `1280x800+38+59`; `minimumSizeHint 1231x789` (nho hon 1280x800) — resize khong con bi content ep giang.
- **Test:** targeted route tool 8/8; full ROS suite **580 passed, 2 skipped** (17.70 s); colcon build PASS; docs_check chay sau. Chua commit/push.
- **Phat hien them:** `test_portproxy_check.py::test_ensure_flow` phu thuoc vao rule netsh that; khi camera da dung gateway 172.30.64.1, test chon nhanh stale va fail. Da mock `stale_camera_portproxy` de test deterministic.

## 0. Cap nhat 2026-11-22 01:55 — Khoi phuc camera app.py (OpenCode)

- **Root cause camera:** file `tools/windows/install_camera_portproxy.ps1` luu UTF-8 khong BOM. PowerShell 5.1 doc nhu ANSI -> byte 0x91 trong "định" tro thanh dau nhay thong minh `‘` -> parser dung o dong 24 truoc ca netsh/UAC. Da doi toan bo comment/message sang ASCII; them test chan non-ASCII.
- **app.py (src):** portproxy async check chay TRUOC khi Popen camera_hub; hub tu retry upstream moi 1 s nen tu reconnect sau UAC. Them health monitor doc `/state` moi 5 s, log mot lan, KHONG restart app. Dashboard co nut "Kiem tra lai camera" (worker thread, khong block Qt).
- **app.py (root):** watchdog DDS hoan restart dashboard neu gateway:8080 chua nghe (dang doi portproxy) — tranh giet camera hub va tranh loi import numpy do Ctrl-C luc restart.
- **Route Tool:** cua so tu co gian theo `availableGeometry()`, mac dinh ~1200x760 (san 1000x650), can giua; gi nguyen side panel/toolbar (user chon "Cua so qua to").
- **Test:** py_compile PASS; targeted 29 passed; full ROS suite 577 passed, 2 skipped; colcon build PASS. docs_check can chay sau. Chua commit/push.
- **Blocker con lai:** rule portproxy van stale `172.26.128.1:8080`; can user chay PowerShell admin lenh da cho de ap dung file ASCII moi, roi verify snapshot 200.

> Cập nhật: **2026-11-22 00:54 · OpenCode** (NAT baseline: fix DDS telemetry + camera portproxy tự rebind; costmap đối chiếu Ảnh 1 đạt a–f ở vòng 3/12; full test 567 PASS/2 skip; build OK. **Blocker:** UAC Windows chưa duyệt ⇒ rule portproxy 8080 cũ vẫn còn.)
> Trước đó 21:40: ADR-052 preview costmap kiểu Ảnh 3 + tường biên 2–3 px + cổng p20; 459 test PASS.
> Phase: **3 — đã hiệu chuẩn camera↔LiDAR bằng số đo thật (ADR-014); chờ người dùng nhìn overlay trên app**
>
> Sự kiện 2026-11-13: thẻ nhớ Pi hỏng, đã flash lại (Raspberry Pi OS Bookworm). Đã khôi phục toàn bộ
> phía Pi (IP .67, tunnel, Docker + image ROS Humble, gateway, camera, đồng bộ giờ) — xem
> `tools/TUNNEL.md` mục "Khôi phục Pi sau khi flash lại thẻ nhớ".


## 0. Cap nhat 2026-11-22 01:35 - Laml sach cho Nav2 co do luong (OpenCode)

- **Giu NAT baseline:** Mirror hoan; video HTTP thang :8080; khong dong tunnel/DDS. Rule portproxy van stale (172.26.128.1:8080) du da sua wrapper UAC + verify installer; 3 lan thu xin UAC khong duoc duyet. Lenh chay tay duong dan tuyet doi da in boi python3 -m mecanum_robot.portproxy_check --fix. curl http://172.30.64.1:8080/snapshot -> 000; hub /state chua co => **camera CHUA DAT**.
- **Map that** ~/maps/quan_map_normalized.yaml (0.0125 m/px): tuong p50 **0.075 m**, p90 0.080 m, max 0.160 m. Pipeline v2 giam day co kiem soat => p50 **0.050 m**, bo **2679 o**, topology OK, component occupied 4->4, guardrail OK (reach 6.31->6.45 m2, mat 0 %, unknown preserved). Target 3 cm **chua dat** o cap 50 % (gioi han raster 1.25 cm/px + topology); khong noi cap de tao loi gia.
- UI Route Tool: du 8 field (Target wall thickness, Max wall reduction, Min noise area, Small obstacle filtering, Preserve thin walls, Preserve unknown, 2 preview), luu/khoi phuc ~/.config/mecanum_robot/nav2_cleanup.yaml co .bak, doc map goc tu dia moi lan bam, Xem truoc -> Xac nhan, Undo/Redo/Restore giu nguyen.
- Audit SLAM (tools/audit_slam_source.py, docs/AUDIT_SLAM_SOURCE_2026-11-22.md): **khong co rosbag/mcap/db3** => khong quyi loi duoc thickness cho SLAM; **khong doi tham so SLAM**.
- Do chieu costmap: harness HSV+CIELAB, tach 4 lop (Occupancy/Cost/Color/Renderer), 3 vong => a-f PASS nhung direct_pass=False (both_pass=False): ti le cyan/gradient **0.742 vs 0.725** dat; sharpness deltaE **125.4 vs 50.6** va color share lech => ghi honest_gaps, **khong doi palette de gia dat**.
- Test: moi 9/9 + targeted 33 passed; full suite ROS Humble **576 passed, 2 skipped** (17.96 s); colcon build --symlink-install --packages-select mecanum_robot PASS; docs_check **0 loi, 0 canh bao**. Chua commit/push.

## 1. Trạng thái các phase

| Phase | Nội dung | Trạng thái |
|---|---|---|
| 0 | Camera, LiDAR, đồng bộ giờ | 🟢 **Đo lại 2026-11-21 23:18 sau sửa tunnel**: `tun0 10.200.0.1/30`, route `10.200.0.2 dev tun0`, SSH `quan@10.200.0.2` OK; 8/8 topic phần cứng `Publisher count: 1` (`/scan_full`, `/scan`, `/imu/data_raw`, `/robot/hardware/status`, 4 bridge topic), `/scan_full` echo có `ranges`, IMU echo có stamp; Pi lấy giờ từ laptop `NTP=10.200.0.1`. Sửa: relay `port_in_use()` giữ service active (không exit) để `Requires=` không kéo tunnel xuống; restart gateway Pi tạo DDS participant mới (`tools/fix_tunnel_and_relay.sh`, `tools/TUNNEL.md`). **Chưa xong:** Ollama `192.168.100.1:11434` + camera `192.168.100.1:8080` đóng (cần admin Windows). |
| 1 | Video HTTP trong dashboard, tách khỏi DDS/tunnel | 🟢 `mecanum-media.service` (ustreamer) chạy trên Pi; 8.6 fps / 4.6 Mbps trong 38 s |
| 2 | Tối ưu control plane | 🟡 DDS: **giữ Discovery Server** (ADR-012). **Đo tài nguyên 2026-11-14** (`docs/RESOURCE_AUDIT_2026-11-14.md`): Pi RAM đỉnh 503/7820 MB, CPU 19 %; Wi-Fi TX 1.9 Mbps; DDS tun0 89 KB/s (app) → 114 KB/s (Nav2, vượt nhẹ mục tiêu 100); RTT tun0 p95 36–65 ms, đỉnh 242 ms (đã TẮT Wi-Fi power save 15:25 → đỉnh 242→114 ms, TB không đổi ~22 ms; Wi-Fi thẳng chỉ ~5 ms ⇒ trễ chủ yếu do lớp SSH TUN; log rotate đã thêm vào `pi/run_gateway.sh`, chưa deploy); laptop CPU 24 %, VRAM trống ~4.6 GB. **Pi sụt áp** (kernel Undervoltage 02:41, 14:31; `get_throttled=0x50000`) |
| 3 | Camera + LiDAR geometric overlay | 🟢 Đã hiệu chuẩn (ADR-014): f = 627.3 px (HFOV 54.1°), camera `xyz=[0.1766, 0, 0.1801]`, yaw +8.26°; overlay khớp thùng carton và tấm xốp trên ảnh thật; dashboard không còn nút hiệu chuẩn |
| 3b | Camera + LiDAR → 3D (ADR-017) | 🟡 Code + build + 18 test mới PASS; chạy thật: hub giữ 1 luồng Pi (Pi TX 1.65 Mbps như cũ), depth GPU 6 ms, Nav2 nạp VoxelLayer. **Pitch đã kiểm tra 2026-11-15 00:33**: mép trên tấm xốp cao hơn tâm ống kính 6.5 cm ở 25 cm, ảnh v≈79 px ⇒ ngóc lên +0.2° (±1°) ⇒ pitch 0 của ADR-014 ĐÚNG, không ghi lại. Đo sàn (ADR-018): ống kính 205 / khe quét 250 / nắp 260 mm ⇒ laser z 0.185, camera z 0.140 (thấp hơn 45 mm); URDF + mesh camera đã sửa; kiểm live: fit 15/15 (trước 0 %); thùng ROG 75.5 cm (thước): sau bù LiDAR +1.4 cm + bảng lệch hàng (ADR-020) ⇒ mọi dải hàng −0.5…+1.0 cm (chỉ mới kiểm ở 75.5 cm). **Sai số 3D đo 00:45: 31 cm +5–8 %, 65 cm < 4 % ⇒ ĐẠT gần; ≥ 1.5 m chưa kiểm** (robot trên giá + kệ lưới làm LiDAR không thấy thùng). `use_floor: false`. **OctoMap live 2026-11-15 23:30**: lên/xuống theo nút SLAM, 58 MB / 3 % CPU; Lưu map ra `_3d.bt`; `_3d.yaml` cần saver VOLATILE (đã sửa; 23:37 kiểm qua nút ĐẠT: đủ `_3d.bt/.yaml/.pgm`, 3D 2.94 Hz khi SLAM) |
| 3c | Nhận diện vật phía trước (ADR-027) | 🟡 Người dùng xác nhận dùng YOLO (2026-11-17). Code + test + chạy node với YOLO giả ĐẠT (2026-11-17); chưa có `yolo11n.onnx` (chạy `src/mecanum_ai/scripts/export_yolo_onnx.sh`); chưa đo với camera thật |
| 4 | Trợ lý AI ngôn ngữ (ADR-030) | 🟡 bonsai-2:9b qua Ollama, nút AI + tab chat, mode NL, 8 hướng ≤ 1 m, dừng khẩn khi lối đi bị chắn — đạt với robot giả lập (2026-11-18); chưa chạy robot thật, chưa đo VRAM khi chạy cùng depth/YOLO; giọng nói chưa làm |

## 2. Thay đổi fusion hiện có

- Camera dùng cùng `HttpMjpegCamera`; frame UI và shared latest-frame slot tách riêng nên UI
  không thể lấy mất fusion frame. Snapshot có sequence, giờ laptop nhận frame và monotonic age.
  Không mở HTTP stream thứ hai.
- DashboardRosNode giữ tối đa 5 snapshot `/scan/local`; ROS callback chỉ sao chép metadata/ranges.
- `camera_lidar_fusion.py` lọc ranges sai, chuyển polar→Cartesian, chọn scan midpoint gần
  giờ nhận frame, áp dụng intrinsics/distortion OpenCV rồi vẽ overlay. Từ 2026-11-14 ma trận
  `optical←laser` dựng từ YAML extrinsic (+ offset thanh trượt) ∘ TF `base_link←laser`
  (`camera_lidar_autocal.optical_from_laser`), không cần `MECANUM_CAMERA_TF`/restart.
- Checkbox overlay mặc định tắt. Khi bật mà thiếu dữ liệu/calibration, camera gốc vẫn hiển thị
  và trạng thái báo `WAITING_CALIBRATION`, `WAITING_LIDAR_OR_TIME` hoặc lỗi tương ứng.
- Dashboard **không có nút hiệu chuẩn** (ADR-014): checkerboard ≥25 ảnh đã xoá; nhóm chụp 3 tư thế
  của ADR-013 cũng đã gỡ theo yêu cầu người dùng. Hiệu chuẩn nằm ở
  `~/.config/mecanum_robot/camera_{intrinsics,lidar_extrinsics}.yaml` (ưu tiên) và bản sao mặc định
  trong `config/`; hiệu chuẩn lại bằng `scripts/calibrate_camera_lidar.py`.
- Cấu hình mặc định trong `config/camera_lidar_fusion.yaml`; từ 2026-11-12 hai file calibration
  đã `calibration_valid: true` (số đo thật, xem mục 3b) và overlay được bật. Vẫn không dùng
  intrinsic zero hay extrinsic giả: nếu YAML không hợp lệ, fusion báo `WAITING_CALIBRATION`.
- `camera_link` + `camera_optical_frame` chỉ có trong Xacro khi `camera_tf:=true`; `app.py`
  chỉ truyền pose đo được khi `MECANUM_CAMERA_TF=1` và extrinsic YAML hợp lệ.

## 3. Kiểm chứng

- Python syntax check: PASS.
- `python3 -m unittest discover -s src/mecanum_robot/test -p 'test_camera_lidar_fusion.py' -v`:
  PASS, 8 tests (includes calibration path resolution, distortion handling, and
  non-consuming camera mailbox snapshot).
- Xacro default-off và camera frames khi bật `camera_tf`: PASS.
- `colcon build --symlink-install --packages-select mecanum_robot`: PASS (2026-11-11 00:37).
- Runtime camera, `/scan/local`, TF và phép chiếu trên vật cản: CHƯA KIỂM CHỨNG trong lượt này;
  không khởi chạy/restart app, tunnel hay gateway.
- Không có `pytest` executable; các test mới dùng `unittest` để chạy được trong môi trường hiện tại.

## 3a. Sửa lỗi hiển thị camera fusion và RViz (2026-11-11)

- Ảnh người dùng gửi cho thấy camera HTTP vẫn có hình. Fusion báo `No such file` vì
  Dashboard ghép tên calibration tương đối vào package share root; các file thật được
  cài dưới `share/mecanum_robot/config`. Đã sửa để resolve đường dẫn tương đối cạnh
  `camera_lidar_fusion.yaml`; file intrinsic/extrinsic mẫu vẫn không hợp lệ về calibration,
  nên trạng thái đúng sau sửa là `WAITING_CALIBRATION` cho tới khi hiệu chuẩn thật.
- Log ROS mới nhất ghi launch dừng với `Unable to parse ... robot_description as yaml`.
  Đã bọc kết quả Xacro bằng `ParameterValue(..., value_type=str)` trong desktop/laptop,
  display và core launch. Lỗi đó làm launch thoát trước khi node RViz được tạo, giải thích
  vì sao cửa sổ bản đồ 2D không xuất hiện.
- Source/build/test đã kiểm tra; app và RViz chưa được khởi chạy lại trong lượt này nên
  chưa xác nhận runtime sau sửa.

## 3b. Hiệu chuẩn camera↔LiDAR (2026-11-12)

Không dùng checkerboard, không cần thước dài. Vật hiệu chuẩn là tấm/vật phẳng sáng đặt trước
robot; LiDAR đo trực tiếp hình học của nó, ảnh cho số pixel, mô hình pinhole giải ra tiêu cự và
vị trí camera.

| Đại lượng | Giá trị | Nguồn |
|---|---|---|
| Mặt vật (hệ laser) | `x = 0.816 m`, `y = −0.217 … +0.348 m` (rộng 0.565 m) | `/scan_full`, bước nhảy range `0.881→1.51 m` tại `+23.3°` và `0.866→1.46 m` tại `−14.5°` |
| Vật trong ảnh | `u = 100 … 595 px`, `v ≈ 185 … 282 px` | snapshot 640×480 |
| Tiêu cự | `f = 673.2 px` (HFOV 50.9°, VFOV 37.3°) | khớp 3 ràng buộc, residual 0.00 px |
| Lệch ngang | `y = +0.0950 m` → camera nằm **bên trái** trục LiDAR | cùng phép giải, `yaw = 0.00°` |
| Cao độ | `z = 0.1801 m` (ngang mặt phẳng scan) | chỉ bị chặn trong `z ∈ [0.113, 0.216] m` |
| Extrinsic ghi vào YAML | `xyz = [0.1548, 0.0950, 0.1801]`, `rpy = [0, 0, 0]` | `config/camera_lidar_extrinsics.yaml` |

- Overlay kiểm chứng: đường chiếu của `/scan_full` nằm đúng trên mặt vật (u 100..575, v≈235),
  không lệch dọc — ảnh `calib_overlay2.png` trong phiên làm việc.
- **Bug đã sửa:** `camera_optical_joint` dùng `rpy=(+π/2,0,+π/2)` sinh ma trận lật 180° so với
  quy ước optical chuẩn; đổi sang `(−π/2,0,−π/2)`. Không sửa thì overlay luôn lật ngược.
- Chưa đo: `cx/cy` (giả định tâm ảnh), méo ống kính (đặt 0), `pitch` (đặt 0), cao độ chính xác.



## 3c. Hiệu chuẩn 3 tư thế (2026-11-14, ADR-013)

- Tham số giải: `f`, `yaw`, `ty` (khi các tư thế chênh độ sâu ≥ 25 cm); `cx` = tâm ảnh (trùng tác
  dụng với `yaw`). Hợp lệ khi RMS ≤ 3 px, max ≤ 8 px, HFOV 30–120°.
- Phát hiện: phép giải 1 tư thế của 2026-11-12 không tách được `ty` với `yaw` → giá trị
  `ty = +0.095 m` trong YAML mặc định **chưa đáng tin**; hiệu chuẩn 3 tư thế sẽ thay nó.
- Kiểm chứng: 16 test tổng hợp PASS; GUI offscreen PASS; dữ liệu thật (thùng 0.815 m) nhận đúng
  mép u=114…590 px, overlay nằm trên mặt thùng (1 tư thế, f=645 px — chưa tự kiểm được).

## 3d. Hiệu chuẩn bằng số đo thật (2026-11-14 01:20, ADR-014)

| Đại lượng | Giá trị | Nguồn |
|---|---|---|
| Vị trí dọc ống kính | `tx = 0.0738 m` trước tâm quét | LiDAR đo tấm xốp 0.3538 m − 28 cm (người dùng đo) |
| Lệch ngang | `ty = 0` | người dùng: camera thẳng hàng trước LiDAR |
| Tiêu cự | `f = 627.3 px`, HFOV 54.1° | mẫu thùng carton 0.815 m, mép ảnh u 114…590 |
| Yaw camera | `+8.26°` (xoay sang trái) | cùng mẫu |
| z / pitch | `0.1801 m` (= mặt quét) / `0` | giả định — LiDAR 2D không đo được |

Kiểm chứng: overlay production trên thùng carton và tấm xốp đều nằm trên mặt vật;
`CameraLidarFusionWorker` → `FUSION_OK`, 86 điểm. Chưa có phần dư tự kiểm (1 mẫu ngang).

## 4. Việc còn thiếu để nghiệm thu fusion

1. **Người dùng:** mở lại `python3 app.py`, bật “Hiển thị điểm LiDAR lên ảnh”, đặt vật ở 0.5–2 m:
   chấm LiDAR phải nằm trên mặt vật. Lệch dọc → báo để chỉnh `z`/`pitch` trong YAML.
2. Nghiệm thu bằng mắt ở 0.5 / 1.0 / 2.0 m: lệch < 40 px so với biên vật (ADR-011 ngưỡng cũ vẫn dùng).
3. Méo ống kính chưa mô hình hoá; chỉ làm nếu cần < 2 px ở rìa ảnh.
4. Timestamp HTTP là lúc laptop nhận frame, không phải thời điểm phơi sáng; khi robot chạy, phép
   ghép thời gian chỉ gần đúng — hiệu chuẩn phải làm khi xe đứng yên.

## 4b. Test

- `pytest test/` → **239 passed, 0 failed** (2026-11-14 02:00). 12 test lỗi thời (gamepad,
  kinematics, control_logic, tf_tree) đã cập nhật theo hành vi người dùng kiểm chứng trên robot.

## 4c. Bánh xe — hiệu chuẩn PID 2026-11-14 03:25 (ADR-015)

- FR hoạt động (đấu lại dây A/B). Motor cả 4 bánh ~72 RPM ở PWM 255 vòng hở.
- PID mới Kp 0.5 / Ki 2.0 / trim 0: test 8 hướng 60 RPM 20 s/hướng → 0 bất thường, RPM 59.6–61.6,
  dao động ±1.3–4.3 RPM, quãng đường 4 bánh lệch ≤ 1.6 % (`scripts/8dir_report_2026-11-14_tuned.json`).
  Bất đối xứng chiều của RL được khâu I bù hết.
- Chưa kiểm trên sàn có tải.
- `wheel_trim.json` (trim tự học phía laptop) đặt về 0 — không dùng khi đã có trim hiệu chuẩn.
- Nav2: không thêm PID (ADR-016). Sàn tốc độ bánh cho lệnh Nav2 chậm 28.2 → 16 RPM (`nav_min_wheel_rpm`);
  dưới 16 RPM motor kẹt-trượt (`scripts/lowspeed_tracking_2026-11-14.json`). Chưa thử Nav2 trên sàn.

## 5. Bất biến được giữ

- Không phát ảnh lên DDS, không thay pipeline `/scan/local`, SLAM/Nav2 hay điều khiển.
- Không sửa hoặc deploy gì lên Pi trong lượt hiệu chuẩn này.
- Camera gốc vẫn là nguồn hiển thị khi fusion không khả dụng; tắt bằng
  `camera_lidar_fusion.yaml → enabled: false`.

## 6. Route Tool — preview costmap + tường biên (2026-11-21 21:40, ADR-052)

- `render_costmap_target()` dùng đúng `costmap_texture`/`TextureStyle` đo từ Ảnh 3; Route Tool mặc định kiểu ảnh mẫu,
  checkbox tắt để xem đúng từng ô cost. Hình ảo 254 tô magenta + inflation; 253/1..252 overlay.
- ⚡ mặc định `vector_method="contour"`: contour vùng trống + `approxPolyDP` 3 cm, tường 3 px, đẩy biên vào 2 px;
  vật thể không phải component tường bao được giữ. `vector_method="skeleton"` là fallback.
- Ba bộ đo bằng `python3 tools/nav2_visual_compare.py ~/maps/quan_map_normalized.yaml`:
  - Trước: trống 9.520 m² · vật cản 1.599 m² · p20 0.450 m · p10 0.195 m · roughness 34.22.
  - A mặc định 3 px: 9.373 m² · 1.545 m² · p20 0.425 m · p10 0.425 m · roughness 33.07 (chọn mặc định).
  - B 2 px: 9.597 m² · 1.114 m² · p20 0.450 m · p10 0.450 m (an toàn hơn, hành lang không hẹp đi).
  - C skeleton 3 px: 9.493 m² · 1.508 m² · p20 0.425 m · p10 0.075 m (chỉ cảnh báo túi hẹp).
  Ảnh + `metrics.json`: `debug_out/nav2_compare/`.
- Cổng: chặn khi `before_p20 ≥ 0.30 m` và `after_p20 < before_p20 − 0.05 m`; map gốc hẹp chỉ cảnh báo. p10 giảm > 5 cm cảnh báo.
  `0.03 m` trong reachability là dịch chuyển mép hợp lệ, không phải khe hở/bán kính robot. Popup có override "đã kiểm tra",
  mặc định hủy.
- UI Route Tool có spinbox Inflation/Scaling và nút lưu `config/nav2_params.yaml` (global + local + MPPI), giữ `.bak`.
- Test: ROS Humble + `install/setup.bash`, `QT_QPA_PLATFORM=offscreen`: **459 passed, 1 skipped**.
- **Chưa kiểm:** Nav2/AMCL live, costmap thật/flicker, robot trên sàn; Ảnh 3 là map demo khác tỉ lệ nên không thể pixel-perfect.

## 7. NAT baseline — camera timeout + costmap đối chiếu Ảnh 1 (2026-11-22 00:54)

- **Không đụng Mirror** theo yêu cầu; mọi thử nghiệm vẫn đi `tun0 10.200.0.1 ⇄ 10.200.0.2`.
  NAT verify 8 s OK: 40 mẫu `/robot/hardware/status` (`esp32_connected:true`, `stm32_connected:true`),
  `/imu/data_raw → /imu/data_raw_local → /imu/data` 201/201/201, `/scan_full` 80 mẫu.
- **Nguyên nhân mất telemetry** là rclpy parameter services chặn endpoint Pi: export `ROS_SUPER_CLIENT=TRUE` cho
  CLI/dashboard; node rclpy tiêu thụ topic Pi dùng `start_parameter_services=False` + pre-spin 0.5–1.5 s.
- **Camera timeout:** gateway WSL hiện tại `172.30.64.1`; rule Windows còn stale `172.26.128.1:8080 → 192.168.137.67:8080`.
  `portproxy_check.ensure_camera_portproxy()` giờ tự phát hiện stale, ghi gateway vào
  `C:\Users\Admin\AppData\Local\Temp\mecanum_wsl_gateway.txt`, xin UAC chạy installer (xoá rule 8080 cũ, add rule mới,
  firewall, scheduled task `MecanumPortproxyRefresh` mỗi 2 phút). Đã thử kích hoạt trong phiên này: **UAC bị từ chối**,
  `before_open/after_open = False`, rule vẫn cũ ⇒ cần user bấm Yes lần sau hoặc chạy tay:
  `powershell -ExecutionPolicy Bypass -File tools/windows/install_camera_portproxy.ps1 -ListenAddress 172.30.64.1 -WslSubnet 172.30.64.0/24 -PiAddress 192.168.137.67`.
- **Costmap:** LUT byte 0..255 dùng chung (`costmap_palette.costmap_byte_rgb` ← `costmap_preview.cost_rgb`);
  vật đặc lấp lỗ/khe mảnh theo component (không nuốt phòng), gộp mảnh vụn < 2×inscribed; tường RDP ε 1.5–3 px,
  snap 0/45/90°, Bresenham 2–3 ô; preview + Nav2 dùng chung grid đã làm sạch. Thêm spinbox
  "Robot radius / Inscribed (m)" cạnh Inflation/Scaling, lưu cùng YAML (có `.bak`); nút ⚡ trên map sạch báo đúng
  `Map đã sạch — không đổi ô nào`.
- **Quét tham số:** `python3 tools/nav2_costmap_iterate.py --max-iter 12`, 3 ảnh + metrics cho mỗi vòng trong
  `debug_out/iter_1..3_*`. Baseline (0.25/12) chưa đạt b/c; scaling gợi ý 44 vẫn chưa đạt; **vòng 3 đạt a–f**:
  `inscribed=0.140 m`, `inflation=0.350 m`, `scaling=23.03`. Số đo: cyan/gradient 0.697 (target 0.727),
  symmetry median 0.5 ô, edge offset 0.075 ô, cyan area share 0.413 (target 0.349), tâm magenta 3/3.
  Đã ghi vào `config/nav2_params.yaml` (global/local/MPPI) + `.bak`; default `CostmapParams` cũng cập nhật.
- **Kiểm chứng:** `py_compile` PASS; targeted PASS; full ROS suite **567 passed, 2 skipped** (17.39 s);
  `colcon build --symlink-install --packages-select mecanum_robot` PASS.
- **Tiếp theo / chưa xong:** user duyệt UAC installer rồi mở lại app để xác nhận tab Điều khiển/Trợ lý AI hết chờ upstream;
  chạy AMCL + Nav2 live đo costmap thật/flicker; chưa thử robot trên sàn. Costmap so sánh bằng OpenCV metrics/run-length,
  không phải “mở ảnh bằng mắt” — phần nào lệch đã ghi số ở trên.

## Cập nhật 2026-11-22 21:30 — Costmap autotune S1–S9 (OpenCode)
- S1: nguồn grid hash + invalidate; LUT chung preview/cloud/mesh; load_costmap_params đọc section cụ thể.
- S2: wall vectorize snap theo mét (MIN_SNAP_M), guardrail reachability; clean M1 accepted=True.
- S3: virtual layer mặc định OFF, max-combine, 254 seed, xoá có .bak.
- S4: BLOCKER — không có Nav2 costmap_raw runtime; ghi `debug_out/S4_blocker.md`.
- S5: `costmap_autotune.py` + test; M1 geometry_blocked=True, feasible=False; wide room feasible=True; deterministic pass.
- S6: UI tự chọn thông số + stale warning + xuất `nav2_params.proposed.yaml`.
- S7: tổng quát hóa params theo mét, hồ sơ costmap `_costmap_profile.yaml`, bộ map M1–M7.
- S8: launch arg `costmap_profile` + `costmap_profile_loader.py`, mặc định không đổi.
- S9: báo cáo giật/không tiến `debug_out/S9_robot_stuck_report.md`.
- Evidence: `debug_out/build_log.md`, S0/S2/S3/S4/S5/S6/S7/S8/S9 files.
- Test: full suite `508 passed, 1 skipped`; build PASS; docs_check PASS sau cập nhật STATUS.
- Không commit/push; không restart Nav2/dashboard; `nav2_params.yaml` giữ nguyên.

## Cập nhật Route Tool 2026-11-26 11:20 +07 — verify hoàn tất
- `py_compile`: PASS.
- Targeted (Route Tool + costmap preview + user guide): **30 passed, 1 skipped**.
- Full `src/mecanum_robot/test`: **624 passed, 6 skipped** (18.76 s).
- `colcon build --packages-select mecanum_robot`: **1 package finished, 0 failed**.
- `UiLagProbe` (test `test_drag_free_build_still_under_budget`): **PASS**, p95 < 120 ms.
- `tools/docs_check.sh`: **0 lỗi, 0 cảnh báo**.
- Sửa tương thích: `CostmapParams` virtual inflation kế thừa static khi không đặt riêng; guide giữ từ khóa cũ `Bút vẽ`/`Bút xóa`/`Bán kính ảnh hưởng`/`Mức giảm chi phí theo khoảng cách`.
- GUI đang mở đúng một cửa sổ: dashboard PID **2605** (wrapper `2587`, `ros2 run` `2604`), map `~/maps/room_map_normalized_4x.yaml`; screenshot 1280×800 `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_FINAL_FIX_1280x800.png` (1280×800), screenshot 1024×768 `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_FINAL_FIX_1024x768.png` (1024×768); log `/tmp/opencode/nav2_route_tool_final_fix_gui.log` không traceback.
- Runtime Nav2 end-to-end vẫn **NOT VERIFIED**; không bật Navigation/gửi goal/publish cmd_vel/restart AMCL/Nav2.

## Cập nhật Route Tool R&D 2026-11-26 23:20 +07 — OpenCode
- **Clean Map** tách khỏi Normalize: vùng hợp lệ suy từ `FREE∪OCCUPIED`, ngoài vùng → `UNKNOWN`, bảo toàn vật cản nhỏ/tách rời và nét Brush; boolean idempotent theo source snapshot + signature. Trên `room_map_normalized_4x.yaml`: 5.623 ô đổi, 5.578 ô ngoài → Unknown, guardrail OK.
- **Normalize 2D** là pipeline riêng (gap bridge → Douglas-Peucker + snap góc → reduce thickness có trần → guardrail), không skeletonize toàn cục. Sau Clean trên map thật: 2.266 ô đổi, wall median 0.125→0.10 m, occupied −6.49%, guardrail OK. Trên bản `preclean`: occupied −34.87%, wall median 0.10→0.075 m.
- **Costmap Preview** có một nút `HIỆN COSTMAP / ẨN COSTMAP`, legend static cyan / virtual magenta / tím, vẫn chỉ offline preview; toggle không mutate working map.
- Save ghi working map + Virtual Forms + Costmap Profile + Global/Local + manifest có `clean_signature`, `normalize_signature`, `normalize_report`, `static_source=working_map`, `costmap_mode=offline_preview_only`.
- Kiểm chứng: py_compile PASS; targeted Route Tool **25 passed**; full suite **630 passed, 6 skipped**; build **0 failed**; docs_check PASS; UiLagProbe vẫn PASS.
- GUI đã mở lại đúng một Route Tool với map `~/maps/room_map_normalized_4x.yaml`, bật Costmap Preview, chụp 1280×800 và 1024×768; log không traceback.
- Bổ sung cờ verification trong `app.py` nhánh Route Tool: `--route-tool-preview`, `--route-tool-size=WxH`, `--screenshot=`; chỉ để chụp/mở GUI offline, không đổi dashboard chính hay runtime.
- Chưa xác minh runtime Nav2; yêu cầu “Global Planner path màu Green trong RViz” vẫn bảo lưu, ngoài phạm vi.

## Cập nhật 2026-12-01 01:15 +07 — Pre-Navigation Map Editor (ADR-094, OpenCode)

- **Phase:** 3 — nâng cấp SAS Map Editor đã vendor thành Pre-Navigation Map Editor; patch trực tiếp, không fork/new editor, không CDN/npm/build.
- **Đổi:** `sas_map_editor_web/{index.html,pre_nav.js,pre_nav.css,PATCH_NOTES.md,SHA256SUMS,SHA256SUMS.upstream}`;
  `pre_nav_api.py` (mới: 7 op cleanup + ROI/no-guard + validate + Save All 8 artifact atomic thư mục mới);
  `sas_map_editor.py` (thêm 3 route JSON, vẫn bind `127.0.0.1`, 64 MiB); `costmap_profile_loader.py` tách
  static/dynamic/virtual; `nav2_virtual.py` + `navigation.launch.py` nhận `cost_mode=legacy|independent`,
  radius/scaling riêng (mặc định `legacy`/0); `virtual_layer.hpp/cpp` thêm chế độ independent opt-in
  (sau inflation, tự decay rồi `max`, không double inflation); 2 file RViz `/plan` → `Lines` xanh `0;220;80`.
  Test mới `test_sas_pre_nav.py` + HTTP test, cập nhật test hash vendor và test RViz path.
  Báo cáo đầy đủ: `docs/reports/SAS_MAP_EDITOR_IMPLEMENTATION_REPORT.md`.
- **Số đo:** `py_compile` PASS; targeted **39 passed**; FULL `pytest -q --ignore=build --ignore=install --ignore=log`
  **738 passed, 3 skipped** (22.06 s; baseline 732 + 6 test); `colcon build --symlink-install --packages-select
  mecanum_robot nav2_virtual_layer` **2 packages finished, 0 failed**; `tools/docs_check.sh --strict` PASS cuối.
  Hash `nav2_params.yaml` `22bf75ce…64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi sau FULL pytest.
- **Kết quả:** ĐẠT mức offline/unit/build. Backup `/home/minhquan/SAS_PRE_NAV_BACKUP/20261201_0055/`; claim đã xoá.
- **Tiếp theo (user):** mở `app.py` → tab Bản đồ & Điều hướng → **Mở SAS Map Editor**, kéo-thả YAML/PGM thật,
  bấm 6 chế độ preview, từng nút clean + Áp dụng/Undo, Virtual Editor, rồi **SAVE ALL**; duyệt thư mục mới trong
  `~/maps` và giữ map gốc làm baseline.
- **Blocker / chưa verify:** GUI/browser thật, import map thật, Save All lên `~/maps` thật, costmap Nav2 runtime
  và RViz live **NOT TESTED**. Lifecycle ADR-090 chưa xác nhận `active [3]` → BLOCKED trước khi chẩn đoán path.
  KeepoutFilter **BLOCKED** (cần ADR riêng). Dynamic không tự classify người/ghế/xe, không ghi PGM.
  Không restart stack, không goal/`cmd_vel`, không SSH/deploy Pi, không commit/push/reset/clean.

## Cập nhật 2026-12-01 12:56 +07 — ADR-094 Phase 5 (SAS map picker + costmap toggle)

- **Phase:** 5 — vẫn ADR-094; patch tiếp bản SAS đã vendor, không fork editor mới, không CDN/npm/build.
- **Đổi:** `sas_map_editor.py` thêm GET `/api/maps` + `/api/map-file` chỉ đọc (localhost, extension allowlist, chặn path traversal/symlink, 64 MiB); `pre_nav.js/css` thêm panel **MAP TRONG ~/maps**, đọc `?load=`, gọi lại `handleFiles()`, `PN.costmapVisible` + nút Hiện/Ẩn costmap, Save All tự `combined` + nút **Tải lại map vừa lưu**; dashboard xoá toàn bộ tab `SLAM && Nav2`, thay file dialog bằng ô chọn map SAS, gom `*_pre_nav_*/map.yaml` vào `refresh_saved_maps()` theo đường dẫn exact, tách `load_nav_speed_config()`, teleop smoothing publish theo env lúc init (ADR-079/080 giờ opt-in bằng flag/env).
- **Số đo:** `py_compile` PASS; `node --check` PASS; targeted **28 passed**; FULL **741 passed, 3 skipped** (21.52 s; baseline 738 + 3 test); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `sha256sum -c SHA256SUMS` PASS; `tools/docs_check.sh --strict` PASS cuối. Hash `nav2_params.yaml` `22bf75ce…64770`; meta/forms không đổi. Backup `/home/minhquan/SAS_PRE_NAV_BACKUP/20261201_125604/`.
- **Kết quả:** ĐẠT mức offline/unit/build. `~/maps` thật không bị chạm bởi lượt sửa này (test dùng `tmp_path` + `MECANUM_SAS_MAPS_DIR`).
- **Tiếp theo (user):** mở lại `app.py` → tab **Bản đồ & Điều hướng** → nhóm SAS: bấm **Tải lại**, chọn map trong combo, **Mở SAS với map này** hoặc **Chọn làm AMCL/Nav2**; trong SAS thử panel ~/maps, đổi 6 preview, bấm **Hiện/Ẩn costmap**, Save All rồi **Tải lại map vừa lưu**.
- **Blocker / chưa verify:** GUI/browser thật, map thật, Save All lên `~/maps` thật, costmap Nav2 runtime và RViz live **NOT TESTED**; lifecycle ADR-090 `active [3]` **BLOCKED**; KeepoutFilter **BLOCKED** cần ADR riêng. Không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean.
