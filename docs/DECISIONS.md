# DECISIONS — các quyết định kiến trúc (ADR)

> Mỗi quyết định đã chốt ghi 1 mục. **Không tự ý đảo ngược** quyết định đang `ACCEPTED`.
> Muốn đổi: tạo ADR mới, đánh dấu ADR cũ là `SUPERSEDED by ADR-xxx`, ghi lý do.

---

## ADR-153 — Deadman trên Pi khi mất lệnh laptop + giảm tốc Nav2 khi đường truyền xấu
**Trạng thái:** ACCEPTED · 2026-12-06 20:30 · Claude
**Bối cảnh:** log 20:17 (Nav2 đã lên nhờ ADR-152): khi chạy vòng lặp, robot đi vào vùng chi phí và tông tường. Tunnel đứng 0.4–4.1 s liên tục
("Bỏ scan trễ", "encoder telemetry stale", IMU trễ 3 s; Pi `throttled=0x50005`). Sau đó planner báo "Starting point in lethal space".
Kiểm code: watchdog STM32 (300 ms) được làm mới bởi `RPM4` (Pi relay encoder 20 Hz) và `SAFETY,x` (Pi, 0.2 s), không chỉ bởi lệnh
laptop. Interlock Pi bỏ qua mode MANUAL, mà Nav2 cũng gửi `WHEELRPM,MANUAL`. Hệ quả: khi tunnel laptop→Pi đứng, STM32 chạy tiếp lệnh
bánh cuối 1–4 s ⇒ robot đi mù 0.2–0.8 m. Chốt "Nav2 safety stop" trên laptop vô dụng vì lệnh dừng cũng kẹt trong tunnel.
**Quyết định:**
1. `hardware_bridge.py`: ghi mốc thời gian mỗi lệnh trên `/robot/bridge/stm32/tx` (laptop gửi `HB` 10 Hz). `local_safety_stop()` trả
   `True` (⇒ `SAFETY,1`) khi lệnh laptop cũ hơn `laptop_link_timeout_s` (0.45 s, `config/robot.yaml`). Kiểm tra đặt **trước** nhánh MANUAL.
   Lệnh laptop mới tới thì interlock gửi lại ngay `SAFETY,0`. Đây là logic an toàn kiểu deadman, cùng loại với interlock sẵn có, không
   phải logic điều khiển ⇒ không trái luật "Pi chỉ chuyển tiếp".
2. `laptop_controller.py` + `control_logic.link_speed_factor`: đếm sự kiện "scan trễ bị bỏ" / "encoder stale" trong 10 s. Có ≥3 sự
   kiện ⇒ giới hạn tốc độ Nav2 60 %; có ≥8 ⇒ 40 %. Sau 10 s sạch thì về 100 % (nhân vào `/robot/nav2_speed_limit`).
**Không làm:** bù quãng đường đi trong khoảng hở encoder. EKF chỉ fuse *vận tốc* của `/odom_raw` nên một khung gộp không phục hồi được
pose. Thay vào đó, deadman giới hạn khoảng chạy mù ≤ 0.45 s.
**Việc sau (cần nạp lại STM32):** `RPM4` không nên làm mới `lastGatewayMs` trong firmware.
**Hệ quả:** tunnel đứng > 0.45 s ⇒ bánh dừng (có thể khựng khi link chập chờn; đó là đánh đổi có chủ đích). Gốc vẫn là nguồn Pi.

## ADR-152 — Discovery Server cục bộ cho Nav2/AMCL/map_server/SLAM (tách khỏi server chung với Pi)
**Trạng thái:** ACCEPTED · 2026-12-06 20:16 · Claude
**Bối cảnh:** log 20:05: ADR-151 không chạy được (chưa cài sudoers) ⇒ server chung 10.200.0.1:11812 vẫn là bản cũ; bật Nav2
làm journal server vọt 1428 lỗi/phút; `failed to send response to /controller_server/change_state (timeout)` (cả `/map_server`),
lifecycle bringup kẹt. Tunnel Pi cùng lúc nghẽn (124 scan trễ bị bỏ). Nav2/AMCL/map_server/SLAM chỉ dùng topic laptop.
**Quyết định:** `mecanum_robot/app.py` khởi động `fast-discovery-server -i 1 -l 127.0.0.1 -p 11813` (user, mới mỗi lần mở app,
đăng ký `process_groups`). Node laptop: `ROS_DISCOVERY_SERVER=<chung>;127.0.0.1:11813`. Launch `navigation`/`localization`/`slam`
của dashboard: `;127.0.0.1:11813` (chỉ cục bộ). Pi không đổi. Server cục bộ lỗi ⇒ giữ hành vi cũ. Tắt: `MECANUM_LOCAL_DISCOVERY=0`.
**Kiểm chứng:** thử cô lập domain 88: node Nav2 khởi động sau khi server chung đã chết vẫn nhận topic laptop, service trả lời
≈1.2 s. ADR-151 giữ nguyên (tuỳ chọn, giúp phía Pi). Không đổi cơ chế an toàn (collision monitor, scan stale, watchdog).

## ADR-151 — Làm mới Discovery Server khi mở app / `--stop` (participant cũ làm Nav2 chậm dần)
**Trạng thái:** ACCEPTED · 2026-12-06 · code/test/build verified, runtime NOT VERIFIED (sửa đổi một phần quyết định 2026-11-19)
**Bối cảnh:** Lượt 19:55: `lifecycle_manager_navigation` "controller_server was unable to be reached after 15.00s by bond …
Aborting bringup"; recovery dashboard mỗi lệnh 7–40 s. `fast-discovery-server` (Fast DDS 2.6.12) 120 % CPU, 11 654 lỗi
`DISCOVERY_DATABASE Error: Matching unexisting participant` từ khi khởi động 15:11, tốc độ tăng dần (216→624/phút). Lượt chạy tốt
duy nhất (15:16) là ngay sau khi server mới bật. Mỗi lần tắt/bật app/Nav2 để lại participant cũ trong DB server ⇒ discovery
service/bond của node mới ngày càng trễ.
**Quyết định:** Launcher `app.py::refresh_discovery_server_if_stale()` — sau khi giữ khoá một-instance (chưa có node laptop),
nếu server đã chạy ≥ 600 s thì `sudo -n systemctl restart fastdds-discovery.service`; thiếu quyền ⇒ in hướng dẫn, chạy tiếp.
`run_robot.sh --stop` gọi cùng hàm sau khi dừng tiến trình. `install_laptop_units.sh` cài `/etc/sudoers.d/mecanum-discovery`
(NOPASSWD chỉ lệnh restart đó, kiểm `visudo -cf`). Pi tham gia lại do luồng sẵn có (`wait_for_hardware_dds` → khôi phục gateway
một lần lúc mở app). `bond_timeout` 15 → 30 s. Vẫn **không** restart server khi tunnel rớt lúc đang chạy (giữ lý do 2026-11-19).
`MECANUM_REFRESH_DISCOVERY=0` để tắt.
**Hệ quả:** Mỗi phiên bắt đầu với server sạch. Phát hiện node Nav2 chết chậm hơn (30 s) — an toàn vẫn do collision monitor,
ngắt `/scan/local` stale và watchdog STM32.

---

## ADR-150 — Bỏ scan trễ khỏi /scan/local; áp range dynamic của SAS; nút xoá tất cả điểm đến
**Trạng thái:** ACCEPTED · 2026-12-06 · code/test/build verified, runtime NOT VERIFIED
**Bối cảnh:** Lượt 19:40: A→B tốt, B→C loay hoay ~150 s (lượt trước một đoạn khác 48 s); controller "Optimizer fail to compute
path" ngay khi nhận goal, 177 lần lỡ nhịp 20 Hz; collision_monitor "source timestamps differ 1.3–1.45 s". Người dùng thấy chấm
đỏ/hồng hiện ra ở vùng trống khi robot chạy. Bản đồ tĩnh sạch (không cụm nhiễu; khe hẹp nhất B→C 0,35 m > 0,236 m). Nguyên nhân:
(1) `on_scan` đóng dấu lại mọi scan theo giờ laptop lúc nhận, nên scan bị tunnel giữ ~1 s được vẽ tại tư thế *hiện tại* ⇒ tường
lệch vào vùng trống; (2) `dynamic.obstacle_range_m/raytrace_range_m` (2,5/3,0 m) của SAS không được áp — local costmap vẫn ghi tới
4,5 m, nơi sai lệch góc/thời gian lớn gấp ~2 lần.
**Quyết định:** `control_logic.ScanLatencyGate`: độ trễ = giờ nhận − stamp gốc Pi; mốc nền = min trượt 30 s (triệt lệch đồng hồ);
trễ vượt mốc > 0,35 s ⇒ không phát `/scan/local` (SLAM/AMCL/Nav2), sector an toàn vẫn dùng range thô; trễ liên tục ≥ 3 s ⇒ lấy lại
mốc (đồng hồ Pi bị chỉnh, không phải nghẽn). Scan bị bỏ không làm mới `last_nav_scan_time` ⇒ nghẽn kéo dài kích hoạt dừng an
toàn "/scan/local stale" có sẵn (dừng chờ thay vì chạy theo dữ liệu cũ). Tham số `scan_max_extra_latency_s: 0.35` (0 = tắt),
`scan_latency_window_s: 30.0`. `costmap_profile_loader`: áp `obstacle_max_range`/`raytrace_max_range` (raytrace ≥ obstacle + 0,5 m,
kẹp 0,5–10 m). Dashboard: nút "Xóa tất cả điểm đến" (xác nhận, chặn khi vòng lặp chạy, lưu `.bak`).
**Hệ quả:** Ít vật cản ma hơn; khi tunnel nghẽn robot có thể đứng chờ ngắn. Gốc nghẽn (Pi sụt áp `0x50005`) vẫn cần thay nguồn.
Hoàn tác: `scan_max_extra_latency_s: 0`.

---

## ADR-149 — Recovery Nav2: lượt sau chỉ cứu node còn lỗi, tối đa 5 lượt, nhãn tiến độ
**Trạng thái:** ACCEPTED · 2026-12-06 · code/test/build verified, runtime NOT VERIFIED (mở rộng ADR-148)
**Bối cảnh:** Lượt 19:23: lifecycle manager kẹt ngay ở `smoother_server` (mất phản hồi `change_state`). Recovery ADR-148 đưa lần lượt
smoother→planner→behavior→bt_navigator→waypoint_follower→velocity_smoother lên ACTIVE (mỗi bước 5–7 s), `collision_monitor`
configure xong lúc …954 thì Nav2 bị tắt lúc …959 (`preshutdown`) — tức recovery đang đúng hướng nhưng chậm (~170 s) và người dùng
không biết phải chờ (RViz panel Navigation 2 báo "unknown" vì hỏi chính lifecycle manager đang kẹt).
**Quyết định:** `navigation_recovery_targets(failed)`: lượt đầu kiểm cả 8 node, lượt sau chỉ node còn lỗi (giữ thứ tự Nav2) — bỏ các
get_state tốn vài giây cho node đã ACTIVE. `NAVIGATION_RECOVERY_DELAYS_MS = (60,150,240,330,420) s`, tối đa 5 lượt. Nhãn Nav2:
"Nav2 đang khởi động: k/8 phần (còn: …) — đợi, chưa nhận goal" → "Nav2: sẵn sàng (8/8 phần) — có thể gửi goal".
Không đổi Discovery Server/tunnel/launch/nav2_params/an toàn.
**Hệ quả:** Người dùng thấy rõ tiến độ và thời điểm gửi goal được. Gốc (phản hồi DDS chậm/mất do tunnel chập chờn, Pi sụt áp
`0x50005`) vẫn cần xử lý phần cứng.

---

## ADR-148 — Recovery lifecycle Nav2 phải làm xong: hạn chót theo số node, cứu lại tối đa 3 lần
**Trạng thái:** ACCEPTED · 2026-12-06 · code/test/build verified, runtime NOT VERIFIED (mở rộng ADR-088/128)
**Bối cảnh:** Lần chạy 19:15: `lifecycle_manager_navigation` configure xong 7 node, `collision_monitor` xử lý chậm 6,4 s rồi
`failed to send response to /collision_monitor/change_state (timeout)`. Lifecycle manager Humble chờ phản hồi vô hạn ⇒ kẹt ở
"Configuring collision_monitor", không activate node nào. Recovery dashboard ở 60 s chỉ activate được 3/8 node trong hạn cố định 18 s
(mỗi activate 5–6 s vì phản hồi DDS chậm; Pi `throttled=0x50005`), mốc 90/120 s bị bỏ vì chỉ cho 1 lần ⇒ `bt_navigator` inactive,
RViz "Goal was rejected by server", không có đường đi.
**Quyết định:** `lifecycle_recovery_budget_s(n) = clamp(10·n, 18, 90)` (navigation 80 s, localization 20 s); `_check_navigation_health`
mốc `NAVIGATION_RECOVERY_DELAYS_MS = (60, 150, 240) s`, tối đa 3 lần, chỉ cứu lại khi lần trước còn node lỗi
(`_navigation_recovery_failed`) và không chồng lượt đang chạy; nhãn Nav2 báo "Nav2 đang khởi động lại (còn: …) — chưa nhận goal".
Mốc đầu vẫn 60 s (không tranh manager đang chạy bình thường). Không đổi nav2_params/launch/BT/an toàn.
**Hệ quả:** Khi manager kẹt vì mất phản hồi, dashboard vẫn đưa đủ 8 node lên ACTIVE trong ~60–150 s. Gốc (DDS chậm do Pi sụt áp /
tunnel) vẫn cần xử lý phần cứng.

---

## ADR-147 — Pi vừa tự khởi động lại: app.py chờ đồng hồ Pi đồng bộ; probe localization 20/40 s
**Trạng thái:** ACCEPTED · 2026-12-06 · code/test/build verified, runtime Nav2 NOT VERIFIED
**Bối cảnh:** Lần chạy 19:06 Nav2 không lên. Pi tự khởi động lại lúc 19:03 (hôm nay 3 lần: 17:10, 17:17, 19:03;
`throttled=0x50000`). Sau boot đồng hồ Pi lệch ~90 s tới khi timesyncd liên lạc được NTP laptop qua tunnel (19:07:27) ⇒ IMU +90 s,
AMCL "extrapolation into the future", scan bị bỏ; tunnel rớt 20 s, laptop mất encoder/scan/STM32, `tun0` Pi drop 1420 gói ⇒
`map_server`/`controller_server` `change_state (timeout)`. Dashboard còn gửi `configure` cho `map_server` ở mốc 5 s, trước cả khi
`lifecycle_manager_localization` bắt đầu bringup (cùng loại race ADR-128 đã sửa cho navigation).
**Quyết định:** (1) `app.py` `check_pi_boot_and_clock`: SSH chỉ đọc `/proc/uptime`, `get_throttled`, chờ ≤ 60 s
`NTPSynchronized=yes`, in độ lệch đồng hồ; cảnh báo khi Pi chạy < 10 phút hoặc lệch > 2 s. Không đổi gì trên Pi.
(2) Probe `_check_localization_health` 5/15 s → 20/40 s. Navigation 60/90/120 s và `_recover_lifecycle_nodes` giữ nguyên.
**Hệ quả:** Không mở dashboard khi đồng hồ Pi còn lệch (trừ khi hết 60 s, có cảnh báo); bớt tranh lifecycle. Pi tự reboot do nguồn
vẫn phải xử lý phần cứng (nguồn 5 V/3 A).

---

## ADR-146 — Robot tới được đích: không xoá lệnh tiếp cận cuối, dung sai planner ≤ goal checker, ẩn mũi tên /odom RViz
**Trạng thái:** ACCEPTED · 2026-12-06 · code/test/build verified, runtime robot NOT VERIFIED
**Bối cảnh:** Vòng lặp 3 điểm × 5 vòng dừng sau điểm A. Log: robot đứng cách A ~16 cm, MPPI ra lệnh tiếp cận nhỏ
(`pre-CollisionMonitor 0.016/0.000/-0.043`) nhưng `laptop_controller` xoá về 0 vì deadzone cứng `xy ≤ 0.02 && |wz| < 0.12`
⇒ "Failed to make progress" ⇒ thử lại 3 lần ⇒ vòng lặp dừng an toàn. Thêm: `GridBased.tolerance 0.15` > `xy_goal_tolerance 0.08`.
Mũi tên xanh trong RViz 2D là display `Odometry (/odom)` (frame odom, lệch khi AMCL sửa map→odom). ADR-142 (đã rollback) đổi
progress checker + MPPI batch + lifecycle/watchdog dashboard cùng lúc và Nav2 kẹt lifecycle.
**Quyết định:** (1) `control_logic.nav_command_is_noise`: chỉ xoá lệnh dưới CẢ HAI ngưỡng `nav_tiny_cmd_xy_mps 0.008` và
`nav_tiny_cmd_wz_radps 0.03` (param mới, `robot.yaml`); lệnh lớn hơn đi vào `nav_low_speed_boost_factor` sẵn có (sàn 16 RPM,
không vượt giới hạn Nav2; lệnh bị Collision Monitor hạ vẫn không được nâng). (2) `GridBased.tolerance 0.10`,
`xy_goal_tolerance 0.12`. (3) Goal RViz phát `external_goal` ⇒ dashboard dừng vòng lặp, không huỷ goal mới.
(4) Tắt `Odometry (/odom)` trong 2 file RViz 2D + `rviz_mode_manager` tắt lại cho config cũ.
**Không đổi:** `SimpleProgressChecker`, `batch_size 400`, lifecycle/recovery dashboard, BT, giới hạn tốc độ, watchdog, stale-check.
**Hệ quả:** Robot đi nốt 8–16 cm cuối và Nav2 báo SUCCEEDED; sai số điểm cuối có thể tới 12 cm (tab Kiểm thử ghi số thật).
Rollback: `~/NAV2_ADR146_BACKUP/20261206_1854/`.

---

## ADR-145 — Rollback ADR-144 về dashboard Claude đã chạy
**Trạng thái:** ACCEPTED · 2026-12-06 · rollback code/test/build verified, runtime Nav2 NOT VERIFIED
**Bối cảnh:** Sau ADR-144, người dùng báo Nav2 vẫn không chạy; trước đó làm việc với Claude thì robot chạy được.
Log live 17:14 cho thấy `lifecycle_manager_navigation` kẹt ở `Configuring waypoint_follower`, node này báo
`failed to send response to /waypoint_follower/change_state (timeout)`, sau đó `controller_server`/`smoother_server`
mới active muộn. ADR-144 đã bỏ cơ chế tự recovery của dashboard, nên khi lifecycle manager gặp timeout DDS quen thuộc,
Nav2 không còn đường tự lên nữa. So hash cho thấy 5/6 file runtime hiện tại đã trùng byte với backup
`/home/minhquan/NAV2_DELIVERY_LOOP_BACKUP/20261206_1606/`; chỉ `dashboard.py` khác.

**Quyết định:**
1. Khôi phục `mecanum_robot/dashboard.py` từ `/home/minhquan/NAV2_ADR144_BACKUP/20261206_1654/dashboard.py`
   (hash `5efeecdd…39b5a`, trùng byte với backup Claude `20261206_1606`).
2. Khôi phục `test/test_dashboard_lifecycle_recovery_adr087.py` từ cùng backup; giữ dummy
   `test_sas_map_editor_ui.py` tương thích cả `_check_navigation_health` cũ.
3. Đánh dấu ADR-144 là **SUPERSEDED by ADR-145**. Không áp lại ADR-144 cho tới khi có cơ chế recovery an toàn
   được test live. Giữ nguyên ADR-143 (chưa áp lại ADR-142), `nav2_params.yaml`, hai RViz 2D và `ros_bridge.py`.
4. Việc sửa gốc lifecycle/DDS (không gửi `change_state` chen vào manager, bỏ CLI fallback ngắn hạn, restart cả
   nhóm navigation nếu manager kẹt) tách thành ADR riêng sau khi bản Claude đã chạy lại.

**Hệ quả:** Quay về đúng hành vi dashboard Claude đã chạy: timer recovery 60/90/120 s được khôi phục. Đây là bản
known-good để kiểm tra robot thật, không phải bản đã sửa gốc race. ADR-142 vẫn chưa áp lại; vòng lặp 3 điểm vẫn
dùng tolerance/progress checker cũ cho tới khi Nav2 khởi động ổn định.

**Verification:** `dashboard.py` hash `5efeecdd…39b5a`; `py_compile` PASS; targeted lifecycle/SAS ADR-140 **13 passed**;
build/full suite ghi ở `CHANGELOG.md`/`STATUS.md`. Runtime bật Nav2 + costmap + waypoint **NOT VERIFIED** — cần chạy
`./run_robot.sh --lite` trên robot thật.

---

## ADR-144 — Navigation chỉ quan sát lifecycle; khôi phục Nav2 thủ công có generation token
**Trạng thái:** SUPERSEDED by ADR-145 (rollback 2026-12-06; giữ làm lịch sử) · bản gốc ACCEPTED 2026-12-06 · runtime Nav2 NOT VERIFIED
**Bối cảnh:** Sau ADR-143, nguyên nhân nghi ngờ là race ADR-088/122/123/128: dashboard dùng nhiều
`QTimer.singleShot(60/90/120 s)` gọi `_check_navigation_health`; callback không bị hủy khi Nav2 stop/restart.
`_recover_lifecycle_nodes` chỉ kiểm tra `_launch_alive(role)`, nên thread của phiên cũ vẫn có thể chạy sang launch mới.
Khi node còn `inactive`, vòng lặp gửi `activate` mỗi 0,5 s; log cho thấy 5 lần gửi trong lúc
`lifecycle_manager_navigation` đang configure `controller_server`, sau đó có
`failed to send response to /controller_server/change_state (timeout)`. Ngoài ra `_check_navigation_health`
tiêu thụ `_navigation_recovery_attempts` trước khi recovery thực sự được lên lịch.

**Quyết định:**
1. Tắt auto-recovery lifecycle navigation. `start_nav2()` tăng `_navigation_generation`, hủy timer cũ và chỉ tạo
   một `_nav_health_timer` một lần sau 90 s.
2. `_report_navigation_health(generation)` và `_navigation_health_worker` chỉ ĐỌC state 8 node qua client rclpy
   của dashboard (`timeout` 2 s/node), phát `navigation_health_result`; tuyệt đối không gửi `configure`/`activate`.
3. Nếu có node chưa active, dashboard ghi log `[ADR-144]`, cảnh báo trên status bar và bật nút
   **“Khôi phục Nav2 (thủ công)”**. Không tự sửa lifecycle.
4. `recover_navigation_lifecycle()` yêu cầu Nav2 đang chạy, tuổi ≥ 90 s, người dùng xác nhận; chạy trong thread nền
   với generation hiện tại. Mỗi node tối đa 1 lần `configure`, 2 lần `activate`, deadline 18 s cho cả danh sách.
5. `_stop_nav2_process()`/reset tăng generation, dừng timer, xóa `_navigation_recovery_attempts` và
   `_navigation_health_reported`, tắt nút. Worker kiểm tra generation trước mỗi node và trước khi phát kết quả;
   kết quả recovery thủ công phát qua `navigation_recovery_done(generation, ...)` để UI bỏ kết quả của phiên cũ.
6. Fallback localization ADR-088 giữ nguyên (không dùng generation, vẫn tự khôi phục map_server/amcl).

**Hệ quả:** Dashboard không còn chen `change_state` vào lúc lifecycle manager đang configure, nên loại bỏ đường gây
timeout `controller_server` đã thấy ở ADR-142/143. Nav2 khởi động bình thường không cần thao tác thêm. Nếu lifecycle
thật sự kẹt, người dùng phải bấm nút thủ công; thao tác này vẫn có thể race nếu manager chưa dừng, nên chỉ bật sau 90 s
và có hộp xác nhận. Không đổi `nav2_params.yaml`, launch lifecycle, BT/planner/controller hay cơ chế an toàn.

**Verification:** targeted `test_dashboard_lifecycle_recovery_adr087.py` **15 passed**; full robot suite và build ghi ở
`docs/CHANGELOG.md`/`docs/STATUS.md`; `py_compile` PASS. Runtime bật Nav2 + costmap + waypoint vẫn **NOT VERIFIED** —
cần chạy `./run_robot.sh --lite` trên robot thật.

---

## ADR-143 — Rollback ADR-142 về bản trước thay đổi delivery loop
**Trạng thái:** ACCEPTED · 2026-12-06 · rollback test/build verified, runtime Nav2 NOT VERIFIED
**Bối cảnh:** Sau ADR-142, người dùng bật Nav2 thì dashboard có cảm giác đơ, costmap trống và waypoint không dùng được.
Log cho thấy `map_server`/`amcl` đã ACTIVE và map nạp đúng, `controller_server` load `PoseProgressChecker` + MPPI bình thường,
nhưng `lifecycle_manager_navigation` kẹt ở `Configuring controller_server`; có
`failed to send response to /controller_server/change_state (timeout)` và dashboard ADR-088 gửi
`activate ... (inactive)` lặp 5 lần. Vì `controller_server/local_costmap` chưa active nên
`/global_costmap/costmap`, `/local_costmap/costmap` không publish; waypoint/NavigateToPose chưa sẵn sàng.
Lỗi xảy ra trước khi gửi goal nên không phải do tolerance/progress checker/batch_size, nhưng người dùng yêu cầu
đưa robot về trạng thái Claude đã chạy tốt trước khi thử tiếp.

**Quyết định:**
1. Khôi phục 6 file từ `/home/minhquan/NAV2_DELIVERY_LOOP_BACKUP/20261206_1606/`:
   `config/nav2_params.yaml`, `rviz/mecanum_mapping.rviz`, `rviz/mecanum_nav2.rviz`,
   `mecanum_robot/dashboard.py`, `mecanum_robot/ros_bridge.py`, `mecanum_robot/rviz_mode_manager.py`.
2. Gỡ test/assert ADR-142 đã thêm để bộ test khớp code rollback. Giữ backup trạng thái ADR-142 tại
   `/home/minhquan/NAV2_DELIVERY_LOOP_ROLLBACK_BACKUP/20261206_1632/` để có thể tham khảo/áp lại từng bước.
3. Chưa áp lại ADR-142 cho tới khi Nav2 lifecycle khởi động ổn định và được xác minh. Khi áp lại, làm từng thay đổi nhỏ,
   bắt đầu bằng ẩn `/odom` RViz (rủi ro thấp), rồi mới tới tolerance/progress checker/watchdog.

**Hệ quả:** Nav2 trở về hành vi trước ADR-142; mũi tên `/odom` xanh trong RViz 2D và các hạn chế vòng lặp cũ quay lại.
Test robot **773 passed, 2 skipped**; build `mecanum_robot` PASS; `py_compile` PASS. Runtime 3 điểm × 3 vòng vẫn **NOT VERIFIED**.
Nếu rollback vẫn kẹt lifecycle, nguyên nhân nằm ở race lifecycle/DDS (nhóm ADR-122/123/128), không phải ADR-142;
bước tiếp theo là hủy timer recovery cũ và không gửi `activate` khi lifecycle manager đang configure — đã thử ở ADR-144 nhưng phải rollback ở ADR-145 vì Nav2 không tự lên.

---

## ADR-142 — Vòng lặp delivery tin cậy: dung sai planner khớp goal, progress checker theo pose, watchdog dashboard, ẩn odom RViz
**Trạng thái:** SUPERSEDED by ADR-143 (rollback runtime 2026-12-06; giữ làm lịch sử)
**Bối cảnh:** Log Nav2 cho thấy robot tới gần A (~16 cm) nhưng goal bị hủy thay vì `SUCCEEDED`; mỗi lần lỗi dashboard
thử lại rồi dừng sau 3 lần. Nguyên nhân cấu hình: `GridBased.tolerance: 0.15` cho phép điểm cuối cách goal tới 15 cm
trong khi `xy_goal_tolerance: 0.08`; `use_final_approach_orientation: false` nên hướng cuối đường không khớp hướng
goal A/B/C; `SimpleProgressChecker` chỉ tính tịnh tiến nên quay tại chỗ bị coi là “không tiến bộ” sau 20 s. Dashboard
không có watchdog từng goal, dừng ngay khi một mẫu pose cũ, không hủy goal khi `/scan/local` cũ, và goal RViz
preempt vòng lặp mà không dừng bookkeeping. Mũi tên xanh trong RViz 2D là display `Odometry (/odom)` thô trong frame
`odom`, bị lệch trước robot sau khi AMCL sửa `map→odom`, không phải đường đi Nav2.

**Quyết định:**
1. `nav2_params.yaml`: `GridBased.tolerance: 0.05` (nhỏ hơn goal checker 0.08), `use_final_approach_orientation: true`;
   thay `SimpleProgressChecker` bằng `nav2_controller::PoseProgressChecker` với `required_movement_radius: 0.05`,
   `required_movement_angle: 0.15`, `movement_time_allowance: 25.0`. Giữ `xy_goal_tolerance: 0.08`, `yaw_goal_tolerance: 0.2`.
2. Áp fallback ADR-075: `batch_size: 400 → 300`, giữ 20 Hz, `time_steps: 20`, `model_dt: 0.1`, critics/limits/smoother.
3. Dashboard: watchdog goal theo tiến bộ (30 s không tiến bộ, timeout tổng theo quãng đường 45–240 s) ⇒ hủy goal và thử lại;
   chờ pose/scan tối đa 5 s trước khi gửi goal thay vì dừng ngay; `/scan/local` cũ giữ 5 s rồi hủy goal (không ghi va chạm);
   cho phép pose map cũ ≤ 30 s khi odom xác nhận robot đứng yên.
4. Goal ngoài: `ros_bridge.on_goal_pose()` phát `external_goal` trước khi gửi; dashboard dừng vòng lặp nhưng không hủy goal mới.
5. RViz: tắt `Odometry (/odom)` mặc định ở `mecanum_mapping.rviz` và `mecanum_nav2.rviz` (giữ display để bật debug);
   `rviz_mode_manager` tắt lại `/odom` cho config 2D cũ. Giữ mũi tên cam 3D.

**Hệ quả:** Planner kết thúc trong ngưỡng goal, quay căn hướng cuối không còn bị coi là kẹt, loop có watchdog và không
bị goal RViz preempt lặng lẽ; RViz 2D không còn mũi tên xanh gây nhầm với plan. Không đổi cơ chế an toàn, không đổi
AMCL `update_min_d/a`, không đổi topic/protocol. Test: robot **779 passed, 2 skipped**; build `mecanum_robot` PASS.
Backup tại `/home/minhquan/NAV2_DELIVERY_LOOP_BACKUP/20261206_1606/`. Runtime 3 điểm × 3 vòng vẫn **NOT VERIFIED** vì `/scan/local`
từng mất 8–10 s, tunnel/gateway chập chờn và Pi báo `get_throttled=0x50000`.

---

## ADR-141 — AI "Robot Mecanum" tập trung việc robot; khớp lệnh theo từ trọn vẹn; gọi "robot" mới trò chuyện
**Trạng thái:** ACCEPTED · 2026-12-06 (mở rộng ADR-135/106)
**Bối cảnh:** Người dùng: đang trò chuyện thì AI nghe nhầm yêu cầu; chỉ muốn AI tập trung việc robot. Nguyên nhân: `needs_action` khớp
CHUỖI CON ("tiến" khớp "tiếng việt"/"tiến độ", "tìm" khớp "tìm hiểu", "quay" khớp "quay phim") ⇒ câu thường thành lệnh và lọt qua cổng
giọng nói (lệnh được miễn wake word); wake word + lọc ngoài miền chỉ bật ở `--free-ai`; câu ngoài lề đi LLM trò chuyện tự do.
**Quyết định:** (1) `ai_intent.has_phrase` khớp cụm từ trọn vẹn; `NON_ACTION_PHRASES` (tiến độ/bộ/sĩ/hành…, tìm hiểu/cách/việc, kiếm
tiền/sống, quay phim/video, lùi lịch/ngày…) bỏ trước khi khớp `needs_action` và `parse_search_command`; `is_robot_related` khớp theo từ,
thêm từ điều hướng/vị trí/trạng thái. (2) `MECANUM_AI_ROBOT_FOCUS=1`: câu không thuộc robot (trừ chào hỏi `fast_reply`) ⇒ trả lời cố
định `ROBOT_FOCUS_REPLY`, không gọi LLM; `CHAT_SYSTEM_PROMPT` chỉ trong phạm vi robot. (3) `run_robot.sh`: wake word "robot" + lọc
ngoài miền + robot focus cho MỌI chế độ có AI (người dùng chọn cần gọi "robot"); lệnh ngắn rõ ràng / "dừng" vẫn không cần gọi tên.
**Hệ quả:** Bớt lệnh giả từ câu thường; hỏi/trò chuyện bằng giọng phải có "robot …"; câu ngoài lề nhận một câu ngắn. `MECANUM_AI_ROBOT_FOCUS=0`
quay về trò chuyện tự do. Chưa thử nói thật với micro.

## ADR-140 — Tab Bản đồ tinh gọn: bỏ mục AMCL riêng; "Bật Nav2" tự bật AMCL, "Tắt Nav2" tắt cả hai
**Trạng thái:** ACCEPTED · 2026-12-06 (thay nút Bật/Tắt AMCL riêng; ADR-139 dùng chuỗi mới)
**Bối cảnh:** Người dùng muốn tinh gọn: xoá mục AMCL, bật Nav2 thì tự bật AMCL, giữ danh sách bản đồ (đặt tại Nav2); chọn "Tắt Nav2"
tắt cả Nav2 + AMCL.
**Quyết định:** Một hộp "2) NAV2 — bản đồ, định vị (AMCL tự bật) & tự hành" chứa ô chọn bản đồ cũ (`map_combo`, alias
`amcl_map_combo`/`nav_map_combo`, Tải lại/Xóa map), nhãn AMCL/Nav2, "Bật Nav2 (tự bật AMCL)" / "Tắt Nav2 + AMCL". `start_nav2`: không
SLAM và AMCL chưa chạy hoặc đang chạy map khác ⇒ `start_amcl()` (đổi map ⇒ nạp lại), chờ `_nav2_after_amcl_ready` (≤ 15 s, đúng map +
scan tươi) rồi tiếp tục luồng cũ (chờ pose map 8 s, mọi kiểm tra giữ nguyên). SLAM đang chạy ⇒ Nav2 trên SLAM như cũ. `stop_nav2` ⇒
dừng Nav2 rồi `stop_amcl()` (không đụng SLAM). SAS "Bật AMCL + Nav2" ⇒ dừng AMCL/Nav2 cũ rồi `start_nav2()`.
**Hệ quả:** Bớt một mục và hai nút; không đổi cơ chế an toàn. Lần bật Nav2 sau "Tắt Nav2" cần pose ban đầu (vị trí đã lưu hoặc 2D Pose
Estimate). `start_amcl`/`stop_amcl` vẫn là hàm nội bộ (AI, SAS, SLAM).

## ADR-139 — SAS: chọn map SLAM ở panel trái, lưu một lần mỗi lượt sửa, "Lưu & gửi" bật AMCL + Nav2
**Trạng thái:** ACCEPTED · 2026-12-06 (thay phần "Nav2 không tự bật" của ADR-098)
**Bối cảnh:** Người dùng không thấy danh sách map SLAM trong SAS (ô chọn nằm khuất trong tab "Lưu"); muốn Save đưa map đã sửa sang
GUI, bật AMCL + Nav2; mỗi lượt sửa chỉ lưu một lần, không tạo nhiều bản giống nhau. ~/maps còn 3 thư mục `*_pre_nav_<giờ>` từ trước
khi SAS lưu đè, làm rối danh sách.
**Quyết định:** (1) Ô chọn ~/maps ở đầu panel FILES trái, nhóm theo map SLAM (`[SLAM gốc]` rồi `[Đã sửa]`), chọn là mở;
`list_saved_maps` thêm `group`, bỏ `quarantine*`. (2) `pre_nav_api.save_all`: mọi file sắp ghi trùng từng byte ⇒ `UNCHANGED`, không ghi,
không .bak; JS vẫn chặn lưu khi chưa đổi. SLAM gốc không bị ghi đè (lần đầu ⇒ `<tên>_edited` cố định). (3) Dashboard
`_on_sas_map_saved`: hỏi một lần (`_confirm_sas_run`); "Bật AMCL + Nav2" ⇒ STOP, dừng Nav2/AMCL cũ, chọn map, bật AMCL, chờ (≤ 15 s)
AMCL đúng map + scan tươi ⇒ `start_nav2()` (giữ mọi kiểm tra). Robot đứng yên tới khi có 2D Pose Estimate + goal. "Chỉ lưu" ⇒
không đổi AMCL/Nav2 (nếu đang tắt thì chọn sẵn map). (4) Dọn ~/maps: bản mới nhất mỗi map đổi tên `<map>_edited`
(DoAn…161439, map3…030612), bản trùng DoAn…161430 ⇒ `quarantine_20261206/`; con trỏ `sas_last_saved.json` /
`virtual_layer_meta.json` cập nhật (bản cũ `.bak-adr139`).
**Hệ quả:** Danh sách SAS/AMCL/Nav2: mỗi map SLAM + một bản đã sửa. "Lưu & gửi" chỉ tới GUI khi SAS mở từ dashboard. Chưa thử bấm
trên robot thật.

## ADR-138 — Dải chi phí liền mạch hai phía tường bao (vùng chưa biết sát tường) — SAS + RViz, chỉ hiển thị
**Trạng thái:** ACCEPTED · 2026-12-06 (bổ sung ADR-137)
**Bối cảnh:** Ảnh SAS (Combined) sau ADR-137: phía NGOÀI tường bao là vùng chưa biết ⇒ preview tô xám bỏ qua cost đã tính, dải chỉ lộ ra
ngoài mép map (padding ADR-114) với alpha 0.85 ⇒ mờ, lệch khỏi tường. Ảnh mẫu arXiv: dải bám đều hai phía mọi tường. RViz cũng vậy:
Nav2 `inflate_unknown: false` chỉ đặt 253 cho ô chưa biết trong bán kính nội tiếp, phần còn lại 255 ⇒ xám.
**Quyết định:** CHỈ HIỂN THỊ — ô chưa biết trong bán kính inflation tô màu dải: SAS `buildPreviewImage` dùng `sCost` của ô đó; RViz
`costmap_texture.display_inflate_levels` (khoảng cách tới ô 100, công thức Nav2, dịch cost→level) trong `costmap_visualizer.texture_marker`.
Alpha inflation chế độ Combined = 1.0. Không bật `inflate_unknown` (planner sẽ coi ô chưa biết sát tường là đi được). Xa hơn bán kính vẫn xám.
**Hệ quả:** Dải cyan → hồng → lavender liền mạch hai phía tường bao trên SAS và RViz. RViz không đệm texture ra ngoài mép map
(quad đục sẽ vẽ khung) — dải ngoài mép map chỉ có ở SAS.

## ADR-137 — Dải màu static costmap = ảnh tham chiếu arXiv "Natural-Language to Nav2" (SAS + RViz, chỉ hiển thị)
**Trạng thái:** ACCEPTED · 2026-12-06 (thay token màu static của ADR-096; byte cost / Nav2 params không đổi)
**Bối cảnh:** Người dùng muốn dải màu costmap vật cản tĩnh trong SAS map editor và RViz giống 100 % ảnh arXiv (đang ~90 %). Đo pixel ảnh
mẫu (mặt cắt qua tường): tường (69,9,73) · inscribed (195,251,253) · inflation HAI TÔNG: hồng (220,182,202) ~43 % bề rộng rồi lavender
(202,181,223) tới mép, cắt gọn sang trắng · trống (254,254,254). Bản cũ nội suy theo COST (cost Nav2 giảm theo hàm mũ ⇒ gần cả dải rơi
vào màu xa nhạt), màu xa sai họ (hồng nhạt), alpha 0.88–0.90 làm nhạt mọi dải. Người dùng chọn: chỉ đổi màu (giữ inflation 0.34 m /
scaling 10), giữ vùng chưa biết xám.
**Quyết định:** Màu dải inflation theo KHOẢNG CÁCH chuẩn hoá t = ln(252/cost)/(k·(R − r_ins)) với k, R, r_ins của Nav2 đang chạy;
t ≤ 0.43 ⇒ hồng #DEB6C8→#DAB6CC, t > 0.43 ⇒ lavender #CCB5DD→#C8B5E1; tường #450949, inscribed #C3FBFD; alpha static free/inflation
1.0. Một nguồn: `pre_nav_palette.js` (`setInflationParams`, `staticLut`, `inflationFraction`) ↔ `costmap_palette.py`
(`sas_costmap_byte_rgb(value, params)`, tham số đọc từ nav2_params qua `costmap_preview.load_costmap_params`) — trùng từng byte (256/256).
`scripts/costmap_palette_match.py` đo ΔE (CIELAB) từng dải so với ảnh mẫu.
**Hệ quả:** ΔE = 0.0 cả 5 dải trên SAS và đường RViz (OccupancyGrid 0..100). Dải màu vẫn rộng hơn ảnh mẫu (R 0.34 m vs ~0.25 m của ảnh)
— đúng khoảng an toàn thật của robot. Tường dày là do dữ liệu map (dùng "Giảm dày tường"), không do màu.

## ADR-136 — Tìm vật tổng quát bằng camera + LiDAR/depth, lọc miền robot
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-12-05
**Bối cảnh:** Người dùng muốn AI free-drive tìm nhiều đồ vật, không chỉ quả bóng;
robot phải dùng LiDAR như giác quan 360°, camera/YOLO như mắt, IMU/odom giữ
hướng; đồng thời bỏ các câu nói ngoài chuyên môn. Code cũ chỉ dùng LiDAR +
`person_near` khi lái, camera depth chưa vào cổng chặn, và chưa có state machine
tìm vật.
**Quyết định:**
1. `search_targets.py`: chuẩn hóa tên tiếng Việt ⇒ nhãn model hiện tại
   (`sports_ball`, `bottle`, `chair`, `cell_phone`…). Target ngoài vocabulary
   trả “chưa nhận diện”, không bịa/không chạy.
2. `parse_search_command()` nhận “tìm/tìm kiếm <vật>”, tạo `Intent search`;
   không phụ thuộc LLM.
3. Search state machine: quay quét 360° → tiến thăm dò 0,35 m nếu an toàn →
   quét lại; tối đa 60 s; thấy target xác nhận 2 khung ⇒ dừng ngay và báo
   khoảng cách/hướng.
4. `motion_blocked()` nhận thêm `depth_front` + `camera_objects`; phía trước lấy
   min(LiDAR, depth, YOLO 3D). IMU/odom (EKF) giữ hướng và phát hiện quay đủ 360°.
5. Voice domain filter `MECANUM_VOICE_DOMAIN_FILTER=1` trong free-ai: lệnh ngắn
   vẫn nhận; chat chỉ nhận câu thuộc robot/cảm biến/bản đồ/tìm vật; câu ngoài
   miền robot bị bỏ trước `/ai/request`.
6. Chưa hỗ trợ tên vật tự do ngoài vocabulary model. Muốn mở rộng phải dùng
   YOLOE vocabulary rộng hoặc open-vocabulary detector (YOLO-World/GroundingDINO)
   và benchmark GPU.
**Hệ quả:** Không đổi arbiter, Nav2, PID/PWM, watchdog; search chỉ chạy mode NL.
Test SITL: fake scan/odom/scene “robot tìm quả bóng” ⇒ “Mình thấy quả bóng cách
1.25 m phía trước. Đã dừng tìm.”; chưa test camera thật vì tunnel/DDS lúc test
mất `/scan`. Tĩnh: AI **146 passed**, robot **746 passed**, 2 skipped.

---

## ADR-135 — Voice free-drive: Silero hai mức, lệnh tất định và bấm AI mới NL
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-12-05
**Bối cảnh:** Log `--free-ai` cho thấy micro `RDP Source` chỉ đạt Silero 0–35 %
trong khi cổng cũ đòi 45 %, nên câu bị bỏ **trước ASR** và không có
`/ai/request`. Ngoài ra assistant tự bật nhưng controller vẫn `STOP`, nên lệnh
di chuyển bị từ chối. Khi hạ cổng, Whisper nghe “tiến” thành “tiếng” và Qwen
0.5B từng đổi “tiến hai mươi cm” thành **20 m**.
**Quyết định:**
1. Silero mặc định `0.30`; nếu `0.20–0.30` vẫn chạy ASR nhưng chỉ chấp nhận
   lệnh robot/lệnh dừng (`needs_action`/`is_stop_command`), bỏ chat/nhiễu.
2. Chuẩn hóa lỗi ASR phổ biến: `tiếng <số>` ⇒ `tiến <số>`,
   `xăng ti mét` ⇒ `cm`; không đổi câu chat không có số/hướng.
3. Lệnh đơn giản (`tiến/lùi/sang trái/phải/chéo/quay`) đi qua bộ parse tất định
   trong `ai_intent.parse_simple_command`, không để LLM tự đổi đơn vị; an toàn
   LiDAR/mode vẫn do `start_motion`/`motion_tick` quyết định.
4. `--free-ai` không ép `MECANUM_AI_ALWAYS_LISTEN=1`; assistant/voice node vẫn
   khởi động nhưng chờ nút AI. Bấm AI mới chuyển `NL` + bật micro/TTS.
5. `MECANUM_MIC_LOOPBACK=1` chỉ là công tắc chẩn đoán để thu `Monitor of RDP Sink`
   khi test TTS vòng lặp; mặc định tắt.
6. Free-ai đặt `MECANUM_WAKE_WORD=robot`: lệnh ngắn (`needs_action`/stop) vẫn
   nhận trực tiếp; chat phải có “robot …”. Mục đích là chặn Whisper biến tiếng
   TV/nền thành câu lệnh.
7. Chặn ASR nếu TTS bắt đầu trong lúc Whisper đang chạy (kiểm tra lại
   `speaking_until` trước khi publish `/ai/request`).
**Hệ quả:** Không đổi arbiter, `/cmd_vel_nl`, LiDAR safety, PID/PWM hay Nav2.
Test phần mềm: TTS “tiến 20 cm” ⇒ ASR “tiến hai mươi cm” ⇒
`/cmd_vel_nl` `x=0.12566 m/s` ⇒ AI “Xong” sau 0.2 m giả lập; “dừng lại” ⇒
Twist 0; câu rác thiếu wake bị bỏ. Test phần cứng thật: Pi online, bánh kê cao,
PWM `165/169/179/169`, RPM `27.0/27.0/26.4/26.2`; “dừng lại” ⇒ PWM 0.

---

## ADR-126 — Một nút AMCL duy nhất; calibration 8 hướng có RViz 3D
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-12-05
**Bối cảnh:** Trong nhóm SAS Map Editor có nút `Chọn làm AMCL/Nav2`, nhưng nó
chỉ gọi `refresh_saved_maps()` để đổi map trong combo, không bật AMCL. Người dùng
hiểu nhầm là nút AMCL thứ hai. Đồng thời cần đo lại 4 bánh 8 hướng sau khi trim
về 0; script calibration cũ gửi PIDW/TRIM dồn nên STM32 có thể bỏ frame.
**Quyết định:**
1. Bỏ nút `Chọn làm AMCL/Nav2` và `activate_sas_map()` khỏi SAS; chỉ giữ một
   nút **Bật AMCL (nạp bản đồ)** trong mục định vị.
2. Giữ `scripts/calibrate_mecanum_8_directions.py` làm nguồn đo/calibration;
   stagger PIDW 0,20 s và gửi TRIM lặp trước verification.
3. Thêm `scripts/8dir_rviz_joint_bridge.py` chỉ đọc encoder ESP32 và publish
   `/joint_states`; không publish motor nên chạy được cùng calibration, đáp ứng
   yêu cầu xem RViz 3D trong lúc test.
4. Chạy 8 hướng × 20 s, nghỉ 5 s; PWM max 200, cân trim PWM 180, verify 35 RPM;
   robot phải kê bánh và app/controller phải tắt để độc quyền cổng STM32.
5. Chỉ lưu trim sau verification pass. Trim bánh rời sàn là provisional; phải
   kiểm tra lại quãng đường trên sàn có tải.
**Kết quả:** trim `[5,-10,9,-5]`, PID `[0.5,2.0,0]`; chênh quãng đường encoder
giữa bánh active ≤1,61%; report `scripts/8dir_calibration_2026-12-05.json`.
**Hệ quả:** Một nguồn chọn map AMCL; calibration có visualization nhưng không
xung đột lệnh motor. Nếu cần đo lại, phải tắt app/controller trước.

---

## ADR-125 — Recovery Nav2 không được bỏ qua Collision Monitor
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-12-05
**Bối cảnh:** Log 03:29 cho thấy `bt_navigator` nhận goal và planner/smoother
tạo path, nhưng `collision_monitor_lifecycle_manager` dừng ở
`Configuring collision_monitor`; `collision_monitor` báo
`failed to send response to /collision_monitor/change_state (timeout)`.
Không có `/cmd_vel_safe` nên `laptop_controller` không nhận lệnh và
`controller_server` báo `Failed to make progress`.
**Nguyên nhân:** `_check_navigation_health()` return sớm khi
`nav2_action_ready=True`. Cờ này chỉ chứng minh `bt_navigator` có
`NavigateToPose`, không chứng minh `collision_monitor` active. Recovery 25/35/50/65 s
vì thế bị bỏ qua đúng lúc collision monitor kẹt.
**Quyết định:**
1. Bỏ early-return theo `nav2_action_ready`; recovery luôn kiểm tra toàn bộ
   `NAVIGATION_LIFECYCLE_NODES`, bao gồm `collision_monitor`.
2. Chỉ bỏ qua khi cả 8 node đã `active` (do `_recover_lifecycle_nodes()` tự no-op).
3. Giữ lịch 25/35/50/65 s để không race lifecycle manager lúc startup.
4. Không đổi Nav2 params, TF/EKF, motor/safety.
**Hệ quả:** Khi collision monitor timeout, dashboard tự activate lại; nếu vẫn
không active, status bar báo lỗi và goal không nên được coi là đã chạy.
Cần live test `collision_monitor active` + `/cmd_vel_safe` trước khi kết luận.

---

## ADR-124 — Waypoint trong RViz, palette SAS cho runtime, goal ngoài tự nhận NAV
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-12-05
**Bối cảnh:** ADR-122 bỏ panel `Navigation 2` để chống treo RViz, nhưng panel đó
chứa nút **Waypoint** nên người dùng mất chức năng. Đồng thời RViz runtime dùng
LUT ADR-091 còn SAS Pre-Nav dùng token ADR-096; cùng một costmap hiển thị hai
bảng màu khác nhau. Goal gửi từ `2D Goal Pose` của RViz không chuyển dashboard
sang `NAV`, nên controller vẫn ở STOP và robot không chạy.
**Quyết định:**
1. Khôi phục panel `nav2_rviz_plugins/Navigation 2` ở hai config 2D để có nút
   Waypoint. `MECANUM_RVIZ_NO_NAV2_PANEL=1` là opt-out nếu một driver WSLg cụ thể
   không ổn định. Các lớp nặng vẫn tắt (particle, trail, Map/cloud trùng).
2. Palette SAS là canonical cho **runtime texture/mesh RViz**: thêm
   `sas_costmap_byte_rgb()`/`sas_costmap_level_rgb()`, `render_costmap_lut_texture()`;
   texture global tô từng ô theo đúng token `pre_nav_palette.js`.
   `MECANUM_COSTMAP_PALETTE=rviz` giữ LUT cũ để so sánh/rollback.
3. Goal từ RViz/external action: `update_navigation()` nhận `sending/accepted/
   route_sending/route_accepted` và tự gọi `set_mode("NAV")` nếu mode chưa NAV.
4. Không đổi byte cost, inflation, `nav2_params.yaml`, TF/EKF, motor/safety.
**Hệ quả:** Waypoint dùng lại được, màu RViz khớp SAS, 2D Goal không bị kẹt STOP.
Nếu panel Navigation 2 vẫn làm treo RViz trên máy cụ thể, dùng env opt-out và
thao tác waypoint qua dashboard/action; không cần bật lại các lớp Map/cloud cũ.

---

## ADR-123 — Dọn process group Nav2 mồ côi trước khi mở launch mới
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-12-05
**Bối cảnh:** Sau khi bật/tắt Nav2 nhiều lần, log live có 2
`lifecycle_manager_navigation` và 2 `collision_monitor_lifecycle_manager` cùng
sống. Manager cũ có `PPID=1`, `PGID=42802`, vẫn gọi `change_state`; manager mới
cũng gọi. `smoother_server`/`collision_monitor` báo response timeout,
`controller_server` kẹt `inactive`, nên action `NavigateToPose` không có và 2D
Pose Goal không làm robot chạy.
**Nguyên nhân gốc:** `Dashboard._stop_launch()` kiểm tra
`process.poll() is not None` rồi return. `poll()` chỉ cho biết leader
`ros2 launch` đã thoát; các node con trong cùng process group vẫn sống. Vì không
kill group, lần launch sau tạo thêm lifecycle manager.
**Quyết định:**
1. Thêm `process_groups.stop_named(name)` để dừng/xóa đúng entry registry
   (`dashboard:navigation`) và kill cả group kể cả leader đã chết.
2. `_stop_launch()` luôn gọi `stop_named()` và `stop_groups([process.pid])`;
   không bỏ qua khi `poll()` khác None.
3. Registry `~/.cache/mecanum_robot/child_groups` vẫn là nguồn dọn chính;
   `run_robot.sh --stop` và app shutdown dùng `stop_registered()`.
4. Trên llvmpipe, tắt thêm AMCL particles/odometry trail/SLAM trail mặc định
   để giảm CPU RViz; bật lại thủ công khi debug.
**Hệ quả:** Không đổi Nav2 params, TF/EKF, motor, safety. Nếu người dùng chạy
Nav2 ngoài dashboard, cơ chế registry không thấy; khi đó phải tự bảo đảm chỉ một
Nav2 stack. Test mới mô phỏng leader chết nhưng child sống và xác nhận group bị kill.

---

## ADR-122 — RViz llvmpipe chỉ dùng một lớp costmap; không race lifecycle Nav2
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-12-05
**Bối cảnh:** Người dùng bật Nav2 rồi bật costmap trong RViz thì toàn bộ RViz đơ.
Log 02:31 cho thấy lúc bấm hiện costmap, Nav2 **chưa publish costmap** (controller_server
chưa active), nên không phải payload costmap làm nghẽn. Cùng lúc:
`controller_server` kẹt inactive, `smoother_server`/`collision_monitor` báo
`failed to send response to .../change_state (timeout)`, `ekf_node` trễ update rate.
Dashboard lại chạy recovery lifecycle ở 6 s/15 s, chồng lên lifecycle manager đang
configure (manager bắt đầu sau 3 s, cần ~20 s). RViz dùng `mecanum_mapping.rviz`,
vẫn bật panel `nav2_rviz_plugins/Navigation 2` (đã ghi nhận segfault trên WSLg/llvmpipe)
và 6 lớp costmap trùng (2 Map, 2 MarkerArray, 2 PointCloud2).
**Quyết định:**
1. `mecanum_mapping.rviz` bỏ panel `Navigation 2`; 2D RViz chỉ dùng một lớp costmap
   MarkerArray mesh (`/global_costmap/visual_mesh`, `/local_costmap/visual_mesh`).
2. Tắt mặc định Map display `/global_costmap/costmap_visual`,
   `/local_costmap/costmap_visual`, hai PointCloud2 costmap và `/map/visual_markers`;
   giữ `/map/visual_mesh` làm nền.
3. `rviz_mode_manager` sanitize cả config runtime/temp/cũ: xóa panel Navigation 2,
   tắt các lớp trùng trên llvmpipe, hạ Frame Rate còn 5; bảo vệ khi người dùng đã
   sửa config.
4. Bỏ display `Nav2 Global Plan (/plan_visual)` khỏi 2 config 2D để không còn đường
   dài xanh trước mũi robot; local plan màu cam vẫn giữ.
5. Dashboard không chạy recovery lifecycle trước 25 s; lịch mới 25/35/50/65 s và
   bỏ qua nếu `NavigateToPose` đã sẵn sàng. Không gửi `change_state` chồng lên
   lifecycle manager.
**Hệ quả:** Không đổi Nav2 params, TF/EKF, motor, safety. Có thể tăng Frame Rate
khi chạy GPU native; nếu RViz vẫn nặng, dùng env `MECANUM_COSTMAP_RENDER=mesh`
hoặc tắt thêm local plan. Cần kiểm live trên robot trước khi chốt.

---

## ADR-121 — Gỡ LabVIEW; tab kiểm thử chuyển động dùng số liệu Nav2/AMCL/odom/LiDAR
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-12-05
**Bối cảnh:** LabVIEW không còn cần cho báo cáo; người dùng cần đo thực nghiệm
Nav2 trên bản đồ chuẩn hóa: số lần thử/hoàn thành/va chạm, tỷ lệ hoàn thành,
sai số trục X/Y/theta và điểm cuối (mean/max/std), odom drift, khoảng cách LiDAR
và latency. Không dùng AI/YOLO/Qwen để suy ra số liệu.
**Quyết định:**
1. Gỡ toàn bộ LabVIEW khỏi dashboard, ROS bridge, launch, entry point, Pi proxy,
   tools và tài liệu tích hợp; không giữ tab ẩn.
2. Tab **Kiểm thử chuyển động** tự đọc `<map>_destinations.json` của bản đồ
   chuẩn hóa đang chọn; người dùng chỉ sửa số lần thử cho từng điểm.
3. Mỗi goal dùng Nav2 `NavigateToPose`, chạy tuần tự theo vòng A/B/C; không gửi
   motor trực tiếp.
4. Số liệu lấy từ: kết quả/feedback Nav2, `/amcl_pose`/TF map, `/odom`,
   `/scan/local`, `safety_stop` STM32. Không dùng scene/YOLO/AI.
5. Sai số X/Y/theta/điểm cuối và odom drift chỉ thống kê trên các lần hoàn
   thành; counters vẫn tính mọi lần thử. Std là độ lệch chuẩn mẫu.
6. “Va chạm” = safety-stop khi robot đang chạy **và** LiDAR đồng thời thấy vật
   cản ≤ 0.35 m. Safety-stop do mất link/gateway với LiDAR trống vẫn dừng test
   nhưng không bị tính là va chạm. Robot không có bumper nên đây không phải phép
   đo chạm vật lý; UI ghi rõ giới hạn này.
7. Không xuất CSV/PNG; biểu đồ QPainter chỉ hiển thị để chụp báo cáo.
8. An toàn: xác nhận trước khi chạy, kiểm tra Nav2/AMCL/map khớp, hủy goal khi
   rời NAV hoặc bấm DỪNG, dừng test ngay khi safety-stop, dừng sau 2 lỗi liên tiếp.
**Hệ quả:** tab mới độc lập với AI và không đổi Nav2 params, TF/EKF, motor,
Qwen/Whisper/TTS/YOLO. Muốn đo va chạm vật lý thật phải bổ sung bumper/limit
switch hoặc thuật toán IMU shock và hiệu chỉnh riêng.

---

## ADR-120 — Giữ pipeline YOLO preprocessing hiện tại; không thêm ROI/tracker/enhancement
**Trạng thái:** ACCEPTED · 2026-12-05
**Bối cảnh:** Audit luồng Pi camera → `camera_hub` → `scene_perception` → YOLO11n
ONNX. Camera MJPEG 640×480@6, latest-frame mailbox, không ROS image topic.
Preprocessing hiện tại: JPEG decode → `frame_stats`/`quality_gate` → gamma có
điều kiện → letterbox 640 pad 114 → BGR→RGB một lần → `/255` float32 → YOLO
CUDA. Không ROI, không CLAHE/blur/sharpen/super-resolution, không tracker.
**Quyết định:**
1. Giữ nguyên camera acquisition, latest-frame, HTTP hub, letterbox, gamma,
   color conversion, YOLO fp16 và post-processing.
2. Không thêm ROI vì có thể bỏ sót người/vật ở mép; không thêm CLAHE/blur/
   sharpen vì đo cũ cho thấy YOLO kém hơn; không thêm super-resolution vì tăng
   latency mà không tạo thông tin thật.
3. Không thêm ByteTrack/SORT; temporal confirm hiện tại là đủ. Chỉ thêm tracker
   nếu có dữ liệu chứng minh cần ID ổn định.
4. Không đổi camera FPS, YOLO model, input size, confidence/IoU.
5. `camera_node.py`/`usb_camera` là legacy ngoài pipeline; giữ và đánh dấu
   deprecated, chưa xóa vì còn liên quan launch contract `camera:=...` phía Pi.
6. Báo cáo audit: `docs/YOLO_PREPROCESSING_OPTIMIZATION_REVIEW.md`.
**Hệ quả:** Pipeline giữ nguyên, rủi ro thấp. Không đổi Nav2, Qwen, Whisper, TTS,
Pi/STM32, TF/EKF, map/PGM. Nếu cần tối ưu latency, đo trước rồi mới sửa
`frame_stats`/letterbox.

---

## ADR-119 — Qwen2.5:0.5B text-only + YOLO11n fp16 + dọn artifact
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-12-05
**Bối cảnh:** Local LLM được chốt là `qwen2.5:0.5b` (Ollama, text-only,
capabilities `completion`/`tools`, không có vision). Code cũ mặc định
`bonsai-2:9b`, gửi ảnh cho `look`/map và kiểm model cũ trong `run_robot.sh`.
YOLO11n fp16 đã có sẵn; đo local nhanh hơn fp32 và giảm VRAM. Build/install còn
sót `dashboard_patch*.py`/`ground_plot.py`; log/cache/artifact chiếm chỗ.
**Quyết định:**
1. Giữ nguyên `qwen2.5:0.5b`; không đổi Ollama/model.
2. `ai_assistant_node` mặc định `qwen2.5:0.5b`; `MECANUM_AI_VISION=0` mặc định.
   Không gửi `images` cho Qwen. `look` dùng `/scene` + LiDAR; map AI chỉ dùng
   `stats_text`; câu hỏi thị giác không đính ảnh.
3. YOLO dùng `yolo11n_fp16.onnx`; giữ `yolo11n.onnx` để rollback. Đo snapshot
   thật: fp32 ~8.27 ms, fp16 ~6.43 ms, cùng detection.
4. TTS giữ `edge-tts 7.2.3 + HoaiMy`; Piper `vi_VN-vais1000-medium` chỉ là
   backend offline opt-in, không tự fallback.
5. `map_change` không tự bật theo YOLO; chỉ bật khi `MECANUM_MAP_CHANGE=1`.
   `scene_perception` hạ YOLO còn 2 Hz khi controller ở mode NAV
   (`rate_hz_nav`).
6. Dọn `build/`, `install/`, `log/`, `src/mecanum_robot/build/`, `debug_out/`,
   `.pytest_cache/`, `__pycache__/`, stale patch/ground_plot; xóa cache pip cũ,
   log ROS cũ. Giữ source/maps/model đang dùng/backups.
**Hệ quả:** Qwen chỉ xử lý text/JSON; các câu cần ảnh trả lời từ YOLO/LiDAR.
VRAM AI ước tính ~2.25 GiB + overhead, đủ chỗ cho ASR GPU. Không đổi
`nav2_params.yaml`, TF/EKF, controller/planner, motor, map/PGM, Pi gateway.

---

## ADR-118 — Pi Edge-Lite: camera 6 FPS + lọc scan trước tunnel, safety dùng scan thô
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-12-05 (unit/build PASS; Pi live camera/scan-rate verified; safety vật lý **NOT VERIFIED**)
**Bối cảnh:** Full app AI + YOLO + Nav2 làm laptop lag. Pi 4 8 GB chỉ dùng ~444 MB
RAM, còn ~7.2 GB trống; CPU Pi ~36 %. Tuy nhiên Pi đang `throttled=0x50005`
(undervoltage), nên không thể chuyển thuật toán nặng. Các filter scan hiện chạy
trên laptop: `filter_laser_scan`, Kalman, deskew, đổi góc; trong đó chỉ lọc
range/speckle là stateless và có thể chuyển an toàn sang Pi.
**Quyết định:**
1. `pi/mecanum-media.service`: giữ 640×480 nhưng giảm `desired-fps` 10 → 6 để
   giảm decode/CPU laptop; không đổi saturation/sharpness/power-line.
2. `scan_throttle` nhận thêm `filter_enabled` (mặc định **false** để rollout an
   toàn), `filter_speckle_distance_m`, `filter_speckle_window`; lọc
   range/speckle trước decimate, giữ nguyên angle/time/frame.
3. `hardware_bridge` chuyển safety interlock sang `/scan_full` thô 360 tia,
   không dùng `/scan` đã lọc/decimate. Đây là nguồn an toàn duy nhất trên Pi.
4. Không chuyển YOLO/Depth/Nav2/AMCL/EKF/Madgwick/odom/RViz/dashboard sang Pi.
5. `filter_enabled` chỉ bật sau khi so sánh `/scan_full` với `/scan`, test vật
   cản gần/người đi qua/tường thẳng và xác nhận safety vẫn dừng đúng.
**Hệ quả:** Pi xử lý thêm vài chục micro-giây mỗi scan; laptop nhận ít nhiễu và
camera ít frame hơn. Không đổi `nav2_params.yaml`, TF/EKF, controller/planner,
map/PGM, motor hay cơ chế an toàn. Rollback: đặt `filter_enabled=false`, trả
`desired-fps=10`, và nếu cần trả `hardware_bridge` về `/scan`.

---

## ADR-117 — FastDDS profile sinh động theo IP WSL, không hard-code whitelist
**Trạng thái:** ACCEPTED · 2026-12-04
**Bối cảnh:** `tools/fastdds/laptop.xml` chỉ whitelist `10.200.0.1` (tun0) và
`127.0.0.1`. WSL đổi IP `eth0` mỗi lần khởi động (hiện `172.30.66.16/20`). Topic
vẫn chạy qua SHM nên cảm biến trông bình thường, nhưng endpoint **service** DDS
của lifecycle Nav2 (`change_state`, `get_state`, bond) không mở được trên IP WSL;
`lifecycle_manager` timeout 15 s, `controller_server`/`planner_server` kẹt
`inactive`, kéo theo costmap không publish. Đây là lỗi cấu hình DDS, không phải lỗi
`nav2_params.yaml` hay controller.
**Quyết định:**
1. Giữ `tools/fastdds/laptop.xml` làm template tĩnh, không hard-code IP WSL.
2. `dds_health.ensure_fastdds_profile()` đọc `interfaceWhiteList` hiện có, thêm
   mọi IPv4 của interface thật (bỏ `lo`) và `127.0.0.1`, rồi ghi atomically vào
   `$XDG_RUNTIME_DIR/mecanum_robot/fastdds/laptop.xml` (fallback `/tmp`).
3. Mọi launcher/probe/RViz dùng `sanitized_dds_env()` hoặc
   `ensure_fastdds_profile()`; root `app.py` cũng export profile đã sinh cho
   `ros2 run mecanum_robot dashboard`.
4. Nếu template không có `interfaceWhiteList` (test/workspace tối giản), giữ
   nguyên đường dẫn gốc; nếu runtime dir không ghi được, fallback profile gốc.
**Hệ quả:** Không còn phụ thuộc IP WSL cố định; service lifecycle Nav2 dùng được
DDS. Dashboard cũng tăng timeout đọc state lên 4 s và `change_state` lên 10 s để
retry chịu được response trễ khi RViz llvmpipe đang dựng costmap. Khi IP WSL đổi
giữa phiên, phải khởi động lại participant (app) để profile mới có hiệu lực.
Không đổi `nav2_params.yaml`, controller/planner, TF/EKF, map, motor hay cơ chế
an toàn.

---

## ADR-001 — Pi 4 là gateway thuần, toàn bộ AI chạy trên laptop
**Trạng thái:** ACCEPTED · 2026-11-10
**Bối cảnh:** Pi 4 không có NPU, 4×A72 1.5 GHz; laptop có i7-13650HX + RTX 4050 6 GB.
**Quyết định:** Pi chỉ cầu ROS↔serial, đọc IMU/LiDAR/camera, phát video. Không chạy
YOLO/LLM/VLM/ASR. Mọi model chạy trên laptop.
**Hệ quả:** Pi CPU giữ ~25 %, ổn định dài hạn; AI có thể nâng cấp mà không đụng robot.
Đánh đổi: robot phụ thuộc laptop (chấp nhận — laptop vốn đã là bộ não cho Nav2).

---

## ADR-002 — Ảnh không đi qua DDS
**Trạng thái:** ACCEPTED · 2026-11-10
**Bối cảnh:** `camera_node` publish `CompressedImage` với QoS **RELIABLE, depth 1** qua
DDS → tunnel TCP. Một fragment mất gây retransmit + head-of-line blocking, làm encoder
telemetry chậm → an toàn STOP robot ("đơ" khi mở camera).
**Quyết định:** Video đi HTTP từ ustreamer Pi qua Windows portproxy tới dashboard.
Không topic ảnh nào được publish qua DDS/tunnel; chi tiết route trong ADR-009.
**Hệ quả:** Video không chiếm DDS/tunnel. Dashboard hiển thị MJPEG bằng HTTP trong
worker riêng, giữ tối đa một frame mới nhất và tự kết nối lại; stream Pi giới hạn
640×480, tối đa 10 fps.

---

## ADR-003 — Ba mặt phẳng truyền thông tách biệt
**Trạng thái:** SUPERSEDED by ADR-009 · 2026-11-10
**Quyết định:**
1. Điều khiển: DDS qua `tun0`, mục tiêu < 300 kbps.
2. Media: HTTP thẳng qua Wi-Fi, không tunnel.
3. AI: local trên laptop, chỉ trao đổi JSON nhỏ qua DDS.
**Hệ quả cũ:** Bỏ route Pi `/32` khỏi `tun0`; cách này khiến WSL NAT không SSH được
tới Pi và làm `app.py` không khởi động lại được gateway.

---

## ADR-009 — Tách video khỏi tunnel nhưng giữ đường SSH quản trị
**Trạng thái:** ACCEPTED · 2026-11-10
**Bối cảnh:** WSL2 NAT không truy cập trực tiếp ổn định mạng hotspot `192.168.137.0/24`.
Khi bỏ route Pi `/32` khỏi tunnel, WSL chọn `eth0` và SSH tới Pi timeout; chuyển route
đó qua tunnel thì video cũng sẽ đi vào tunnel nếu dashboard gọi thẳng Pi.
**Quyết định:** Route `192.168.137.67/32` qua `tun0` chỉ cho SSH/quản trị và DDS. Video
đi HTTP qua Windows portproxy tại WSL gateway `:8080`, được chuyển từ Windows Wi‑Fi
đến Pi `:8080`. Dashboard tự mở endpoint portproxy; tuyệt đối không stream ảnh qua DDS
hay SSH tunnel. Installer xác nhận route và lấy được snapshot trước khi báo thành công.
**Hệ quả:** Một lần cấu hình portproxy/firewall trên Windows; sau đó video và robot
management đi các đường riêng. Nếu snapshot preflight lỗi, cài đặt phải báo lỗi thay vì
để người dùng tưởng camera đã sẵn sàng.

---

## ADR-010 — Geometric overlay dùng HTTP frame hiện tại và `/scan/local`, mặc định tắt
**Trạng thái:** ACCEPTED · 2026-11-11 · phần "intrinsic từ ảnh dashboard" và "phép chiếu lấy từ TF2"
SUPERSEDED by ADR-013 (2026-11-14)
**Bối cảnh:** Dashboard đã nhận camera qua HTTP riêng; `/scan/local` đã được laptop controller
đưa về frame `laser`, kiểm tra TF và timestamp. Ảnh không có ROS header/capture timestamp,
CameraInfo ROS hiện có K=0, và pose camera vật lý chưa được xác nhận.
**Quyết định:** Fusion laptop-side dùng snapshot đọc chung từ worker MJPEG hiện tại và buffer
5 scan; không tạo HTTP client hoặc ROS image publisher mới. Checkbox overlay mặc định tắt.
Không chiếu nếu intrinsic/extrinsic YAML chưa có `calibration_valid: true`; scan pairing dùng
midpoint gần đúng và báo delta lúc nhận frame. Intrinsic được hiệu chuẩn bằng ảnh đã lưu từ
dashboard; extrinsic phải được đo/kiểm chứng, không lấy pose lịch sử làm sự thật. Xacro chỉ
tạo camera frames khi `camera_tf:=true`; `app.py` giữ mặc định tắt và chỉ truyền pose YAML
đã xác nhận khi `MECANUM_CAMERA_TF=1`. *(Phần camera frame SUPERSEDED by ADR-019, 2026-11-15.)* Phép chiếu lấy ma trận từ TF2.
**Hệ quả:** Camera và LiDAR có thể được hiển thị cùng nhau mà không đổi DDS/video/control path.
Overlay khi robot chạy chưa được xem là chính xác theo thời điểm phơi sáng; cần static test
và đánh giá motion error trước khi nghiệm thu hoặc phát `/scene`.

---

## ADR-004 — Code AI nằm trong package sidecar `mecanum_ai`, mặc định tắt
**Trạng thái:** ACCEPTED · 2026-11-10
**Quyết định:** Code mới nằm ở `src/mecanum_ai/`. Repo cũ chỉ chạm 4 chỗ, tất cả
`default=false`: thêm section `ai:`/`perception:` trong `robot.yaml`, mode `NL` +
subscriber `/cmd_vel_nl` trong `laptop_controller.py`, thêm QoS profile trong `qos.py`,
entry point trong `setup.py`. Pi **0 file sửa**.
**Hệ quả:** AI/camera crash không làm robot đơ; bỏ package là về nguyên trạng.
Đánh đổi: cấu hình camera tồn tại ở 2 nơi (chấp nhận).

---

## ADR-005 — Lệnh ngôn ngữ tự nhiên đi qua mode `NL`, không bypass arbiter
**Trạng thái:** ACCEPTED · 2026-11-10
**Quyết định:** LLM chỉ sinh JSON thuộc schema cố định (`goto | move | query | stop`).
Lệnh đi vào `/cmd_vel_nl` và chỉ có hiệu lực khi arbiter ở mode `NL` (mô phỏng cơ chế
`MIT` đã có). Từ khoá "dừng/stop" có **fast-path < 100 ms**, không qua LLM.
**Hệ quả:** Không có đường tắt xuống serial; giới hạn tốc độ và thời lượng được clamp
tại controller; lỗi AI không thể vượt qua lớp an toàn.

---

## ADR-006 — Ngưỡng nghiệm thu cố định
**Trạng thái:** ACCEPTED · 2026-11-10
**Quyết định:** Một thay đổi chỉ được coi là ĐẠT khi đạt các ngưỡng:
Pi TX < 3 Mbps · DDS < 100 KB/s · telemetry age p99 < 300 ms · video ≥ 8 fps 30 phút
không stall · lệnh tay < 150 ms · NL "dừng" < 1 s (100 %) · 8 giờ soak không treo,
không restart container, `get_throttled=0x0`, nhiệt < 75 °C.
**Hệ quả:** Mọi entry CHANGELOG phải ghi rõ ĐẠT/CHƯA ĐẠT theo ngưỡng này.

---

## ADR-007 — Tài liệu cập nhật theo tầng, CHANGELOG là kênh bàn giao
**Trạng thái:** ACCEPTED · 2026-11-10
**Bối cảnh:** Hai agent cùng làm; `docs/PROJECT_STATE_AND_RECOVERY.md` đã 92 KB, `README.md`
42 KB. Bắt cập nhật toàn bộ md mỗi lần sửa là tốn kém và dễ sinh nội dung sai.
**Quyết định:** Áp dụng phân tầng ở `AGENTS.md` mục 4. Mỗi lần sửa code bắt buộc cập nhật
`CHANGELOG.md` + `STATUS.md` + `CLAIMS.md`; các file lớn chỉ cập nhật khi đúng loại
thay đổi. `tools/docs_check.sh` kiểm tra tự động.
**Hệ quả:** Chi phí ghi chép ~30 dòng/lần; agent sau đọc 5 file là đủ ngữ cảnh.

---

## ADR-008 — Quản lý phiên bản bằng git (baseline cục bộ)
**Trạng thái:** ACCEPTED · 2026-11-10
**Bối cảnh:** Repo không có `.git`; hai agent cùng sửa thì không thể diff/revert.
**Quyết định:** `git init` tại `DoAn_XeTuHanh_ROS2`, commit baseline. `build/`, `install/`,
`log/`, `__pycache__`, log runtime và build firmware được ignore.
**Hệ quả:** Mỗi thay đổi có thể hoàn tác; commit message theo mẫu
`<phase>: <việc> (<agent>)`.

---

## ADR-011 — Hiệu chuẩn camera↔LiDAR bằng vật phẳng do chính LiDAR đo
**Trạng thái:** SUPERSEDED by ADR-013 · 2026-11-14 (ý tưởng giữ nguyên, mở rộng lên nhiều tư thế)
**Bối cảnh:** Quy trình cũ yêu cầu ≥25 ảnh checkerboard ở nhiều góc và một thước dài để đo
khoảng cách/kích thước ô. Người dùng không có thước dài, không muốn chụp 25 ảnh, và tấm
checkerboard in trên giấy cũng không phẳng. Trong khi đó LiDAR 2D đã cho vị trí tuyệt đối
(±1 cm) của mọi mặt phẳng đứng trong tầm quét.
**Quyết định:**
1. Dùng **một** vật phẳng, sáng, đặt trước robot; cả LiDAR và camera cùng thấy.
2. LiDAR (`/scan_full`, góc thô đã quy về hệ robot) đo mặt vật: `x_face`, `y_left`, `y_right`
   từ các bước nhảy range — không cần thước.
3. Ảnh 640×480 đo `u_left`, `u_right`, `u_center` của cùng vật.
4. Giải đồng thời 3 phương trình pinhole cho `(ty, yaw, f)`; `x` lấy từ CAD
   (`camera 0.155`, `laser 0.1028`); `z` lấy bằng độ cao mặt phẳng scan.
5. Script `scripts/calibrate_camera_lidar.py` sinh hai YAML + ảnh overlay để nghiệm thu,
   thay cho `calibrate_camera_intrinsics.py` (chưa từng được viết).
**Hệ quả:**
- Ưu: nhanh (một ảnh), không cần thước, không cần checkerboard, sai số biên ~2 px.
- Nhược: chỉ ràng buộc **ngang**; `cx/cy`, méo ống kính, `pitch` và cao độ chỉ được chặn
  trong cửa sổ ±5 cm (do mặt phẳng scan phải cắt mặt vật). Ghi rõ giới hạn này trong YAML và
  `STATUS.md`; coi là **provisional** cho tới khi nghiệm thu bằng mắt ở 3 khoảng cách.
- Bắt buộc sửa `camera_optical_joint` về `rpy=(−π/2, 0, −π/2)`; ma trận cũ lật 180° mặt phẳng ảnh.
- Ngưỡng nghiệm thu: vật ở 0.5/1.0/2.0 m, điểm chiếu lệch < 40 px so với biên vật; nếu lệch dọc
  thì chỉnh `z` 2–3 cm mỗi lần, nếu lệch ngang thì đo lại `u_*` và chạy lại script.
**Test:** Script khớp 3 ràng buộc với residual 0.00 px; overlay đặt đúng trên mặt vật
(u 100..575, v≈235); `pytest test_camera_lidar_fusion.py` + test camera_tf PASS (9 tests).

---

## ADR-012 — Giữ Fast DDS Discovery Server; huỷ migration `initialPeers`
**Trạng thái:** ACCEPTED · 2026-11-14
**Bối cảnh:** Ngày 2026-11-12/13 OpenCode bắt đầu chuyển discovery sang `initialPeersList`
(comment trong `pi/compose.yaml` gọi là "ADR-013" nhưng ADR đó chưa từng được ghi). Việc dừng
giữa chừng: Pi bỏ `ROS_DISCOVERY_SERVER`, laptop (`app.py`, probe, `fastdds-discovery.service`)
vẫn dùng server → dashboard báo ESP32/STM32/IMU/LiDAR OFFLINE. Đo thêm: với `initialPeers`
không ghi cổng, Fast DDS chỉ dò participant ID 0–3 (`maxInitialPeersRange` = 4) nên 2/6 node của Pi
(`hardware_bridge`, `mit_control_server`) không bao giờ được thấy. Lỗi gốc dẫn tới migration
("`ros2 topic list` rỗng") là do lệnh CLI chạy **thiếu** `ROS_SUPER_CLIENT=TRUE`: client thường
của Discovery Server chỉ nhận endpoint khớp với mình.
**Quyết định:** Một cơ chế duy nhất là Discovery Server `10.200.0.1:11812` qua `tun0`.
Container Pi đặt `ROS_DISCOVERY_SERVER`; `pi.xml`/`laptop.xml` chỉ giới hạn interface
(`10.200.0.x`, `127.0.0.1`) + SHM, không có `initialPeersList`. Mọi lệnh `ros2` thủ công trên
laptop phải export `ROS_SUPER_CLIENT=TRUE` (xem `CLAUDE.md`, `tools/TUNNEL.md`).
**Hệ quả:** ESP32/STM32/IMU/LiDAR trở lại ONLINE (đo 2026-11-14: scan 10.04 Hz, IMU 24.5 Hz,
STM32 tx có 1 subscriber). Phụ thuộc `fastdds-discovery.service` trên laptop vẫn còn; keepalive
đã giám sát nó. Muốn đổi sang `initialPeers` sau này phải viết ADR mới, đổi **đồng thời** Pi và
laptop, và đặt `maxInitialPeersRange` ≥ số participant.

---

## ADR-013 — Hiệu chuẩn camera↔LiDAR nhiều tư thế trong dashboard, không checkerboard
**Trạng thái:** ACCEPTED · 2026-11-14 · thay ADR-011 và phần hiệu chuẩn của ADR-010 · phần UI
dashboard (mục 4 và nút chụp) SUPERSEDED by ADR-014 cùng ngày; module/CLI vẫn dùng
**Bối cảnh:** Người dùng thấy quy trình ≥25 ảnh checkerboard bất tiện. ADR-011 (1 vật phẳng,
1 ảnh) đúng hướng nhưng: chạy tay bằng CLI; 3 phương trình của **một** độ sâu chỉ có 2 ràng buộc
độc lập (cột tâm = trung bình 2 mép) nên `ty` và `yaw` **không tách được** (giải thích nghi vấn
"camera lệch trái 9.5 cm"); mép LiDAR lấy ở tia trúng cuối nên lệch tới nửa bước góc (~6 px);
overlay phụ thuộc TF `camera_tf` nên phải restart app sau mỗi lần sửa extrinsic.
**Quyết định:**
1. Module thuần `mecanum_robot/camera_lidar_autocal.py` (có test) là nguồn duy nhất; dashboard và
   `scripts/calibrate_camera_lidar.py` cùng dùng.
2. Mỗi tư thế: LiDAR cho 2 mép vật (khớp đường thẳng qua mặt vật + đặt mép ở nửa bước tia ra
   ngoài → sai số dưới 1 bước tia, xử lý được vật đặt chéo); ảnh cho cột 2 mép (Otsu trong dải
   hàng quanh mặt phẳng scan dự đoán, ưu tiên vùng sáng trùng cột LiDAR dự đoán; từ chối vật chạm
   mép ảnh).
3. Tham số giải: `f` (fx=fy), `yaw`, và `ty` khi các tư thế chênh độ sâu ≥ 25 cm. `cx` cố định ở
   tâm ảnh vì với camera nhìn thẳng nó trùng tác dụng với `yaw`. 3 tư thế ~0.6/0.9/1.3 m cho 6
   phương trình / 3 ẩn → RMS tái chiếu là phép tự kiểm: `calibration_valid` chỉ true khi RMS ≤ 3 px,
   max ≤ 8 px, HFOV 30–120°, nghiệm không chạm biên.
4. `z`/`pitch` (LiDAR 2D không quan sát được) tinh chỉnh bằng thanh trượt Δz ±5 cm, Δpitch ±5°
   trên overlay trực tiếp, rồi "Lưu tinh chỉnh".
5. Kết quả ghi ở `~/.config/mecanum_robot/` (ngoài repo); fusion và `app.py` ưu tiên file này,
   file trong `config/` là mặc định. Overlay dựng `optical←laser` = pose camera (YAML + offset) ∘
   TF `base_link←laser` (luôn có từ URDF) → không cần `MECANUM_CAMERA_TF`, không cần restart.
6. Xoá `src/mecanum_robot/scripts/calibrate_camera_intrinsics.py` (checkerboard ≥25 ảnh).
**Hệ quả:** ~1 phút, 3 lần bấm, không thước, không checkerboard, có số đo chất lượng.
Giới hạn: méo ống kính chưa mô hình hoá (sai vài px ở rìa ảnh); `cy` giả định tâm ảnh (bù bằng
Δpitch). Nếu cần độ chính xác dưới 2 px ở rìa ảnh mới cân nhắc thêm hiệu chuẩn méo riêng.

---

## ADR-014 — Hiệu chuẩn bằng số đo cơ khí + mẫu LiDAR thật, không có nút trong dashboard
**Trạng thái:** ACCEPTED · 2026-11-14
**Bối cảnh:** Người dùng không muốn thao tác hiệu chuẩn trong app, đã đo: ống kính cách tấm xốp
28 cm, mép sau camera cách LiDAR 3 cm, camera thẳng hàng trước LiDAR. Robot kê bánh nên không thể
tự lùi để tạo nhiều độ sâu (ADR-013). Ở 28 cm tấm xốp phủ kín khung nên chỉ cho vị trí dọc.
**Quyết định:**
1. `tx` = khoảng cách LiDAR tới mặt tấm xốp trên trục camera − 28 cm (đo: 0.0738 m).
2. `ty = 0` theo số đo người dùng — chính là ẩn mà 1 độ sâu không tách được khỏi `yaw`.
3. `f`, `yaw` giải từ mẫu thật (vật phẳng có 2 mép trong ảnh, LiDAR đo 2 mép) bằng
   `camera_lidar_autocal.solve(..., ty_prior=0)`; `z` = độ cao mặt quét, `pitch` = 0.
4. Ghi vào `~/.config/mecanum_robot/` (đang dùng) và `src/mecanum_robot/config/` (mặc định cho máy
   khác). Dashboard chỉ hiển thị overlay; không có nút/thanh trượt hiệu chuẩn.
5. Hiệu chuẩn lại (khi camera bị chỉnh): `scripts/calibrate_camera_lidar.py` với `--tx`, `--ty`.
**Hệ quả:** Không thao tác trong app. Đổi lại không có phép tự kiểm phần dư (1 mẫu, 2 phương trình,
2 ẩn) — độ đúng dựa vào số đo `ty = 0`; overlay trên ảnh thật được dùng làm nghiệm thu.

---

## ADR-015 — PID bánh có tích phân (Kp 0.5, Ki 2.0), trim tĩnh = 0
**Trạng thái:** ACCEPTED · 2026-11-14
**Bối cảnh:** Cấu hình Kp 0.7 / Ki 0 + trim −84…−66 làm bánh không đạt lệnh (35 RPM → 9–12 RPM) và
chập chờn ở tốc độ thấp khi lùi (trim đẩy PWM dưới ngưỡng khởi động → PID săn). Firmware STM32 đã có
khâu I (`PIDW`) nhưng chưa dùng; feed-forward tuyến tính 60 RPM↔255 không khớp đường cong motor (vùng chết
~PWM 115, 72 RPM @255) nên chỉ P/trim không bù được, và trim/bánh không bù được bất đối xứng theo chiều (RL).
**Quyết định:** PID mọi bánh `(0.5, 2.0, 0.0)`, trim `[0, 0, 0, 0]`, lưu `~/.config/mecanum_robot/wheel_pid.json`
và làm mặc định trong `wheel_pid_store.py`. Chọn bằng quét vòng kín 11 cấu hình (`scripts/pid_sweep_2026-11-14.json`).
Không đổi `max_motor_rpm` (motor 72 RPM > 60 RPM, vòng kín còn dư địa) và không đổi firmware.
**Hệ quả:** bám lệnh ±2 % ở 20–60 RPM cả hai chiều, lệch giữa bánh ≤ 0.6 %, PWM σ ≤ 4; tích phân tự xả khi
target = 0 (firmware) nên không mang sai số sang lệnh sau. Ki cao hơn (≥ 2.5) chưa thử; Kp ≥ 1.0 làm săn
(PWM σ 30–40). Cần kiểm lại khi có tải trên sàn.

---

## ADR-016 — Không thêm "PID Nav2"; sàn tốc độ bánh cho Nav2 = 16 RPM (tham số)
**Trạng thái:** ACCEPTED · 2026-11-14
**Bối cảnh:** Chuỗi điều khiển: Nav2 MPPI (vòng kín bám đường) → velocity_smoother → controller
(NAV: không HeadingHold) → PID tốc độ từng bánh STM32 (ADR-015). Thêm PID ở tầng Nav2 sẽ tạo vòng
điều khiển chồng lên MPPI. Controller còn một hằng "PWM floor" nâng lệnh Nav2 lên 28.2 RPM/bánh, đặt ra
khi PID bánh chưa có Ki; với Ki, bánh bám êm từ ~16 RPM (5–12 RPM vẫn kẹt-trượt do cơ khí).
**Quyết định:** Không thêm PID cho Nav2. Thay hằng bằng tham số `nav_min_wheel_rpm` (mặc định 16.0,
`robot.yaml`; 0 = tắt) qua hàm thuần `control_logic.nav_low_speed_boost_factor` (vẫn bị giới hạn bởi
`nav_max_xy_speed_mps`/`nav_max_rotation_radps`). Độ mượt Nav2 tiếp theo chỉnh bằng tham số MPPI/smoother.
**Hệ quả:** lệnh chậm gần đích chỉ nâng tới ~0.067 m/s thay vì ~0.12 m/s. Cần kiểm trên sàn.


---

## ADR-017 — Không gian 3D từ camera + LiDAR 2D: SLAM vẫn 2D, camera chỉ bổ sung chiều cao
**Trạng thái:** ACCEPTED · 2026-11-15
**Bối cảnh:** Người dùng muốn camera USB (một ống kính, 640×480 MJPEG) + LiDAR C1 (một mặt quét ~18 cm)
tạo không gian 3D cho SLAM/Nav2, tối ưu tải laptop và băng thông Pi. Một camera không đo được độ sâu.
**Quyết định:**
- Package `src/mecanum_ai` (ADR-004), mặc định TẮT (`MECANUM_CAMERA_3D=1` hoặc launch arg).
- `camera_hub` giữ **đúng 1 kết nối MJPEG tới Pi**, phát lại ở `127.0.0.1:8090` cho dashboard và
  depth node ⇒ băng thông Pi không tăng; ảnh vẫn không qua DDS/tunnel (ADR-002).
- `depth_3d_node`: Depth Anything V2-Small (Apache-2.0, ONNX, GPU ~6 ms) → inverse-depth tương đối →
  quy ra mét bằng RANSAC trên điểm LiDAR chiếu vào ảnh (+ điểm sàn); cảnh "phẳng" chỉ chỉnh độ lệch
  theo thang đo khung tốt trước; fit kém ⇒ không publish. Xuất `/camera/points_3d` (PointCloud2,
  base_link, 0.03–0.60 m, voxel 5 cm) — chỉ trên laptop.
- Nav2: `camera_3d:=true` chèn `VoxelLayer` vào local costmap (LiDAR `obstacle_layer` giữ nguyên);
  `camera_3d_map:=<yaml>` thêm static layer thứ hai (chỉ cộng vật cản). collision_monitor KHÔNG đổi.
- SLAM Toolbox/AMCL giữ nguyên 2D (định vị bằng LiDAR). Khi tạo map: octomap_server (tuỳ chọn) dựng
  bản đồ 3D từ `/camera/points_3d` + pose SLAM, chiếu ra `/map_3d_obstacles`.
- Tối ưu tải: decode JPEG nửa độ phân giải, 3 Hz khi chạy / 0.5 Hz khi đứng yên, bỏ khung khi quay
  > 0.8 rad/s, process riêng `nice 10` + `taskset`, QoS best-effort depth 1.
- Pitch camera (LiDAR 2D không đo được) hiệu chuẩn bằng `scripts/calibrate_camera_pitch.py`
  (thùng có chiều cao đã biết hoặc số đo tay) — bổ sung cho ADR-014, không thêm nút dashboard.
  Kiểm tra 2026-11-15: ngóc lên +0.2° ± 1° (mép tấm xốp cao hơn ống kính 6.5 cm ở 25 cm) ⇒ giữ pitch 0.
  Chiều cao camera: người dùng đo tâm ống kính thấp hơn khe quét LiDAR 4 cm ⇒ `xyz_m[2]` = 0.1401.
  Ràng buộc sàn tắt mặc định (`use_floor: false`) — sai khi robot kê giá/sàn hoa văn.
**Hệ quả:** Thấy được vật cao/thấp hơn mặt quét (mặt bàn, chân ghế) cho Nav2; sai số độ sâu ~5–10 %
trong 0.3–3 m (ước tính, chờ đo). Người đi lại sẽ bị vẽ vào octomap cho tới bước AI (mặt nạ người —
tham số `mask` đã chừa trong `cloud_builder.build_cloud`). Cần venv `~/.venvs/mecanum_ai`
(onnxruntime-gpu, numpy<2) + model ở `~/.local/share/mecanum_ai/models`.

---

## ADR-018 — Độ cao LiDAR/camera theo số đo sàn thay cho CAD
**Trạng thái:** ACCEPTED · 2026-11-15
**Bối cảnh:** URDF đặt khung `laser` ở nắp C1M1 (z 0.1800506, từ CAD) và vẽ thân LiDAR thấp hơn thật; khối camera
trong mesh CAD sai vị trí ⇒ RViz cho thấy LiDAR "ngang" camera. Người dùng đo robot trên sàn: ống kính 205 mm,
giữa khe quét 250 mm, nắp LiDAR 260 mm; mép trước LiDAR → mép sau camera 32 mm, → mặt kính 55 mm.
**Quyết định:** base_link cao 65 mm ⇒ `laser_joint` z = **0.185** (mặt quét), nắp +10 mm; `DEFAULT_LASER_IN_BASE_XYZ`
cùng giá trị; extrinsic camera z = **0.140** (thấp hơn mặt quét 45 mm), x 0.1766 giữ nguyên (tâm quang học ~9 mm sau
mặt kính x 0.1856). Mesh `complete_robot_rviz_body.stl`: 300 tam giác khối camera dời (+5.6, 0, −10.5) mm bằng
`scripts/shift_cad_camera.py`. Không thêm frame TF.
**Hệ quả:** SLAM/AMCL/Nav2 (scan 2D) không đổi hành vi; overlay/depth 3D dùng hiệu 45 mm đúng thực tế. Còn lệch:
theo các số này đáy LiDAR (~153 mm) cao hơn mặt tầng CAD (137 mm) và đáy camera (~126 mm) thấp hơn mặt tầng — có thể
LiDAR kê đệm/camera gá trước mép tầng, hoặc chiều cao base_link 65 mm (bánh R 40 mm) chưa đúng; chưa sửa phần này.

---

## ADR-019 — Camera là frame thành phần mặc định trong cây TF, thân camera màu đen
**Trạng thái:** ACCEPTED · 2026-11-15 · thay phần camera frame của ADR-006 (mục fusion ở trên)
**Bối cảnh:** Người dùng muốn camera hiện như LiDAR trong RViz: thân đen, có frame riêng trong TF. Trước đây
`camera_link` chỉ có khi `camera_tf:=true` vì pose chưa đo; nay pose đã đo/kiểm (ADR-014/018).
**Quyết định:** xacro `camera_tf` mặc định true; `camera_xyz`/`camera_rpy` rỗng ⇒ pose đo mặc định
(0.1766 0 0.140 / 0 0 0.14415). `camera_link` = tâm quang học (REP-103) + `camera_optical_frame`; visual là mesh
`meshes/camera_cad.stl` (300 tam giác tách khỏi thân CAD bằng `scripts/split_cad_camera.py`, trong khung camera_link)
màu `lidar_dark`; chế độ nhẹ là hộp đen. `app.py` luôn truyền pose từ extrinsic YAML (~/.config ưu tiên); YAML lỗi ⇒
cảnh báo và dùng mặc định URDF; `MECANUM_CAMERA_TF=0` tắt hẳn. RViz 2D bật hiển thị `camera_link` như `imu_link`.
**Hệ quả:** TF thêm 2 frame tĩnh trên laptop (laser→camera_link = +0.074, 0, −0.045 m). Fusion/depth_3d vẫn đọc YAML
trực tiếp. Pose mặc định trong xacro và `split_cad_camera.py` phải trùng nhau nếu hiệu chuẩn lại (mesh theo frame).

*Bổ sung ADR-017/018/019 (2026-11-15 01:28):* depth_3d bù bias LiDAR `lidar_range_offset_m` = +0.014 m (thước: C1 đọc thiếu 1.4–1.5 cm ở
0.3–0.8 m) — chỉ trong depth, không đổi `/scan`. Camera: thước thùng ROG cho mép trước LiDAR → mặt kính 50 mm (x 0.1806),
extrinsic x 0.1766 (tâm quang học ~4 mm sau kính) giữ; mesh camera lùi 5 mm. Launch phải đặt pose camera trong nháy đơn
(`camera_xyz:='…'`) vì `Command()` tách khoảng trắng.

---

## ADR-020 — Giao diện HMI sáng chuẩn công nghiệp; bù lệch theo hàng ảnh của camera 3D
**Trạng thái:** ACCEPTED · 2026-11-15
**Bối cảnh:** Người dùng muốn dashboard đẹp, dễ nhìn theo chuẩn HMI robotics, nền sáng, giữ PyQt5 (realtime tốt);
bỏ biểu đồ tọa độ mặt đất; 3D còn lệch theo chiều cao trên mặt phẳng đứng.
**Quyết định (UI):** `mecanum_robot/ui_theme.py` — một QSS toàn cục theo tinh thần ISA-101 (nền xám trung tính, panel
trắng, chữ tối; màu chỉ cho trạng thái), vai trò nút qua property `role` (estop/danger/success/primary/warning/mode).
Thanh trên: nhận dạng | 4 trạng thái 2×2 | 4 chế độ 2×2 | **DỪNG KHẨN** luôn hiện bên phải. Tab chính: splitter
[camera | bản đồ Nav2 — tự xếp dọc khi hẹp (< 900 px)] | cột điều khiển cuộn. Không gradient/hiệu ứng (rẻ CPU).
`GroundPlot` bị xoá. Timer nút cửa sổ 3D tạo một lần trong `__init__` (trước đây tạo lại mỗi lần LabVIEW cập nhật).
**Quyết định (3D):** `RowGain` g(ny) nhân vào Z theo hàng ảnh trước khi dựng cloud; bảng
`~/.config/mecanum_robot/depth_row_gain.yaml` từ `scripts/calibrate_depth_rows.py` (mặt phẳng đứng, LiDAR làm chuẩn,
`--refine` lặp). RANSAC: khi bình phương tối thiểu suy biến (inlier dồn một cụm cùng độ sâu) giữ hệ số RANSAC và chỉnh lại
độ lệch bằng median thay vì bỏ khung. RViz 3D dùng Fixed Frame `odom` (frame `map` chỉ có khi SLAM/AMCL chạy).
**Hệ quả:** Bảng chỉ mới hiệu chuẩn ở một khoảng cách (75.5 cm) — cần kiểm ở khoảng cách khác; nếu sai lệch phụ thuộc
khoảng cách thì phải hiệu chuẩn nhiều mức.

## ADR-021 — HMI dùng QPalette thay QSS toàn app; camera/costmap vẽ không relayout
**Trạng thái:** ACCEPTED · 2026-11-15 (sửa phần UI của ADR-020)
**Bối cảnh:** Người dùng: giao diện ADR-020 đẹp nhưng đơ/lag khi thao tác (khó bấm Lưu map). Nguyên nhân: (1)
`app.setStyleSheet` toàn app ⇒ mọi widget đi qua `QStyleSheetStyle`, resolve CSS mỗi lần vẽ/setText/sizeHint;
(2) camera `QLabel` Expanding + `setPixmap` 10 Hz ⇒ `updateGeometry` relayout cả cửa sổ; (3) costmap trên bản đồ
tổng quan vẽ từng ô bằng đa giác Python ~11 lần/giây (đo: 12k ô ⇒ 180 ms/khung).
**Quyết định:** `ui_theme.apply_theme` chỉ đặt `QPalette` sáng trên Fusion (không QSS toàn app); `set_role`/`hint`/
`style_top_bar` dùng palette + font riêng widget (riêng nút DỪNG KHẨN có stylesheet một widget để giữ đỏ đậm).
`ui_widgets.CameraView` vẽ ảnh trong `paintEvent` (sizeHint cố định). `RouteMapView` dựng costmap thành QImage RGBA bằng
numpy một lần/costmap rồi `drawImage` với `QTransform`; số ô vật cản cache theo costmap. Nhãn trạng thái dùng cache
`_apply_status_style`. `UiLagProbe` (env `MECANUM_UI_PROFILE=1`, mặc định tắt) in độ trễ vòng sự kiện p50/p95/max.
**Hệ quả:** Bench offscreen: khung cập nhật nhãn+camera 3.3–3.8 → 2.2 ms (median); costmap 180 → 1.1 ms/khung. Nút Fusion
có gradient nhẹ thay vì phẳng như QSS. Không đụng logic điều khiển/an toàn.

## ADR-022 — camera_link theo trục thân robot; hướng hiệu chuẩn nằm ở camera_optical_joint
**Trạng thái:** ACCEPTED · 2026-11-16 (sửa cách biểu diễn của ADR-019, không đổi số hiệu chuẩn ADR-014)
**Bối cảnh:** Người dùng mở RViz 3D thấy trục TF camera "sai hướng"; muốn đỏ X thẳng mũi robot, xanh lá Y sang trái, Z lên.
Trước: `camera_joint` rpy `0 0 0.14415` (X lệch trái 8.26°) và `camera_optical_frame` (X phải/Y xuống/Z trước) trùng gốc nên
RViz vẽ thêm trục đỏ chĩa sang phải.
**Quyết định:** `camera_joint` rpy = 0 (camera_link = khung gắn, gốc ở tâm quang học đo được, trục = thân robot). Hướng hiệu chuẩn
`camera_rpy` (YAML, mặc định `0 0 0.14415`) được gộp vào `camera_optical_joint`: R = R_cal·R_opt, R_opt = rpy(−π/2, 0, −π/2),
tính bằng biểu thức xacro ⇒ app.py/launch vẫn truyền `camera_rpy` như cũ. base_link→camera_optical_frame giữ nguyên (đã kiểm
|Δ| < 5e-10 kể cả roll/pitch ≠ 0) ⇒ overlay LiDAR, cloud 3D không đổi. Mesh `camera_cad.stl` xoay Rz(+0.14415) về khung mới
(hộp thân camera sâu 28 mm như thật, trước bị xiên 42 mm); `split_cad_camera.py` CAM_YAW = 0. RViz 3D ẩn trục `camera_optical_frame`.
**Hệ quả:** Trục camera_link không còn thể hiện hướng nhìn thực; hướng nhìn = `camera_optical_frame` (trục Z). Yaw 8.26° vẫn chưa
được kiểm lại theo chiều ngang (yaw và cx bù lẫn nhau) — cần phép thử mép hộp.

## ADR-023 — Global costmap chỉ map tĩnh; RViz vẽ costmap bằng display Map gốc
**Trạng thái:** ACCEPTED · 2026-11-16 (kiểm live display Map trên llvmpipe: CHƯA)
**Bối cảnh:** Người dùng: costmap không ổn định, màu khó nhìn; muốn như ảnh Nav2 (tường tím, dải cyan inscribed, gradient,
đứng yên). Trước: global `[static, obstacle(LiDAR), inflation]` ⇒ đánh dấu/xoá liên tục; RViz không dùng display Map ("WSLg shader
unsupported") mà `laptop_controller` lặp Python từng ô, lấy mẫu thưa ≤ 25k điểm, vẽ PointCloud2 ⇒ lốm đốm, nhấp nháy, tốn CPU node điều khiển.
**Quyết định:** global costmap `plugins: [static_layer, inflation_layer]` (khối obstacle_layer giữ trong file, không nạp); vật cản động do
local costmap (LiDAR + voxel camera 3D) xử lý. Controller relay nguyên `OccupancyGrid` sang `/global_costmap/costmap_visual`,
`/local_costmap/costmap_visual` (reliable, transient-local); ẩn/hết hạn ⇒ lưới 1×1 giá trị 0 (trong suốt). RViz nav2/mapping: display
`rviz_default_plugins/Map` Color Scheme `costmap` (global α 0.7, local α 0.45); cloud cũ giữ nhưng tắt, chỉ phát khi param
`costmap_cloud_enabled` (dựng bằng numpy, đủ độ phân giải tới 250k ô — `costmap_palette.costmap_cloud_payload`).
**Hệ quả:** Planner toàn cục không thấy vật cản mới ngoài map; MPPI/local costmap né. Nếu display Map không vẽ trên llvmpipe ⇒ bật
cloud dự phòng hoặc chạy RViz bằng GPU (`MECANUM_SOFTWARE_GL=0`).
**Cập nhật 2026-11-16 22:37 (kiểm live):** trên llvmpipe display Map KHÔNG vẽ — RViz log `rviz/glsl120/indexed_8bit_image … GLSL link result: active
samplers with a different type refer to the same texture image unit` (mọi Color Scheme dùng shader này). Controller giờ có param
`costmap_render` = `auto` (mặc định) | `cloud` | `grid`: auto ⇒ cloud khi `graphics.stable_graphics_env()` khác rỗng (llvmpipe, như RViz),
display Map gốc khi có GPU; chỉ phát một loại. RViz bật sẵn cả hai display (cloud Flat Squares 0.025 m = độ phân giải costmap).
**Cập nhật 2026-11-16 22:51:** cloud (ô vuông rời) không mịn như ảnh mẫu ⇒ `auto` trên llvmpipe giờ là **mesh**: node riêng `costmap_visualizer` dựng
costmap thành `Marker` TRIANGLE_LIST tô màu đỉnh (gộp max về ô 0.025 m, gộp dải cùng giá trị theo hàng rồi cột — `costmap_palette.
costmap_rectangles/costmap_mesh_arrays`), topic `/global_costmap/visual_mesh`, `/local_costmap/visual_mesh` (transient-local); chỉ dựng lại khi
dữ liệu đổi. Vật liệu màu đỉnh không dùng shader bảng màu ⇒ chạy llvmpipe, không cần GPU. Chế độ: env `MECANUM_COSTMAP_RENDER` hoặc param
`costmap_render` = auto | mesh | cloud | grid. Controller không vẽ gì ở chế độ mesh.
**Cập nhật 2026-11-16 23:04:** theo ảnh người dùng: (1) local costmap 6×6 m > cả map ⇒ phủ hết, vòng tường lệch đôi, đốm LiDAR ngoài map ⇒ chỉ HIỂN THỊ ô
`local_view_m` = 2 m quanh robot + ô nền trắng α 0.25 (Nav2 vẫn dùng 6 m); (2) inflation 0.35 m / hệ số 4.0 cho chi phí 45–97 ⇒ bảng RViz
ra đỏ/nâu ⇒ mesh dùng bảng hiển thị `demo_costmap_rgba` (100 tím, 99 cyan, 1–98 tím→xanh tím nhạt dần, α 0.85→0.35) — **tham số Nav2
không đổi**, chỉ màu vẽ; (3) global không gộp ô (giữ 0.0125 m) cho tường mảnh như map.
**Cập nhật 2026-11-16 23:10:** ô cục bộ vẫn vẽ lại toàn bộ tường đã có (AMCL lệch vài cm ⇒ tường đôi, ô nhuộm tím) ⇒ `local_mode=new_obstacles` (mặc định):
chỉ vẽ ô cục bộ ≥ 99 mà costmap toàn cục tại cùng vị trí (qua TF map←odom) < 99 — vật cản cách tường đã biết > bán kính inscribed —
màu đỏ cam (255, 80, 40) α 0.9, không vẽ inflation cục bộ; thiếu TF/global ⇒ không vẽ. Ô nền α 0.18. `local_mode=full` để so.

## ADR-024 — Route Tool tự làm sạch map (map_cleanup.py) + công cụ vẽ chính xác; free_thresh 0.196 cho map SLAM
**Trạng thái:** ACCEPTED · 2026-11-16
**Bối cảnh:** Người dùng muốn map sau SLAM "đều và đẹp", tự động là ưu tiên, có công cụ tự sửa. Phát hiện thêm: map_saver Humble ghi ô
chưa biết = 205 nhưng YAML `free_thresh: 0.25` ⇒ p(205) = 0.196 < 0.25 ⇒ map_server đọc **chưa biết thành trống** (cả vùng ngoài tường
đi được; `*_normalized.pgm` hiện tại không còn ô chưa biết nào).
**Quyết định:** Module thuần `mecanum_robot/map_cleanup.py`: xoá đốm vật cản; nối khe tường bằng đầu mút khung xương (xa theo đường đi
> 3·khe, đúng hướng kéo dài ≤ 40°, bù mòn đầu mút = độ dày + 2 ô); nắn tường: hướng chính từ đoạn Hough đã khớp lại bằng fitLine
(trọng số chiều dài²), gom mảnh thẳng hàng (lệch ≤ 2.5 ô), vẽ lại một đường/bức tường đúng độ dày cấu hình qua trung vị khung xương;
độ dày tối thiểu (chỉ THÊM, không khoét vật cản đặc); lấp túi chưa biết kín; vùng trống tách khỏi phòng < 0.5 m² ⇒ chưa biết.
Route Tool: tab "Làm sạch & vẽ" (Xem trước / Áp dụng (1 bước Hoàn tác) / So sánh trước-sau / báo cáo), công cụ Tường thẳng (cm, bắt góc
0/45/90° quanh hướng tường chính, bắt điểm đầu vào tường 10 cm), Thước đo (m, °), lưới 0.25/0.5/1 m, tọa độ con trỏ; chuẩn hoá/lọc nhiễu
1 ô viết lại bằng numpy; ngưỡng 3 chữ số thập phân. Khi mở map có ô 205 bị đọc nhầm ⇒ tự đặt free_thresh 0.196 + cảnh báo.
Dashboard lưu map SLAM: `map_saver_cli … --free 0.196`.
**Hệ quả:** Map cũ cần mở Route Tool → Làm sạch/Chuẩn hoá → Lưu để YAML có 0.196; map mới lưu đúng từ đầu. Tường nắn có thể dời
≤ ~1 ô (5 cm); nấc tường > 12 cm được giữ.

## ADR-025 — Robot mecanum qua khe hẹp: footprint đúng thân, inflation mảnh, MPPI holonomic, bỏ Spin recovery
**Trạng thái:** ACCEPTED · 2026-11-16
**Bối cảnh:** Người dùng: hai vật cản giữa đường, khe đủ rộng nhưng robot loay hoay quay tại chỗ; costmap "quá rộng". Thân 0.36 × 0.26 m, MPPI Omni.
Nguyên nhân: (1) lề cộng dồn — footprint +2 cm/bên và MPPI `collision_margin_distance 0.08`, `critical_weight 16` ⇒ cần ≥ 46 cm mới không bị phạt nặng;
(2) BT recovery có Spin 0.78 rad — robot chữ nhật xoay giữa hai vật thì kẹt lại; (3) `PathAngleCritic.forward_preference true`, `PreferForwardCritic`,
`PathAlignCritic.use_path_orientations true` ép robot holonomic quay mặt theo đường; (4) inflation 0.35 m, hệ số 4 ⇒ dải chi phí cao, chồng nhau
giữa khe, Smac2D `cost_travel_multiplier 1.5` né khe; (5) voxel camera 3D `min_obstacle_height 0.03`, `mark_threshold 0` ⇒ nhiễu depth trên sàn
bịt khe. Collision monitor (1.2 s) + motor kẹt dính < 16 RPM góp phần.
**Quyết định:** footprint `[[±0.19, ±0.14]]` (thân + 1 cm); inflation global = local = MPPI 0.30 m, hệ số 10; MPPI lề 0.03, critical 10, repulsion 0.2,
`failure_tolerance 0.5`, holonomic (forward_preference false, PreferForward tắt, use_path_orientations false); Smac2D `cost_travel_multiplier 1.0`;
voxel `min_obstacle_height 0.08`, `mark_threshold 1`, tầm 2 m; BT recovery: xoá costmap (local + global) → Wait → BackUp, **không Spin**.
Collision monitor GIỮ nguyên (an toàn). Va chạm vẫn kiểm theo toàn footprint (`consider_footprint`). Công cụ `tools/nav2_corridor_check.py`
(`mecanum_robot/corridor_check.py`) liệt kê khe hẹp và đi được hay không.
**Hệ quả:** MPPI cần khe ≥ 34 cm (trước 46 cm), planner > 28 cm (trước 30 cm). Trên `3t_map_normalized`: khe 45 cm ở (1.43, 0.50) trước không qua,
nay qua. Robot đi sát vật hơn (lề 4 cm/bên thay vì 10 cm) — chưa kiểm live.

## ADR-026 — Costmap toàn cục = texture mịn (MESH_RESOURCE + PNG), nền map trơn; chỉ hiển thị
**Trạng thái:** ACCEPTED · 2026-11-16
**Bối cảnh:** Người dùng muốn costmap và vùng đường đi giống hệt ảnh mẫu Nav2: nền trơn sáng (không lưới caro), tường là một đường mảnh,
dải cyan + dải tím mép mềm, mịn như texture. Mesh hình chữ nhật theo ô luôn răng cưa; display Map (texture) lỗi shader trên llvmpipe;
nền map cũ `/map/visual_markers` (CUBE_LIST từng ô, shade đổi theo ô) trông như lưới caro.
**Quyết định:** `mecanum_robot/costmap_texture.py` dựng ảnh từ ô vật cản của global costmap (phóng ×4, làm mịn biên, distance transform):
khung xương vật cản (đã tỉa gai) = đường tường tím đậm 3 px; ≤ inscribed (0.14 m) = cyan; (0.14, 0.30] = dải tím nhạt dần + mép tối; trống =
xám sáng + lưới 1 m mờ; chưa biết = màu nền RViz. Ghi PNG + COLLADA 1 quad (`/tmp/mecanum_rviz_textures`, tên theo hash, giữ 6 bộ);
`costmap_visualizer` phát `Marker.MESH_RESOURCE` với **màu marker 0** (đo trên RViz llvmpipe: màu 1 ⇒ hiện 128 + gốc/2, màu 0 ⇒ khớp chính xác;
vật liệu chỉ phát xạ ⇒ RViz không nạp texture — phải dùng diffuse). Nền map: `/map/visual_mesh` mesh một màu (trống 232, vật cản 40),
controller không dựng CUBE_LIST ở chế độ mesh. Lớp z cách nhiều cm (map 0.003 < global 0.02 < ô cục bộ 0.035 < vật cản mới 0.045) —
2 mm thì depth buffer không phân biệt và map che mất costmap (đã gặp khi kiểm). Param `global_style` = texture | mesh.
**Hệ quả:** Kiểm trên RViz thật (llvmpipe, config `mecanum_nav2.rviz`, domain riêng, chụp cửa sổ qua PowerShell) 2 lần liên tiếp cùng kết quả,
31 fps. Texture dựng lại chỉ khi costmap đổi (~1.1 s cho 296×360 ô). Không đổi tham số Nav2.


## ADR-027 — Nhận diện vật phía trước: YOLO11n + điểm 3D có sẵn ⇒ `/scene` (chỉ quan sát, mặc định TẮT)
**Trạng thái:** ACCEPTED · 2026-11-17
**Bối cảnh:** Camera + LiDAR đã cho không gian 3D (ADR-017: `/camera/points_3d`, OctoMap, voxel Nav2) nhưng robot chưa biết vật là GÌ.
Người dùng muốn dữ liệu này phục vụ SLAM/Nav2 và cho AI local "nhìn" phía trước.
**Người dùng xác nhận 2026-11-17:** dùng YOLO realtime để AI nhận biết vật phía trước; camera + LiDAR tạo không gian 3D cho bản đồ
và hỗ trợ AI local. (AI trợ lý / LLM vẫn CHƯA chọn — PLAN §10 chỉ là bảng đề xuất.)
**Quyết định:** node laptop `mecanum_ai/scene_perception_node.py` (venv AI, nice 10 + lõi 12–19 như depth_3d): snapshot camera_hub (không thêm
luồng Pi) → YOLO11n ONNX 640 (GPU, COCO 80 lớp, NMS theo lớp) 5 Hz → vị trí: điểm chiếu vào lõi hộp, ưu tiên `/camera/points_3d` còn mới
(≤ 1 s) rồi chấm LiDAR (dải ngang ⇒ không cắt mép dọc); khoảng cách = phân vị 25 % tầm (bỏ nền > 35 cm sau mặt gần), góc = trung vị,
rộng/đỉnh = hộp ảnh × độ sâu. Phát `/scene` (JSON: nhãn EN + VI, điểm tin cậy, hộp px, khoảng cách, góc, x/y, rộng/cao, nguồn, `person_near`,
câu tóm tắt tiếng Việt), `/scene/markers` (RViz 3D), `/scene/status`. Bật: `MECANUM_PERCEPTION=1` cùng `MECANUM_CAMERA_3D=1`
(`camera_3d.launch.py perception:=true`). **Không** gửi lệnh motor, **không** đổi tốc độ Nav2 (`/robot/nav2_speed_limit` thuộc controller —
giảm tốc khi có người cần ADR an toàn riêng). Model tạo bằng `src/mecanum_ai/scripts/export_yolo_onnx.sh` (Ultralytics AGPL-3.0, dùng đồ án).
**Hệ quả:** thuần tính toán có test (giải mã, chiếu, định vị); chạy node với YOLO giả + snapshot/cloud giả: người đặt ở (1.10, 0.30) ⇒
1.13 m, 15.3°, rộng 0.39/0.40 m, 5.9 ms/khung trừ model. Chưa kiểm với model thật và camera thật (cần chạy script export).

**ADR-027 bổ sung 2026-11-17 — tiền xử lý / lọc quanh YOLO (đo bằng YOLO11n trên ảnh thật, `src/mecanum_ai/scripts/eval_preprocess.py`):**
ảnh đủ sáng giữ NGUYÊN (không chuẩn hoá mean/std, không làm nét, không cân bằng histogram RGB). Độ sáng trung vị < 60 ⇒ chỉ gamma nhẹ về ~80
(người ở ảnh sáng 48: 0.61 → 0.63). CLAHE (0.33 + "vase" nhầm), làm mờ khử nhiễu (0.44 + "bed" nhầm), gamma→110 + CLAHE (0.40 + "bed" 0.39)
đều LÀM HẠI ⇒ tắt mặc định. Độ sáng < 12 hoặc nhoè khi robot chạy/quay ⇒ bỏ khung, `/scene.image_quality` = "tối"/"nhoè" (không kết luận
"trống"). Sau YOLO: chỉ lớp trong nhà, ngưỡng theo lớp (người 0.40, vật nhỏ 0.50, khác 0.40), cạnh hộp ≥ 24 px, xác nhận ≥ 2/3 khung
(IoU 0.3), kích thước 3D vô lý cho lớp ⇒ `certain: false` ("có thể là …"), không tính `person_near`. Ảnh thật sáng 158: "bird 0.26" bị loại.
Giới hạn còn lại: YOLO11n + 80 lớp COCO bỏ sót sách/túi sau lưới, không có lớp "giày/thùng" ⇒ hướng tiếp: YOLO11s hoặc fine-tune trên ảnh của robot.

## ADR-028 — Thông số ảnh camera icon-Q20 cho YOLO/depth: 640×480, saturation 256, sharpness 96, chống nhấp nháy 50 Hz
**Trạng thái:** ACCEPTED · 2026-11-17
**Bối cảnh:** Người dùng muốn ảnh vào YOLO luôn rõ nhất theo tỉ lệ khung và chất lượng camera. Camera (UVC, MJPEG) có 1920×1080, 1280×720,
640×480, 640×360, 352×288 @ 25/30 fps; lúc cấp nguồn tự nạp saturation 475 (mặc định UVC 256), sharpness 180 (128), power_line_frequency tắt;
white balance cố định 4500 K (không có auto).
**Quyết định:** giữ **640×480 (4:3)**: khớp đúng đầu vào YOLO 640 (chỉ thêm viền 80 px, không mất điểm ảnh), khớp hiệu chuẩn camera↔LiDAR
(f 627 px, ADR-014) và depth_3d; 720p/1080p 16:9 thu về 640 rộng chỉ còn 360 hàng (ít chi tiết dọc hơn, FOV rộng hơn ⇒ ít px/độ) và
nặng Wi-Fi gấp ~2–4 lần — chỉ có lợi với vật rất nhỏ/xa khi chạy YOLO 1280 hoặc cắt ô, kèm hiệu chuẩn lại. Đặt **saturation 256,
sharpness 96** (cờ ustreamer, áp lại mỗi lần mở thiết bị) + **power_line_frequency 50 Hz** (`ExecStartPre=-v4l2-ctl`) trong `pi/mecanum-media.service`.
**Hệ quả (đo A/B 2026-11-17, cùng cảnh, 5 khung/cấu hình):** nhiễu (độ lệch phần dư) 8.70 → 7.39 (−15 %), vùng phẳng 7.36 → 6.30, JPEG 60 → 49 KB
(−18 % Wi-Fi), độ bão hoà trung bình 53 → 32 (màu tự nhiên). Điểm YOLO11n trên cảnh thử không đổi — cảnh không có vật COCO mà YOLO11n nhận
được (mọi cấu hình chỉ ra cat/bird/dog nhầm, bộ lọc ADR-027 loại hết) ⇒ chưa đo được lợi ích trực tiếp lên YOLO. gain 6 / contrast+gamma
mặc định làm sáng thêm 14–18 mức ở cảnh đủ sáng (dễ cháy) ⇒ giữ gain 4, contrast 250, gamma 22; chưa thử trong phòng tối.

## ADR-029 — Bản đồ 3D hiển thị cả khi AMCL + Nav2; lớp "vật cản 3D" hổ phách trên bản đồ 2D
**Trạng thái:** ACCEPTED · 2026-11-17
**Bối cảnh:** Người dùng: SLAM ⇒ RViz 3D vẽ 3D, RViz 2D song song vẫn 2D là chính; AMCL + Nav2 ⇒ bản đồ 2D là chính nhưng có một ít chi tiết 3D.
Trước đây: SLAM có voxel OctoMap trong RViz 3D, nhưng AMCL không nạp `<map>_3d.bt` (RViz 3D không có 3D) và `<map>_3d.yaml` chỉ vào global
costmap (không nhìn thấy riêng trên bản đồ 2D).
**Quyết định:** (1) `octomap.launch.py map_file:=<map>_3d.bt` = chế độ XEM: octomap_server tên `octomap_view` nạp file (`octomap_path`, latch),
cloud và projected_map remap sang topic riêng không dùng (không tích luỹ, không đè `/map_3d_obstacles` của Nav2); `mecanum_ai/octomap_kick`
gửi 1 điểm z = 5 m (ngoài dải chèn 0.03–0.70 m) để octomap_server Humble phát voxel đã nạp (nó chỉ phát sau khi chèn cloud). Dashboard chạy
khi bật AMCL (camera 3D + có `.bt`, `nav2_camera_3d.find_map_3d_bt`), dừng khi tắt AMCL. (2) `costmap_visualizer` nghe `/map_3d_obstacles`
(TRANSIENT_LOCAL từ map_server khi AMCL + VOLATILE từ octomap khi SLAM) ⇒ `/map_3d/visual_mesh` TRIANGLE_LIST hổ phách (1.0, 0.62, 0, α 0.8),
z 0.03 (trên global costmap 0.02, dưới ô cục bộ 0.035); thêm display "Vật cản 3D (camera)" vào mapping/nav2/3D rviz.
**Hệ quả:** chỉ hiển thị, Nav2 không đổi. Kiểm: RViz 2D thật (domain 99) với map `3t_map` + 2 khối giả ⇒ lớp hổ phách đúng vị trí;
octomap_view nạp `~/maps/mecanum_map_3d.bt` (4305 nút) ⇒ phát 712 voxel qua launch. Chưa kiểm với map thật có `_3d.bt` đầy đủ.

**ADR-026 bổ sung 2026-11-18 — màu dải chi phí theo đo ảnh mẫu, kiểm trên nhiều map:** lát cắt ảnh mẫu Nav2: sàn (229,229,230) → tím-xanh ≈(100,70,192)
→ tím-đỏ ≈(170,74,138) → cyan ≈(130,235,235) → đường tường. Bản trước có hai tông xanh-tím (thiếu tím-đỏ) ⇒ `TextureStyle` cyan (128,236,236),
band_inner (170,74,140), band_outer (100,70,192). Đo lại trên ảnh dựng: (104,66,174) → (154,73,151) → (128,236,236) → tường. Công cụ
`tools/costmap_preview.py <map.yaml> [--clean]` dựng y hệt node cho map bất kỳ. Kiểm: map tổng hợp theo bố cục ảnh mẫu + room_map,
3t_map (gốc, đã làm sạch), test_smoke. Bề rộng dải là kích thước thật của robot (inscribed 0.14 m, inflation 0.30 m) — phòng nhỏ (3t_map ~3.7 m)
nên dải trông dày hơn ảnh mẫu (map lớn); không chỉnh bề rộng để giống ảnh.

## ADR-030 — Trợ lý AI local bonsai-2:9b là "cố vấn" của controller; mode NL + `/cmd_vel_nl`
**Trạng thái:** ACCEPTED · 2026-11-18
**Bối cảnh:** Người dùng chọn bonsai-2:9b (Ternary-Bonsai-2-9B Q2_0, Ollama trên Windows). Đo 2026-11-18: +3.46 GB VRAM, 57 token/s, ~1 s/lệnh,
0 băng thông Wi-Fi; để LLM tự đổi đơn vị thì sai ("50 cm" ⇒ 50 m, "sang trái" ⇒ quay; qwen3:4b còn nói "an toàn" khi có người); lược đồ giữ
số + đơn vị: bonsai 6/7, qwen3:4b 6/7; cả hai vẫn cho tiến khi có người ⇒ an toàn KHÔNG được giao cho LLM. bonsai nhìn ảnh nhận đúng
giày/sách/túi (YOLO11n bỏ sót), ~16 s/ảnh. Yêu cầu: nút AI trong dashboard, tắt bằng nút đỏ, AI gợi ý/hỏi đáp/di chuyển 8 hướng qua controller,
dừng khẩn khi lối đi bị chắn.
**Quyết định:** (1) Controller thêm mode **NL** (`control_logic.CONTROL_MODES`): `/cmd_vel_nl` chỉ nhận khi mode NL, qua cùng
`_apply_twist_command(is_nav=False)` như MANUAL — một chủ, dừng sau 0.6 s mất lệnh (`TWIST_STREAM_MODES`), trần PWM tay
(`MANUAL_ENVELOPE_MODES`), heading hold, chặn NaN; MCU nhận `MODE,MANUAL` (`mcu_mode_for`). Yêu cầu mode lạ ⇒ STOP như cũ.
(2) Node `mecanum_ai/ai_assistant` (MECANUM_AI=1): LLM ⇒ JSON ý định; `ai_intent.validate` (code) đổi đơn vị, kẹp ≤ 1 m / ≤ 180°,
8 hướng mecanum; chuyển động chậm (0.12 m/s, 0.5 rad/s) theo `/odom`; 10 Hz `motion_blocked` (hành lang thân 0.28 m + lề 3 cm mỗi bên,
dừng khi < 0.30 m; người gần phía trước ⇒ không tiến) ⇒ STOP như nút đỏ; "dừng" không chờ LLM; goto ⇒ `/ai/action` cho dashboard gửi goal
Nav2 (dashboard vẫn là chủ duy nhất của goal). (3) Dashboard nút **AI** (mode NL, hoặc giữ NAV nếu Nav2 đang chạy ⇒ AI chỉ gợi ý), tab
"Trợ lý AI"; nút đỏ DỪNG KHẨN ⇒ STOP + `/ai/enabled false` (node gỡ model, trả VRAM); AI tự STOP vì vật cản ⇒ STOP nhưng giữ AI bật.
**Hệ quả:** thử thật bonsai + robot giả lập (domain 98): "sang trái 20 phân" ⇒ đi ngang 0.20 m; "phía trước có gì" ⇒ đúng /scene (1.25 s);
"tiến lên 1 mét" vào tường 1 m ⇒ đi 0.52 m rồi STOP (còn 29 cm); "dừng lại" ⇒ STOP tức thì. Chưa: chạy trên robot thật; đo VRAM khi app +
depth_3d + YOLO + bonsai cùng chạy; Giai đoạn 2 (AI gợi ý khe cho Nav2 khi kẹt).

**ADR-030 bổ sung 2026-11-18 — giọng nói, Telex, tối ưu GPU:** (1) Node `mecanum_ai/voice_node` (venv, CPU, nice 10, lõi 12–19): nút 🎤 bật ⇒ LUÔN nghe
(micro Windows qua WSLg "RDP Source"/libpulse, gói `soundcard`); `voice_vad.Segmenter` (ồn nền × 3, ≥ 150 ms bắt đầu, 0.8 s im kết thúc, ≤ 10 s)
⇒ **PhoWhisper-small** CT2 (`mad1999/pho-whisper-small-ct2`) int8 ⇒ `clean_transcript` + `accept_transcript` ⇒ `/ai/request`. Đo bằng giọng Piper
tổng hợp: whisper small sai nặng ("dừng lại" ⇒ "chào tạm biệt"); PhoWhisper-small tốt hơn (~2 s/câu, 0.5 GB); medium / large-v3-turbo 5–8 s/câu
trên CPU ⇒ không chọn. Đọc trả lời: Piper `vi_VN-vais1000-medium` (CPU, 0.1 s/câu), micro bỏ qua trong lúc đọc + 0.4 s. "Dừng" qua
`ai_intent.is_stop_command` (bỏ dấu, câu ≤ 5 từ, thiên về dừng) — không chờ LLM. (2) Telex: bộ gõ Windows qua WSLg làm hỏng chữ ⇒ bộ gõ
Telex tích hợp `mecanum_robot/telex.py` (chỉ đổi từ toàn chữ không dấu). (3) Bỏ 4 nút gợi ý. (4) GPU: `/ai/busy` ⇒ YOLO 5 ⇒ 2 Hz khi AI sinh
(đo: YOLO 24 ⇒ 47 ms khi tranh GPU); ảnh `look` 448×336; num_ctx 3072 (chỉ −34 MiB — KV của model nhỏ). VRAM khi đủ app + depth + YOLO + bonsai:
5.4/6.1 GB, không tăng khi sinh. Cài: `src/mecanum_ai/scripts/install_voice.sh` — gói faster-whisper kéo `onnxruntime` CPU ĐÈ onnxruntime-gpu
(depth/YOLO mất CUDA) ⇒ script gỡ và cài lại bản GPU, có kiểm.

## ADR-031 — Một chủ gửi goal Nav2 (sửa goal trùng từ RViz), công cụ như RViz trên bản đồ chuẩn hoá, AI hiểu bản đồ + costmap
**Trạng thái:** ACCEPTED · 2026-11-18
**Bối cảnh:** Người dùng muốn điều khiển trên bản đồ chuẩn hoá như RViz (2D Pose Estimate, 2D Goal Pose, Nav2 Goal) song song với RViz không
xung đột; đặt tên điểm tự do; bỏ tuyến lặp; hỏi AI có xem bản đồ/costmap không và ra lệnh AI khi đang Nav2 có xung đột không.
Khảo sát: RViz "2D Goal Pose" phát `/goal_pose` — bt_navigator Humble tự nghe topic này VÀ `ros_bridge.on_goal_pose` gửi thêm goal ⇒
**2 goal mỗi lần bấm** (cái sau huỷ cái trước). AI chỉ biết `/scene`; lệnh ngắn bị từ chối khi đang NAV.
**Quyết định:** (1) SetGoal trong 3 file rviz phát `/robot/rviz_goal_pose`; ros_bridge nghe topic đó ⇒ mọi goal (nút, bản đồ, AI, RViz 2D Goal Pose)
qua `ros_bridge.navigate_to` (một chủ, có nhãn, route_status/LabVIEW đúng). RViz Nav2 Goal (action thẳng) vẫn được quan sát qua action status ⇒
dashboard chuyển NAV (có sẵn); Nav2 tự huỷ goal cũ khi nhận goal mới. (2) `RouteMapView` công cụ nhấn-kéo-thả (`pose_tool_finished`):
2D Pose Estimate ⇒ `/initialpose`; 2D Goal Pose / Nav2 Goal ⇒ `send_goal`; Đánh dấu điểm ⇒ đặt tên tự do + lưu. Feedback Nav2 (quãng còn lại,
ETA, số lần hồi phục) dưới bản đồ. Bỏ UI tuyến lặp. (3) AI: `/ai/context` (bản đồ + điểm đến, dashboard phát latched), `/local_costmap/costmap`,
`/amcl_pose`, `/plan`, route_status ⇒ `ai_context.map_summary` (khoảng trống 8 hướng gắn nhãn BỊ CHẮN/hẹp/trống). Đang NAV: move/turn của AI ⇒
goal TƯƠNG ĐỐI qua dashboard (`ros_bridge.navigate_relative(dist, bearing, yaw_delta)`) — Nav2 + costmap tự tránh vật; mode NL giữ cmd_vel_nl.
**Hệ quả:** thử bonsai thật (domain 98, costmap giả tường 0.4 m phía trước): "bên trái và phía trước có trống không" ⇒ "trước hẹp, cần thận trọng"
(trước khi gắn nhãn: "đều trống" — sai); "Bàn làm việc ở đâu" ⇒ đúng 2.0 m phía trước; "sang trái 20 phân" ⇒ đúng 1 goal tương đối dy 0.2.
Chưa: chạy với Nav2 thật.

**ADR-030 bổ sung 2026-11-18 (2) — tốc độ + giao diện:** PhoWhisper chạy GPU int8_float16 khi VRAM trống ≥ 700 MiB (đo 1.15 s/câu, +451 MiB) ngược lại
CPU (4.4 s/câu, tới 13.8 s khi CPU bận); chuẩn hoá mức âm (bỏ DC, đỉnh 0.9, ≤ ×30) trước nhận dạng; VAD kết thúc sau 0.6 s im. LLM: câu hỏi đặt
TRƯỚC dữ liệu cảm biến, lịch sử 2 lượt, `num_predict` 160, khởi động nóng lời dặn khi nạp ⇒ câu đầu 5.4 ⇒ 1.5 s, các câu sau ~1.2 s. Tab AI:
thẻ trạng thái (AI/MODE/độ trễ), bong bóng chat `ui_widgets.ChatView` (≤ 150 tin, stylesheet theo widget), micro tròn + vạch mức âm; ký hiệu
DejaVu thay emoji (WSL không có font emoji).

## ADR-032 — Hiệu chuẩn lại camera bằng thước + thùng ở 1.5 m và 2.0 m: f 862 px, pitch −7.96°, yaw +6.51°
**Trạng thái:** ACCEPTED · 2026-11-18
**Bối cảnh:** Người dùng kẻ thước 0–2 m (vạch 0 = mặt kính camera, x = 0.1806 m base_link), thùng ROG đứng thẳng rộng 57 cm, cao 37.5 cm,
ở vạch 1.5 m rồi 2.0 m. Chấm LiDAR trên dashboard nằm TRÊN rèm phía trên thùng dù LiDAR (cao 25 cm từ sàn) trúng mặt thùng. Hiệu chuẩn cũ
(ADR-014: f 627 px, pitch 0, yaw +8.26°) dựng từ MỘT tấm phẳng ở 0.8 m ⇒ ước lượng sai tiêu cự; camera cũng ngóc lên.
**Đo (scripts/calibrate_ruler.py, chỉ đo):** LiDAR 1.5609 / 2.0673 m so với thật 1.5778 / 2.0778 m ⇒ −1.7 / −1.0 cm; sau bù
`lidar_range_offset_m` 0.014 còn −0.3 / +0.35 cm ⇒ GIỮ bù. Khung thùng ảnh 1.5 m u 231–563 v_top 261 (chạm đáy), 2.0 m u 247–495 v 289–451.
Bề rộng 57 cm ⇒ f ≈ 872–876 px. Giải bình phương tối thiểu f/pitch/yaw (7 phương trình: mép trên, mép dưới, mép trái/phải; tâm ngang theo LiDAR,
bề rộng theo thước): f 861.7 px (HFOV 40.7°), pitch −7.96° (ngóc lên), yaw +6.51°, RMS 82 ⇒ 8 px (dọc ≤ 2.3 px; ngang ±10 px = lượng tử tâm
thùng của LiDAR ±3 cm).
**Quyết định:** ghi f vào `~/.config/mecanum_robot/camera_intrinsics.yaml`, pitch/yaw vào `camera_lidar_extrinsics.yaml` (sao lưu
`.bak-20261118-132712`); tinh chỉnh bảng lệch hàng depth (`calibrate_depth_rows.py --refine --write`, sao lưu `.bak-…`).
**Hệ quả:** kiểm 2.0 m sau ghi: lệch ngang −5.3 px (−0.35°); chấm LiDAR nằm trên mặt thùng ở v 341 (dự đoán hình học 342); LiDAR⇒mặt phẳng 200.3–200.5 cm
(thước 200); camera 3D mặt thùng −1.5…−3.2 cm (trước −8.5). Bảng lệch hàng giờ chỉ phủ ny 0.07–0.27 (ngoài kẹp) — nên đo thêm ở ~1 m.
Overlay, depth_3d, scene_perception tự nạp lại theo thời gian sửa file; TF camera trong RViz/URDF nhận pitch mới khi mở app lại.

## ADR-033 — Camera đơn + LiDAR 2D giá rẻ: giữ "depth đơn ảnh + neo LiDAR" (= phương án B của Gemini), nâng thành B+
**Trạng thái:** ACCEPTED · 2026-11-18
**Bối cảnh:** Người dùng (ngân sách thấp) đưa đề xuất của Gemini: "LiDAR-guided metric depth completion" (DA V2 Small + chiếu LiDAR bằng K,(R,t) +
bình phương tối thiểu s,t + EMA + lọc biên + cloud RGB, topic mới `/camera_lidar/points`). Đối chiếu code: cách hiện tại (ADR-017/020/032) ĐÃ là
phương án đó — và fit `1/Z = a·d + b` (DA V2 tương đối xuất độ sâu NGHỊCH ĐẢO affine) đúng hơn `Z = s·D + t`; có RANSAC, prior cảnh phẳng,
bảng lệch hàng, tích luỹ OctoMap. Audit: K có (ADR-032), méo chưa mô hình (D=0), ống kính cố định (v4l2 không có focus/zoom); (R,t) có; không
dùng ApproximateTimeSynchronizer vì ảnh đi HTTP (luật 2) — ghép theo giờ nhận + bỏ khung khi quay; cloud dày toàn ảnh (cố ý thưa cho Nav2).
**Quyết định (B+):** giữ kiến trúc + topic `/camera/points_3d` (Nav2/OctoMap/YOLO dùng). Thêm: (1) `model.kind: metric` — DA V2
Metric-Indoor-Small (độ sâu mét; `src/mecanum_ai/scripts/export_depth_metric.sh`), LiDAR chỉ sửa 1 hệ số thang (`fit_metric_scale`, trung vị
có loại ngoại lai) + `ScaleEma` (log-EMA, bỏ nhảy > 15 %, chấp nhận sau 3 lần) ⇒ vẫn phát khi cảnh phẳng/ít neo. EMA KHÔNG áp cho model tương đối
((a,b) đổi hợp lệ theo từng ảnh). (2) `edge_mask` lọc pixel bay — đo thùng 2 m: 0.06 bỏ ~12 % điểm thật ở mép, không bớt điểm sau thùng ⇒ mặc định
TẮT. (3) `cloud.rgb` (mặc định tắt) — trường rgb kiểu PCL cho RViz. Mặc định vẫn `relative` tới khi so bằng thước (thùng 1.5/2.0 m) cho thấy metric
tốt hơn. Phương án khác cho ngân sách thấp (ghi nhận, chưa làm): LiDAR 2D gật bằng servo (3D thật, chậm, cần cơ khí); hiệu chuẩn méo bằng bàn cờ.
**Hệ quả:** 55 test mecanum_ai (+4). Không đổi hành vi mặc định trừ không còn gì (edge 0, rgb off, kind relative).

## ADR-034 — Đối chiếu đề xuất Gemini về YOLO / bonsai2 / giọng nói: giữ kiến trúc tách tiến trình, thêm Silero gác cổng, YOLOE từ vựng trong nhà
**Trạng thái:** ACCEPTED · 2026-11-18
**Bối cảnh:** Người dùng đưa prompt Gemini (tiền xử lý YOLO chuẩn, chọn phiên bản/định dạng YOLO, STT 2 tầng Silero VAD + faster-whisper INT8 CPU,
chống quá tải). Audit: tiền xử lý đã đúng chuẩn (không blur/xám/Canny; BGR→RGB; letterbox 114; /255; gamma nhẹ CHỈ khi tối — đo có lợi, CLAHE/
làm mờ có hại); lọc sau YOLO theo lớp + 2/3 khung + kích thước 3D ⇒ `/scene` JSON gọn; bonsai2 qua Ollama (Windows, llama.cpp), ~3.4 GB VRAM;
mỗi khối một tiến trình (depth_3d, scene_perception, ai_assistant hàng đợi, voice 3 luồng). Gemini `conf ≥ 0.55` cắt người thật (0.61/0.63 khi
tối) ⇒ giữ ngưỡng theo lớp. Gemini "faster-whisper INT8 CPU 0.3–0.7 s": đo máy này 4.4 s (tới 13.8 s khi CPU bận) vs GPU 1.15 s ⇒ giữ GPU khi
còn ≥ 0.7 GB VRAM. Undistort: méo chưa hiệu chuẩn (D = 0) và phép chiếu 3D cũng bỏ méo ⇒ nhất quán; làm khi có bàn cờ.
**Quyết định:** (1) Silero VAD gác cổng trước ASR (`voice_vad.speech_ratio`, < 30 % thời lượng là giọng ⇒ bỏ): giọng tổng hợp 1.0, tiếng gõ 0.0.
(2) YOLOE-11s từ vựng trong nhà "nướng sẵn" ⇒ ONNX FP16 + `<model>.json` (`scripts/export_yoloe_onnx.sh`); `scene_geometry.set_class_names`,
giải mã đầu ra seg (bỏ 32 hệ số mặt nạ), nhãn VI mới — mặc định vẫn YOLO11n. (3) FP16 cho YOLO11n (`scripts/yolo_to_fp16.sh`): đo 14.3 ms vs
fp32 9.1 ms (CHẬM hơn) nhưng VRAM 88 vs 229 MiB ⇒ chỉ dùng khi thiếu VRAM. (4) TensorRT: thiếu libnvinfer trong venv (~1 GB) ⇒ không làm;
Seg: ghi nhận (cụm điểm 3D sạch hơn) — để sau.
**Hệ quả:** tài nguyên khi đủ app (đo): VRAM ~5.4/6.1 GB (+0.45 ASR GPU nếu còn chỗ); YOLO 9 ms riêng / 20–24 ms trong app (47 khi bonsai sinh,
⇒ tự hạ 2 Hz); depth 6 ms; bonsai ~1.2 s/câu; ASR 1.15 s GPU; Silero 10–50 ms CPU; TTS 0.1 s. mecanum_ai tests 57 passed 1 skipped.

## ADR-035 — Trợ lý AI không Nav2: quãng mỗi lệnh ≤ 3 m, tốc độ theo thanh kéo PWM chung
**Trạng thái:** ACCEPTED · 2026-11-18
**Bối cảnh:** Người dùng nói "đi 2 m" khi không bật AMCL + Nav2; AI kẹp 1 m/lệnh và đi cố định 0.12 m/s, thanh kéo PWM chỉ là trần PWM ở
controller nên kéo gần như không đổi tốc độ. Người dùng muốn thanh kéo PWM điều khiển mọi chế độ tự do (trừ Nav2 có PWM riêng).
Không xung đột tay cầm: mode `NL` ⇒ dashboard tắt tay cầm, controller từ chối `/cmd_vel_teleop`; bấm ĐIỀU KHIỂN (MANUAL) ⇒ AI huỷ chuyển động.
**Quyết định:** `MAX_MOVE_M` 1.0 → 3.0 (số không đơn vị ≤ 3 ⇒ mét, lớn hơn ⇒ cm). Tốc độ AI = `max_wheel_speed × slider/255` (slider 140..255 ⇒
0.138..0.251 m/s) — cùng công thức tay cầm đẩy hết cần; tịnh tiến chuẩn hoá theo |ux|+|uy| để bánh nhanh nhất = tốc độ slider (chéo không vượt);
quay = tốc độ slider / nửa tổng cơ sở bánh. Khoảng dừng khẩn theo tốc độ: 0.30 m + 1.0 s × (v − 0.12) (0.43 m ở 0.25 m/s), kiểm 10 lần/s.
Controller giữ nguyên (vẫn trần `manual_pwm_limit`, cổng an toàn MANUAL, stale 0.6 s). Dashboard phát lại slider khi bật AI.
**Hệ quả:** lệnh AI dài hơn và nhanh hơn trong cùng phong bì MANUAL; người/vật gần phía trước vẫn chặn trước khi đi và trong khi đi.

## ADR-036 — Giọng đọc VieNeu-TTS (venv riêng) + AI xem/chuẩn hoá map SLAM trong Nav2 Route Tool
**Trạng thái:** ACCEPTED · 2026-11-18
**Bối cảnh:** (1) Giọng Piper `vi_VN-vais1000` cứng/thô. (2) Người dùng muốn AI local xem map SLAM trong Nav2 Route Tool và chuẩn hoá map đẹp hơn
cho Nav2; Route Tool đã có làm sạch tự động (ADR-024) nhưng phải tự chỉnh 7 thông số.
**Quyết định:** (1) VieNeu-TTS 3.8.4 (Apache-2.0, CPU GGUF, 24 kHz) trong venv RIÊNG `~/.venvs/mecanum_tts` (kéo numpy 2 + onnxruntime CPU — chung
venv AI sẽ đè onnxruntime-gpu). `tts_server.py` thường trú (JSON vào stdin, PCM float32 ra stdout; log C chuyển sang stderr), `voice_node` tách câu,
đổi số/đơn vị thành chữ (`tts_text`), đọc câu đầu ngay + tổng hợp câu sau song song; giọng mặc định "Thùy Dung" (nữ miền Nam, người dùng chọn);
lỗi ⇒ Piper. Đo: khởi động 5.8 s, RTF 0.34–0.43 trên lõi 12–19, câu đầu ~2 s, RAM ~1.5 GB, 0 VRAM.
(2) `map_ai.map_stats` (đốm nhiễu, chỗ hở hẹp ≤ 15 cm, hướng/độ lệch tường, lỗ chưa biết, răng cưa) + ảnh map ở `~/.cache/mecanum_robot/ai_map.png`
(không qua DDS) ⇒ `/ai/map/request` ⇒ `ai_assistant` (bonsai-2 vision, prompt `map_prompt`) ⇒ `/ai/map/reply` JSON {comment, params} ⇒ Route Tool
kẹp thông số đúng phạm vi ô nhập (`params_from_ai`), tự chạy Xem trước; người dùng Áp dụng/Lưu (AI không ghi file, bản gốc giữ nguyên).
Nhận xét map gần nhất vào ngữ cảnh chat AI. Không cần bật nút AI (không lái robot).
**Hệ quả:** giọng tự nhiên không tốn GPU; chuẩn hoá map bằng câu nói tự nhiên, vẫn qua bước xem trước an toàn.

## ADR-037 — Robot Mecanum: AI tự xưng là robot + hiểu dự án, đi tự do không giới hạn quãng (dừng theo LiDAR), tab AI có khung YOLO + bản đồ
**Trạng thái:** ACCEPTED · 2026-11-18 · thay giới hạn quãng của ADR-035
**Bối cảnh:** Người dùng đặt tên AI là "Robot Mecanum", muốn AI nói như chính con robot và biết dự án khi được hỏi; ở chế độ AI tự do (mode NL,
không Nav2) muốn đi không giới hạn quãng, gặp vật cản LiDAR thì dừng; tab AI cần thấy đúng ảnh YOLO nhận và bản đồ chuẩn hoá.
**Quyết định:**
1. `ai_intent.ROBOT_IDENTITY` (ngôi thứ nhất, linh kiện là bộ phận, tên model đang dùng) + `fix_self_reference` ("Mình là ESP32, …" ⇒ "ESP32 của mình
   …" — model 9B vẫn lẫn dù có lời dặn).
2. `project_knowledge` (CHỈ ĐỌC): chỉ mục README/AGENTS/PROTOCOL/docs (theo tiêu đề) + docstring module, tìm từ khoá không dấu kiểu BM25, chỉ tra khi
   câu hỏi nói về dự án (`is_project_question`), ≤ 2 đoạn / 1500 ký tự; `num_ctx` 3072 → 4096 (VRAM bonsai đo 2.63 GB, không đổi đáng kể).
3. Không kẹp quãng; số không đơn vị ≤ 10 ⇒ mét; không nói quãng ⇒ đi tới khi LiDAR thấy vật cản. Gặp vật cản (hoặc người) trong lúc đi ⇒ Twist 0 +
   dừng BÌNH THƯỜNG, giữ mode NL (trước: dừng khẩn); mất LiDAR > 0.5 s ⇒ vẫn dừng khẩn. Khoảng dừng theo tốc độ (0.30–0.43 m, 10 Hz), giới hạn
   10 phút/lệnh; ở NAV phải nói quãng cụ thể. Controller (stale 0.6 s, phong bì MANUAL, PWM) + ESP32 dừng khẩn cục bộ giữ nguyên.
4. `scene_perception` phục vụ ĐÚNG ảnh đầu vào YOLO (sau tăng sáng khi tối + letterbox 640, viền 114) ở `http://127.0.0.1:8092/yolo` (MJPEG,
   chỉ mã hoá khi có người xem; không qua DDS); `/scene` thêm `yolo_input` [size, r, pad]. Dashboard: `YoloView` vẽ hộp/nhãn VI bằng Qt + chip các
   bước + "Mình thấy: …"; `MapMirrorView` vẽ lại `RouteMapView` 4 Hz. Tab AI: chat | cột phải (YOLO + bản đồ), bo góc, không tiêu đề.
**Hệ quả:** robot có danh tính nhất quán, trả lời câu hỏi dự án bằng tài liệu thật; lệnh tự do dài phụ thuộc LiDAR 10 Hz + odometry.

## ADR-038 — Giọng đọc mặc định Microsoft HoaiMy Neural (online, edge-tts), dự phòng VieNeu cục bộ
**Trạng thái:** ACCEPTED · 2026-11-18 · sửa ADR-036 (giọng mặc định)
**Bối cảnh:** VieNeu cục bộ (Thùy Dung → Thục Đoan, đã chuẩn hoá âm lượng/âm sắc, phát qua trình phát Windows để hết rè WSLg) người dùng vẫn thấy rè,
không mềm. Giọng tiếng Việt tự nhiên, phổ biến nhất là neural đám mây (Microsoft HoaiMy/NamMinh, Google). Windows của máy chưa có giọng tiếng Việt.
Người dùng nghe mẫu HoaiMy (qua trình phát Windows) và chọn; đã được báo cần Internet và câu trả lời được gửi lên Microsoft.
**Quyết định:** `tts_server` (venv `~/.venvs/mecanum_tts`): giọng `vi-VN-…Neural`/"HoaiMy"/"NamMinh" ⇒ `edge-tts` 7.3.1 → MP3 → `miniaudio` (không
cần ffmpeg), chờ 6 s + độ dài/8, thử lại 1 lần; lỗi ⇒ đọc câu đó bằng VieNeu "Thục Đoan" (nạp lười). `DEFAULT_VOICE` = `vi-VN-HoaiMyNeural`
(`MECANUM_TTS_VOICE` đổi được, đặt tên giọng VieNeu để chạy hoàn toàn offline). Âm sắc "goc" (không EQ) cho giọng đám mây; vẫn chuẩn hoá −14 dBFS,
48 kHz, phát qua `WindowsPlayer`.
**Phạm vi gửi ra ngoài:** CHỈ chữ của câu robot đọc. Âm thanh micro, ảnh camera, bản đồ, dữ liệu cảm biến KHÔNG gửi. LLM (bonsai-2), nhận dạng giọng
(PhoWhisper), YOLO vẫn chạy cục bộ.
**Hệ quả:** giọng mềm, rõ; độ trễ phụ thuộc mạng (đo 0.6–8 s/câu, câu sau tải trong lúc đọc câu trước); server khởi động 0.1 s (không nạp VieNeu nếu
không cần, tiết kiệm ~1.5 GB RAM).

## ADR-039 — Một thang PWM 100–200 (100 ≈ 30 rpm, 200 ≈ 60 rpm) cho mọi điều khiển; khung 3D robot theo IMU ở tab Encoder
**Trạng thái:** ACCEPTED · 2026-11-18 · thay giới hạn PWM thủ công 140–255 (control_logic) và thanh Nav2 120–255
**Bối cảnh:** Động cơ chỉ 60 rpm; firmware STM32 coi PWM 200 là trần dùng được (trên 200 bị kẹp). Thanh tự do 140–255 tính tốc độ theo /255 nên
200 chỉ ra 47 rpm, thanh AUTO riêng 100–200, thanh Nav2 120–255. Người dùng muốn: min 100 ≈ 30 rpm, max 200 ≈ 60 rpm; MỘT thanh tự do cho tay cầm
(tự do/SLAM/AMCL), Trợ lý AI, tự hành AUTO, MIT app; thanh Nav2 riêng cùng thang.
**Quyết định:** `control_logic`: `PWM_MIN/MAX` = 100/200, `clamp_pwm`, `pwm_fraction` (=pwm/200, 0 ⇒ 0), `pwm_to_rpm`, `pwm_speed_mps`; `MANUAL_PWM_MIN/MAX`
= 100/200. Tốc độ = tốc độ bánh tối đa × pwm/200 ở: dashboard (tay cầm, nhãn rpm), `kinematics.angle_pwm_to_twist/twist_to_angle_pwm` (phím, AUTO,
lệnh DRIVE), controller (`set_auto_rotation`, AUTO_PWM/AUTO_MIN/AUTO_REVERSE kẹp 100–200), `ai_intent.slider_speed`. MIT app: trần tốc độ = thanh tự do
(controller, không cần deploy Pi). Lệnh STM32 `WHEELRPM,…,cap,floor`: sàn 100 cho mọi chế độ (trước 140 tự do / 120 Nav2), trần ≤ 200. Thanh AUTO ẩn,
đồng bộ theo thanh tự do (và ô AUTO ở tab PID). Thanh Nav2 100–200 (mặc định 200). `robot.yaml` `manual_pwm_limit` 100.
Khung 3D: `robot_model_3d` đọc URDF (link visual + joint origin + màu), giảm lưới gom đỉnh (thân 215k → ~7.9k tam giác, cache npz), `Robot3DView`
vẽ QPainter (chiếu phối cảnh, bỏ mặt khuất, sắp sâu, đổ bóng), quay theo quaternion `/imu/data` (yaw tương đối, nút đặt lại), ≤ 6 khung/s khi IMU đổi
> 0.5°, chỉ khi tab hiện (PyQt5 hệ thống không có hàm OpenGL).
**Hệ quả:** cùng vị trí thanh kéo ⇒ cùng tốc độ ở mọi chế độ; tốc độ tối thiểu khi bánh chạy cao hơn trước ở Nav2 (sàn 100 thay 120 nhưng thang mới).

### ADR-039 bổ sung (2026-11-18): gỡ khung 3D robot theo IMU
Người dùng thấy khung 3D tab Encoder làm app lag, lo chạy lâu nặng ⇒ gỡ hẳn (`robot3d_view.py`, `robot_model_3d.py`, test, cache npz, trường quaternion
thêm vào tín hiệu IMU). Khung không dùng thêm băng thông mạng (dùng lại `/imu/data` sẵn có); chi phí là CPU luồng giao diện khi vẽ (60–145 ms/khung).
Thang PWM 100–200 của ADR-039 GIỮ NGUYÊN.

### ADR-038 bổ sung (2026-11-19): chỉ MỘT giọng — bỏ mọi giọng dự phòng
Người dùng vẫn nghe giọng cũ xen kẽ: `tts_server` lỗi mạng ⇒ VieNeu "Thục Đoan", rồi `voice_node` ⇒ Piper. Gỡ hết: `tts_server` chỉ edge-tts HoaiMy; câu dài
cắt đoạn ≤ 70 ký tự; mỗi đoạn thử ≤ 6 lần, mỗi lần đổi nhẹ tốc độ/cao độ (−1…−4 %, ±1–2 Hz — tai không nhận ra; đo: đoạn bị máy chủ trả rỗng 4/4 với cùng
tham số đọc được ngay khi đổi −1 %); cache đĩa `~/.cache/mecanum_robot/tts`. Hỏng hẳn ⇒ không đọc câu đó (chữ vẫn hiện), KHÔNG đổi giọng. Đã xoá model Piper,
gói piper-tts (venv AI), VieNeu + cache 581 MB; venv TTS dựng lại 108 MB (edge-tts, miniaudio, numpy).

### ADR-037 bổ sung (2026-11-19): Robot Mecanum luôn nhìn camera realtime
Mỗi câu hỏi gửi kèm khung mới nhất từ camera_hub (`/snapshot`, HTTP cục bộ, không qua DDS) thu 448×336 cho bonsai-2 (vision) cùng tóm tắt YOLO + bản đồ;
"look" trả lời luôn trong cùng lượt. Đo: thêm 0.4–2.8 s/câu; mô tả đúng vật YOLO11n bỏ sót (túi đỏ RHYS MAN, túi vàng LV, kệ giày). Không có camera ⇒ chỉ chữ.

### ADR-040 (2026-11-19): Discovery Server không khởi động lại theo tunnel; dashboard tự tạo lại subscription trạng thái
Bối cảnh: Pi sụt áp ⇒ tunnel rớt 30 s ⇒ `PartOf=pi-tunnel.service` khởi động lại `fastdds-discovery` ⇒ controller + Pi khớp lại nhưng dashboard
báo ESP32/STM32 OFFLINE mãi (người dùng xác nhận). Đo: Pi/controller báo cả hai kết nối; `ros2 topic info` (super-client) báo nhầm 0 subscriber.
Quyết định: (1) bỏ `PartOf` — server sống qua mỗi lần tunnel nối lại (socket UDP vẫn gắn 10.200.0.1), keepalive vẫn bật lại nếu chết thật;
`tools/systemd/install_laptop_units.sh` cài unit. (2) `ros_bridge`: mọi nguồn trạng thái ESP32/STM32 im lặng > 8 s ⇒ huỷ + tạo lại 6 subscription
trạng thái (cooldown 15 s). (3) `app.py` kiểm đường lệnh STM32 bằng số subscriber đã khớp của một publisher rclpy (không publish) thay cho CLI.
Không đổi safety/firmware/Pi. Mô phỏng localhost: khởi động lại server không làm đứt khớp cũ; subscription tạo mới khớp ngay sau khi server mới lên.

### ADR-037 bổ sung (2026-11-19): LiDAR trong khung camera tab AI + khoảng cách thật cho trợ lý
Hiệu chuẩn camera↔LiDAR (ruler_box 2026-11-18) kiểm lại bằng khung thật: 37 chấm LiDAR nằm đúng trên túi ở x≈1.0 m, khe trùng cột kệ ⇒ giữ nguyên.
Lỗ hổng là dữ liệu: `/scene` chỉ có khoảng cách cho vật YOLO gọi được tên. Thêm `lidar_view`/`lidar_summary_vi` (scene_geometry) ⇒ `/scene.lidar`
(≤ 90 điểm [u, v, d], d tới mũi xe = x − 0.19) + `lidar_summary` trong MỌI bản tin; `lidar_clearance` (ai_context) ⇒ trước/trái/phải/sau từ thân
xe trong prompt; YOLO không gọi tên nhưng LiDAR thấy vật ⇒ ngữ cảnh nói rõ "LiDAR có thấy vật". YoloView vẽ chấm LiDAR + nhãn khoảng cách.
Không topic mới, không đổi an toàn.

### ADR-038 bổ sung (2026-11-19): micro tắt không mất câu; ghim edge-tts 7.2.3; hạn 10 s mỗi câu
Người dùng: "bật micro hỏi rồi tắt micro thì AI trả lời chậm, đôi khi không trả lời". Nguyên nhân đo được: (1) tắt micro ⇒ `capture_loop`
`seg.reset()` bỏ câu đang nói dở, `asr_loop` bỏ câu còn trong hàng đợi; (2) edge-tts 7.3.1 dùng máy chủ `speech.platform.bing.com` — đo 2/12 câu
có tiếng (NoAudioReceived), mỗi câu hỏng chặn hàng đọc ~30 s; bản 7.2.3 (`api.msedgeservices.com`) 22/24, TB 0.9 s. Quyết định: `Segmenter.flush()`
khi micro tắt + ASR luôn xử lý câu đã thu; ghim `edge-tts==7.2.3` (install_voice/run_robot kiểm đúng bản); hạn tổng 10 s mỗi câu (mỗi lần thử 4 s);
cắt câu chỉ khi > 180 ký tự; `keep_alive` bonsai 60 phút khi AI bật. Vẫn MỘT giọng HoaiMy, không giọng dự phòng.

## ADR-041 — "Con mắt AI" (LiDAR + camera depth + YOLO) cho Nav2 trên map đã định vị
**Trạng thái:** ACCEPTED · 2026-11-19 (kiểm costmap thật đơn lẻ: ĐẠT; chưa thử trên sàn)
**Bối cảnh:** Người dùng: AI là con mắt hỗ trợ controller Nav2 trên map đã vẽ + AMCL; "YOLO chỉ là thuật toán giúp AI nhận dữ liệu camera tốt hơn để
hỗ trợ controller Nav2 xem phía trước có vật cản hay không". Trước: global costmap chỉ static + inflation (ADR-023) ⇒ planner mù vật mới, MPPI kẹt;
YOLO không vào Nav2; không ai báo người dùng.
**Quyết định:** (1) **thay một phần ADR-023**: global costmap `[static_layer, obstacle_layer, inflation_layer]`, LiDAR đánh dấu ≤ 2.5 m (xa nhiễu =
nguồn nhấp nháy cũ), raytrace 3.5 m, persistence 0. (2) `add_camera_3d_layers` (camera_3d): `voxel_layer` vào cả LOCAL lẫn GLOBAL, hai nguồn: `camera`
(`/camera/points_3d`, đánh dấu + xoá) và `yolo` (`/scene/obstacles`, chỉ đánh dấu) — `scene_perception` biến mỗi vật YOLO chắc chắn ≤ 2.5 m (vị trí 3D từ
LiDAR/depth) thành lưới điểm rộng = bề rộng vật (≥ 0.10 m, người ≥ 0.45 m) × cao 0.10…0.55 m ⇒ ≥ 2 voxel (qua mark_threshold ADR-025); tia depth xoá khi
vật đi. (3) `laptop_controller` param `nav_person_slowdown` (mặc định False; run_robot bật qua `MECANUM_NAV_PERSON_SLOW=1`, `--no-person-slow` tắt):
`/scene.person_near` ⇒ giới hạn Nav2 min(hiện tại, 40 %) giữ 2 s — CHỈ giảm (`control_logic.nav_speed_percent`), STM32 cap không đổi. (4) `ai_assistant`
(AI bật + mode NAV): `NavEventMonitor` nói khi đường mới dài thêm ≥ 0.5 m & ≥ 30 % (đổi đường vòng), YOLO thấy vật trên lối ≤ 1.5 m, người gần; 1 câu/10 s/loại.
Giữ nguyên ADR-025 (footprint, inflation 0.30/scaling 10, margin 0.03) và MPPI 10 Hz tới khi có số đo trên sàn. LLM không vào vòng điều khiển.
**Hệ quả:** RViz global costmap lại có vật cản sống (giới hạn 2.5 m). Kiểm: costmap node riêng nạp `static/obstacle/voxel(camera yolo)/inflation`;
vật YOLO giả ở 1.0 m ⇒ ô 99, ô xa 0.

### ADR-037 bổ sung (2026-11-19): AI xác nhận vật cản — phía trước LiDAR + camera, các hướng khác chỉ LiDAR 360°
Ảnh 14:43: chấm LiDAR khớp đúng trên vật; nhưng hỏi "phía trước có vật cản gì không" AI trả 0.05 m (số BÊN PHẢI). Người dùng: xác nhận vật cản phải
dựa vào LiDAR và camera; camera chỉ nhìn phía trước, mọi góc khác dựa vào LiDAR; AI biết vị trí robot như RViz. Quyết định: `ai_context.fuse_obstacles`
(phía trước = LiDAR hành lang + depth camera `/camera/points_3d` + chấm LiDAR trong khung + tên vật YOLO, lệch ≤ 0.25 m ⇒ "CHẮC CHẮN"; trái/phải/sau
+ 4 góc chéo `lidar_corners` = chỉ LiDAR), mỗi hướng một dòng; prompt bắt trả lời đúng hướng được hỏi + nguồn; vị trí AMCL + costmap Nav2 giữ trong
`map_summary`. Khung YOLO: YOLO không gọi tên nhưng LiDAR thấy vật ⇒ chú thích khoảng cách LiDAR. Thật: trước 0.81 m (LiDAR + depth), phải 0.05 m (LiDAR).

## ADR-042 — Robot Mecanum trả lời theo dữ liệu realtime + nhớ vị trí ban đầu theo từng bản đồ
**Trạng thái:** ACCEPTED · 2026-11-19
**Bối cảnh:** Người dùng: hỏi robot thì trả lời đúng thực tế lúc đó (đặt robot chỗ bất kỳ có vật cản ⇒ số đúng lúc hỏi), và robot luôn nhớ vị trí ban
đầu khi đặt trên bản đồ / 2D Pose Estimate. Trước: lịch sử chat chứa JSON trả lời cũ có số liệu; vị trí chỉ từ `/amcl_pose`; không nghe `/initialpose`;
AMCL luôn khởi tạo ở pose cố định trong nav2_params.
**Quyết định:** (1) mỗi câu hỏi: dòng "Thời điểm đo HH:MM:SS (LiDAR x s trước, camera/YOLO …, vị trí bản đồ …)"; lịch sử chỉ còn ý chính kèm giờ
"số liệu có thể đã cũ"; prompt bắt số liệu CHỈ lấy từ dữ liệu lúc này. (2) vị trí realtime theo TF `map→base_footprint` (AMCL hoặc SLAM), dự phòng
`/amcl_pose`; chưa định vị ⇒ odometry so với lúc mở app. (3) `mecanum_robot/start_pose_store.py` (`~/.config/mecanum_robot/start_poses.json`, theo tên
map, bỏ hậu tố `_normalized`): dashboard ghi khi 2D Pose Estimate (RViz hoặc map dashboard) / "Đặt vị trí đầu"; bật AMCL ⇒ khởi tạo tại pose đã lưu
(không có ⇒ pose cấu hình như cũ). AI nghe `/initialpose` + đọc store ⇒ "Vị trí ban đầu …, hiện cách D m".
**Hệ quả:** Robot bị dời mà không đặt lại 2D Pose Estimate ⇒ AMCL khởi tạo sai chỗ (như pose cấu hình trước đây) — đặt lại bằng 2D Pose Estimate.

## ADR-043 — Giao diện sáng kiểu phần mềm AMR doanh nghiệp: một màu nhấn, màu chỉ cho trạng thái (thay phần màu của ADR-020)
**Trạng thái:** ACCEPTED · 2026-11-19
**Bối cảnh:** Người dùng: nút các tab đủ màu (xanh dương, xanh lá, cam, tím, xám), ô trạng thái tô kín đỏ sẫm/xanh đậm ⇒ lòe loẹt, khó nhìn; muốn giống app
nhà sản xuất robot cho doanh nghiệp; chọn "Sáng doanh nghiệp".
**Quyết định:** `ui_theme`: nền #F4F6F8, thẻ trắng, viền #D9DEE4, MỘT màu nhấn xanh than #1F4E79. `set_role`: primary = nền nhấn; danger = chữ đỏ nền trắng;
success/warning/mode = nút phụ trắng viền xám; estop giữ đỏ đậm. Ô trạng thái `status_qss` (ok/warn/alarm/idle/info): nền nhạt + chữ/viền màu + chấm ●;
`status_kind` ánh xạ các mã màu cũ (vd. "đang tắt" #5d1f1f ⇒ xám chờ, không còn đỏ). 5 nút chế độ trung tính, chỉ chế độ đang chạy tô màu nhấn; ô
CHẾ ĐỘ ghi tên tiếng Việt. Khối số liệu tối (IK, hiệu chỉnh) ⇒ thẻ sáng chữ mono. Chip tab AI theo status_qss. Màu dữ liệu (ô map, costmap, chấm
LiDAR) giữ nguyên. Nút có màu dùng stylesheet RIÊNG từng nút (phẳng) — vẫn không QSS toàn app (ADR-021).

## ADR-044 — Một nguồn thông số xe cho cả dự án (tab "Thông số xe" ⇒ `~/.config/mecanum_robot/vehicle.yaml`)
**Trạng thái:** ACCEPTED · 2026-11-19
**Bối cảnh:** Người dùng hỏi 12 thông số tab "Thông số xe" đã vào mọi tính toán chưa. Rà: controller dùng 6 số (Ø, wheelbase, track, PPR, hộp số,
RPM) cho odometry/IK/m·s↔RPM, nhưng chỉ trong phiên (không lưu); khối lượng/mô-men/khung chỉ ở ô xem trước IK; Nav2 (footprint, vận tốc, gia tốc), trần
Nav2 trong controller, AI (tốc độ bánh, nửa sải, thân xe) là bản chép cứng.
**Quyết định:** `mecanum_robot/vehicle_store.py` (12 thông số, `derived`: v_max, v_ngang = 0.72·v_max, wz = v_max/nửa sải, footprint = khung/2 + 1 cm,
a_max = 4·T·tỷ lệ/(r·m)); tab đọc/lưu file, hiện "Đang dùng ở…"; controller đọc file khi khởi động (đè robot.yaml), trần Nav2 co giãn theo v_max; launch
Nav2 `nav2_vehicle.apply_vehicle_to_nav2` (footprint, MPPI + smoother co giãn, gia tốc = min(cấu hình, a_max) — chỉ giảm, inflation ≥ ngoại tiếp +
0.064 m nếu xe to ra); AI + `ai_context` + `scene_geometry` đọc cùng nguồn. Xe mặc định ⇒ mọi giá trị Y HỆT (test). URDF giữ hình học CAD (chỉ
hiển thị/TF, không dùng tính toán).

## ADR-045 — SLAM: phát map 1 Hz; controller không lặp từng ô map
**Trạng thái:** ACCEPTED · 2026-11-19
**Bối cảnh:** RViz 2D đứng khi chạy SLAM (23:19). Đo: tunnel/băng thông bình thường (ping 0 % mất, scan 6.4 Hz, IMU 23 Hz, odom 18.5 Hz); Pi tự
khởi động lại ~23:18:50 do sụt áp (`0x50005`) ngay trước khi bật SLAM ⇒ SLAM không nhận scan nào (không có "Registering sensor"), không có /map.
Thêm tải phần mềm: `map_update_interval 0.25` (map đầy đủ 4 Hz) và `laptop_controller.on_map` đếm ô bằng vòng Python (20.5 ms / map 1000×1000,
chung executor với vòng điều khiển 50 Hz).
**Quyết định:** `map_update_interval` 1.0 s (pose/TF SLAM không đổi; mesh RViz vốn ≤ 0.5 Hz); `on_map` dùng numpy (0.56 ms) và ở chế độ mesh trả về
ngay sau lần log đầu. Thử mesh RViz nhẹ (8× ít tam giác): llvmpipe 36 % → 35 % khi đứng yên — không đáng kể ⇒ KHÔNG áp dụng.

## ADR-046 — Lái tay có PID: thanh PWM là giới hạn TỐC ĐỘ bánh; duty được tới 200 với sàn khởi động 140
**Trạng thái:** ACCEPTED · 2026-11-20 (thay phần "PWM thô" của ADR-039 cho đường tay khi PID + encoder mới)
**Bối cảnh:** Người dùng: L1+R2 quay đủ 4 bánh, L1+L2 chỉ 2 bánh một bên quay. Đo trên robot (kê bánh): firmware/driver đối xứng; ngưỡng khởi động
hiện ~PWM 140–150 (128 ⇒ 0 rpm, 153 ⇒ 13–16, 179 ⇒ 29–33, 204 ⇒ 43–48, 255 ⇒ 56–72 rpm — pin yếu hơn lần đo 14/11). Qua controller thật: thanh 100 ⇒
duty ghim ±120 ⇒ cả 4 bánh gần đứng (sàn nhà có tải ⇒ bánh ma sát lớn đứng, bánh khác quay).
**Quyết định:** `laptop_controller` (MANUAL/NL, PID + encoder ≤ 0.25 s): `control_logic.manual_speed_capped_twist` co twist cho bánh nhanh nhất ≤
pwm_to_rpm(thanh) (100 ≈ 30 rpm … 200 ≈ 60 rpm, giữ hướng/tỉ lệ), gửi `WHEELRPM,…,200,140` (trần 200 của firmware, sàn
`MANUAL_BREAKAWAY_PWM_FLOOR` 140 — firmware nhận 120–140). Không PID ⇒ như cũ. Đo sau sửa: thanh 100 ⇒ 4 bánh 28.6–30.4 rpm cả hai chiều; 150/200 ⇒
40–46 rpm (duty chạm 200 — pin không đủ cho 60 rpm).

## ADR-047 — IMU + encoder không mất mẫu; timestamp IMU giữ khoảng cách mẫu
**Trạng thái:** ACCEPTED · 2026-11-20
**Bối cảnh:** Robot trong map chưa đồng bộ robot thật. Đo: `/imu/data_raw` 23.5 Hz nhưng `imu_timestamp_sync` ra 16.9 Hz (QoS depth 1, dữ liệu
Wi-Fi về theo cụm) và đóng dấu cả cụm "giờ nhận" ⇒ dt ≈ 0 cho Madgwick (dt từ header); controller `/imu/ekf` 15.7 Hz; `/odom_raw` 13.7 Hz dù
ESP32 tới 18 Hz (ENCODER_QOS depth 1).
**Quyết định:** `IMU_QOS` depth 25 (sync + controller IMU vào/ra); `StampMapper`: giờ laptop = giờ Pi + min(giờ nhận − giờ Pi) trong 5 s (giữ khoảng
40 ms, ≤ giờ nhận, luôn tăng); controller nghe encoder với depth 10. Đo sau: IMU 23.7–24.3 Hz suốt chuỗi (dt trung vị 40.0 ms, 0 mẫu dt < 5 ms),
`/odom_raw` 19.1 Hz, `/odom` 19 Hz, LiDAR 6.8 Hz.

## ADR-048 — "Con mắt" đối chiếu bản đồ: vật cản MỚI xác nhận đa cảm biến; bỏ lớp 3D đã lưu và voxel camera khỏi global; SLAM tiếp tục đúng
**Trạng thái:** ACCEPTED · 2026-11-20 (thay phần global của ADR-041, phần tự nạp `<map>_3d.yaml` của ADR-029)
**Bối cảnh:** Ảnh 00:40: mảng cam khi AMCL/Nav2 = `quan_3d.yaml` (OctoMap camera đã lưu) — 3086 ô vật cản giả; dashboard tự nạp vào global costmap
(StaticLayer thứ hai còn đổi kích thước costmap theo map 3D) ⇒ vùng đi được vỡ thành 7 mảnh, planner hết đường, không vạch lộ trình, robot không tới đích.
Voxel camera trong global (ADR-041) tích luỹ nhiễu. SLAM "tiếp tục" truyền `map_file_name`/`map_start_at_dock` nhưng `slam.launch.py` không dùng ⇒ map
mới chồng lệch. Người dùng: camera realtime phải đối chiếu map đã có để biết đường còn trống / vật đột ngột — phối hợp như odometry + IMU trong EKF.
**Quyết định:** (1) `<map>_3d.yaml` + OctoMap view chỉ khi `MECANUM_NAV_MAP_3D=1`; RViz ẩn lớp cam. (2) Voxel camera/YOLO chỉ LOCAL costmap. (3) Node
`mecanum_ai/map_change_node` (5 Hz, `camera_3d.launch map_change:=true`, app bật khi PERCEPTION): lưới log-odds căn theo `/map`, hai lưới LiDAR/camera
(LiDAR không xoá lưới camera — vật thấp), điểm chạm tường map (giãn 2 ô) bỏ qua; xác nhận khi tổng phần dương ≥ 1.5 (LiDAR 2 lần, LiDAR + camera, hoặc
camera ≥ 3 khung; 1 khung camera/YOLO không đủ); tia đi qua ⇒ xoá. Phát `/perception/new_obstacles_map` ⇒ global costmap StaticLayer
`new_obstacles_layer` (use_maximum, subscribe_to_updates), `/perception/path_status` (lộ trình 3 m còn trống?), `/perception/new_obstacles_markers`;
AI nói + đưa vào prompt. (4) `slam.launch.py` nhận `map_file_name` + `map_start_pose`; dashboard lấy pose robot trên map đó (AMCL / vị trí đặt đã lưu),
không có ⇒ từ chối.
**Hệ quả:** Costmap thật `quan_normalized`: trước 7 vùng rời (lớn nhất 2092 ô) ⇒ sau 1 vùng liền 26 712 ô, dải inflation đều. Node map_change chưa chạy
live (cần AMCL định vị trên sàn).

## ADR-049 — Vòng kín PID + encoder ⇒ WHEELRPM không kèm trần PWM (Nav2 + lái tay)
**Trạng thái:** ACCEPTED · 2026-11-20 (thay phần trần/sàn vòng kín của ADR-046 và trần duty Nav2 của ADR-039 khi PID bật)
**Bối cảnh:** Người dùng: đặt PWM max Nav2 mà xe rất chậm và giật; đi ngang/chéo khi SLAM bị lệch. Đo kê bánh 2026-11-20: firmware ĐANG NẠP
(`GATEWAY_V3_NAVPWM120_20K_ARMED`) kẹp mọi trần gửi kèm (200/230/255) về 200, khác mã nguồn repo (255). Ở trần 200 đích 60 rpm chỉ đạt
FL 45 / FR 44.5 / RL 42 / RR 45 rpm (RL ma sát lớn ⇒ chậm 7 %), PID bão hoà không cân được ⇒ chậm + lệch. WHEELRPM không trần + PID (0.5/2.0/0):
60 rpm đạt 60.6–60.9, chéo 50 ⇒ 50.1/50.2, ngang 12 rpm và xoay 20/30 rpm hai chiều đủ 4 bánh. 8 hướng × 40/50/60 rpm × 10 s: quãng đường 4 bánh
lệch ≤ 1 %, 0 glitch encoder (`scripts/8dir_report_2026-11-20.json`).
**Quyết định:** Khi PID bật + encoder ESP32 tươi (≤ 0.25 s) (`nav_closed_loop_ready`), controller gửi `WHEELRPM` KHÔNG kèm trần/sàn cho Nav2 và lái
tay. Cổng Nav2 vẫn đòi STM32 tươi, đúng firmware, `link_ok`, `safety_stop=0`, `/scan/local` tươi. Mất PID/encoder ⇒ quay lại trần + sàn firmware như
cũ. Tốc độ vẫn giới hạn bằng RPM đích (thanh PWM ⇒ tốc độ, SpeedLimit Nav2, firmware kẹp `maxMotorRPM`), collision monitor, watchdog, ESP32 dừng khẩn.
**Hệ quả:** Thanh "PWM tối đa Nav2" 200 ⇒ 100 % tốc độ Nav2 (0.25 m/s ≈ 60 rpm) thật sự đạt. Chưa thử trên sàn với tải thật.

## ADR-050 — Costmap gọn kiểu Nav2, Nav2 đi theo đầu xe, SLAM chống lag/chồng map, Route Tool làm sạch map cho Nav2
**Trạng thái:** ACCEPTED · 2026-11-20 (thay ADR-041 phần LiDAR trong global costmap; bổ sung ADR-048)
**Bối cảnh:** Ảnh 2026-11-20: global costmap phủ kín đĩa cyan/tím, robot loay hoay; scan lệch ~15° so với map (AMCL lệch) ⇒ mỗi điểm scan
thành ô lethal + đĩa inflation trong global; map_change cũng học nhầm. Nav2 lùi tới đích (vx_min −0.25, PreferForward tắt). Đo đường truyền:
ping Pi TB 45 / max 162 ms, `/scan` 6.7 Hz hở tới 392 ms, encoder hở tới 317 ms, Pi sụt áp 28 lần; SLAM chèn scan mỗi 2 cm/2° với
transform_timeout 0.2 s ⇒ scan trễ khớp sai ⇒ map nhòe/tường đôi (map `quan_map` có nhiều tường đôi song song).
**Quyết định:** (1) Global = static + inflation; scan chỉ local (persistence 0); vật mới vào global chỉ qua `new_obstacles_layer`.
(2) Inflation đều local/global/MPPI 0.25 m, hệ số 12. (3) MPPI: `PreferForwardCritic` bật (5), `PathAngleCritic.forward_preference`
(4), `vx_min −0.08`. (4) `map_change`: học chỉ khi ≥ 60 % điểm LiDAR trùng tường map; bằng chứng giảm 0.01/chu kỳ; AI báo "định vị
lệch". (5) SLAM: travel 0.10 m / 0.10 rad, transform_timeout 0.5, queue 3; dashboard trần PWM lái tay 130 khi SLAM; controller giữ lệnh
tay = 0 khi encoder trễ > 0.30 s (PID bật). (6) Route Tool: "⚡ Làm sạch cho Nav2" (ngoài tường, đốm, nối khe, gộp tường đôi, tường
mảnh 5 cm, bịt chỗ trống chạm chưa biết), "Xem trước costmap Nav2", lưu map gốc ⇒ tự tạo lại `_normalized`.
**Hệ quả:** Costmap Nav2 thật domain 88 với `quan_map`: vùng đi được 30.6 % ⇒ 33.8 %, dải inflation mảnh đều
(`docs/img_adr050_costmap_truoc_sau.png`). Chưa thử trên sàn. Wi-Fi hotspot + nguồn Pi là phần cứng — chưa sửa bằng code.

## ADR-051 — Route Tool: làm sạch v2 + vector hoá tường + hình học ảo (virtual layer Nav2 Humble)
**Trạng thái:** ACCEPTED · 2026-11-20 (hoàn thiện task do OpenCode làm dở; bổ sung ADR-050)
**Bối cảnh:** Người dùng muốn Route Tool tạo đường biên, vùng cấm, dải chi phí chính xác như ảnh "Nav2 virtual layer" (tham khảo
SherifFathey/nav2-virtual-layer — README nhắm ROS 2 Jazzy, sidebar MIT / badge Apache-2.0 — và VirtuLayer). OpenCode đã viết (chưa ghi docs):
`map_cleanup_v2.py` (từ bản gốc bất biến, guardrail `map_quality.py`, phát hiện drift), `map_coords.py` (pixel↔world có yaw),
`virtual_geometry.py` + UI vẽ, `costmap_preview.py`, `nav2_virtual.py`, gói C++ `src/mecanum_virtual_layer` (plugin Humble VIẾT LẠI, MIT,
không chép mã upstream). Thiếu: tường vẫn răng cưa, launch không có `virtual_layer`, cú pháp polygon kín lệch upstream, chưa kiểm Nav2 thật.
**Quyết định:** (1) `wall_vectorize.py`: khung xương tường (khối đặc > 25 cm giữ nguyên) ⇒ tỉa gai 10 cm ⇒ dò polyline ⇒ nối đoạn cùng
hướng (bảng băm đầu mút) ⇒ `approxPolyDP` 2 cm ⇒ vẽ lại dày đều (trung vị đo được, 5–10 cm); ô gốc xa nét mới ⇒ giữ raster (không mất vật
thật); bịt mọi chỗ trống chạm chưa biết. `trim_outer_shell`: vật cản ngoài phòng xa vùng đi được > 8 cm (tường đôi drift) ⇒ chưa biết.
Bật mặc định trong ⚡ v2 (guardrail vẫn chặn). (2) Xuất `POLYGON((), x y, …)` đúng cú pháp upstream cho đa giác kín; Python + C++ vẫn đọc
`POLYGON((…))` cũ. (3) `navigation.launch.py`: `virtual_layer` (mặc định false), `virtual_layer_local`, `virtual_forms`; plugin
`mecanum_virtual_layer/VirtualGeometryLayer` chèn sau static_layer (global) / trước inflation (local). Dashboard thêm `virtual_layer:=true`
khi `~/.config/mecanum_robot/virtual_layer_forms.yaml` có ≥ 1 hình (người dùng đã bấm "Áp dụng cho Nav2"). Inflation chỉ ở runtime, không
ghi vào PGM.
**Hệ quả:** Map thật `quan_map_normalized`: ⚡ 0.26 s, 0 chỗ hở, bit-identical khi bấm lại, trống 9.63 ⇒ 9.43 m², hành lang hẹp nhất 0.21 m.
Costmap Nav2 Humble thật (domain 88) với plugin: tâm tròn/tam giác/đường = lethal, cách tâm tròn 0.30 m = inscribed, `reload_shapes`
"Đã nạp 2 hình" (`docs/img_adr051_costmap_virtual_nav2.png`). Chưa: đề xuất hình học tự động (sau làm sạch không còn khe cần vá), chưa
chạy Nav2 trên sàn với vùng cấm. Upstream: dịch vụ add_circle/add_line/add_polygon/remove_shape/restore_defaults và topic shapes CHƯA có.

## ADR-052 — Route Tool: preview costmap kiểu ảnh mẫu, tường biên 2–3 px, cổng hành lang p20
**Trạng thái:** ACCEPTED · 2026-11-21
**Bối cảnh:** Ảnh mục tiêu `Screenshot 2026-11-16 000556.png` cho thấy costmap Nav2 có tường tím mảnh, dải cyan sát tường và vùng
inflation tím/xanh mịn. Route Tool trước đó vẽ bằng `render_cost_grid()` (palette phẳng) nên map nhìn khác; raster sau ⚡ vẫn còn
tường dày 5–10 cm và răng cưa. Người dùng cũng bị popup chặn ⚡ khi map gốc vốn đã hẹp, vì cổng cũ dùng p10 toàn map và so trực tiếp
với ngưỡng 0,40 m.
**Quyết định:**
1. **Preview**: thêm `render_costmap_target()` trong `costmap_preview.py`, tái dùng `render_costmap_texture()` + `TextureStyle`
   đã đo từ Ảnh 3 (tường `(112,50,196)`, cyan `(128,236,236)`, dải trong `(170,74,140)`, dải ngoài `(100,70,192)`).
   Renderer chỉ là lớp hiển thị; `build_cost_grid()` vẫn là nguồn cost EXACT cho probe/cổng. Route Tool mặc định "Kiểu ảnh mẫu";
   checkbox tắt ⇒ `render_cost_grid()` nearest-neighbor để kiểm từng ô. Hình ảo 254 tô magenta và seed inflation; 253/1..252
   overlay màu tương ứng. Ảnh renderer trả hàng 0 = trên; `render_costmap_texture()` trả hàng 0 = y nhỏ nên phải flip một lần.
2. **Tường**: thêm `vectorize_walls_contour()` (mặc định trong ⚡) lấy contour vùng FREE, `approxPolyDP` 3 cm, vẽ 2–3 px; biên
   được đẩy vào phía tường 2 px (`contour_dilate_px`) để không ăn vùng robot đi được. Vật thể đặc/không phải component tường bao
   được giữ nguyên. `vectorize_walls()` khung xương cũ giữ làm fallback (`vector_method="skeleton"`). Độ dày cấu hình
   `vector_min_thickness_m`/`vector_max_thickness_m`; snap 0/45/90/135° trong 3°; bỏ gai < 12 cm; chỉ vẽ đoạn ≥ 4 cm.
3. **Cổng an toàn**: `measure_map()` báo `bottleneck_p20_m` (hành lang chính) và `bottleneck_p10_m` (túi hẹp). Chỉ **chặn** khi
   `before_p20 ≥ 0.30 m` và `after_p20 < before_p20 − 0.05 m`; map gốc hẹp chỉ cảnh báo. p10 giảm > 5 cm cũng chỉ cảnh báo.
   Reachability vẫn kiểm 3 % diện tích và chỉ chặn khi vùng robot đi được cũng teo; ngưỡng `0.03 m` là **dịch chuyển mép hợp lệ**,
   không phải khe hở hay bán kính robot. Popup chặn có nút "Vẫn áp dụng (đã kiểm tra)"; mặc định "Hủy (an toàn)".
4. **UI**: hai spinbox Inflation (m)/Scaling + nút "Lưu inflation/scaling" ghi `config/nav2_params.yaml` (global, local,
   MPPI `ObstaclesCritic`), giữ `.bak`; không tự khởi động lại Nav2.
**Tham số mặc định:** contour, `vector_epsilon_m=0.03`, `vector_min_wall_m=0.20`, `vector_spur_m=0.12`, dày 3 px
(`0.0375 m` ở 0.0125 m/px), `contour_dilate_px=2`, `vector_snap_deg=3`, inflation 0.25 m, scaling 12.
**Hệ quả:** Map thật `quan_map_normalized` (328×364, 0.0125 m/px), ba bộ đo bằng `tools/nav2_visual_compare.py`:
A mặc định 3 px: trống 9.520 → 9.373 m², vật cản 1.599 → 1.545 m², p20 0.450 → 0.425 m, roughness 34.22 → 33.07;
B 2 px: trống 9.597 m², p20 0.450 m; C skeleton: p20 0.425 m, p10 0.195 → 0.075 m (cảnh báo).
Chọn A vì giống ảnh mẫu nhất và vẫn qua cổng; B là phương án an toàn hơn nếu cần giữ nguyên hành lang.
**Chưa làm:** chưa có Nav2/AMCL live để so costmap thật/flicker; Ảnh 3 là map demo khác tỉ lệ nên không thể pixel-perfect; chưa kiểm
trên sàn; plugin `mecanum_virtual_layer` vẫn là feature riêng (mặc định TẮT).

## ADR-053 — Launcher không tự restart dashboard khi DDS probe fail

**Trạng thái:** ACCEPTED · 2026-11-22
**Bối cảnh:** Watchdog trong `app.py` chạy mỗi 20 s, gọi `hardware_dds_report(..., imu_timeout_s=5.0)`. IMU mất ~12 s hiệu chuẩn, nên probe 5 s gây false-negative khi máy nạp AI/camera/depth; launcher sau đó restart dashboard, thực chất restart toàn stack và gửi STOP.
**Quyết định:** Launcher chỉ cảnh báo khi DDS probe fail (rate-limit 60 s), không `stop_process_group`/`start_dashboard`. Dashboard có nút "Kiểm tra lại DDS" để probe ESP32/STM32, LiDAR, IMU thủ công. DDS probe nằm trong `mecanum_robot.dds_health`, dùng chung cho launcher và dashboard.
**Hệ quả:** Tránh gửi STOP/giật stack khi tunnel/DDS tạm chậm; vẫn có chẩn đoán DDS. Camera/portproxy/tunnel không bị đụng.

## ADR-054 — Costmap preview: một nguồn sự thật + sửa lấp phòng

**Trạng thái:** ACCEPTED · 2026-11-22
**Bối cảnh:** `_fill_small_components()` lấp toàn bộ phòng thành lethal (`cost unique = {254, 255}`); renderer hiển thị tự tính distance transform riêng, không phản ánh cost grid.
**Quyết định:** Chỉ lấp lỗ kín nhỏ (`max EDT <= 0.14 m`, `area <= 0.04 m²`, không lấp unknown); hiển thị lấy trực tiếp từ `build_cost_grid()` qua LUT; inflation `0.30 → 0.34 m`, scaling giữ `10.0`; virtual giữ đúng mapping repo tác giả (`>=254→254`, `==253→253`, else raw; thickness là bán kính; chỉ 254 inflate).
**Hệ quả:** Preview phản ánh đúng cost Nav2 sẽ tính; không hạ inscribed; palette LUT dùng chung texture/cloud/mesh.

## ADR-055 — Costmap preview ăn grid hiện hành (Bước 1B)

**Trạng thái:** ACCEPTED · 2026-11-22
**Bối cảnh:** Costmap preview có thể đọc PGM trên đĩa hoặc cache `_last_clean_result`, không nhất quán với canvas/Xem trước ⚡.
**Quyết định:** Một hàm duy nhất `active_costmap_classes()` là nguồn grid cho `build_cost_grid()`, readouts và hash. Làm sạch Nav2 lấy grid hiện hành, không đọc đĩa. `_set_classes()` emit `map_edited` để auto-refresh. Lethal mask == occupied của grid hiệu dụng sau lấp lỗ nhỏ.
**Hệ quả:** Costmap phản ánh đúng bản đang hiện, kể cả Xem trước ⚡ chưa Lưu; undo khôi phục hash ban đầu.

---

## ADR-056 — Dùng upstream `nav2_virtual_layer::VirtualLayer`, map-aware params, lọc map theo gốc SLAM
**Trạng thái:** ACCEPTED · 2026-11-22
**Bối cảnh:** Plugin nội bộ `mecanum_virtual_layer/VirtualGeometryLayer` đã có, nhưng người dùng muốn dùng plugin gốc của Sherif Fathey. Map hiện tại nhiều hành lang hẹp (~0.28 m), nên cấu hình demo `default_cost_level=254`, `line_thickness=0.3` sẽ chặn đường.
**Quyết định:**
1. Chuyển source upstream vào `src/nav2-virtual-layer/` và dùng class `nav2_virtual_layer::VirtualLayer`.
2. Injection: global `static_layer → virtual_layer → inflation_layer`; local `obstacle_layer → virtual_layer → inflation_layer`.
3. Thông số mặc định an toàn: `default_cost_level=200`, `line_thickness=0.03 m` (bán kính), `enable_visualization=false`; bảng cost giữ `254/253/200/128/50`.
4. Chỉ hiện map có gốc SLAM; map bị xoá khỏi SLAM list thì ẩn khỏi Route Tool, AMCL, Nav2; xoá map kéo theo artifact dẫn xuất.
5. Lưu map gốc sẽ tạo/cập nhật `_normalized.yaml` và chuyển sang bản đó; AMCL/combo đồng bộ.
6. Thêm `map_calibration.py` đo clearance/component và gợi ý thickness/cost; không hạ `inscribed_radius`.
**Hệ quả:** Virtual layer merge bằng max cost; `254→LETHAL`, `253→INSCRIBED`, cost khác giữ raw. `inflation_radius=0.34`, `cost_scaling_factor=10.0` giữ nguyên. Runtime pluginlib load trong Nav2 Humble còn cần kiểm live.

---

## ADR-057 — Vùng ảo tự sinh theo vật cản SLAM, Route Tool gọn, đường plan chấm cyan
**Trạng thái:** ACCEPTED · 2026-11-22
**Bối cảnh:** Người dùng muốn vùng chi phí ảo “đặt trên vật cản” sau SLAM như ảnh tác giả, nhưng map hẹp: tô đầy `254` sẽ trùng lethal có sẵn và inflate thêm ~0.34 m ⇒ chặn đường. Đồng thời cần cửa sổ Route Tool có nút minimize/maximize, bỏ 2 tab không dùng, bỏ 3 chấm unknown trong map giả, và thấy đường chấm xanh khi bấm 2D Goal Pose.
**Quyết định:**
1. Thêm `virtual_auto.py`: dùng `cv2.findContours(..., RETR_LIST, ...)` trên mask `OCCUPIED` của chính map đang mở (không `RETR_EXTERNAL`, vì tường bao là vòng kín sẽ nuốt mọi vật cản bên trong), approx poly, đổi pixel→world qua `origin`/`resolution`. Sinh `POLYGON` mở, `COST:200`, `THICKNESS` lấy từ `map_calibration.recommend_params()` (0.005–0.020 m) — **không dùng 254**.
2. Hình tự sinh có ID từ `10000` (WKT plugin không lưu field `source`). Nút “Vùng ảo theo vật cản” chỉ thay các ID này, giữ hình vẽ tay; file `_virtual_forms.yaml` được backup `.bak` trước khi ghi; bật luôn 2 checkbox preview.
3. Route Tool thêm hint `WindowMinimizeButtonHint | WindowMaximizeButtonHint | WindowCloseButtonHint`; 2 tab “Làm sạch & vẽ”/“Route Nav2” bị ẩn (widget vẫn tồn tại dưới dạng `QScrollArea` ẩn để các hàm cũ không crash); canvas chiếm toàn chiều ngang.
4. Map giả `~/maps/fake_preview_seed42.*` được tạo lại seed 42, chỉ còn free/occupied — bỏ cả 3 vùng unknown lẫn các đĩa tròn ngẫu nhiên (nguồn gốc các chấm đen).
5. RViz `mecanum_nav2.rviz` + `mecanum_mapping.rviz`: display `/plan` đổi thành `Line Style: Dots`, `Color: 0; 200; 255`, width 0.055. Giữ ADR-031: goal vẫn dùng `/robot/rviz_goal_pose`, không `/goal_pose`.
**Hệ quả:** Preview phản ánh đúng dải chi phí mềm sát vật cản mà không làm tăng vùng lethal. Người dùng đóng/mở lại Route Tool để thấy UI mới; Nav2/dashboard không bị restart. Chưa có đối chiếu runtime `/plan` trên robot thật — chỉ kiểm config + offscreen.
**Cập nhật ADR-060:** điểm 1 ở trên (sinh `POLYGON` mở + `THICKNESS`) **không còn áp dụng**. Plugin upstream bỏ `THICKNESS` cho polygon mở và chỉ đọc 2 điểm đầu của `LINESTRING`, nên giờ sinh `LINESTRING` 2 điểm đã tách; vùng tô đầy dùng `POLYGON((), …)`. ID ≥ 10000 và chi phí mềm `200` vẫn giữ nguyên.


---

## ADR-058 — IMU-aided perception fusion: deskew LiDAR, level cloud camera, weight camera theo chuyển động
**Trạng thái:** ACCEPTED · 2026-11-23
**Bối cảnh:** Hiện IMU chỉ đến camera/LiDAR **gián tiếp** qua `/odom` và TF `odom→laser`; chưa có bước bù chuyển động ở tầng perception. Khi robot quay/chạy, một scan LiDAR bị “quét cong” (mỗi tia ở một tư thế khác nhau), còn cloud camera bị nghiêng theo roll/pitch của chassis. Người dùng cần fusion IMU + camera + LiDAR để pose/map và AI local chính xác hơn, nhưng **không hiệu chuẩn lại camera–LiDAR**, không crash, và không đổi chủ sở hữu `map→odom`.
**Quyết định:** Chọn **fusion ở tầng perception**, không thay bằng LIO/VIO và không thêm một Kalman định vị LiDAR toàn cục:
1. **Deskew LiDAR** trong `laptop_controller.on_scan()` trước SLAM/AMCL/Nav2. Dùng `angular_velocity.z` từ `/imu/data` + body twist `/odom` để đưa từng tia về thời điểm tia đầu, rồi re-bin về đúng lưới góc cũ (giữ nguyên số tia/`angle_min`/`angle_increment`). Tham số `scan_deskew_enabled` mặc định **false**; IMU cũ, scan thiếu tia, hoặc yaw/translation vượt ngưỡng ⇒ dùng scan gốc. Safety sector/watchdog vẫn dùng range thô, không đổi.
2. **Level cloud camera** trong `depth_3d_node`: bỏ roll/pitch khỏi `/camera/points_3d` bằng orientation `/imu/data` (Madgwick), giữ yaw hiện tại. Dùng TF tĩnh `base_link←imu_link` từ URDF, **không** đọc lại intrinsics/extrinsics camera–LiDAR. `leveling.enabled` mặc định **false**; thiếu IMU/TF, quaternion xấu, hoặc nghiêng quá ngưỡng ⇒ trả cloud gốc.
3. **Weight camera/YOLO** trong `map_change`: `motion_quality` 0..1 từ gyro, tốc độ `/odom`, và tuổi IMU; chỉ giảm trọng số camera/YOLO (`scale`), **không** giảm LiDAR. `imu_weighting_enabled` mặc định **false**, `min_camera_scale=0.25`; LiDAR vẫn có thể tự xác nhận vật sau 2 lần quét.
4. **Không** thay đổi `camera_intrinsics.yaml`, `camera_lidar_extrinsics.yaml`, TF `imu_link`, topic gốc, launch ownership, hay code Pi. Không thêm chủ `map→odom` thứ hai.
**Hệ quả:** Khi tất cả cờ TẮT, hành vi/yêu cầu tài nguyên giống hệt trước. Khi bật, scan/cloud ít méo hơn và camera ít đóng góp sai khi robot đang quay; không cần hiệu chuẩn lại. Yaw Madgwick **không phải heading tuyệt đối** (`use_mag=False`) nên chỉ dùng roll/pitch để level và dùng gyro rate để deskew, không dùng yaw làm góc toàn cục. Cần đo A/B trên robot thật (tường thẳng khi quay tại chỗ, vật cản 2 bên) trước khi bật mặc định. AI pose smoother và dashboard hiển thị chi tiết (S5/S6 trong kế hoạch) để sau khi có số đo jitter.
**Trả lời câu hỏi “có phải lấy từ Madgwick không?”:** Có, ở mức `/imu/data`: orientation dùng cho level là output của `imu_filter_madgwick`; `angular_velocity` dùng cho deskew là gyro mà filter chuyển tiếp từ IMU thô (Madgwick chỉ lọc orientation, không tạo gyro). Không dùng magnetometer, nên yaw không tuyệt đối; fusion này không phụ thuộc yaw tuyệt đối.

## ADR-059 — Bật mặc định 3 lớp IMU fusion sau A/B thật
**Trạng thái:** ACCEPTED · 2026-11-23
**Bối cảnh:** ADR-058 đưa 3 lớp fusion với cờ mặc định `false` theo nguyên tắc “mặc định tắt” của AGENTS.md. Người dùng đã cho phép chạy A/B thật với gyro ICM-20948 và duyệt số liệu: `gyro_z -0.312…+0.388 rad/s`; deskew `applied=true` 14/64, `reason=ok`, yaw span `~0.0245 rad`, valid ratio `~0.908`; leveling `leveled=true` 5/5, `reason=ok`; weighting `motion_quality 0.702…1.0`, `camera_scale 0.777…1.0`, `localized=true`. Các fallback `stationary`/`imu_stale` vẫn đúng; A/B bằng IMU giả trước đó cũng đạt. Gyro từng tưởng hỏng thực chất bị `bias_adapt_rate` của driver hấp thụ ở tốc độ xoay chậm, cảm biến vẫn tốt.
**Quyết định:** Đổi mặc định thành bật cho cả 3 lớp: `scan_deskew_enabled: true` trong `robot.yaml`, `leveling.enabled: true` trong `depth_3d.yaml`, `imu_weighting_enabled: true` trong `map_change.yaml`. Giữ nguyên mọi ngưỡng, `min_camera_scale=0.25`, fallback scan/cloud gốc, chủ sở hữu `map→odom`, topic/TF, Pi, watchdog/arbiter và safety path. Đây là ngoại lệ có chủ đích cho nguyên tắc “mặc định tắt”, được biện minh bằng A/B thật ở trên; rollback = đổi 3 dòng về `false`.
**Hệ quả:** Khi chạy stack mặc định, LiDAR/camera đã được bù IMU ngay. Vẫn cần IMU tươi (`imu_age_s` nhỏ) và định vị (`localized=true` cho `map_change`); nếu thiếu thì fallback về hành vi cũ nên không crash. Tốc độ xoay dưới `0.08 rad/s` vẫn không kích hoạt deskew/weighting do thiết kế ngưỡng, và driver IMU có thể hấp thụ xoay rất chậm — không nhầm với lỗi fusion. Tiếp tục theo dõi S5/S6 khi có số đo jitter. Không commit/push trong lượt này trừ khi user yêu cầu.

## ADR-060 — Nav2 Route Tool: chuẩn hóa bản đồ preview-first, WKT tương thích plugin, Inspector offline
**Trạng thái:** ACCEPTED · 2026-11-23
**Bối cảnh:** Route Tool có nút “⚡ Làm sạch cho Nav2” gọi trực tiếp cleanup, Virtual Editor bị dựng trong panel ẩn nên vô hình, preview gộp static/virtual/inflation thành một lớp và tự gắn nhãn “costmap Nav2 thật”. Audit `virtual_layer.cpp` cho thấy plugin upstream chỉ đọc **2 điểm đầu** của `LINESTRING`, bỏ `THICKNESS` của polygon mở (dùng bán kính cứng `0.05 m`), và `line_thickness` chỉ áp dụng cho shape thêm qua service. Map normalized `0.0125 m/ô` khác `global_costmap.resolution: 0.025 m/ô`; không được đánh đồng hay tự hạ inflation để ép đường.
**Quyết định:**
1. Đổi nhãn nút thành **“Chuẩn hóa bản đồ mới”**. Nút chỉ gọi `clean_nav2_map_v2()` để **xem trước**; guardrail/backup/Undo-Redo/Restore giữ nguyên, không tự ghi đè map SLAM. Supersampling 4× là nút riêng gọi `normalize_saved_map()`.
2. Không patch C++ upstream. Ở phía Python: `LINESTRING` nhiều điểm được tách thành nhiều đoạn 2 điểm khi ghi `forms:`; polygon mở bị từ chối, form cũ được đọc và chuyển thành `line`; `POLYGON((), …)` giữ cho vùng tô đầy. YAML có thêm khối `shapes:` (plugin bỏ qua) để gi tên/nhóm/visible/enabled/toạ độ polyline gốc. `254` là lethal/seed inflation; `200/128/50` là soft — không đánh đồng. Rectangle = polygon 4 đỉnh.
3. Preview là **offline simulation**: 4 chế độ Occupancy / Virtual Only / Inflation / Combined, một nguồn `build_preview_grid()`, render LUT không cộng dồn inflation; luôn có nhãn `Offline Simulation — chưa xác minh với Nav2 Runtime`. Không gọi service/costmap runtime để vẽ preview.
4. Tách cấu hình inflation **global / local / MPPI** thành 3 giá trị riêng khi lưu `nav2_params.yaml`; validator chỉ cảnh báo mismatch resolution `map` vs costmap, không tự scale footprint hay tự giảm inflation.
5. Virtual Layer Editor mở trong cửa sổ riêng từ nút “Virtual Editor”; có vẽ/sửa đỉnh/di chuyển/resize/xoá/clear/undo/redo/import-export YAML. **Lưu cục bộ** (`save_local`) chỉ ghi file; **Áp dụng cho Nav2** (`apply_virtual_layer`) phải thấy service `reload_shapes` mới được báo đã áp dụng. Nav2 không chạy ⇒ báo “chưa áp dụng runtime”.
6. Thêm Inspector read-only: Map Quality, Map Coordinate (tâm ô, origin yaw), Costmap Parameter Validator. Export tách riêng map/forms/profile/report/preview snapshot. Launcher package có flag opt-in `--route-tool <map>` mở thẳng `NAV2 ROUTE TOOL` offline (không rclpy, không launch, không SSH Pi).
**Hệ quả:** ADR-057 điểm 1 (sinh `POLYGON` mở có `THICKNESS`) bị thay thế bởi quy tắc `LINESTRING` ở trên; ADR-051/056 (plugin upstream, ID `nav2_virtual_layer::VirtualLayer`, max-combine) giữ nguyên. Mọi thay đổi ở tầng preview/editor là code-level/offline-test verified; **chưa runtime verified** với Nav2 thật. Khi tắt mọi tuỳ chọn mới, hành vi robot không đổi. Không commit/push trong lượt này trừ khi user yêu cầu.

---

## ADR-061 — Nav2 Route Tool HMI v2: ISA-101 sáng, card/icon rail, QSS scoped trong dialog
**Trạng thái:** ACCEPTED · 2026-11-25
**Bối cảnh:** Sau khi tách module và bổ sung tính năng, user vẫn thấy Route Tool “như cũ”: header đậm, rail chữ, toolbar dày, inspector hẹp, mọi công cụ nằm một lúc. ADR-021 đã cấm `QApplication.setStyleSheet` vì làm dashboard lag; vì thế không được giải quyết bằng QSS toàn app. User đã chọn hướng ISA-101 sáng + card, chỉ đổi Route Tool, và cho phép QSS scoped nếu có đo lag.
**Quyết định:**
1. Phạm vi **chỉ `nav2_route_tool`**; dashboard chính, RViz, Nav2/backend/launch, topic/action, BT, planner/controller và map_server giữ nguyên. Không mở đồng thời GUI cũ/new.
2. Layout mới: header 56 px nền sáng + chip trạng thái; navigation rail 104 px gồm icon line-art + nhãn ngắn; điều khiển thiết yếu nằm trong `Card`; công cụ nâng cao nằm trong `AdvancedDrawer` **ẩn mặc định**; canvas nằm trong card riêng; route panel là slide-over ẩn; inspector mở rộng 220–260 px; status bar dùng chip. Các trang Cleaning/Virtual/Costmap/Settings/Guide dùng `PageHeader` + card.
3. `theme.py` chỉ gọi `dialog.setStyleSheet(ROUTE_TOOL_QSS)`; **không** có `app.setStyleSheet`. `widgets/hmi.py` là module thật với `Card`, `PageHeader`, `AdvancedDrawer`, `StatusChip`, `HmiIcons`, `icon_button` — không tạo package rỗng như bản thiết kế đầu.
4. Giữ nguyên mọi attribute/signal/object name cũ (`tool_combo`, `brush_size_spin`, `costmap_*`, `saved_map_combo`, `route_panel_toggle`, `apply_nav2_requested`, `header_dirty_label`, …) và các chuỗi source mà test ADR-057/060 kiểm tra. Save vẫn disk-only; Apply/Reload vẫn tách riêng; partial failure vẫn báo `PARTIAL`.
5. `test/test_route_tool_hmi.py` kiểm tra scoped QSS, drawer/overlay ẩn, rail icon thật, 1280×800-safe, và đo event-loop bằng `UiLagProbe` (p95 < 120 ms offscreen). Nếu vượt ngân sách thì lui palette/QSS tối giản nhưng **giữ bố cục card/icon/drawer**.
**Hệ quả:** Giao diện đổi thật về bố cục chứ không chỉ đổi màu; không đụng bộ não robot hay runtime Nav2. Runtime end-to-end vẫn **NOT VERIFIED** theo giới hạn của user (không bật Navigation, không gửi goal). Không commit/push trong lượt này trừ khi user yêu cầu.

---

## ADR-062 — Nav2 Route Tool: tinh giản về đúng 4 khu vực theo Word gốc

**Trạng thái:** ACCEPTED · 2026-11-25
**Bối cảnh:** ADR-061 đã đưa HMI về ISA-101 sáng/card nhưng vẫn giữ 7 mục điều hướng, Route Designer, 5 chế độ Costmap Studio, Virtual Editor riêng và User Guide 22 mục. User yêu cầu đối chiếu Word gốc: Route Tool chỉ được có `CHỈNH SỬA BẢN ĐỒ`, `VÙNG CẤM & VÙNG TRÁNH`, `BẢN ĐỒ CHI PHÍ`, `HƯỚNG DẪN`, mở đầu ở mục 1.

**Quyết định:**
1. Phạm vi **chỉ `nav2_route_tool`** + test/doc liên quan. Dashboard chính, RViz, Nav2/backend/launch, topic/action, BT, planner/controller, map_server, URDF/TF/EKF/IMU/encoder/motor/gateway/model/key giữ nguyên. Không bật Navigation, không gửi goal, không điều khiển robot, không restart AMCL/Nav2.
2. Rail và `page_stack` có đúng 4 mục theo thứ tự trên; canvas `RouteMapView` là widget dùng chung nằm ngoài stack; inspector vẫn 220–260 px; vẫn giữ nền tảng ADR-061 (`theme.py` scoped, `Card`, `PageHeader`, `AdvancedDrawer`, `StatusChip`, `HmiIcons`).
3. Gộp Clean Map + Smooth Wall + Normalize/Supersampling/Smooth Border thành ba nút chính trong Chỉnh sửa bản đồ; Virtual Editor gộp vào vẽ/sửa trên canvas; 5 chế độ Costmap Preview gộp thành một preview + toggle lớp; Global/Local thành 2 tab; User Guide 22 mục thành 6 bước.
4. Bỏ khỏi UI: Route Designer/nodes/edges/waypoints, GeoJSON, DDS Check, AI Map, Auto Virtual Obstacles, Costmap AutoTune, xuất YAML riêng, Restore Original riêng, Show Original/Difference riêng, Apply/Reload Nav2, chip PENDING/APPLIED/FAILED, chữ Runtime, menu `⋯` thừa. **Không xoá backend/dữ liệu**: attribute/signal/object name cũ (`tool_combo`, `brush_size_spin`, `paint_value_spin`, `costmap_*`, `saved_map_combo`, `route_panel_toggle`, `apply_nav2_requested`, `header_dirty_label`, `_route_panel_widget`, `_advanced_drawer`, `page_nav`) giữ dạng node ẩn hoặc alias. Không xoá map/YAML/PGM/backup/GeoJSON cũ.
5. Chỉ còn một nút `LƯU BẢN ĐỒ`, disk-only. Trạng thái chỉ `Đã lưu` / `Chưa lưu` / `Lưu chưa đầy đủ`. Sau lưu ghi chú mở lại Navigation theo quy trình hiện có; Route Tool không tự restart. Geometry hình chữ nhật vẫn lưu dưới dạng polygon 4 đỉnh; forbidden cost `254`, soft/high-cost `1..252`; schema Nav2/plugin giữ nguyên.
6. `test/test_route_tool_simplification.py` kiểm tra 4 mục, hidden features, canvas dùng chung, 2 tab costmap, virtual inline, một nút lưu, 1280×800/1024×768, `UiLagProbe` p95 < 120 ms. Test guide đổi 22 → 6; test cleanup/inspector cập nhật expectation mới mà vẫn giữ compatibility source-level cho HMI cũ.

**Hệ quả:** ADR-061 vẫn là nền tảng thị giác; ADR-062 chỉ thu bớt phạm vi chức năng hiển thị. Runtime end-to-end vẫn **NOT VERIFIED**; riêng yêu cầu “Global Planner path màu Green trong RViz” được bảo lưu, không thực hiện trong đợt này vì thuộc RViz/runtime. Không commit/push.

## ADR-063 — Tách Static/Virtual Inflation trong Offline Preview

**Trạng thái:** ACCEPTED · 2026-11-26 · offline only  
**Bối cảnh:** Route Tool cần một nút `XEM TRƯỚC TOÀN BỘ COSTMAP` thay cho nhiều checkbox lớp, nhưng vẫn phải phân biệt inflation quanh vật cản tĩnh và inflation quanh vùng ảo. Trước đây `CostmapParams` chỉ có một cặp `inflation_radius_m`/`cost_scaling_factor`.

**Quyết định:**
1. Thêm `virtual_inflation_radius_m` và `virtual_cost_scaling_factor` vào `CostmapParams`; `build_cost_grid()` tạo seed static/virtual riêng rồi inflate riêng.
2. Nếu caller cũ không truyền hai trường virtual, `__post_init__` cho chúng kế thừa static để không phá hành vi/test cũ.
3. UI có đúng một nút preview và bốn spinbox: Static bán kính, Static scaling, Virtual bán kính, Virtual scaling. Static dùng cyan/xanh nhạt; Virtual theo phong cách Sherif Fathey.
4. Chồng lấn dùng **highest-cost-wins**, không tô màu thay đổi cost data.
5. Không claim Nav2 runtime có hai Inflation Layer độc lập khi chưa chứng minh plugin ordering; đây là mô hình offline preview + profile, không phải thay đổi `nav2_params.yaml` runtime.

**Hệ quả:** Preview phản ánh đúng hai nguồn inflation và giữ tương thích API cũ; profile lưu riêng `static_inflation`/`virtual_inflation`. Runtime Nav2 vẫn `NOT VERIFIED`; muốn xác minh dual inflation runtime phải có test plugin ordering riêng.

## ADR-064 — Clean Map và Normalize 2D là hai nhiệm vụ độc lập

**Trạng thái:** ACCEPTED · 2026-11-26  
**Bối cảnh:** `nav2_ready_clean()` dùng `clear_outside_walls` (largest FREE component) nên có thể xoá vật cản tách rời bên trong; `normalize_working_map()` lại gọi chung `auto_clean + uniform_walls`, làm Clean và Normalize trùng thuật toán và không tạo được bản vẽ 2D gọn/mảnh.

**Quyết định:**
1. Clean Map tính từ **clean-source snapshot** (map nguồn + overlayBrush/Eraser), không feedback output. Vùng hợp lệ là `FREE ∪ OCCUPIED`; vùng nằm xa lõi quan sát lớn nhất → `UNKNOWN`, không bao giờ tạo `FREE` giả. Vật cản nhỏ/tách rời và nét Brush được bảo toàn. Guardrail + signature ⇒ bấm lại là no-op.
2. Normalize 2D là pipeline riêng: nối khe geodesic, Douglas-Peucker theo từng component tường + snap 0/45/90/135°, giảm dày có trần, giữ vật đặc, guardrail diện tích/lối đi. Không skeletonize toàn cục, không dùng lại `uniform_walls()`. Kết quả là working map tĩnh làm nguồn Static Costmap Preview.
3. Nút Costmap Preview đổi nhãn thành `HIỆN COSTMAP / ẨN COSTMAP`, giữ object name cũ, legend gọn 5 lớp, một điểm toggle duy nhất; không thêm checkbox lớp mới, không recompute trên mouse move.
4. Save/Reopen lưu working map đã chỉnh + kết quả Clean/Normalize + Virtual Forms + Costmap Profile + Global/Local + manifest có signature và metrics. Undo/Redo khôi phục cả working map lẫn clean-source snapshot.
5. Phạm vi vẫn là Route Tool + test/doc. Không đụng Nav2 runtime, RViz, launch, planner/controller, BT, map_server, topic/action, robot.

**Hệ quả:** Clean trả lời “có dư quét ngoài map không”, Normalize trả lời “có gọn/mảnh hơn không”; hai bộ số đo không chồng chéo. Runtime end-to-end vẫn `NOT VERIFIED`.

## ADR-066 — Gỡ GUI Nav2 Route Tool khỏi repo

**Trạng thái:** ACCEPTED · 2026-11-27  
**Bối cảnh:** User yêu cầu xóa Route Tool để bắt đầu kế hoạch mới. Route Tool từng là cửa sổ offline riêng, nhưng `RouteMapView` của nó cũng được dashboard chính dùng để hiển thị map và đặt goal, nên không thể xóa gộp toàn bộ package mà không gi lại dashboard.

**Quyết định:**
1. Xóa package `src/mecanum_robot/mecanum_robot/nav2_route_tool/`, entry point `--route-tool` trong `app.py`, nút/hàm `open_nav2_route_tool` và các handler chỉ phục vụ Route Tool trong `dashboard.py`.
2. Xóa test và báo cáo riêng của Route Tool: `test_route_tool_*`, `test_costmap_autotune_hash.py`, `test_costmap_grid_source.py`, `test_inflation_config_split.py`, `docs/NAV2_ROUTE_TOOL_*.md`.
3. Giữ runtime Nav2, plugin `nav2_virtual_layer`, `costmap_profile_loader.py`, `nav2_virtual.py`, `map_cleanup.py`, `map_normalizer.py`, `costmap_preview.py`, `virtual_geometry.py` và các module dùng chung khác. Chuyển canvas `RouteMapView` sang `mecanum_robot/dashboard_map/` để dashboard vẽ map/gửi goal như cũ; không re-export `RouteGraphDialog`.
4. Giữ các ADR trước làm lịch sử; ADR này ghi nhận việc gỡ. Giữ mọi backup ngoài repo, không đụng `~/maps`, không commit/push, không restart AMCL/Nav2.

**Hệ quả:** Không còn lệnh `ros2 run mecanum_robot dashboard --route-tool <map.yaml>` và không còn cửa sổ Route Tool. Dashboard/RViz/Nav2 runtime giữ nguyên; runtime end-to-end vẫn `NOT VERIFIED`. Cần ADR mới nếu sau này đưa Route Tool trở lại hoặc đổi runtime costmap.

---

## ADR-067 — Nav2 Costmap Studio: công cụ costmap offline mới

**Trạng thái:** ACCEPTED · 2026-11-27  
**Bối cảnh:** Sau khi gỡ Route Tool, user muốn một công cụ Nav2 riêng vẫn cho chỉnh sửa bản đồ,
có polygon vùng chi phí ảo, lấy cấu hình global costmap từ 2 file zip đã cung cấp, chứa các
tham số tăng/giảm costmap và có phím tắt xem trước. User đã chốt: dùng lại plugin
`nav2_virtual_layer`, mặc định `k=3.0 / inflation_radius=0.34`, và **Save-only** (không Apply).

**Quyết định:**
1. Tạo package/module độc lập `mecanum_robot/nav2_costmap_studio/` với entry point
   `costmap_studio`; không gắn nút vào dashboard, không khôi phục Route Tool cũ (ADR-066).
2. Dùng lại các module đã kiểm chứng thay vì nhân bản: `dashboard_map.RouteMapView` để vẽ,
   `virtual_geometry.VirtualGeometryStore` cho polygon/line/circle, `costmap_preview` để tính
   lưới offline, `costmap_profile_loader` + `nav2_vehicle` để apply profile theo đúng thứ tự
   launch `vehicle → profile → virtual`, và `nav2_virtual.save_local` để copy forms/profile
   sang path ổn định.
3. Global costmap lấy **spec** từ Nav2 Humble (`nav2_costmap_2d`: `static_layer → inflation_layer`,
   công thức `252·exp(−k·(d−inscribed))`) và từ `AMR-Mastery/mechabot_navigation/config/costmap.yaml`
   (tần số update/publish, local obstacle layer). Không vendor source 49 MB của zip vào repo;
   resolution vẫn lấy theo map dự án.
4. Mặc định `cost_scaling_factor=3.0`, global/local/MPPI `inflation_radius=0.34`,
   `inscribed=0.14`. Cost `254` nằm trước `inflation_layer` ⇒ được phình như tường; cost `<254`
   là overlay cố định, không bị inflation.
5. Studio chỉ **Save bản mới** vào `~/.config/mecanum_robot/nav2_costmap_studio/<tên_map>/`;
   không ghi đè `~/maps`, không gọi `reload_shapes`, không restart AMCL/Nav2, không gửi goal hay
   `cmd_vel`. Checkbox ghi `nav2_params.yaml` mặc định TẮT và chỉ ghi sau hộp thoại xác nhận +
   backup; runtime vẫn `NOT VERIFIED`.

**Hệ quả:** Có một cửa sổ offline riêng để chỉnh map, vẽ vùng chi phí ảo, chỉnh Inflation Layer
và bấm `Ctrl+P` xem trước; mọi thay đổi chỉ có hiệu lực khi user bật lại Nav2 với profile đã lưu.
Không đảo ngược ADR-066; nếu sau này cho phép Apply/runtime verification thì lập ADR mới.

---

## ADR-068 — Áp spec zip, palette Virtual Layer, Clean ngoài map, Normalize tường mảnh

**Trạng thái:** ACCEPTED · 2026-11-27  
**Bối cảnh:** User xác nhận 2 file zip (`navigation2-humble.zip`, `AMR-Mastery-…zip`) được đưa để
**áp dụng**, không chỉ tham khảo. Sau đó user thu hẹp phạm vi màu: chỉ vùng được khoanh bởi
polygon Virtual Layer dùng màu giống thư mục `nav2-virtual-layer-main`; đồng thời yêu cầu nút
Làm sạch xóa cả chi tiết ngoài map và chuẩn hóa 2D làm tường tĩnh mỏng lại.

**Quyết định:**
1. Phạm vi vẫn **Offline + profile** như ADR-067: không sửa `nav2_params.yaml`, không reload
   service, không restart AMCL/Nav2, không goal/`cmd_vel`. Runtime tiếp tục `NOT VERIFIED`.
2. Preset mặc định đổi thành `Zip Hybrid (k=3.0, r=0.34)`: kế thừa cấu trúc global
   `static → obstacle → inflation` của cả 2 zip, chèn virtual layer sau `static_layer`; giữ
   `k=3.0`, `r=0.34`, `inscribed=0.14` của dự án. `resolution` lấy theo map đang mở,
   không copy `0.05` của zip. Bằng chứng trích xuất tại `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md`.
3. Bảng màu mới `virtual_polygon_rgb()` trong `costmap_palette.py` chỉ dùng cho **polygon khép
   kín** trong `RouteMapView`. Line/circle/polygon mở và ô costmap giữ LUT dùng chung. Màu sampled
   từ GIF của `nav2-virtual-layer-main`; không đổi byte cost hay WKT.
4. Nút `LÀM SẠCH BẢN ĐỒ` gọi thêm `clear_outside_walls()` sau `clean_working_map()`, với checkbox
   `Xóa chi tiết ngoài map khi làm sạch` mặc định **bật**; chi tiết ngoài tường bao chuyển thành
   `UNKNOWN`, không tạo `FREE` giả, và báo số ô trong status bar.
5. Nút `CHUẨN HÓA 2D (tường mảnh hơn)` đổi từ `preview_normalize_saved_map()` sang
   `normalize_working_map()` trên working copy, với `target_thickness_cm=3.0` và
   `max_reduction_pct=45` chỉnh được trong UI; vật cản đặc (`solid_thickness_cm=25`) và guardrail
   được giữ. Nếu guardrail từ chối thì không áp và hiện lý do. Không đổi resolution.

**Hệ quả:** Studio phản ánh cấu trúc/màu đã trích xuất nhưng vẫn là mô phỏng offline. Muốn đưa
cấu hình này lên runtime phải xin phép riêng và lập ADR mới; mọi file gốc trong `~/maps` và
`nav2_params.yaml` giữ nguyên.

---

## ADR-069 — Tách LUT ô costmap trong preview Studio khỏi màu polygon

**Trạng thái:** ACCEPTED · 2026-11-27  
**Bối cảnh:** Sau ADR-068, user báo tường tĩnh trong `XEM TRƯỚC COSTMAP` có màu magenta/cyan
giống vùng chi phí ảo. Kiểm tra nguồn cho thấy LUT dùng chung `costmap_byte_rgb()` vốn đã gán
`254 = #932d9d`, `253 = #9aeff8`; palette polygon mới sampled từ demo Virtual Layer cũng dùng
magenta/cyan. Đồng thời, scheme `costmap` chuẩn của RViz Humble vẫn là `100 = (255,0,255)` purple
và `99 = (0,255,255)` cyan, nên đổi theo RViz không giải quyết được yêu cầu “không giống chi phí ảo”.

**Quyết định:**
1. Giữ nguyên `costmap_byte_rgb()` dùng chung bởi dashboard, `costmap_cloud_payload()` và RViz;
   không đổi runtime, không đổi màu cloud/mesh, không đổi line/circle/polygon mở.
2. Thêm `studio_costmap_byte_rgb()` trong `costmap_palette.py`, **chỉ** dùng trong
   `CostmapPreviewDialog.set_image()` của Nav2 Costmap Studio: `254 = (220,38,38)` đỏ đậm,
   `253 = (20,70,170)` xanh dương đậm, `1..252` đi `(90,150,220) → (225,225,225) → (220,38,38)`
   để tránh đi qua magenta; `0`/`255` giữ cũ.
3. `virtual_polygon_rgb()` vẫn chỉ áp cho polygon khép kín. Hai bảng màu là hai khái niệm
   riêng byte cost vs. lớp vẽ; không bên nào ghi đè bên nào.
4. Bằng chứng source RViz/Nav2 và bảng màu được ghi trong
   `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md` mục 5. Runtime Nav2 vẫn **NOT VERIFIED**.

**Hệ quả:** Tường tĩnh/inflation trong preview có màu đỏ/xanh/trung tính, dễ phân biệt với polygon
magenta/cyan. Dashboard/RViz thực tế giữ nguyên; nếu sau này muốn đồng bộ màu sang runtime phải
xin phép riêng và lập ADR mới.

> **Superseded by ADR-072 (2026-11-27):** LUT custom `studio_costmap_byte_rgb()` đã bị gỡ khỏi
> preview Studio theo lựa chọn của user; ADR này chỉ còn là lịch sử.

---

## ADR-070 — Preview Costmap Studio có 2 bảng màu, mặc định RViz costmap

**Trạng thái:** ACCEPTED · 2026-11-27  
**Bối cảnh:** Sau ADR-069, user hỏi màu preview đã đúng với mô tả trong 2 file zip chưa. Đối chiếu
cho thấy zip chỉ khai báo `Color Scheme: costmap`, còn RGB nằm ở source RViz Humble: `253` cyan,
`254` purple, gradient `(v,0,255-v)`. LUT custom của ADR-069 tách polygon tốt nhưng **không khớp**
scheme đó. Hai yêu cầu “khớp zip” và “khác polygon” xung đột nên cần hai chế độ rõ ràng.

**Quyết định:**
1. Giữ nguyên mọi quyết định ADR-069: `costmap_byte_rgb()` dùng chung và
   `virtual_polygon_rgb()` cho polygon không đổi; không đụng runtime/`nav2_params.yaml`.
2. Thêm `rviz_costmap_byte_rgb()` tái tạo chính xác ánh xạ `cost → OccupancyGrid →
   makeCostmapPalette()` của RViz Humble. Cost `0` trong suốt trong RViz được thay bằng nền xám
   trong preview RGB (không có kênh alpha).
3. Cửa sổ `XEM TRƯỚC COSTMAP` có combo `Bảng màu` với 2 lựa chọn:
   `RViz costmap (khớp file zip)` — **mặc định**, và `Tách polygon (custom)` — LUT ADR-069.
   Đổi combo vẽ lại ngay ảnh preview và cập nhật status bar.
4. Test xác nhận pixel `254` là purple ở chế độ mặc định và đỏ ở chế độ custom; test LUT RViz
   kiểm tra `200 → (196,0,59)`, `253 → cyan`, `254 → purple`, `255 → (112,137,134)`.
   Bằng chứng source tại `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md` mục 5.

**Hệ quả:** Khi cần đối chiếu với zip/RViz, mở preview và giữ chế độ mặc định. Khi cần phân biệt
tường với polygon, chọn `Tách polygon (custom)`. Dashboard/RViz thật vẫn dùng LUT dùng chung cũ;
runtime Nav2 vẫn **NOT VERIFIED** cho tới khi có phép riêng.

> **Superseded by ADR-072 (2026-11-27):** Combo `Bảng màu` và lựa chọn `Tách polygon (custom)` đã bị
> gỡ; chỉ giữ `rviz_costmap_byte_rgb()` như user đã xác nhận đúng với file zip.

---

## ADR-071 — Preview phân biệt nguồn Static/Virtual (chỉ hiển thị)

**Trạng thái:** ACCEPTED · 2026-11-27  
**Bối cảnh:** Atlas màu `~/maps/costmap_color_atlas_20261127/` cho thấy rõ giới hạn của ADR-069/070:
cả hai palette trước đó đều tra màu theo **byte cost**, nên tường tĩnh `254` và polygon ảo `254`
vẫn ra cùng RGB (`RViz (255,0,255)`, `Custom (220,38,38)`). User yêu cầu phân biệt bằng màu giữa
“vật cản tĩnh do LiDAR quét” và “polygon ảo”, nhưng vẫn giữ nguyên ngữ nghĩa runtime.

**Quyết định:**
1. Thêm `CostmapSources` và `build_cost_grid_with_sources()` trong `costmap_preview.py`. Hàm cũ
   `build_cost_grid()` chỉ là wrapper bỏ mask, giữ nguyên API và hành vi cho dashboard/cloud/RViz.
   Mask gồm `static_seed`, `static_inflation`, `virtual_owned`, `polygon_owned`, `virtual_seed`,
   `polygon_seed`, `virtual_inflation`, `virtual_seed_cost`, `virtual_seed_polygon`, `overlap`,
   `unknown`. `polygon_owned` chỉ raster polygon `closed=True`; circle/line/polygon mở vẫn nằm
   trong `virtual_owned` nhưng dùng LUT dùng chung `costmap_byte_rgb()`.
2. `show_preview()` tính mask từ **cùng lớp/shape/profile** dùng để vẽ lưới, rồi truyền vào
   `CostmapPreviewDialog`. Combo `Bảng màu` có lựa chọn thứ ba
   `Phân biệt nguồn (Static/Virtual)`; **mặc định vẫn là `RViz costmap (khớp file zip)`**.
3. Ở chế độ nguồn: ô tĩnh (seed + inflation) dùng `studio_costmap_byte_rgb()` (đỏ/xanh); polygon
   khép kín dùng đúng `virtual_polygon_rgb()` của `nav2-virtual-layer-main`; inflation của polygon
   dùng cùng hue nhưng nhạt hơn (`lighten_rgb(..., 0.55)`) và **chỉ seed `254` mới inflate** —
   `200/128/50/120/60` vẫn là overlay cố định. Circle/line/polygon mở không lấy palette polygon.
   Vùng chồng lấp có vạch trắng nhắc người đọc, kèm legend số ô ngay dưới ảnh preview.
4. Đây là **preview-only**: không đổi `costmap_byte_rgb()`, dashboard/cloud/RViz thật, launch,
   plugin hay `src/mecanum_robot/config/nav2_params.yaml`. Không sinh service reload, goal hay
   `cmd_vel`; không restart AMCL/Nav2.

**Hệ quả / bằng chứng:** Trên atlas, điểm tường `(col,row)=(100,133)` ra `(220,38,38)` trong khi
polygon `254` ở `(425,105)` ra `(180,72,170)`; polygon `253/200/128/50` lần lượt ra
`(72,252,255)/(252,252,170)/(72,252,170)/(36,252,255)`. Mask đo được: tĩnh seed `11350`, tĩnh
inflation `73206`, virtual seed `13222`, virtual inflation `42230`, overlap `6132`, unknown `6400`.
Runtime Nav2 vẫn **NOT VERIFIED** cho tới khi có phép riêng.

> **Superseded by ADR-072 (2026-11-27):** Chế độ phân biệt nguồn, mask `CostmapSources`, legend và
> `build_cost_grid_with_sources()` đã bị gỡ khỏi Studio preview theo lựa chọn của user. ADR này chỉ
> còn là lịch sử; byte cost/runtime không đổi.

---

## ADR-072 — Xem trước Costmap Studio chỉ giữ bảng màu RViz

**Trạng thái:** ACCEPTED (mặc định toàn Studio) · 2026-11-27  
> **ADR-073 (2026-11-27)** mở lại **một phần** cho map demo: thêm palette Virtual
> Distinct và mask nguồn theo profile, nhưng **default vẫn là RViz-only**. Các map
> không có `preview_color_mode` không đổi hành vi.  
**Bối cảnh:** Sau khi thử cả 3 lựa chọn trong `XEM TRƯỚC COSTMAP`
(`RViz costmap (khớp file zip)`, `Tách polygon (custom)`, `Phân biệt nguồn (Static/Virtual)`), user
xác nhận **`RViz costmap (khớp file zip)` là đúng** và chọn **“Chỉ giữ RViz”**. Hai chế độ kia dù
có ích khi đối chiếu tạm thời nhưng làm người dùng bối rối: `Tách polygon` không khớp file zip,
còn `Phân biệt nguồn` tách được nguồn nhưng không phản ánh đúng cách RViz/Nav2 hiển thị byte cost.

**Quyết định:**
1. `CostmapPreviewDialog` luôn dùng `rviz_costmap_byte_rgb()` để vẽ lưới cost. Bỏ combo `Bảng màu`,
   bỏ các hằng `PREVIEW_PALETTE_SPLIT/SOURCE/CHOICES`, bỏ `source_preview_rgb()`,
   `source_legend_html()` và legend nguồn. Giữ một nhãn tĩnh
   `Bảng màu: RViz costmap (khớp file zip)` để người đọc biết đang dùng LUT nào.
2. Gỡ khỏi `costmap_preview.py` lớp `CostmapSources`, hàm `build_cost_grid_with_sources()` và wrapper
   tương ứng; `build_cost_grid()` trở lại là **một** builder duy nhất, API/hành vi không đổi cho
   dashboard, cloud payload và RViz.
3. Gỡ `studio_costmap_byte_rgb()`, các hằng `STUDIO_COSTMAP_*` và `lighten_rgb()` khỏi
   `costmap_palette.py`. **Giữ nguyên** `costmap_byte_rgb()` (dùng chung), `virtual_polygon_rgb()`
   (chỉ cho polygon khép kín trên canvas) và `rviz_costmap_byte_rgb()` (preview Studio).
4. Theo đó, tường tĩnh `254` và polygon ảo `254` lại có cùng RGB `(255,0,255)` trong preview — đây
   là biểu diễn đúng của một byte cost duy nhất trong RViz/runtime, không phải lỗi. Muốn phân biệt
   nguồn thì đọc canvas/forms, không đổi màu preview.
5. ADR-069/070/071 được giữ làm lịch sử và đánh dấu **superseded** bởi ADR này. Không đổi launch,
   plugin, service reload, `nav2_params.yaml`, không sinh goal/`cmd_vel`, không restart AMCL/Nav2.

**Hệ quả / bằng chứng:** 12 test targeted PASS; FULL `src/mecanum_robot/test` **579 passed,
2 skipped**; `colcon build --packages-select mecanum_robot` **0 failed**. Trên atlas, cả tường
`(100,133)` và polygon `(425,105)` đều ra `254 → (255,0,255)` như file zip; `253 → (0,255,255)`,
`255 → (112,137,134)`, cost `0` dùng nền xám `(232,232,232)` trong ảnh RGB. Runtime Nav2 vẫn
**NOT VERIFIED**; muốn đổi màu dashboard/RViz thật hoặc áp runtime cần phép riêng + ADR mới.

---

## ADR-073 — Demo Static RViz + Virtual Distinct (chỉ map demo)

**Trạng thái:** ACCEPTED / demo — phần màu đã được user duyệt và nâng thành mặc định ở ADR-074 · 2026-11-27  
**Bối cảnh:** ADR-072 đã trả preview về đúng byte cost RViz, nhưng tường tĩnh `254` và polygon ảo
`254` lại cùng purple `(255,0,255)`. User yêu cầu một **map demo riêng** để phân biệt rõ vật cản
tĩnh với vùng ảo (Virtual Layer + Inflation Layer), trong khi màu static **phải giữ đúng RViz**.
Palette Sherif Fathey lấy từ GIF/plugin ban đầu bị trùng RViz: đo CIE76 thấy `dE` nhỏ nhất `1.8`,
`79/254` mức cost có `dE < 10`, và `253/50` gần như trùng cyan `(0,255,255)`.

**Quyết định:**
1. Static/occupancy luôn dùng `rviz_costmap_byte_rgb()`: `254 (255,0,255)`,
   `253 (0,255,255)`, `1..252 (v,0,255-v)`, `255 (112,137,134)`, `0` nền xám.
2. Thêm `VIRTUAL_DISTINCT_ANCHORS` + `virtual_distinct_rgb()` với các mốc:
   `1 (0,170,190)`, `50 (0,215,150)`, `128 (100,230,60)`, `200 (255,205,60)`,
   `253 (255,120,0)`, `254 (225,35,160)`. Đo lại: mọi cost virtual cách mọi màu RViz
   `dE >= 25.1`; khoảng cách nhỏ nhất giữa các mốc virtual là `46.5`. Giữ
   `virtual_polygon_rgb()` cũ cho canvas đến khi user duyệt, để thay đổi không lan ra toàn bộ map.
3. Thêm `preview_color_mode` vào `CostmapStudioProfile`. Default là `rviz_only`; chỉ profile
   demo dùng `static_rviz_virtual_distinct`. Chế độ kép chỉ áp cho `Combined Costmap`.
   Map không có khóa này giữ nguyên ADR-072.
4. Dùng lại `CostmapSources` + `build_cost_grid_with_sources()` **một nguồn tính cost**:
   `build_cost_grid()` là wrapper bỏ mask; `_build_cost_grid_impl()` tính cost và mask cùng lúc.
   Mask gồm static seed/inflation, virtual raw/seed/inflation, owner, overlap, unknown.
5. Ô được tô virtual khi cost virtual **cao hơn** static; hòa `254/254` ưu tiên static để tường
   vẫn purple. Vùng chồng lấp tô hatch trắng, không đổi byte cost. Chỉ seed `254` sinh inflation;
   `253/200/128/50` là overlay cố định, đúng ngữ nghĩa plugin hiện tại.
6. Map demo mới: `~/maps/static_virtual_author_demo_20261127/` gồm `.yaml/.pgm`,
   `_virtual_forms.yaml`, `_costmap_profile.yaml`, `_LEGEND.md`. Không ghi đè atlas/map cũ.
7. **Không** đổi dashboard/cloud/RViz runtime, launch, plugin, service reload hay
   `src/mecanum_robot/config/nav2_params.yaml`; không gửi goal/`cmd_vel`, không restart AMCL/Nav2.

**Hệ quả / bằng chứng:** Preview GUI offline của map demo chứa đủ `(255,0,255)`,
`(0,255,255)`, `(112,137,134)`, cả 5 màu virtual và hatch trắng; tường tĩnh vẫn purple.
Mask đo trên map: static seed `41912`, static inflation `284872`, virtual raw `36526`,
virtual seed `10282`, virtual inflation `36570`, overlap `9648`. Targeted test PASS; full test,
build và docs check ghi ở `CHANGELOG.md`/`STATUS.md`. Runtime Nav2 **NOT VERIFIED**.
Sau khi user duyệt demo mới được đổi default/canvas sang Virtual Distinct; đổi runtime cần ADR
và quyền xác minh riêng. Phần màu đã được user duyệt ở ADR-074.

---

## ADR-074 — Tách 2 nhóm điều khiển: Inflation tĩnh vs Lớp chi phí ảo + Inflation

**Trạng thái:** ACCEPTED · 2026-11-27 · offline only  
**Bối cảnh:** User xác nhận palette RViz đã khớp file zip và áp dụng được cho **static + inflation**.
Tuy nhiên inflation tĩnh sau SLAM và phần viền/halo của **Lớp chi phí ảo Sherif Fathey** là hai
lớp khác nhau: khi vùng chi phí chiếm đường đi thì phải chỉnh được riêng từng lớp. ADR-063 đã
định nghĩa 4 thông số nhưng UI đang gộp chúng lại và `virtual_inflation_radius_m` bị gán theo
`global_inflation_spin`; canvas polygon vẫn dùng palette cũ trùng/gần RViz.

**Quyết định:**
1. Tab `LỚP CHI PHÍ ẢO` và tab costmap có hai `QGroupBox` riêng:
   - `LỚP INFLATION TĨNH — SAU SLAM (RViz)`: `inscribed_radius_m`, `inflation_radius_m`,
     `cost_scaling_factor`; phần nâng cao giữ `local`/`MPPI inflation_radius_m`.
   - `LỚP CHI PHÍ ẢO + INFLATION — SHERIF FATHEY`: `virtual_inflation_radius_m`,
     `virtual_cost_scaling_factor`.
   Bốn spinbox đọc/ghi độc lập vào profile; preset chỉ đặt giá trị ban đầu.
2. `preview_color_mode` mặc định đổi thành `static_rviz_virtual_distinct`. Profile cũ không có
   khóa cũng dùng palette kép để **mọi** hình ảo khác RViz; `rviz_only` vẫn là giá trị hợp lệ
   để tương thích/đối chiếu zip.
3. `virtual_polygon_rgb()` giữ tên API nhưng là alias của `virtual_distinct_rgb()`. Mọi hình
   (polygon khép kín, line, circle, polygon mở) trên canvas dùng palette Virtual Distinct.
   `rviz_costmap_byte_rgb()` vẫn là màu duy nhất của static + inflation tĩnh.
4. Legend preview ghi rõ số ô `Static + Inflation (RViz)`, `Lớp chi phí ảo + Inflation
   (Sherif Fathey)` và `chồng lấp`; thanh trạng thái hiện riêng `static k/r`, `virtual k/r`
   và khe hở sau inflation.
5. `CostmapSources` + `build_cost_grid_with_sources()` vẫn là một nguồn tính cost; thêm
   `source_mask_stats()` chỉ để đếm ô theo nguồn. Không đổi byte cost, hatch trắng hay quy tắc
   "chỉ 254 inflate / static thắng hòa 254".
6. Phạm vi vẫn là **offline preview + canvas của Studio/dashboard**. Không đổi launch, plugin,
   service reload, RViz runtime hay `src/mecanum_robot/config/nav2_params.yaml`. Nav2 stock chỉ
   có một `inflation_layer` cho mọi seed 254, nên tách inflation runtime thật cần ADR + quyền
   xác minh riêng.

**Hệ quả / bằng chứng:** UI có 2 group với tên tiếng Việt ở trên; sửa virtual radius/k không làm
đổi static radius/k và ngược lại (test mask + test GUI). CIE76 virtual↔RViz vẫn `dE >= 25.1`.
Runtime Nav2 **NOT VERIFIED**; mọi thay đổi vẫn không gửi goal/`cmd_vel`, không restart AMCL/Nav2.

---

## ADR-075 — MPPI 20 Hz với tải thấp; DOCX là tham chiếu, không copy cứng

**Trạng thái:** ACCEPTED · 2026-11-28 · offline/build verified, runtime motion NOT VERIFIED  
**Bối cảnh:** User muốn MPPI “giống DOCX” nhưng ưu tiên cao hơn là robot đi **ổn định, mượt,
linh hoạt**. DOCX dùng `controller_frequency 20.0`, `batch_size 2000`, `time_steps 56`,
`model_dt 0.05` (horizon 2.8 s), critic `CostCritic` và smoother `50 Hz`. Repo hiện tại đã hạ
xuống `10 Hz / 500 / 20 / 0.1` vì log cũ ghi `control loop missed` ở `1000` mẫu / `10 Hz`.
Kiểm tra trước sửa: laptop i7-13650HX/20 luồng đang gần rảnh (`loadavg 0.21`) nhưng Nav2
không chạy nên không có mẫu CPU MPPI trực tiếp; Pi qua tunnel báo `throttled=0x50005`
(đang undervoltage/freq cap) — jitter cảm biến từ Pi không được đổ lỗi cho MPPI.

**Quyết định:**
1. Đổi `controller_frequency: 10.0 → 20.0` để khớp `velocity_smoother.smoothing_frequency: 20.0`
   hiện có, tăng phản hồi điều khiển mà không đụng arbiter/watchdog/giới hạn tốc độ.
2. Giảm `batch_size: 500 → 400`; giữ nguyên `time_steps: 20`, `model_dt: 0.1` (horizon 2.0 s),
   `iteration_count`, sampling std, `temperature`, `gamma`, critics và mọi giới hạn vận tốc.
   Tải danh nghĩa `20 × 400 × 20 = 160k` điểm/s, thấp hơn mức `10 × 1000 × 20 = 200k`
   từng gây miss — chủ động tránh lặp lại lỗi CPU.
3. **Không** chuyển sang `CostCritic` của DOCX trong đợt này: `ObstaclesCritic` hiện tại đã được
   ADR-025/050 chỉnh cho khe hẹp và `consider_footprint: true` của `CostCritic` có thể rất tốn
   CPU. Không thêm `ax/ay/az`, `publish_optimal_trajectory`, `PathAngleCritic.mode` hay
   `CostCritic.trajectory_point_step` vì bản Humble cài không hỗ trợ các tên này.
4. Giữ `vy_max 0.18`, `wz_max 1.1` thay vì DOCX `0.22 / 1.25`: DOCX smoother thực chất có
   `vy 0.12`, `wz 0.70`, thấp hơn hiện tại ⇒ copy đúng sẽ làm robot kém linh hoạt ngang/xoay.
   Giữ `goal_checker 0.08 / 0.2` thay vì `0.02 / 0.03` để tránh rung gần đích.
5. Runtime gate: nếu log `controller_server` hiện `Control loop missed 20Hz` hoặc lệnh
   `/cmd_vel` giật hơn baseline, fallback đã thống nhất là `batch_size: 300` (giữ 20 Hz),
   rồi `controller_frequency: 15.0` nếu vẫn miss. Không tự gửi goal hay `cmd_vel` để tự kiểm.
   **2026-12-06:** ADR-142 từng áp bước đầu của fallback này (`batch_size: 300`); ADR-143 đã rollback về `400`,
   20 Hz giữ nguyên. Chưa áp lại cho tới khi Nav2 lifecycle ổn định.

**Hệ quả:** Vòng điều khiển 20 Hz khớp smoother; tải MPPI thấp hơn ngưỡng đã biết gây miss.
Không đổi footprint/inflation, critics, limits, goal checker hay velocity smoother. Hash cấu hình
cũ `a8d6ea...ef3ce6424eed344568f0d3290` được backup tại
`/home/minhquan/NAV2_MPPI_BACKUP/20261128_0019_adr075/`. Runtime Nav2 vẫn **NOT VERIFIED**
vì không restart Nav2, không gửi goal, không publish `cmd_vel` trong đợt này; user cần bấm
Navigation trong dashboard và quan sát log trước khi coi là đã xác minh trên sàn.
Pi cần kiểm tra nguồn (undervoltage `0x50005`) riêng để loại trừ jitter LiDAR/IMU.

---

## ADR-076 — Person-slow hold 3.5 s để hết chatter 40 % ↔ 100 %

**Trạng thái:** ACCEPTED · 2026-11-28 · code/build verified, runtime re-check pending  
**Bối cảnh:** Log app full lúc 01:02:49–55 ghi lặp `Camera thấy người gần — Nav2 giảm còn 40 %`
rồi `Hết người gần — Nav2 trở lại tốc độ thường` cứ ~2 s một lần. ADR-041 dùng
`NAV_PERSON_HOLD_S = 2.0`, bằng đúng chu kỳ `/scene` khi AI busy (`rate_hz_ai_busy = 2.0`
trong `scene_perception_node.py`). Một khung YOLO bỏ lỡ người là speed limit nhảy về 100 %
trước khung kế, làm lệnh Nav2 giật tốc độ dù người vẫn ở gần.

**Quyết định:**
1. Đổi `NAV_PERSON_HOLD_S: 2.0 → 3.5` trong `control_logic.py`. Giữ
   `NAV_PERSON_SPEED_PCT = 40.0`, giữ nguyên ngữ nghĩa “chỉ giảm, không bao giờ tăng”
   của `nav_speed_percent()` — với 1 khung `/scene` 2 Hz trễ/bỏ lỡ vẫn còn dưới 3.5 s.
2. Không đổi tần số `/scene`, ngưỡng `person_near_m`, cờ `MECANUM_NAV_PERSON_SLOW`,
   launch hay `nav2_params.yaml`. Mặc định ADR-041 vẫn TẮT; `run_robot.sh --lite` /
   `--no-person-slow` vẫn là cách tắt nhanh đã có.
3. Test cập nhật: `3.4 s` vẫn giảm 40 %, `3.6 s` mới trả 100 %, `enabled=false` y hệt cũ.
4. Nếu sau runtime re-check vẫn chatter, bước sau mới cân nhắc hysteresis “2 khung liên
   tiếp không có người mới thoát” — không làm trong đợt này để tránh đụng thêm logic an toàn.

**Hệ quả:** Không tốn CPU, không đổi topic/limit/arbiter/watchdog. Backup trước sửa tại
`/home/minhquan/NAV2_PERSON_WATCHDOG_BACKUP/20261128_0109/`. Runtime Nav2 vẫn **NOT VERIFIED**:
cần chạy lại **app full** (`./run_robot.sh --stop && ./run_robot.sh`, person-slow bật) và quan sát
2 phút; bản `--lite` tắt person-slow nên chỉ dùng để kiểm ADR-077. Không gửi goal/`cmd_vel`.

---

## ADR-077 — Watchdog bỏ restart imu_filter khi chưa từng có mẫu /imu/data

**Trạng thái:** ACCEPTED · 2026-11-28 · code/build verified, runtime re-check pending  
**Bối cảnh:** Cùng log 01:02, `tunnel_watchdog` xác nhận outage sau 4 lần ping fail (~20 s)
và `Restart imu_filter` dù Madgwick đang in `Still waiting for data on topic imu/data_raw`.
Khi bộ lọc chưa từng nhận mẫu thì không có `dt` cũ cần bảo vệ; restart lúc này chỉ làm
mẫu IMU đầu tiên đến muộn thêm ~6 s. Cảnh báo `delta timestamp +1.028 s` là trễ DDS/tunnel
(Pi timesync offset chỉ `+6.284 ms`) và đã được `imu_timestamp_sync` re-stamp đúng.

**Quyết định:**
1. Trong `tunnel_watchdog.tick()`, nếu `last_imu is None` khi xác nhận outage thì chỉ log
   `chưa có mẫu /imu/data — không restart imu_filter lúc startup` và đặt
   `restarted_this_outage = False`. Giữ nguyên restart ngay khi `last_imu` đã tồn tại —
   đây là phần bảo vệ yaw khỏi `dt` lớn sau gap.
2. Giữ nguyên 4 thông số `probe_period 5 / down_failures 4 / up_successes 2 /
   min_outage 15 / settle 5 / imu_stale 6 / cooldown 10`, bước force-restart sau recovery
   và mọi remap/topic/launch. Không can thiệp EKF hay re-stamp.
3. Thêm 3 test: startup outage không restart; outage sau khi có IMU vẫn restart ngay;
   startup outage mà `/imu/data` vẫn im lặng sau recovery thì vẫn force restart.

**Hệ quả:** IMU vào sớm hơn ở lần mở app khi tunnel chậm ấm, không mất cơ chế chống yaw
nhảy. Backup tại `/home/minhquan/NAV2_PERSON_WATCHDOG_BACKUP/20261128_0109/`. Runtime
chưa tự restart app/Nav2; user cần chạy lại `./run_robot.sh --stop && ./run_robot.sh --lite`
và quan sát 2 phút. Pi vẫn `throttled=0x50005` — lỗi nguồn, nằm ngoài ADR này.

---

## ADR-078 — Khôi phục Nav2 Route Tool: `--route-tool` + nút trong dashboard

**Trạng thái:** SUPERSEDED bởi ADR-092 · 2026-11-30 (bản gốc ACCEPTED 2026-11-28)  \n**Bối cảnh:** User báo Route Tool “biến mất hoàn toàn trên app.py” và yêu cầu thêm lại. ADR-066
đã gỡ tool theo yêu cầu cũ; ADR-067 thay bằng Costmap Studio nhưng chỉ có console script,
không có flag hay nút dashboard. Vì dụng ý mới là có lại cửa sổ Route Tool, ADR này đảo ngược
phần liên quan của ADR-066 chứ không đảo ADR-067/074.

**Quyết định:**
1. Khôi phục package `mecanum_robot/nav2_route_tool/` từ bản **cuối cùng trước khi gỡ**
   `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261127_removed_gui/` (không lấy bản
   `20261127_upgrade` đã revert, không lấy `stale_build/stale_install`). Giữ `main_window.py`,
   `theme.py`, `widgets/`, `help/`; **không copy lại** `common.py` và `map_view.py` mà patch
   2 dòng import sang `mecanum_robot.dashboard_map.*`. Canvas vẫn là một bản duy nhất, giữ
   màu Virtual Distinct ADR-074 — không nhân bản và không lùi palette.
2. Thêm lại `--route-tool <map.yaml>` / `--route-tool=<map.yaml>` và `--screenshot=` trong
   cả `mecanum_robot/app.py` lẫn `app.py` gốc. Launcher gốc nhận diện flag **trước** khi đợi
   Pi/discovery và không mở RViz/camera/AI; validate YAML có khóa `image` rồi launch thẳng
   `ros2 run mecanum_robot dashboard --route-tool <map>`; `--screenshot=<path>` được truyền
   thành **một token** (`--screenshot=<path>`, không phải 2 token) để package parse đúng.
   `run_robot.sh` cũng nhận `--route-tool <map>` / `--route-tool=<map>` và forward sang
   `app.py`, nhưng vẫn chạy các bước kiểm/build như cũ. Chế độ thường của app giữ y hệt,
   đúng luật feature mặc định TẮT.
3. Thêm lại nút `Mở Nav2 Route Tool (chuẩn hóa map / chỉnh tuyến)` trong dashboard cạnh
   `Dùng RViz hiện tại cho Nav2`, cùng `open_nav2_route_tool`, `on_route_map_saved`,
   `on_route_graph_saved`, `on_route_map_selected`, `on_route_apply_nav2` và 2 helper restart.
   Save vẫn chỉ ghi đĩa + refresh preview; Apply/Reload vẫn **hỏi xác nhận** và chỉ user mới
   được bấm — code không tự restart AMCL/Nav2, không gửi goal/`cmd_vel`.
4. Khôi phục 11 testRoute Tool/costmap từ backup + thêm `test_route_tool_restored_adr078.py`
   (5 test). Adapt 2 chỗ cũ cho kiến trúc mới: helper `rviz_window_geometry` giờ nằm ở Route
   Tool, canvas import từ `dashboard_map`; test mới chặn `rclpy.init` và kiểm parser gốc.
5. ADR-066 được coi là **superseded** ở các mục 1–2 (package/flag/nút/test); các mục giữ
   module dùng chung, canvas trong `dashboard_map`, backup và an toàn vẫn còn nguyên. ADR-067
   (Costmap Studio), ADR-074 (palette), `nav2_params.yaml`, launch, topic, arbiter, watchdog
   và `~/maps` không đổi.
6. Sửa lỗi dừng phát hiện khi tự verify: vòng đợi launcher gốc thoát khi có lệnh dừng thay vì
   chờ child mãi, package app cài handler `SIGINT/SIGTERM → app.quit()`, và launcher luôn dọn
   theo **PGID** ngay cả khi `ros2 run` đã thoát trước dashboard thật (tránh cửa sổ orphan).
   Đây là sửa an toàn vận hành của chính chế độ opt-in; không đụng luồng app thường.

**Hệ quả:** Backup hiện trạng `/home/minhquan/NAV2_ROUTE_TOOL_RESTORE_BACKUP/20261128_0136/` và
`/home/minhquan/NAV2_ROUTE_TOOL_FINISH_BACKUP/20261128_0152/`. Offline `py_compile` PASS;
Route Tool targeted **67 passed, 4 skipped**; ADR-078 test **5 passed**;
FULL `src/mecanum_robot/test` **658 passed, 6 skipped** (25.66 s);
`colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; bản cài có
`nav2_route_tool` dùng chung `RouteMapView`, CLI map lỗi trả exit 2. `bash -n run_robot.sh` PASS,
`--help` đúng, `--route-tool` thiếu map trả exit 2.
**GUI offscreen verified:** chạy thật `mecanum_robot.app.main(['--route-tool', <map>, '--screenshot=…'])`
và `python3 app.py --route-tool <map> --screenshot=…`, ảnh PNG **1280×800** có nội dung map,
log không `Traceback`/`ERROR`; chỉ có cảnh báo Qt offscreen `This plugin does not support raise()`
(là bình thường khi `QT_QPA_PLATFORM=offscreen`). Sau khi sửa rule dừng, `timeout 10s` đóng sạch
không còn process `dashboard --route-tool` sót lại. Ảnh minh chứng:
`/tmp/opencode/route_gui/route_tool.png`, `/tmp/opencode/route_gui/route_tool_root3.png`.
Runtime Nav2 vẫn **NOT VERIFIED**: user tự mở `python3 app.py --route-tool ~/maps/room_map_normalized_4x.yaml`
hoặc bấm nút trong dashboard để duyệt trên màn hình thật; không commit/push, không git reset/clean.

## ADR-079 — Gộp vật cản 3D camera+LiDAR vào bản đồ SLAM khi lưu — opt-in, map mới, LiDAR/IMU xác nhận
**Trạng thái:** ACCEPTED · 2026-11-28 · code/build/test verified, SLAM runtime chờ user  
**Bối cảnh:** User hiện đã có camera + LiDAR + IMU chạy cùng nhau và muốn khi vẽ map bằng SLAM thì dùng
vật cản 3D chiếu xuống thành vật cản 2D để map chính xác hơn. Cần phân biệt: `VoxelLayer` là plugin
**costmap Nav2**, không phải đầu vào của `slam_toolbox`; ADR-048 từng thử đưa camera voxel vào global
và tự nạp `<map>_3d.yaml` ⇒ 3086 ô giả, vùng đi được vỡ 7 mảnh, planner hết đường. Vì vậy không được
bật camera vào map theo mặc định.

**Quyết định:**
1. Bổ sung chế độ **opt-in** `MECANUM_SLAM_VOXEL=1` / `--slam-voxel` và launch arg
   `camera_3d.launch.py slam_voxel:=false`. Không bật ⇒ `start_slam()`, `save_map()` và app thường
   chạy y hệt hiện trạng. Dashboard tab `SLAM & Nav2` có checkbox
   “Gộp vật cản 3D (camera+LiDAR) vào map khi lưu”, mặc định **không tick**; tick mới bake khi Save.
2. Dùng nguồn có sẵn `/camera/points_3d` (base_link, ADR-017/014), `/scan/local`, `/imu/data`,
   `/odom` và TF `map→base_link` do **chính SLAM** chủ sở hữu. Không thêm luồng camera, không đụng Pi,
   không mở thêm AMCL (`AGENTS.md` luật 6). Node mới `slam_voxel_fusion_node` chạy numpy ~5 Hz trên
   laptop, dùng lại ý tưởng log-odds/xác nhận của `MapChangeFilter` (ADR-048) thay vì copy canvas hay
   costmap.
3. Lưới mới căn đúng `info` của `/map` hiện tại (`resolution`, `origin`, `width`, `height`). Dải độ
   cao mặc định `z = 0.08…0.60 m` (vật thấp dưới mặt quét LiDAR — đúng dải `map_change` đang dùng),
   có param chỉnh. Ô chỉ thành `100` khi **LiDAR cùng thấy**, hoặc camera tích lũy **≥ 3 khung**;
   tia LiDAR đi qua ⇒ xoá. IMU/odom stale hoặc quay nhanh ⇒ giảm trọng số camera theo
   `motion_quality` ADR-058, không đoán khi thiếu TF. Nhãn `person` từ `/scene` bị loại khỏi bản đồ
   lưu (người động không bake vĩnh viễn).
4. Node publish `/slam/voxel_projected_map` (OccupancyGrid latched) + marker RViz để **xem trước**.
   Khi bấm Save và checkbox bật, dashboard ghi thêm file mới `<name>_voxel.yaml/.pgm` rồi chạy
   `normalize_saved_map(...)` như chuỗi hiện tại ⇒ `<name>_voxel_normalized_4x.yaml/.pgm`.
   **Không ghi đè** `<name>.yaml/.pgm` hay `<name>_normalized_4x.yaml`; không tự nạp map mới vào
   AMCL/Nav2, không goal/`cmd_vel`. User mở map mới bằng Route Tool (ADR-078) để soi rồi mới tự quyết.
5. ADR-048 chỉ bị **supersede một phần**: phần “camera voxel không được vào map đã lưu”. Phần cấm
   camera voxel trong **global costmap Nav2**, phần tắt tự nạp `<map>_3d.yaml`, ADR-017/041/058,
   arbiter/watchdog, `nav2_params.yaml`, topic điều khiển và `~/maps` gốc vẫn giữ nguyên.

**Hệ quả / verification đã chạy:** Thêm `slam_voxel_fusion.py` + `slam_voxel_fusion_node.py` +
`config/slam_voxel.yaml` + launch arg `slam_voxel` (mặc định `false`); checkbox mặc định TẮT trong
tab `SLAM & Nav2`; `--slam-voxel` / `MECANUM_SLAM_VOXEL=1` được forward từ `run_robot.sh` → `app.py`
gốc → package app → `camera_3d.launch.py`. `save_map()` chỉ gọi `map_saver_cli -t
/slam/voxel_projected_map -f <name>_voxel` khi checkbox tick; map gốc được lưu trước, không ghi đè,
không tự nạp AMCL/Nav2. `py_compile` PASS; targeted **12 passed** (6 ADR-079 + 6 smoke GUI);
FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **755 passed, 7 skipped** (25.49 s);
`colcon build --packages-select mecanum_robot mecanum_ai` **2 packages finished, 0 failed** (2.58 s);
`bash -n run_robot.sh` PASS, `--help` có flag mới, `--slam-voxel --no-3d` trả exit 2;
`ros2 launch mecanum_ai camera_3d.launch.py --show-args` thấy default `false`; smoke ROS phát
`/slam/voxel_projected_map` 1600 ô từ `/map` giả. Backup trước sửa
`/home/minhquan/NAV2_SLAM_VOXEL_BACKUP/20261128_1556/`. Runtime SLAM thật vẫn
**NOT VERIFIED** cho tới khi user tự chạy và duyệt map mới bằng Route Tool. Không commit/push/reset/clean.

## ADR-080 — Voxel Layer cho global costmap từ cloud ADR-079 đã xác nhận — opt-in
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-11-28 16:34 (offline/build/node-smoke; runtime **NOT VERIFIED**)  
**Bối cảnh:** User yêu cầu Nav2 costmap tối thiểu có `Static Layer + Voxel Layer + Inflation Layer`, và nhấn mạnh Voxel Layer khi hỗ trợ SLAM phải **kết hợp LiDAR + camera để biết vật phía trước có hình dạng 3D rồi vẽ lại đúng kích thước lên map 2D**. ADR-048 từng đưa camera voxel raw vào global ⇒ 3086 ô giả, vùng đi được vỡ 7 mảnh. ADR-079 nay đã có cloud đã xác nhận (LiDAR/camera/IMU, loại người) nên có nguồn an toàn hơn.

**Quyết định:**
1. Nâng `SlamVoxelFusion` từ log-odds 2D lên **voxel grid 3D** (`origin_z=0`, `z_resolution=0.05 m`, `z_voxels=12` ⇒ `0…0.60 m`). Mỗi điểm `/camera/points_3d` (đã là depth camera scale bằng anchor LiDAR ADR-014, frame `base_link`) → TF `map→base_link` → ô `(i,j,k)`; LiDAR `/scan/local` xác nhận/clear ở bin `lidar_z=0.20 m`. `decay=0` trong phiên lập bản đồ; IMU/odom stale ⇒ giảm trọng số camera ADR-058; nhãn `person` xoá **mọi bin z** tại cột đó.
2. Chiếu 2D = ô có **ít nhất một voxel được xác nhận** (giữ `filter.confirmed()` làm gating LiDAR/đa khung). Không dilation/inflate lúc vẽ map; inflation chỉ do `InflationLayer` Nav2. Map lưu vẫn là `<name>_voxel.yaml/.pgm` → normalize 4x giữ nguyên kích thước vật lý, không bịa chi tiết nhỏ hơn cảm biến.
3. Node publish thêm `/slam/voxel_projected_cloud` (PointCloud2, `base_link`, ~5 Hz): **tâm voxel thật với z theo bin**, không phải z cố định; chỉ voxel trong tầm `≤ 2 m`, cap số điểm, `publish_voxel_map:false`. Chỉ tồn tại khi `slam_voxel:=true`.
4. Nav2 có launch arg mới `voxel_global:=false` (`MECANUM_NAV_GLOBAL_VOXEL=1`, `--voxel-global`, checkbox tab `SLAM & Nav2`, mặc định TẮT). Khi bật, `nav2_camera_3d.add_global_voxel_layer()` chèn `voxel_layer` vào global sau `static_layer`, trước `inflation_layer`, đọc `/slam/voxel_projected_cloud`; `combination_method=1` (max) để voxel chỉ thêm cost, không xoá tường static. `voxel_global:=true` tự kéo `camera_3d:=true` vì cần nguồn cloud. Không sửa file `nav2_params.yaml` trên đĩa.
5. ADR-048 chỉ bị **supersede một phần** cho global costmap khi opt-in. Vẫn cấm camera voxel raw trong global, cấm tự nạp `<map>_3d.yaml`, không restart AMCL/Nav2, không goal/`cmd_vel`, một chủ `map→odom` (ADR-079/SLAM). Saved map vẫn do user tự chọn.

**Hệ quả / verification:** `py_compile` + `bash -n` PASS; targeted **19 passed**; FULL **762 passed, 7 skipped**; `colcon build` 2 packages PASS; `--show-args` `voxel_global` default `false`; smoke ROS `/slam/voxel_projected_cloud` 1 điểm `base_link`, z=0.325 đúng bin; smoke YAML thực global `static → voxel → inflation`. Unit hộp `0.40×0.30×0.25 m`: footprint sai ≤ 1 ô, z không vượt bin 0.25 m, person mask xoá mọi bin. Backup `/home/minhquan/NAV2_GLOBAL_VOXEL_BACKUP/20261128_1621/`. Runtime RViz/costmap vẫn **NOT VERIFIED** cho tới khi user đo thử vật thật và soi path không vỡ như ADR-048. Không commit/push/reset/clean.

---

## ADR-081 — Route Tool mở được khi chưa có map đã lưu (bản nháp cache, offline)
**Trạng thái:** SUPERSEDED bởi ADR-092 · 2026-11-30 (bản gốc ACCEPTED 2026-11-28)  
**Bối cảnh:** ADR-078 mang nút `Mở Nav2 Route Tool` trở lại, nhưng nút vẫn hiện
`Chưa chọn bản đồ` và `return` khi dashboard chưa có map đã lưu — user muốn bấm là cửa sổ
luôn mở để vẽ/chuẩn hóa dù mới chỉ đang lập bản đồ. Không được vì thế mà tự tạo map trong
`~/maps`, tự nạp map nháp vào AMCL/Nav2 hay gửi goal/`cmd_vel`.

**Quyết định:**
1. Thêm module `nav2_route_tool/scratch_map.py` với `ensure_route_tool_scratch_map()` và
   `is_route_tool_scratch_map()`. Bản nháp là occupancy map trắng **20 m × 20 m @ 0.05 m**,
   origin `[-10, -10, 0]`, nằm ở `~/.cache/mecanum_robot/route_tool_scratch/`
   (`route_tool_scratch.yaml/.pgm`). Chỉ tạo nếu chưa có/hỏng; có sẵn thì giữ nét vẽ của user.
   **Không ghi vào `~/maps`** và không đụng map thật.
2. `dashboard.open_nav2_route_tool()` khi combo map rỗng gọi helper rồi dựng
   `RouteGraphDialog(..., scratch=True)` thay vì cảnh báo. Khi có map thì hành vi y ADR-078.
   Status bar báo rõ đang dùng bản nháp. CLI `--route-tool <map>` giữ nguyên (opt-in cũ).
3. Route Tool đánh dấu `is_scratch_map`: tiêu đề `NAV2 ROUTE TOOL — bản nháp`, header có
   `· bản nháp (cache)`, nút **Apply/Reload Nav2 bị disable** + tooltip giải thích. Khi user
   bấm **Chọn map** sang map đã lưu, cờ tự tắt và Apply được bật lại. `_request_apply_nav2()`
   vẫn chặn ở tầng dialog như defense-in-depth.
4. Dashboard không promote bản nháp: `on_route_map_saved()`, `on_route_map_selected()`,
   `on_route_graph_saved()` và `on_route_apply_nav2()` đều nhận diện path cache và chỉ báo
   trạng thái — không `refresh_saved_maps()`, không `load_overview_map()`, không restart
   AMCL/Nav2, không đẩy overlay RViz. Save của bản nháp vẫn disk-only trong cache.
5. ADR-078 không bị đảo: CLI, offline, Save disk-only, Apply có xác nhận, canvas dùng chung
   `dashboard_map.RouteMapView` và palette ADR-074 đều giữ nguyên. `nav2_params.yaml`, launch,
   topic điều khiển, arbiter/watchdog, `~/maps` và mọi flag ADR-079/080 không đổi.

**Hệ quả / verification:** Backup trước sửa `/home/minhquan/NAV2_ROUTE_SCRATCH_BACKUP/20261128_1700/`.
`py_compile` PASS; targeted **9 passed** (4 ADR-081 + 5 ADR-078); Full suite, `colcon build`,
GUI offscreen và `tools/docs_check.sh` được ghi ở `docs/STATUS.md`. Runtime GUI trên màn hình
thật vẫn **NOT VERIFIED** — user tự bấm nút và duyệt; không commit/push/reset/clean.

---

## ADR-082 — Chuẩn hóa 2D theo map SLAM gốc + dọn hình học ngoài map (Route Tool)
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-11-28 17:55 (offline/build/unit; runtime **NOT VERIFIED**)  
**Bối cảnh:** Sau ADR-078/081, Route Tool sửa được working map nhưng chuẩn hóa vẫn chỉ dựa trên chính bản đang sửa: ô vật cản gốc có thể bị xoá nhầm, nét vẽ/hình ảo có thể nằm ngoài thân map, và Douglas–Peucker cũ còn snap góc 0/45/90° làm mất hướng thật. User chốt: map sau **LƯU** phải là map RViz/Nav2 nạp khi bật AMCL; vật cản tĩnh từ map SLAM gốc thắng khi xung đột; shape cắt ranh giới thì giữ phần trong; tường target `3 cm` nhưng không dưới `2 × resolution`.

**Quyết định:**
1. `find_source_slam_map()` ưu tiên metadata `mecanum_normalization.source` trong YAML `_normalized_4x`; fallback tên stem; không có nguồn ⇒ cảnh báo trong status rồi chuẩn hóa working map (không là lỗi). `source_classes_on_grid()` lấy mẫu theo toạ độ world về đúng grid/resolution/origin hiện tại (nearest-neighbour, không phóng to ô gốc thành khối vuông giả).
2. `classify_reference_obstacles()` tách tường dài/mỏng (có thể làm mỏng) và vật cản compact/đặc (protect, không đụng). Ô `occupied` của nguồn được khôi phục trước mọi bước mịn; nét vẽ tay chỉ tồn tại ở working map thì vẫn giữ — không xoá để “sạch quá tay”.
3. `clear_outside_observed()` biến ô đã quan sát nhưng nằm xa thành phần map chính thành `UNKNOWN`. `clip_virtual_shapes_to_observed()` dùng rect của `FREE∪OCCUPIED`: hình ngoài hoàn toàn → xoá; hình cắt ranh giới → giữ phần trong (polygon đóng Sutherland–Hodgman, line Liang–Barsky, circle → polygon 32 cạnh, polyline mở → nhiều `line` 2 điểm đúng Runtime Compatibility ADR-051). Trước khi sửa forms có backup `.bak` và mọi thay đổi có Undo/Lưu riêng.
4. `_regularize_wall_contours()` chỉ dùng Douglas–Peucker với `snap_deg=0`; phần `angle_snap` vẫn tồn tại trong code cho caller cũ nhưng Route Tool không gọi. Reduce thickness target `3 cm`, auto nâng lên `2 × resolution`; ở `0.05 m/ô` target hiệu dụng `10 cm`, vẫn cho phép tường 3 ô (skeleton ngắn hơn ⇒ mean ~3.2 ô) nhưng chặn vật đặc ≥ 4 ô. Guardrail `_accept_change()` vẫn có quyền từ chối nếu mất lối đi/topology.
5. UI có nhóm `Chuẩn hóa 2D` với target thickness và 2 checkbox mặc định bật trong chính thao tác **CHUẨN HÓA**; không chạy nền, không sửa map đã lưu, không tự Save/Apply/Reload. ADR-081 bản nháp vẫn không được promote. ADR-048, một chủ `map→odom`, cấm autoload map 3D và camera voxel raw ở global costmap giữ nguyên.

**Hệ quả / verification:** Backup `/home/minhquan/NAV2_NORMALIZE_SLAM_COLOR_BACKUP/20261128_1735/`. `py_compile` PASS; targeted **149 passed, 1 skipped**; FULL **774 passed, 7 skipped**; `colcon build --packages-select mecanum_robot` PASS; unit kiểm resample 4×, restore vật cản nguồn, outside → UNKNOWN, protected preserved, wall thinned 14 ô @0.05 m, clip shape, handoff meta. Runtime AMCL/Nav2 **NOT VERIFIED**; user tự Chuẩn hóa → Lưu → bật AMCL + Nav2. Không commit/push/reset/clean.

## ADR-083 — Canvas Route Tool dùng LUT costmap zip RViz (ADR-072 mở rộng)
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-11-28 17:55 (offline/unit; runtime **NOT VERIFIED**)  
**Bối cảnh:** ADR-072 đã đưa Costmap Studio sang `rviz_costmap_byte_rgb()` để khớp zip/RViz, nhưng canvas của Route Tool vẫn gọi `costmap_byte_rgb()` pastel ⇒ người dùng thấy hai màu khác nhau cho cùng một byte. Không được làm đổi màu cloud/RViz runtime đã duyệt.

**Quyết định:**
1. `costmap_preview.cost_rgb()` là alias trực tiếp của `rviz_costmap_byte_rgb()`: `254 → (255,0,255)`, `253 → (0,255,255)`, `255 → (112,137,134)`, `0 → (232,232,232)`, `1..252 → (v,0,255-v)`. Mọi nơi render preview/canvas dùng `cost_rgb()` nay khớp zip.
2. `costmap_palette.costmap_byte_rgb()` (pastel: `254 (147,45,157)`, `253 (154,239,248)`) giữ nguyên cho pointcloud/mesh/dashboard/RViz runtime. Không đổi `nav2_params.yaml`, launch, plugin, topic hay profile costmap.
3. Test `test_costmap_preview.py` cập nhật kỳ vọng theo LUT zip nhưng vẫn khẳng định palette runtime pastel không đổi; test mới `test_normalize_strict_adr082.py` kiểm cả hai LUT.

**Hệ quả / verification:** Nằm chung backup ADR-082. Unit: `cost_rgb(254)/(253)` đúng zip, `costmap_byte_rgb(254)/(253)` vẫn pastel; FULL suite **774 passed, 7 skipped**; build PASS; docs_check PASS. Runtime RViz **NOT VERIFIED**; không commit/push/reset/clean.

## ADR-084 — Lái tay mượt khi SLAM: giảm dần trước ngưỡng dừng encoder (opt-in)
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-11-28 18:30 (offline/unit/build; runtime tay cầm + SLAM **NOT VERIFIED**)  
**Bối cảnh:** Log đo lúc lái tay trong SLAM ghi encoder ESP32 hở `0.53 s` / `0.31 s`, PID đổi `on ↔ open-loop`, và ADR-050 ép twist về 0 ngay khi encoder cũ hơn `0.30 s` ⇒ xe giật dù không có xung đột arbiter (log vắng `MANUAL command arbitration` / `Nav2 command rejected`). Nguyên nhân hạ tầng là tunnel TCP-trong-TCP + Pi under-voltage (`throttled=0x50000`), không phải lệnh SLAM cướp quyền điều khiển. Không được nới ngưỡng dừng an toàn để chạy mù làm nhòe map.

**Quyết định:**
1. Thêm hàm thuần `slam_teleop_smooth_factor(encoder_age_s, start_s, hold_s)` trong `control_logic.py`: trả `1.0` tới `start_s = 0.15 s`, giảm tuyến tính về `0.0` tại `hold_s = ENCODER_STALL_HOLD_S = 0.30 s`, và `0.0` với mọi tuổi encoder lớn hơn. Guard dừng cứng ADR-050 giữ nguyên `> 0.30 s ⇒ vx=vy=wz=0`; ADR-084 **không kéo dài vùng chạy mù**, chỉ biến cú nhảy `100 % → 0` thành dốc.
2. Ramp chỉ chạy khi đồng thời: lệnh tay (`is_nav=False`, mode `MANUAL` hoặc `NL`), PID đang bật, đã từng có encoder, và opt-in đang bật. Nav2, MIT, PID tắt hoặc chưa có encoder ⇒ code đi y hệt hiện trạng. Ramp đặt **trước** guard ADR-050 trong `_apply_twist_command()` để tại đúng `0.30 s` twist đã về 0. Log `ADR-084: encoder trễ … giảm …` được throttle 1 s để soi runtime.
3. Opt-in mặc định TẮT: param `slam_teleop_smoothing` (env `MECANUM_SLAM_TELEOP_SMOOTH=1`, mặc định `0`) và topic latched `Bool /robot/slam_teleop_smoothing` do dashboard publish. Tab `SLAM & Nav2` có checkbox **Lái tay mượt khi SLAM (ADR-084)**, mặc định unchecked; tick/bỏ tick đổi runtime qua `DashboardRosNode.set_slam_teleop_smoothing()` mà không restart controller. Dashboard publish trạng thái hiện tại lúc khởi tạo để controller khởi động sau vẫn biết.
4. ADR-050 chỉ bị **supersede một phần** trong cửa sổ `0.15…0.30 s` khi user chủ động bật: thay vì giữ nguyên tốc độ rồi cắt, lệnh được giảm dần; ngưỡng cứng `0.30 s`, arbiter mode, watchdog, stale-check IMU/EKF, PWM cap SLAM (`MAPPING_PWM_CAP=130`), trim bánh và mọi giới hạn tốc độ **không đổi**. Không sửa `nav2_params.yaml` (hash `22bf75ce…64770`), launch, flag ADR-079/080, map/`~/maps`, goal hay `cmd_vel` tự phát.

**Hệ quả / verification:** Backup trước sửa `/home/minhquan/NAV2_SLAM_TELEOP_SMOOTH_BACKUP/20261128_1818/`. `py_compile` PASS; targeted **11 passed** (5 ADR-084 + 6 smoke dashboard) — chạy với `source install/setup.bash` để ament thấy package; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **779 passed, 7 skipped** (29.49 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**. Unit khẳng định factor `0.05→1.0`, `0.225→0.5`, `0.30→0`, `0.53→0`; ramp đứng trước hard-stop; checkbox dashboard mặc định `False`. Runtime giật **NOT VERIFIED**: user tự tick checkbox, chạy SLAM bằng tay cầm, soi log `ADR-084:` / `Encoder ESP32 trễ …`, đồng thời vẫn đo nguồn Pi (`vcgencmd get_throttled`) và max gap encoder/IMU/EKF. Không commit/push/reset/clean.

---

## ADR-085 — Route Tool standalone: cửa vào `route_tool` thay đường `app.py → dashboard`
**Trạng thái:** SUPERSEDED bởi ADR-092 · 2026-11-30 (bản gốc ACCEPTED 2026-11-28)  
**Bối cảnh:** User làm rõ bản Route Tool cần dùng là bản **mở thẳng cửa sổ, không cần chạy `app.py`**. Đường ADR-078 hiện tại (`python3 app.py --route-tool <map>` → `ros2 run mecanum_robot dashboard --route-tool <map>`) bị user xác nhận là bản cũ cần thay. Không được mở đồng thời hai implementation, không tự bật Nav2 và không đụng `~/maps`.

**Quyết định:**
1. Thêm `mecanum_robot/nav2_route_tool/standalone.py`: tạo một `QApplication` riêng, dùng chung `RouteGraphDialog`, `ui_theme.apply_theme` và canvas `dashboard_map.RouteMapView`. Module **không import `rclpy`**, không dựng dashboard, không launch, không SSH Pi, không gửi goal/`cmd_vel`. `--map`/`--route-tool`/positional nhận YAML; `--scratch` mở bản nháp cache ADR-081; `--screenshot=<path>` chỉ để verification và vẫn giữ cửa sổ mở. Handler SIGINT/SIGTERM dùng `QTimer.singleShot(0, app.quit)` để thoát ngay cả khi Qt đang nằm trong event loop C++.
2. Đăng ký console script `route_tool = mecanum_robot.nav2_route_tool.standalone:main` trong `setup.py` + `egg-info`. Cách mở chuẩn mới: `ros2 run mecanum_robot route_tool --map <map.yaml>`, không cần `app.py`. Cờ cũ `python3 app.py --route-tool <map.yaml>` và `./run_robot.sh --route-tool <map.yaml>` vẫn nhận diện (validate YAML xong) nhưng giờ `exec ros2 run mecanum_robot route_tool --map <map> [--screenshot=…]`; launcher vẫn dọn cả nhóm theo PGID như ADR-078.
3. `mecanum_robot/app.py` giữ cờ `--route-tool` tương thích nhưng uỷ quyền thẳng cho `standalone.main(["--map", …])`; không còn code dựng `QApplication`/`RouteGraphDialog` riêng trong package app. Nút trong dashboard vẫn mở cùng một dialog, không tạo bản thứ hai. Save vẫn disk-only; Apply/Reload vẫn hỏi xác nhận; ADR-081/082/083 giữ nguyên.
4. ADR-078 chỉ bị **supersede một phần ở mục 2** (đường dẫn launcher); phần package, canvas dùng chung, nút dashboard, backup và nguyên tắc offline vẫn còn nguyên. `nav2_params.yaml` giữ hash `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; launch/topic/arbiter/watchdog/flag ADR-079/080/`~/maps` không đổi.

**Hệ quả / verification:** Backup trước sửa `/home/minhquan/NAV2_ROUTE_TOOL_STANDALONE_BACKUP/20261128_1836/`. `py_compile` PASS; targeted Route Tool/ADR-085/ADR-078/console metadata **28 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **785 passed, 7 skipped** (30.13 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `ros2 run mecanum_robot route_tool --help` đúng; smoke offscreen độc lập và qua `python3 app.py --route-tool` đều ra PNG **1280×800**, log không traceback, launcher gốc không để process con orphan. GUI màn hình thật và Nav2 runtime **NOT VERIFIED** — user tự mở và duyệt. Không commit/push/reset/clean.

---

## ADR-086 — Khôi phục 5 chế độ xem trước costmap trong Route Tool, màu RViz costmap từ file zip
**Trạng thái:** SUPERSEDED bởi ADR-092 · 2026-11-30 (bản gốc ACCEPTED 2026-11-28)  
**Bối cảnh:** User xác nhận bản Route Tool vừa mở bằng ADR-085 không phải bản từng xem: bản cũ có 5 mục xem trước costmap, bản hiện tại chỉ có một nút `HIỆN COSTMAP`. ADR-062 đã gộp 5 chế độ thành một preview + toggle; backend `PREVIEW_MODES` vẫn giữ đủ 5 mode nhưng combo bị ẩn khỏi UI. Không được khôi phục nguyên file HMI 7 trang cũ vì sẽ làm mất ADR-082 normalize, ADR-083 palette và ADR-085 standalone.

**Quyết định:**
1. Giữ nguyên HMI 4 khu vực ADR-062 và đường mở ADR-085. Tái dùng `costmap_mode_combo` có sẵn, chuyển widget từ `self._costmap_params_row` đang ẩn sang hàng mới **Chế độ xem trước** trên trang `BẢN ĐỒ CHI PHÍ`; mặc định `Combined Costmap` để không đổi hành vi lúc mới mở.
2. 5 chế độ là: `Occupancy Map`, `Virtual Layer Only`, `Static + Inflation`, `Combined Costmap`, `Inflation Contribution`. Nút `HIỆN COSTMAP / ẨN COSTMAP` chỉ bật/tắt preview, **không còn ép** `Combined Costmap`. Combo là nguồn sự thật khi đổi mode.
3. `_do_update_costmap_preview()` truyền mọi `virtual_store.active_shapes()` cho `build_preview_grid()` và bỏ đoạn tự hạ `Combined Costmap → Static + Inflation`. Bỏ nhánh `render_source_preview()` (cyan/magenta theo nguồn) khỏi đường preview 5 mode; cả 5 mode đều render qua `render_costmap_target() → cost_rgb() → rviz_costmap_byte_rgb()`.
4. Bằng chứng màu từ zip: `navigation2-humble/nav2_bringup/rviz/nav2_default_view.rviz` và `AMR-Mastery/.../mechabot_localization/rviz/global_localization.rviz` đều dùng `Color Scheme: costmap`; zip không chứa hằng số RGB riêng. `nav2_costmap_2d/src/costmap_2d_publisher.cpp` map `253→99`, `254→100`, `255→-1`, `1..252→1..98`; LUT RViz cho `1..98` là `(v,0,255-v)`, `99` cyan `(0,255,255)`, `100` magenta `(255,0,255)`, `-1` `(112,137,134)`. ADR-083 giữ nguyên; dashboard/cloud/RViz runtime vẫn dùng palette pastel cũ.
5. ADR-062 chỉ bị **supersede một phần ở trang Bản đồ chi phí**; phần 4 khu vực, một canvas dùng chung, Save disk-only, Apply/Reload có xác nhận, ADR-081/082/083/085 giữ nguyên. Không đổi `nav2_params.yaml` (hash `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`), launch, topic, arbiter/watchdog, `~/maps`, không auto-apply/reload, không goal hay `cmd_vel`.

**Hệ quả / verification:** Backup trước sửa `/home/minhquan/NAV2_ROUTE_TOOL_FIVE_PREVIEW_BACKUP/20261128_1856/`. `py_compile` PASS; targeted **54 passed, 1 skipped**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **790 passed, 7 skipped** (45.28 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; smoke offscreen `ros2 run mecanum_robot route_tool --map ~/maps/map3_map_normalized_4x.yaml --screenshot=/tmp/opencode/route_tool_five_preview/route_tool.png` chụp PNG 74 KB, log chỉ có warning Qt offscreen `raise()` quen thuộc. Test mới khẳng định 5 mode hiển thị, đổi từng mode cập nhật `_last_preview_mode`, nút không ép mode, không gọi `render_source_preview`, và LUT khớp anchor zip. `tools/docs_check.sh` PASS ở bước cuối. GUI màn hình thật và Nav2 runtime **NOT VERIFIED** — user tự duyệt; không commit/push/reset/clean.

---

## ADR-087 — Fallback lifecycle cho AMCL/Nav2 vì Humble bỏ qua `service_timeout`
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-11-28 19:22 (unit/build PASS; runtime fallback **NOT VERIFIED** — cần app chạy bản build mới)  
**Bối cảnh:** Log localization lúc 19:07 cho thấy `map_server` nạp đúng `map3_map_normalized_4x.yaml` (332×340 @0.0125) nhưng lifecycle manager kẹt ở `Configuring map_server`; map_server `inactive [2]`, amcl `unconfigured [1]`, không có frame `map` ⇒ RViz `Global Status Error` do LaserScan queue đầy và Nav2 không launch được. `map_server` có warning `failed to send response to /map_server/change_state (timeout): client will not receive response` qua Discovery Server/tải CPU. Điều tra tại runtime xác nhận `service_timeout: 10.0` trong 2 file stack là **vô hiệu**: `ros2 param list /lifecycle_manager_localization` không có tham số này và `ros2 param get ... service_timeout` trả `Parameter not set`. User đã chọn kích hoạt tay: `activate /map_server`, `configure + activate /amcl` đều `Transitioning successful`; sau đó `map→odom`, `map→laser`, `/amcl_pose`, `/map` và `/scan/visual ~7 Hz` đều có.

**Quyết định:**
1. Bỏ khỏi `localization_stack.launch.py` và `navigation_stack.launch.py` tham số `{"service_timeout": 10.0}` (Humble không khai báo ⇒ chỉ tạo log `Failed to get parameters`). Giữ `bond_timeout: 15`, `bond_respawn_max_duration: 30`, `attempt_respawn_reconnection`; giữ nguyên node list/remapping và `nav2_params.yaml` (hash `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`).
2. Thêm vào dashboard helper `_ros2_lifecycle()`, `_lifecycle_state()` và `_recover_lifecycle_nodes(role, nodes, selected_map)`: đọc state từng node, nếu `unconfigured` thì `configure`, nếu `inactive` thì `activate`, bỏ qua node đã `active`. Chỉ chạy khi `_launch_alive(role)` còn đúng, bản đồ localization vẫn khớp và không có lần recover nào đang chạy. Không restart tiến trình, không gửi goal, không publish `cmd_vel`.
3. `_check_localization_health()` (timer 5 s đã có) giờ gọi fallback cho `map_server`/`amcl` trước khi cảnh báo; cập nhật lại nhãn `AMCL: đang chạy` nếu khôi phục được. `start_nav2()` đặt thêm `QTimer.singleShot(6000, self._check_navigation_health)` để fallback 7 node navigation (`controller_server`, `smoother_server`, `planner_server`, `behavior_server`, `bt_navigator`, `waypoint_follower`, `velocity_smoother`) nếu autostart navigation cũng kẹt.
4. Đây là sửa lỗi khởi động, không phải tính năng opt-in mới: không thêm flag/env, không đổi ADR-050/077/079/080/084/085/086, không đụng arbiter/watchdog/limits/topic, không ghi `~/maps`. Khi autostart chạy bình thường helper thấy mọi node `active` và không gọi lệnh nào.
5. Cơ chế an toàn một chủ `map→odom` giữ nguyên: fallback chỉ chạy sau `start_amcl()` (đã stop SLAM/Nav2) hoặc sau `start_nav2()` khi localization còn sống; không bật SLAM và AMCL cùng lúc.

**Hệ quả / verification:** Backup trước sửa `/home/minhquan/NAV2_LIFECYCLE_RECOVERY_BACKUP/20261128_1917/`. `py_compile` PASS; targeted **23 passed** (ADR-087 + layout); FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **796 passed, 7 skipped** (38.40 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS. Test mới khẳng định 2 danh sách node khớp launch, chuyển `unconfigured/inactive → active`, bỏ qua node đã active, không gọi `ros2` khi launch tắt/map đổi, và start_nav2 có timer fallback. Bằng chứng runtime tay: 3 lệnh `ros2 lifecycle set` thành công và các topic/TF kể trên phục hồi. `tools/docs_check.sh` PASS ở bước cuối. **Chưa verify** đường tự fallback vì không restart app đang chạy; user cần mở lại app bản build mới, bật AMCL rồi Nav2 và xác nhận log/status không còn kẹt `Configuring map_server`. Không commit/push/reset/clean.

---

## ADR-088 — Harden fallback lifecycle: CLI no-daemon, retry có deadline, delay manager 3 s
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-11-28 19:45 (unit/build PASS; runtime **NOT VERIFIED** — cần app bản build mới)  
**Bối cảnh:** ADR-087 đúng về ý tưởng nhưng fallback vẫn thất bại runtime lúc 19:25: lifecycle manager gửi `configure` lúc `1795868758.447963005`, amcl vào `Configuring` lúc `1795868759.320171543`, rồi log `failed to send response to /amcl/change_state (timeout)` lúc `1795868759.441138558`. CLI `ros2 lifecycle` dùng daemon có thể stale; fallback chỉ thử một lần, không xử lý state `configuring/activating`, và timer được đặt sau `_start_octomap_view()`/`_refresh_normalized_map_visibility()` nên có thể không bao giờ chạy nếu bước đó lỗi. User chọn **phương án A**: harden fallback, chưa chuyển phương án B (`autostart:=false` + gọi `manage_nodes`) trừ khi A vẫn kẹt.

**Quyết định:**
1. Mọi lệnh trong `_ros2_lifecycle()` thêm `--no-daemon --spin-time 2` để discovery đi thẳng Discovery Server, không dùng daemon stale. Giảm timeout CLI `get` xuống 5 s và `set` xuống 6 s.
2. `_recover_lifecycle_nodes()` giờ poll tối đa **18 s cho toàn bộ danh sách**: xử lý `unconfigured → configure`, `inactive → activate`, **chờ** khi state là `configuring/activating/cleaningup/shuttingdown`, log `[ADR-088]` từng bước, chỉ tính node vào `recovered` nếu lúc đầu nó chưa `active` và cuối cùng lên `active`. Khi hết deadline, các node còn lại vào `failed` kèm `deadline`. Giữ nguyên guard launch còn sống / map khớp / không có recover khác đang chạy.
3. Thêm `_run_lifecycle_recovery_async()` chạy worker trong `threading.Thread` daemon và phát signal Qt `lifecycle_recovery_done(str, list, list, object)` (AutoConnection) để chuyển kết quả về UI thread; UI không bị đóng băng trong lúc poll CLI. **Không** dùng `QTimer.singleShot` từ worker vì `threading.Thread` không có Qt event loop ⇒ callback có thể không bao giờ chạy. `_on_lifecycle_recovery_done()` là nơi duy nhất ghi status cảnh báo/thành công, kể cả hint map→odom.
4. Dời timer health check lên **ngay sau `_start_launch()`**, trước octomap/UI: localization có thêm lần retry ở 15 s (cùng 5 s cũ), navigation có thêm 15 s (cùng 6 s cũ). Nếu octomap lỗi thì fallback vẫn đã được lên lịch.
5. Trong `localization_stack.launch.py` và `navigation_stack.launch.py`, bọc node `lifecycle_manager` bằng `TimerAction(period=3.0, ...)` để map_server/amcl và 7 server Nav2 có 3 s discovery ổn định trước khi manager tạo client/gọi `change_state`. Giữ `autostart: true`, `bond_timeout: 15`, `bond_respawn_max_duration: 30`, `attempt_respawn_reconnection`; không đổi node list/remapping.
6. Đây là sửa lỗi khởi động, **không phải tính năng opt-in mới**: không flag/env, không plan B, không restart tiến trình, không gửi goal/`cmd_vel`, không ghi `~/maps`, không đổi `nav2_params.yaml` (hash `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`), không đụng arbiter/watchdog/topic hay cơ chế một chủ `map→odom`. ADR-087 chỉ bị supersede một phần ở cơ chế fallback; phần bỏ `service_timeout` và guard an toàn giữ nguyên.

**Hệ quả / verification:** Backup trước sửa `/home/minhquan/NAV2_LIFECYCLE_HARDEN_BACKUP/20261128_1936/`. `py_compile` PASS; targeted **26 passed** (7 ADR-087/088 + 19 layout/params); FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **797 passed, 7 skipped** (30.71 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS. Test mới khẳng định mọi lệnh CLI có `--no-daemon --spin-time 2`, state chuyển tiếp được chờ thay vì bỏ qua, node active từ đầu không bị tính là recovered, 2 launch có `TimerAction(period=3.0)`, timer 15 s, worker async và signal `lifecycle_recovery_done` tồn tại. Sau FULL pytest, config `~/.config/mecanum_robot/virtual_layer_meta.json`/`virtual_layer_forms.yaml` đã được khôi phục về map3, không ghi đè `~/maps`. `tools/docs_check.sh --strict` PASS ở bước cuối. Runtime **NOT VERIFIED** — user mở lại app, bật AMCL, chờ 8–12 s, xác nhận log `[ADR-088]`, `map_server/amcl active [3]`, `map→odom`, `/map` trong RViz; sau đó bật Nav2. Nếu vẫn kẹt mới chuyển phương án B. Không commit/push/reset/clean.

---

## ADR-089 — Một nút LƯU BẢN ĐỒ gom mọi tab; profile/RViz bám map hiện tại
**Trạng thái:** SUPERSEDED bởi ADR-092 · 2026-11-30 (bản gốc ACCEPTED 2026-11-28)  
**Bối cảnh:** User báo sau khi chỉnh thông số/các chi tiết ở mọi tab trong Route Tool, phải bấm nhiều nút lưu khác nhau; app.py preview đúng map/profile mới nhưng RViz vẫn vẽ costmap cũ. Điều tra xác định 3 nguyên nhân: (1) `_write_costmap_profile()` giữ `existing_profile[scope]` thay vì đọc widget đang thấy trên tab `Bản đồ chi phí toàn cục/cục bộ`; (2) `save_map()` riêng lẻ không cập nhật `virtual_layer_meta.json`, và `preferred_costmap_profile_path()` ưu tiên meta cũ hơn sidecar của map hiện tại; (3) `costmap_visualizer` đọc `nav2_params.yaml` gốc một lần lúc khởi động (`inflation_radius 0.34`) trong khi profile đã lưu dùng `0.19`, nên texture RViz luôn vẽ dải cũ. Dashboard cũng gọi `preferred_costmap_profile_path(getattr(self, "map_yaml", None))` nhưng `Dashboard` không có thuộc tính `self.map_yaml`.

**Quyết định:**
1. Thêm `_collect_settings_overrides(scope)` trong `nav2_route_tool/main_window.py` làm nguồn duy nhất snapshot các widget global/local costmap. `_write_costmap_profile()` gọi helper cho cả 2 scope và ghi đè `data[scope]` bằng giá trị người dùng đang thấy; nếu widget chưa tồn tại mới fallback sang profile cũ. `_save_settings_overrides()` dùng chung helper để giữ tương thích.
2. `save_all_route_tool()` (nút **LƯU BẢN ĐỒ** duy nhất trên header) giờ gọi `_write_costmap_profile(self.map_yaml)` **sau cùng**, không còn bỏ qua vì `_last_profile_result` từ `save_map()`. Route graph được ghi kể cả khi người dùng xóa sạch node (cờ `_graph_dirty`), manifest liệt kê map, forms, graph, settings global/local, profile và meta. Các nút cũ vẫn giữ API nhưng đổi nhãn rõ là lưu riêng nâng cao; tab Settings có ghi chú không cần bấm riêng.
3. `nav2_virtual.py` thêm `remember_costmap_profile(map_yaml, profile)` — cập nhật `map_yaml`/`costmap_profile` trong meta mà không đụng forms. Mọi lần ghi profile (kể cả menu nâng cao) đều gọi helper này. `preferred_costmap_profile_path(map_yaml)` ưu tiên sidecar `<map>_costmap_profile.yaml` của map được truyền vào; meta chỉ thắng khi nó trỏ cùng map hoặc khi không có map rõ ràng.
4. `dashboard._start_launch()` lấy map cho profile từ `self.localization_map` hoặc combo đang chọn, không dùng `self.map_yaml` không tồn tại. Nav2 vì thế luôn launch với profile của map đang nạp, kể cả khi meta còn cũ.
5. `costmap_texture.estimate_costmap_radii()` ước lượng `inscribed_m` (cost 99) và `inflation_m` (cost 1..98) từ chính lưới `/global_costmap/costmap`; `costmap_visualizer` dùng kết quả này mỗi khi costmap đổi, fallback theo thứ tự profile Route Tool → `nav2_params.yaml`. RViz không còn đọc cứng `inflation_radius 0.34` từ YAML gốc. Sau Apply/Reload, texture tự khớp costmap mới mà không cần restart app.
6. Không đổi `nav2_params.yaml` (hash `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`), không flag/env opt-in, không auto-apply/reload, không restart tiến trình, không gửi goal/`cmd_vel`, không ghi đè `~/maps`, không đụng arbiter/watchdog/cơ chế một chủ `map→odom`. Save vẫn disk-only; ADR-087/088 giữ nguyên.

**Hệ quả / verification:** Backup trước sửa `/home/minhquan/NAV2_ROUTE_TOOL_ONESAVE_BACKUP/20261128_200213/`. `py_compile` PASS; targeted **34 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **802 passed, 7 skipped** (30.49 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS. Sau FULL pytest, config `~/.config/mecanum_robot/virtual_layer_meta.json` và `virtual_layer_forms.yaml` lại dính path pytest; đã backup và khôi phục về map3 (`~/maps/map3_map_normalized_4x*.yaml`, forms rỗng), không ghi đè `~/maps`. Test mới `test_route_tool_single_save.py` kiểm sidecar thắng meta cũ, `remember_costmap_profile` giữ forms, ước lượng bán kính từ costmap, và source contract của một nút LƯU. Runtime GUI thật + bật AMCL/Nav2 để soi Global Status **NOT VERIFIED** — user tự chạy app bản build mới, bấm **LƯU BẢN ĐỒ**, **Apply/Reload**, rồi xác nhận log `[ADR-088]`, `map_server`/`amcl active [3]`, `map→odom` và RViz không mất map/costmap. Không commit/push/reset/clean.

---

## ADR-090 — Fallback lifecycle dùng client rclpy của dashboard, không dùng CLI ngắn hạn
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-11-28 20:35 (unit/build PASS; runtime **NOT VERIFIED**)  
**Bối cảnh:** Sau khi sửa kiểu `width/height` (hotfix 20:19), `controller_server` không còn crash nhưng nav stack vẫn không active. Log 20:24 cho thấy `lifecycle_manager_navigation` đợi 13 s mới thấy `controller_server/get_state`, configure xong `controller_server`/`smoother_server` thì kẹt: server báo `failed to send response to /smoother_server/change_state (timeout)`; state thực tế `controller_server/smoother_server inactive`, các node sau `unconfigured`. `collision_monitor_lifecycle_manager` kẹt y hệt ở `Configuring collision_monitor`. Khi đó CLI `ros2 lifecycle get/set --no-daemon --spin-time 2..10` trong ADR-088 trả `Node not found` dù `ros2 node list` có tên node — participant CLI ngắn hạn không khớp endpoint qua Discovery Server. Hệ quả `/global_costmap/costmap`, `/local_costmap/costmap` không bao giờ phát ⇒ bật costmap trong RViz trống, action `navigate_to_pose` không tồn tại ⇒ goal không đi.

**Quyết định:**
1. Giữ nguyên ADR-087/088 (bỏ `service_timeout`, CLI `--no-daemon --spin-time 2`, retry 18 s, worker async, `TimerAction(period=3.0)`) làm lớp cuối. Thêm lớp **ưu tiên** trong `DashboardRosNode`: tạo sẵn client `GetState`/`ChangeState` cho `map_server`, `amcl`, 7 server Nav2 và `collision_monitor` ngay lúc khởi tạo, dùng chung participant đã pre-spin 1.5 s của dashboard (ADR-012). Không tạo node rclpy mới, không spin từ worker.
2. `lifecycle_state_id()` / `lifecycle_transition()` gọi `call_async()` rồi poll `future.done()` từ worker ADR-088; `rclpy.spin()` thread app xử lý response. Dùng `threading.Lock` để localization và navigation không gọi đồng thời. Transition lấy hằng số `Transition.TRANSITION_CONFIGURE/TRANSITION_ACTIVATE`, state id map sang text cũ để log/assert không đổi.
3. `_recover_lifecycle_nodes()` đọc state qua client rclpy trước, chỉ fallback sang `_lifecycle_state()`/CLI khi client chưa sẵn hoặc lỗi; configure/activate cũng thử rclpy trước, CLI chỉ chạy khi rclpy trả `False`. Thêm `collision_monitor` vào `NAVIGATION_LIFECYCLE_NODES` vì node này có manager riêng nhưng kẹt cùng nhịp.
4. Không chuyển sang plan B (`autostart:=false` + `manage_nodes`) vì lỗi nằm ở endpoint service response, không phải thiếu transition; giữ `autostart: true`, node list/remapping, `bond_timeout`, một chủ `map→odom`, `nav2_params.yaml` hash `22bf75ce…64770`, không flag/env mới, không restart tiến trình, không goal/`cmd_vel`, không ghi `~/maps`.
5. Lỗi GLSL `active samplers with a different type refer to the same texture image unit` lúc RViz tạo map 332×340 là cảnh báo llvmpipe cũ, không phải nguyên nhân costmap trống; costmap trống do costmap node chưa active. Nếu vẫn còn sau khi node active, điều tra riêng, không đổi palette/cloud/RViz runtime.

**Hệ quả / verification:** Backup trước sửa `/home/minhquan/NAV2_COSTMAP_TYPE_BACKUP/20261128_201856/` (cùng lượt hotfix kiểu int) và snapshot cấu hình `~/.config/mecanum_robot/virtual_layer_{meta.json,forms.yaml}` trước FULL pytest. `py_compile` PASS; targeted ADR-087/088/090 **8 passed** (bộ rộng liên quan **33 passed**); FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **804 passed, 7 skipped** (32.58 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS ở bước cuối. Sau FULL pytest, meta/forms dính path pytest đã backup (`*.bak-20261128_205333`) và khôi phục về map3, forms rỗng; `nav2_params.yaml` vẫn hash `22bf75ce…64770`. Unit mới khẳng định khi client rclpy dùng được thì fallback không gọi CLI và vẫn đưa `unconfigured → active`. Runtime **NOT VERIFIED** — user restart stack bản build mới, bật AMCL rồi Nav2, kỳ vọng 10 node lifecycle `active [3]`, `/global_costmap/costmap` + `/local_costmap/costmap` có dữ liệu, RViz hiện costmap và `navigate_to_pose` sẵn sàng. Không commit/push/reset/clean.

---

## ADR-091 — Một LUT RViz/zip duy nhất cho mọi bề mặt costmap (preview, legend, cloud, mesh, texture)
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-11-28 21:16 (unit/build PASS; runtime **NOT VERIFIED**)  
**Bối cảnh:** Route Tool preview/legend dùng LUT lấy từ `AMR-Mastery…zip` / `navigation2-humble.zip` (`nav2_default_view.rviz` → `Color Scheme: costmap`), nhưng runtime cloud/mesh/canvas/texture RViz vẫn đi qua palette pastel `costmap_byte_rgb()` đo từ ảnh mẫu 2026-11-22. Hệ quả cùng một ô cost có màu khác nhau giữa preview và RViz, user không tin được màu khi chỉnh profile. ADR-086/083 mới chuẩn hoá preview;_runtime_ chưa được chuẩn hoá.

**Quyết định:**
1. `rviz_costmap_byte_rgb()` là nguồn màu duy nhất: `0=(232,232,232)`, `1..252` với `level=1+(97*(c-1))/251`, `v=(255*level)//100` ⇒ `(v,0,255-v)`, `253=(0,255,255)`, `254=(255,0,255)`, `255=(112,137,134)`. Đây là LUT của zip/RViz, không phải pastel ADR-072.
2. `costmap_cost_rgb()` đổi từ alias pastel sang alias của `rviz_costmap_byte_rgb()`; `costmap_level_rgb()` đi theo. `costmap_cloud_payload()` và `costmap_mesh_arrays(palette="rviz")` vì thế dùng chung LUT. `mesh_marker()` đổi default `demo → rviz`; `demo` vẫn opt-in, không xoá.
3. `TextureStyle` lấy anchor `free/unknown/cyan/wall` từ hằng số RViz và `band_inner/band_mid/band_outer/band_edge` từ các byte `252/128/1/1`; bỏ màu `band_edge` ngoài LUT. Canvas dashboard (`RouteMapView._cost_color`) và 2 legend Route Tool dùng canonical function (legend gọi trực tiếp `rviz_costmap_byte_rgb()`).
4. `costmap_byte_rgb()` pastel chỉ giữ lại cho regression ADR-072/083 (test cũ vẫn assert `254=(147,45,157)`, `253=(154,239,248)`); không còn call site runtime nào dùng nó làm màu hiển thị.
5. Không đụng `nav2_params.yaml` (hash vẫn `22bf75ce…64770`), không flag/env/default launch mới, không restart AMCL/Nav2/SLAM, không gửi goal/`cmd_vel`, không ghi `~/maps`, không commit/push/reset/clean. Không đổi logic path — chờ log runtime sau ADR-090.

**Hệ quả / verification:** Backup trước sửa `/home/minhquan/NAV2_LUT_UNIFY_BACKUP/20261128_2116/`; snapshot `~/.config/mecanum_robot/virtual_layer_{meta.json,forms.yaml}` trước FULL pytest và khôi phục hashes `b4381c1f…fd2` / `a00774c5…0ac` sau khi chạy. `py_compile` PASS; targeted **65 passed, 1 skipped**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **810 passed, 7 skipped** (32.63 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS ở bước cuối. Test mới `test_costmap_lut_unified_adr091.py` khẳng định alias/level/cloud/mesh/texture/legend cùng LUT và palette pastel chỉ là legacy. Preview của Route Tool không đổi màu (đã đúng từ ADR-086); RViz cloud/mesh/canvas/texture giờ mới khớp preview. Runtime **NOT VERIFIED** — user restart stack bản build mới và gửi log lifecycle/topic như hướng dẫn trước khi bàn tiếp path.

---

## ADR-092 — Gỡ bỏ Nav2 Route Tool; bản đồ được chỉnh bằng công cụ ngoài Nav2
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-11-30 (offline/unit/build PASS; runtime **NOT VERIFIED**)  
**Bối cảnh:** User xác nhận đã nhầm khi dùng Route Tool làm phần mềm sửa bản đồ và sẽ dùng công cụ chỉnh bản đồ khác trước khi đưa map vào Nav2. Route Tool vì thế không còn là luồng biên tập map được hỗ trợ. Các ADR-078/081/085/086/089 (khôi phục, bản nháp, standalone, 5 preview, một nút LƯU) bị triệt tiêu bởi quyết định này. ADR-066 từng gỡ GUI cũ cũng trở lại đúng hướng. ADR-091 vẫn có hiệu lực với nghĩa mới: LUT RViz/zip là chuẩn màu cho runtime (`costmap_palette.py`, cloud, mesh, texture, canvas dashboard) và Costmap Studio; phần preview/legend riêng của Route Tool đã bị xóa cùng tool.

**Quyết định:**
1. Xóa gói `src/mecanum_robot/mecanum_robot/nav2_route_tool/**`, console script `route_tool`, cờ `--route-tool`/`--screenshot` trong `app.py` gốc và `mecanum_robot/app.py`, nhánh `--route-tool` trong `run_robot.sh`. Không còn cửa vào GUI Route Tool nào trong repo.
2. `dashboard.py` bỏ import `RouteGraphDialog`/scratch-map, nút “Mở Nav2 Route Tool…”, state `route_tool_dialog`, `_route_tool_pending_apply`, 4 callback `on_route_*` và chuỗi restart an toàn `_pending_map_nav_restart` / `_restart_saved_map_localization` / `_wait_for_map_tf_before_nav` (không còn caller nào khác). `RouteMapView` vẫn nằm ở `dashboard_map` và phục vụ dashboard/Costmap Studio.
3. Xóa 13 test `test_route_tool_*.py` và 3 test gắn UI đã lỗi thời (`test_inflation_config_split.py`, `test_costmap_grid_source.py`, `test_costmap_autotune_hash.py`); bỏ assert legend Route Tool khỏi `test_costmap_lut_unified_adr091.py`, rename assert canvas trong `test_normalize_strict_adr082.py`. Cập nhật docstring/comment còn lại từ “Route Tool” sang “tool chỉnh bản đồ”.
4. Giữ runtime Nav2: `virtual_layer` + `costmap_profile_loader.py` + `nav2_virtual.py` + `virtual_geometry.py` + palette/texture/visualizer + `nav2_costmap_studio`. Lời gọi trong `navigation.launch.py` chỉ đổi description cho trung tính; không đụng `nav2_params.yaml`, `autostart`, lifecycle ADR-087/088/090, một chủ `map→odom`, bond timeout hay flag/env mặc định.
5. Archive (không xóa cứng) `*_route_tool_save.json`, `~/.cache/mecanum_robot/route_tool_scratch/` và toàn bộ source/code/test cũ về `/home/minhquan/NAV2_ROUTE_TOOL_REMOVAL_BACKUP/20261130_0937/`. Giữ `~/.config/mecanum_robot/virtual_layer_{forms.yaml,meta.json}` vì plugin virtual layer runtime vẫn đọc; giữ `*_costmap_profile.yaml` vì launch profile vẫn đọc.
6. Không SSH/deploy Pi, không restart AMCL/Nav2/SLAM, không gửi goal/`cmd_vel`, không ghi đè `~/maps`, không commit/push/reset/clean. Việc dùng map do công cụ mới tạo ra là thao tác của user qua dashboard; assistant không tự nạp map.

**Hệ quả / verification:** Backup trước sửa `/home/minhquan/NAV2_ROUTE_TOOL_REMOVAL_BACKUP/20261130_0937/` (68 file, 2.2 MB). `py_compile` cho launcher/dashboard PASS; `bash -n run_robot.sh` PASS; targeted **48 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **720 passed, 3 skipped** (19.34 s) sau khi regenerate `egg_info` để bỏ entry point stale; `colcon build --symlink-install --packages-select mecanum_robot` PASS; dọn thêm stale `install/mecanum_robot/lib/mecanum_robot/route_tool` và `build/mecanum_robot/build/lib/mecanum_robot/nav2_route_tool`. Hash `~/.config/mecanum_robot/virtual_layer_meta.json` = `b4381c1f…fd2`, `virtual_layer_forms.yaml` = `a00774c5…0ac` không đổi sau FULL pytest; `nav2_params.yaml` vẫn hash `22bf75ce…64770`. Runtime **NOT VERIFIED** — user restart stack khi có robot; vẫn chờ log lifecycle/topic của ADR-090. Không commit/push/reset/clean.

---

## ADR-093 — SAS Map Editor là công cụ chỉnh occupancy map sau SLAM
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-11-30 22:46 (offline/unit/build PASS; GUI thật **NOT VERIFIED**)  
**Bối cảnh:** Sau ADR-092, Route Tool không còn là editor map. User chọn SAS Map Editor và yêu cầu **đầy đủ công cụ chỉnh sửa**: 10 primitive, 4 kênh (Wall/Erase/Un-scan/Keep-out), bucket fill, xoay map/origin, grid/snap, đo, undo/redo, project `.sasmap.json`, export YAML/PGM. Không được cắt bớt tính năng hay fork upstream để tự nạp map đang chọn.

**Quyết định:**
1. Vendor **nguyên vẹn** `andrei-staicu/sas-map-editor` commit `39f6bf98798c26928263bf3b86db4f23dca9f2b6` (MIT) vào `src/mecanum_robot/mecanum_robot/sas_map_editor_web/`: `index.html`, `assets/sas-logo.png`, `LICENSE`, cộng `UPSTREAM.md` và `SHA256SUMS` do dự án thêm. Không sửa một dòng JS/CSS/HTML của upstream; test hash khẳng định bản đầy đủ, offline (không CDN/npm/build/upload).
2. Module mới `mecanum_robot/sas_map_editor.py`: `ThreadingHTTPServer` bind `127.0.0.1`, thử port `8765…8775` rồi port tạm, chỉ khởi động khi bấm nút, `Cache-Control: no-store`, dừng trong `stop_background_threads()`. Opener WSL-aware: `cmd.exe start` trên WSL2, fallback `webbrowser`/`xdg-open`.
3. Dashboard tab **Bản đồ & Điều hướng** có 2 nút: **Mở SAS Map Editor** và **Nhập map đã chỉnh sửa (.yaml)**, đặt ngay dưới **LƯU BẢN ĐỒ hiện tại**. Dialog nhập mở sẵn Windows Downloads (WSL), `~/Downloads`, `~/maps`.
4. Nhập map là thao tác **copy thành file mới**: validate YAML keys, `resolution ≥ 0.01`, origin 3 số, mode/negate/threshold, PGM P5/P2 8-bit, ảnh cùng thư mục YAML; rewrite `image:` thành tên mới, `os.replace` nguyên tử, không ghi đè (đổi tên `_2`, `_3`…), không normalize, không dính vào AMCL/Nav2, không tự restart. Map gốc chỉ đọc. Cặp `_keepout.yaml/.pgm` nếu có cũng được copy cạnh map và báo “Nav2 hiện chưa dùng keep-out filter”.
5. Không tự nạp map đang chọn vào editor (tránh fork upstream); người dùng kéo-thả `.yaml`/`.pgm`. Không bật filter keep-out ở giai đoạn 1 — cần ADR riêng để thêm `KeepoutFilter` vào global costmap + launch arg opt-in.
6. Giữ nguyên `nav2_params.yaml` hash `22bf75ce…64770`, Costmap Studio, virtual layer, profile runtime, một chủ `map→odom`, ADR-087/088/090. Không SSH/deploy Pi, không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean.

**Hệ quả / verification:** Backup trước sửa `/home/minhquan/SAS_MAP_EDITOR_BACKUP/20261130_2239/` (12 file + snapshot hash `~/maps` và `nav2_params.yaml`). `py_compile` PASS; targeted **21 passed** (editor/server/import + dashboard smoke); FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **731 passed, 3 skipped** (20.12 s) sau `source install/setup.bash`; `colcon build --symlink-install --packages-select mecanum_robot` PASS (sửa `_files()` để setuptools không cố copy thư mục `assets/`). Hash `nav2_params.yaml` vẫn `22bf75ce…64770`; config meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi sau FULL pytest; `~/maps` không đổi. `tools/docs_check.sh --strict` PASS ở bước cuối. Runtime/GUI thật **NOT VERIFIED** — user mở `app.py`, bấm nút SAS, load YAML/PGM bằng kéo-thả, export, nhập lại, soi hash map gốc; mới dừng AMCL/Nav2 để chọn map mới khi cần.

**Hotfix 2026-11-30 23:55 (layout):** Lần đầu mở dashboard thật, nút SAS không hiện vì cột trái tab Bản đồ dựng trực tiếp bằng `QVBoxLayout` và bị các nhóm Tay cầm/Quy trình ép: đo offscreen nhóm SAS cao `25 px`, nút `height=0`. Bọc cột trái trong `QScrollArea` (`setWidgetResizable(True)`, tắt thanh cuộn ngang, objectName `sas_nav_left_scroll`); đo lại nút `height=31`, nhóm SAS `height=190`, cả hai `isVisible()=True`. Không đổi logic editor/import/map/Nav2. Test hồi quy `test_sas_map_editor_ui.py`; targeted **18 passed**, FULL **732 passed, 3 skipped** (22.15 s), build PASS. Backup `/home/minhquan/SAS_MAP_EDITOR_LAYOUT_BACKUP/20261130_2354/`.

---

## ADR-094 — Nâng cấp SAS Map Editor thành Pre-Navigation Map Editor
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-12-01 01:15 (offline/unit/build PASS; GUI + runtime **NOT VERIFIED**)  
**Bối cảnh:** ADR-093 đưa SAS Map Editor vào dashboard nhưng để bản vendor nguyên vẹn và chỉ có biên tập raster/vector cơ bản. User yêu cầu editor trước Nav2 phải tách hẳn Static / Dynamic / Virtual, làm sạch map, cấu hình cost thật, có Virtual Layer Editor với tọa độ world, preview 6 chế độ và một nút Save All ghi đủ artifact. Các ADR-060/074/093 từng chốt "không patch C++ upstream", "virtual inflation offline-only", "không sửa index.html" — giờ cần mở có điều kiện nhưng vẫn giữ mặc định an toàn.

**Quyết định:**
1. **Patch nội bộ bản SAS đã vendor**, không fork/new editor: giữ `LICENSE`, `UPSTREAM.md`, thêm `PATCH_NOTES.md`, cập nhật `SHA256SUMS`. Mọi primitive/target/undo/project/export cũ giữ nguyên; code mới nằm ở `pre_nav.js/css` + vài hook trong `index.html`.
2. **Ba domain dữ liệu riêng:** `static_map` (PGM/YAML occupancy), `virtual_shapes` (world frame `map`, UUID/ID, cost, thickness, filled, layers), `cost_profiles` (static/dynamic/virtual radius+scaling). Dynamic chỉ là cấu hình local/MPPI + candidate annotation; không ghi vào PGM.
3. **Cleaning tái dùng Python có sẵn** (`map_cleanup.py`, `map_cleanup_v2.py`, `map_normalizer.py`) qua API `127.0.0.1` của `MapEditorServer`; mỗi op preview + undo, không tự save, không đụnh file gốc.
4. **Save All atomic:** validate → temp → backup thư mục đích → `os.replace` → manifest/report. Ghi `map.pgm/yaml`, `virtual_layer_forms.yaml`, `virtual_shapes.json`, `nav2_cost_profiles.yaml`, project `.sasmap.json`, `map_manifest.json`, `validation_report.json`. Không ghi đè map đang có trong `~/maps`.
5. **Virtual Layer runtime:** plugin đang dùng là `nav2_virtual_layer::VirtualLayer`. Thêm chế độ `cost_mode=independent` cùng `virtual_inflation_radius`/`virtual_cost_scaling_factor` (default `legacy`, radius 0). Khi independent, plugin được chèn **sau** `inflation_layer` và tự decay + `max(current, cost)`; khi legacy giữ nguyên thứ tự `static → virtual → inflation`. Không thêm InflationLayer thứ hai.
6. **Hai bảng màu:** master costmap/RViz giữ LUT ADR-091; editor preview dùng Static cyan/turquoise + pink inflation và Virtual Distinct ADR-074. RViz phân biệt provenance bằng MarkerArray có sẵn, không giả đổi màu ô costmap.
7. **RViz path:** giữ publisher `plan` của Planner Server, Path display dùng `Lines`, xanh `0;220;80`; không đổi planner/MPPI hay gửi goal.
8. **Mặc định an toàn:** mọi tính năng runtime mới (independent virtual inflation, local virtual layer, Save All auto-apply) đều opt-in/off. Không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean, không đụng `~/maps`, ADR-090 lifecycle, một chủ `map→odom`, motor/STM32/encoder/IMU/EKF/TF/LiDAR driver.

**Supersede có điều kiện:** ADR-093 mục 1 (chỉ sửa phần "không sửa index.html"); ADR-060 mục "không patch C++ upstream" và ADR-074 phần "offline only" chỉ bị thay khi user bật `cost_mode=independent`. Các phần còn lại của các ADR đó giữ nguyên.

**Verification:** Backup `/home/minhquan/SAS_PRE_NAV_BACKUP/20261201_0055/`. `py_compile` PASS; targeted **39 passed** (gồm test HTTP `/api/validate` + `/api/clean` và 5 test cleanup/WKT/profile/save-all); FULL `pytest -q --ignore=build --ignore=install --ignore=log` **738 passed, 3 skipped** (22.06 s; baseline 732 + 6 test mới); `colcon build --symlink-install --packages-select mecanum_robot nav2_virtual_layer` **2 packages finished, 0 failed**; `tools/docs_check.sh --strict` 0 lỗi/0 cảnh báo ở bước cuối. Hash `nav2_params.yaml` vẫn `22bf75ce…64770`. Chi tiết từng mục PASS/NOT TESTED/BLOCKED: `docs/reports/SAS_MAP_EDITOR_IMPLEMENTATION_REPORT.md`. GUI màn hình thật, import map thật, costmap/chạy robot và RViz live **NOT VERIFIED**; không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean.

### Bổ sung Phase 5 — 2026-12-01 12:56 (map picker, costmap toggle, bỏ tab SLAM && Nav2)

**Bối cảnh:** Sau ADR-094, map SAS/SLAM đã lưu chỉ hiện khi người dùng mở hộp thoại thư mục Windows và tab `SLAM && Nav2` vẫn còn là nơi chỉnh costmap trùng lặp với SAS. User yêu cầu map đã lưu tự hiện để chọn, xoá hoàn toàn tab đó, và thêm nút Hiện/Ẩn costmap trong SAS lúc sửa lẫn sau Save All.

**Quyết định:**
1. `sas_map_editor.py` thêm 2 route GET **chỉ đọc**, vẫn bind `127.0.0.1`: `/api/maps` liệt kê occupancy YAML trong `~/maps` (kể cả `<name>_pre_nav_<ts>/map.yaml`), `/api/map-file?path=…` trả YAML/PGM. Chặn extension ngoài `.yaml/.yml/.pgm`, path tuyệt đối/symlink ra ngoài `~/maps`, file >64 MiB; không ghi file, không normalize, không tự apply. `MECANUM_SAS_MAPS_DIR` chỉ để test hermetic.
2. `pre_nav.js` tạo panel **MAP TRONG ~/maps** ngay trong `#pre-nav-root` (không sửa thêm `index.html`): combo + Tải lại + Mở map đã chọn. Fetch YAML/PGM rồi gọi lại `handleFiles()` upstream; dashboard truyền `?load=<đường dẫn>` để mở thẳng map đã chọn. Không còn `QFileDialog` cho luồng chọn map đã lưu.
3. Thêm `PN.costmapVisible` + nút **Hiện costmap / Ẩn costmap** trong PRE-NAVIGATION PREVIEW; state lưu trong `snap.preNav.costmapVisible`. Ẩn costmap vẫn giữ outline ROI. Sau Save All tự bật `combined`, refresh danh sách ~/maps, và có nút **Tải lại map vừa lưu** để đối chiếu artifact thật.
4. Xoá **toàn bộ** tab `SLAM && Nav2` khỏi dashboard (không giữ tab ẩn). Tách `load_nav_speed_config()` chỉ nạp tốc độ/PWM Nav2 từ `robot.yaml` lúc init; teleop smoothing ADR-043 publish theo `MECANUM_SLAM_TELEOP_SMOOTH` mặc định `0`. ADR-079/080 opt-in voxel giờ do flag/env quyết định, không còn checkbox (mọi tính năng mới vẫn mặc định TẮT).
5. Dashboard gom cả `*_pre_nav_*/map.yaml` vào `refresh_saved_maps()`; chọn theo **đường dẫn exact** thay vì `slam_base_stem("map")` để phân biệt nhiều thư mục Save All. Cùng map được đồng bộ vào `map_combo`, `amcl_map_combo`, `nav_map_combo`, `sas_map_combo`.

**Verification Phase 5:** Backup `/home/minhquan/SAS_PRE_NAV_BACKUP/20261201_125604/`. `py_compile` PASS; `node --check pre_nav.js` PASS; targeted **28 passed** (SAS API/UI + ADR-079/080/084 hồi quy); FULL **741 passed, 3 skipped** (21.52 s; baseline 738 + 3 test mới); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `sha256sum -c SHA256SUMS` PASS. Hash `nav2_params.yaml` vẫn `22bf75ce…64770`; meta/forms không đổi. GUI/browser thật, map thật và Nav2/RViz live vẫn **NOT TESTED**; không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean.

---

## ADR-095 — Virtual zone mặc định là outline; static cleaning có tác dụng thật; industrial UI
**Trạng thái:** ACCEPTED / IMPLEMENTED · 2026-12-01 15:45 (offline/unit/build PASS; GUI + runtime **NOT VERIFIED**)
**Bối cảnh:** Ảnh chụp thực tế cho thấy polygon/rectangle ảo mới bị tô kín ngay cả khi người dùng chỉ muốn một đường viền cost zone. Cùng lúc, **Lọc nhiễu** báo 0 ô thay đổi dù có component nhỏ, **Giảm dày tường** gửi sai key (`wall_thickness_cm` thay vì `target_wall_thickness_cm`), no-op `remove_specks` vẫn đổi unknown 147 → 205, preview `edited` hard-code unknown 205 nên map thật 147 bị vẽ thành free, và guardrail chặn thì UI xoá luôn preview/diff thay vì giải thích. User cũng yêu cầu redesign theo hướng industrial.

**Quyết định:**
1. **Outline là mặc định:** `decorateVirtual()` đặt `filled=false`; checkbox *Tô kín vùng (No-Entry)* mặc định tắt; `collectVirtualShapes()` chỉ gửi `filled:true` khi cờ thật sự bật (`s.filled === true`); `shapes_to_virtual()` không còn ép `rectangle` thành filled. UI hiển thị rõ “đường viền” / “tô kín”.
2. **WKT outline:** `VirtualShape.form()` lặp điểm đầu ở cuối open polygon để plugin C++ vẽ đủ cạnh cuối; `parse_form()` bỏ điểm lặp khi đọc lại để editor không sinh handle trùng. Filled vẫn là `POLYGON((), ...)`; open polygon vẫn mang `[THICKNESS:...]`.
3. **Static cleaning đúng tham số:** JS gửi `target_wall_thickness_cm`; thêm input nâng cao cho dày speck, bán kính cô lập, giảm dày tối đa, tường đặc, lấp unknown và free speck. UI hiển thị danh sách component nhiễu kèm lý do giữ/xoá thay vì chỉ báo “0 ô”.
4. **Preserve unknown gốc:** `_to_gray_preserving()` chỉ ghi pixel có class thay đổi; no-op trả **byte-identical** và giữ unknown 147 của map SLAM. `buildPreviewImage()`/`staticSeed()` dùng `grayClass()` theo threshold + mã unknown thật, không hard-code 205.
5. **Guardrail minh bạch:** `/api/clean` trả cả `map_data_b64` (accepted) và `proposed_map_data_b64` (candidate), `report.proposed_diff`; khi bị chặn, UI vẫn vẽ candidate + diff đỏ/xanh/amber/cyan và hiện lý do. `no_guard` bị API từ chối nếu không có `roi_px`; nút override **tính lại** candidate trong ROI rồi mới áp dụng, không dùng candidate full-map đã bị chặn.
6. **Industrial UI:** `pre_nav.css` load sau CSS upstream, dark chrome + canvas sáng, accent cyan/amber, heading sans (không serif italic). Inspector tab hoá **Vẽ / Vùng ảo / Làm sạch / Costmap / Lưu / Help** bằng `buildInspectorTabs()`; canvas có HUD `LOCAL PREVIEW`, legend costmap/diff và z-index tách map/mask/preview/overlay. Không xoá primitive/panel upstream, không CDN/npm/build.
7. **Giới hạn giữ nguyên:** `nav2_params.yaml` hash `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; không restart stack/AMCL/Nav2/SLAM, không gửi goal/`cmd_vel`, không đụng motor/STM32/encoder/IMU/EKF/TF/LiDAR, không SSH/deploy Pi, không ghi đè `~/maps`, không commit/push/reset/clean. Mặc định runtime vẫn `cost_mode=legacy`.

**Verification:** Snapshot source Phase 6 `/home/minhquan/SAS_PRE_NAV_PHASE6_BACKUP/20261201_154442/`. `py_compile` PASS; `node --check pre_nav.js` PASS; targeted SAS/virtual **35 passed**; FULL `pytest -q --ignore=build --ignore=install --ignore=log` **745 passed, 3 skipped** (22.45 s; baseline 741 + 4 test mới). Hash `nav2_params.yaml` vẫn `22bf75ce…64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi sau FULL pytest. `colcon build --symlink-install --packages-select mecanum_robot` và `sha256sum -c SHA256SUMS` + `tools/docs_check.sh --strict` sẽ chạy ở bước cuối. GUI/browser thật, Save All lên `~/maps` thật, Nav2/RViz live **NOT TESTED/BLOCKED** vì user chưa có robot để SSH và phiên này không mở được trình duyệt đồ hoạ.

---

## ADR-096 — Palette costmap tĩnh theo token + virtual band 3 lớp vector (chỉ hiển thị)
**Trạng thái:** ACCEPTED / IMPLEMENTED / **VISUAL ACCEPTED BY USER 2026-12-03** · 2026-12-02 (unit + build + screenshot headless PASS; user xác nhận hiển thị trên `app.py`; Save All/Nav2/RViz live vẫn **NOT TESTED/BLOCKED**)
**Bối cảnh:** Preview costmap của SAS Pre-Nav Editor không đọc được: (A) bảng màu tĩnh cũ dùng `core` teal `[0,170,190]`, gộp bucket `200`/`50` làm mất gradient, free là be `[240,238,230]` chứ không gần trắng, và ảnh RGBA luôn alpha 255 nên che map gốc; (B) vùng ảo bị raster hoá thành cost 254 magenta đặc, rồi `drawShapeOverlay()` tô `style='fill'` đục 100 %, không thấy biên; raster không anti-alias nên band không thể mượt. User đã duyệt spec màu/alpha/band và yêu cầu **không đổi semantics costmap**.

**Quyết định:**
1. **Palette tĩnh (0..255):** `0`→`#FEFEFE`; `254`→`#380C44`; `253`→`C8F0F0`; `1..252` lerp `#EEDCE8` (cost 1) → `#D8B0C8` (cost 252); `255`→unknown `#B0B0A8`. Giá trị byte cost, `inflation_radius`, `cost_scaling_factor`, `footprint`/`robot_radius` và `inflateCosts`/`distanceField` **không đổi**.
2. **Palette virtual:** center `#78F0F0`, mid `#E050E8`, halo `#7048B8`. Band vẽ vector theo mét: cyan = `max(2×thickness_m, 0.06)`; magenta = `max(cyan + 0.04, 0.16)`; violet = `max(cyan + 0.08, 0.22)` (tổng bề rộng, sàn đã duyệt 0.16/0.22 m). Sàn hiển thị `max(band_m/resolution, 2.4/zoom)` map-px. Thứ tự stroke halo → mid → center, `lineJoin/lineCap=round`, polygon `closePath()`.
3. **Fill no-entry:** `filled=true` chỉ tô `rgba(224,80,232,0.36)` **trước** band; outline (mặc định) không tô. Polygon no-entry/WKT/plugin C++ vẫn là 254 như cũ — band chỉ là preview.
4. **Alpha theo mode:** `static` free 0.88 / unknown 0.55 / inflation 0.90 / lethal 1.0; `combined` 0.62 / 0.50 / 0.85 / 1.0; `virtual` free 0, unknown 0.35; `edited` 1.0; `original` tắt canvas. Nhờ vậy map gốc vẫn đọc được dưới lớp preview.
5. **Bỏ raster virtual khỏi render path:** `virtualSeedAndCost()` không còn được gọi khi render (giữ hàm cho test/save); `buildPreviewImage()` chỉ dựng raster static/combined/edited. Band vẽ trong `renderPreview()` bằng `drawVirtualBands()` cùng transform map-px.
6. **Một nguồn token:** file mới `pre_nav_palette.js` (UMD `window.SASPalette` + `module.exports`) chứa token + hàm thuần (`staticCostRgb`, `previewAlpha`, `bandPlan`, `virtualPathSpec`, `layerOrder`). `pre_nav.js` nạp trước, không còn bảng màu legacy; cache preview key thêm `PAL.VERSION` + virtual shape JSON.
7. **Hook overlay thứ 4:** `drawShapeOverlay()` trong `index.html` nhường shape `target==='virtual'` cho `SASPreNav.overlayForVirtual()` — overlay chỉ vẽ ring/handle (và viền mảnh khi ẩn costmap), không tô đặc đè band. Legend lấy màu từ token + 3 dòng band + ghi chú “band là hiển thị; cost plugin vẫn là 254”.

**Hệ quả:** Preview đọc được cả 3 nhóm (free/unknown/obstacle), gradient inflation liên tục, virtual zone có biên rõ và không che map. RViz/dashboard vẫn dùng `costmap_palette.py` ADR-091 (không sửa). Không thêm npm/build/CDN; API vẫn chỉ bind `127.0.0.1`.

**Verification:** `node --check` cả 2 file JS PASS; `pytest src/mecanum_robot/test/test_sas_costmap_palette.py` **24 passed** (A–E, gồm screenshot headless 1280×800 + 1024×768); FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **769 passed, 3 skipped** (baseline 745 + 24 test mới); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `sha256sum -c SHA256SUMS` PASS; `nav2_params.yaml` vẫn `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi. GUI thật + Save All `~/maps` + Nav2/RViz live **NOT TESTED/BLOCKED**; không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean.

**Addendum 2026-12-03 — khóa baseline hiển thị:** User mở `app.py`, bật SAS và xác nhận costmap hiển thị đúng (“những gì tôi muốn hiển thị trên costmap đã thành công”). Đặc tả canonical được ghi tại `docs/SAS_COSTMAP_PREVIEW_SPEC.md`; mọi thay đổi palette/alpha/band sau này phải cập nhật spec + `test_sas_costmap_palette.py`, tăng `SASPalette.VERSION`, cập nhật `SHA256SUMS`/`PATCH_NOTES.md`/ADR/CHANGELOG/STATUS. Không thay bảng SAS bằng LUT RViz ADR-091 hoặc ngược lại. Xác nhận này chỉ cho phần hiển thị; Save All `~/maps`, Nav2/RViz live, lifecycle và KeepoutFilter vẫn **NOT TESTED/BLOCKED**.

---

## ADR-097 — Một pipeline làm sạch SAS; local costmap động chỉ visualization; RViz dùng path/odom thật
**Trạng thái:** ACCEPTED / IMPLEMENTED offline · 2026-12-03 (unit/build PASS; GUI real và Nav2/RViz live **NOT TESTED**)
**Bối cảnh:** SAS Pre-Navigation Editor vẫn để 7 nút clean rời, mỗi nút gọi một op và người dùng phải tự đoán thứ tự; backend đã có `clean_nav2_map_v2` nhưng chưa expose. `clear_outside_walls` chỉ giữ vùng trống lớn nhất nên có thể xoá phòng hợp lệ. RViz mapping/nav2 có display `/local_plan` nhưng MPPI Humble **không phát topic này** (`visualize: false`). Local costmap đã là dữ liệu thật 6×6 m nhưng marker mới chỉ dùng màu cam, cache bỏ qua global/TF và chỉ chạy ở chế độ mesh. Path `/plan` nằm ở `z=0` trong khi map/costmap mesh ở `z>0` nên có thể bị che.

**Quyết định:**
1. **Một action duy nhất** `LÀM SẠCH BẢN ĐỒ` gọi `run_clean_pipeline()` một lần từ map đã commit. Thứ tự: validate → nhiễu → dọn vật đặc nội bộ → lấp unknown có kiểm soát → nối khe → gộp tường đôi ≤ ngưỡng → hiệu chỉnh độ dày → làm mịn → chuẩn hóa hình học → dọn ngoài tường → guardrail. Mỗi bước dùng ngưỡng mét/m² và resolution/origin thật; không hardcode pixel.
2. **Exterior cleanup an toàn:** editor dùng `clear_outside_walls_preserve_regions()` — giữ mọi vùng trống ≥ 0.10 m², giữ tường chạm vùng giữ và tường đủ lớn; chỉ bỏ đốm nhỏ. Hành vi cũ vẫn giữ cho caller cũ qua `safe_exterior=False`.
3. **Preview/Undo:** trả candidate + `pipeline_stages` + stats + diff; UI có `Trước / Sau / Khác biệt`, `Áp dụng`, `Huỷ`, `Hoàn tác` (snapshot 5 mức). Không ghi file; Save All vẫn ghi thư mục mới.
4. **Local costmap động:** chỉ dùng `/local_costmap/costmap` + `/global_costmap/costmap` + TF `map←odom` + `/scan/local` thật. Solid mới `#D83D62`, halo `#E85B83` lấy từ ô inflation local thật quanh seed mới. Static wall đã có trong global bị loại. Cửa sổ hiển thị đủ 6×6 m (tham số `local_view_m` vẫn chỉnh được). Cache gồm global + TF; global đến sau/TF muộn sẽ republish; stale 2.5 s xoá ở cả mesh/grid. Không đổi cost value/inflation/scaling.
5. **RViz path/odom thật:** global planner vẫn `/plan`; MPPI bật `visualize` bằng **launch overlay** (`mppi_visualize`, mặc định true, step 10/5) để giữ nguyên byte `nav2_params.yaml`. Local path dùng `/transformed_global_plan`, trajectory dùng `/trajectories`; không còn `/local_plan`. Odometry dùng `/odom`; trail EKF là `/robot/odom_path`; trail SLAM là `/robot/path`.
6. **Z-order:** `costmap_visualizer` republish path thật thành `/plan_visual` và `/transformed_global_plan_visual`, chỉ nâng `z=0.06`; không đổi pose xy, frame, stamp hay planner. RViz hiển thị topic visual này để không bị map/costmap đục che.
7. **Giới hạn:** không đổi STM32/motor/kinematics/gateway/IMU/EKF/camera/LiDAR/URDF/TF/SLAM/BT/planner/controller/footprint; không overwrite map gốc; không commit/push/reset/clean. `nav2_params.yaml` giữ hash `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`.

**Verification:** `pytest src/mecanum_robot/test src/mecanum_ai/test` **779 passed, 3 skipped**; `colcon build --symlink-install --packages-select mecanum_robot` PASS; `node --check pre_nav.js` PASS; `py_compile` PASS. GUI real, Save All `~/maps` thật, Nav2 lifecycle `active [3]`, `/plan_visual`/`/transformed_global_plan_visual`/`/trajectories` live và dynamic local marking/clearing vẫn **NOT TESTED/BLOCKED** — cần user chạy stack thật.

---

## ADR-098 — SAVE trong SAS ghi map và gửi thẳng sang AMCL + Nav2 (có xác nhận)
**Trạng thái:** ACCEPTED · 2026-12-03
**Bối cảnh:** Nút `Save` upstream của SAS Map Editor gọi `saveProject()` và dùng `a.download` để tải `.sasmap.json` về thư mục Downloads Windows. Trong khi đó `SAVE ALL` đã ghi 8 artifact vào `~/maps/<...>_pre_nav_<timestamp>/` nhưng dashboard Qt không được thông báo, nên mục `Bản đồ (AMCL + Nav2)` chỉ đổi sau khi bấm `Tải lại`.
**Quyết định:**
1. Nút `Save` (và `Ctrl+S`) đổi thành `Lưu & gửi AMCL/Nav2`: gọi `/api/save-all` với `apply_to_amcl_nav2: true`, ghi thư mục mới trong `~/maps`, không tải JSON về Windows.
2. `MapEditorServer` nhận callback optional `on_map_saved`; HTTP thread chỉ phát callback `map.yaml` sang Qt signal `sas_map_saved`, không gọi ROS trực tiếp.
3. Dashboard slot `_on_sas_map_saved()` xác thực map rồi:
   - AMCL/Nav2 đang tắt ⇒ `refresh_saved_maps(path, exact=True)`, chọn đúng map mới, không tự bật node;
   - đang chạy ⇒ hỏi `Chỉ lưu` hoặc `Dừng & nạp map mới`. Chọn nạp sẽ `STOP`, dừng Nav2/AMCL, chọn map mới và bật lại AMCL; **không tự bật Nav2**.
4. `SAVE ALL` còn lại là backup thuần, không tự gửi. `Xuất project (.sasmap.json)` là nút riêng để giữ round-trip upstream.
5. Không overwrite map cũ, không sửa `nav2_params.yaml`, không gửi goal/`cmd_vel`; nếu callback lỗi, map vẫn an toàn trong `~/maps` và UI yêu cầu `Tải lại`.
**Hệ quả:** Một thao tác SAVE đưa map mới vào đúng chỗ AMCL/Nav2; thao tác nguy hiểm (đổi map khi đang chạy) vẫn cần xác nhận. `nav2_params.yaml` giữ hash `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`.

---

## ADR-099 — AI luôn trực, trả lời nhanh hơn và xác minh person trước khi khẳng định
**Trạng thái:** ACCEPTED · 2026-12-03
**Bối cảnh:** Trợ lý `Robot Mecanum` chỉ nghe sau khi bấm micro; mỗi câu hỏi đều gửi ảnh 448×336 (thêm ~1.6 s) và chờ `stream:false`; ASR CPU chỉ dùng 4 thread, endpoint 0.6 s. YOLO11n lấy top-1 class nên ca `person 0.46 / chair 0.42` vẫn bị báo chắc chắn là người; `person` chỉ cần rộng 0.12 m và xác nhận 2/3 khung.
**Quyết định:**
1. Khi `MECANUM_AI=1`, dashboard tự bật assistant + micro một lần (3 lần thử), **không tự chuyển controller sang mode NL**. Nút micro còn lại là mute; `DỪNG KHẨN` tắt AI/mic và huỷ auto-start.
2. Voice node tự lắng nghe nếu `MECANUM_AI=1` và `MECANUM_AI_ALWAYS_LISTEN != 0`; VAD endpoint 0.6 → 0.4 s; ASR CPU mặc định 8 thread (`MECANUM_ASR_THREADS`).
3. Assistant chỉ gửi ảnh camera cho câu hỏi thị giác (`needs_vision`); câu chat/vị trí/trạng thái dùng `/scene` + LiDAR. History còn 2 lượt. Prompt bắt buộc ưu tiên nhãn YOLO đã xác nhận, không khẳng định vật `certain=false`.
4. YOLO: giữ model hiện tại; thêm top-2 class + cờ `ambiguous`; `person` phải có box cao hơn rộng, rộng ≥ 0.25 m, và nếu có cloud depth thì cao ≥ 1.10 m; temporal confirm 3/5 khung; `certain=false` không kích hoạt `person_near`/costmap obstacle.
5. Không đổi `nav2_params.yaml`, controller/planner, motor, TF/EKF, map/costmap. Không gửi audio lên cloud.
**Tham khảo kỹ thuật:** Two-pass Endpoint Detection (arXiv:2401.08916); ChipChat (arXiv:2509.00078); PredGen (arXiv:2506.15556); WhisperKit (arXiv:2507.10860); Part-Based Self-Monitoring for Person Detection (arXiv:2307.04533); sequential-IoU false-positive filtering (DOI 10.1007/s10796-025-10584-4); Deep Learning + Verification (arXiv:1912.12270); Calibration of Human Pose Estimation (arXiv:2311.17105). Các bài này định hướng endpoint/streaming và xác minh detection; code hiện chỉ triển khai phần không phụ thuộc model mới.
**Hệ quả:** AI không cần bấm nút mỗi lần; câu chat thường bớt một lần vision encoder; ca ghế giống người bị hạ thành "có thể" thay vì khẳng định. Đánh đổi: always-on có thể bắt nhầm tiếng nền; mute/DỪNG KHẨN là đường tắt. Chưa đo live.

---

## ADR-100 — Voice-first cho câu trả lời; AI chỉ trả lời khi được hỏi
**Trạng thái:** ACCEPTED · 2026-12-03
**Bối cảnh:** Voice node chỉ đọc khi `/ai/voice/tts=true`; dashboard có thể chưa gửi hoặc TTS chưa preload. `ai_assistant_node` luôn nhét `lidar_text()` + `scene_context()` vào mọi prompt và tự phát câu chào/`say_nav_events`, nên model nhỏ trả lời chat kèm cảnh báo vật cản dù người dùng không hỏi.
**Quyết định:**
1. Voice-first: khi `MECANUM_AI=1`, voice node mặc định `tts_on=true` (tắt bằng `MECANUM_AI_TTS=0`), preload TTS; dashboard gửi `/ai/voice/tts=true` khi bật AI. Chat vẫn hiển thị, nhưng câu trả lời được đọc.
2. Bỏ câu chào tự động khi nạp model; chỉ cập nhật chip `AI · SẴN SÀNG`.
3. Answer-only: chỉ đưa LiDAR/scene vào prompt khi câu hỏi có nhu cầu vật cản/thị giác; chỉ đưa map/pose khi hỏi vị trí/đường đi. Chat thường chỉ có mode + tài liệu dự án liên quan.
4. Prompt cấm tự thêm cảnh báo vật cản/khoảng cách/vị trí/an toàn và cấm tự chào.
5. `say_nav_events` mặc định TẮT (`MECANUM_AI_NAV_ALERTS=0`); chỉ bật có chủ ý.
6. Giữ nguyên model AI, Ollama, `nav2_params.yaml`, controller/planner, costmap.
**Hệ quả:** AI trả lời bằng giọng nói và không tự đọc cảnh báo; muốn nghe cảnh báo Nav2 phải bật env. TTS vẫn phụ thuộc edge-tts/Internet cho giọng HoaiMy; lỗi mạng hiện báo trạng thái, chưa có fallback local.

---

## ADR-101 — Tab AI chỉ còn voice; chọn micro/gain cho WSLg
**Trạng thái:** ACCEPTED · 2026-12-03
**Bối cảnh:** ChatView/ô nhập vẫn hiển thị câu trả lời nên người dùng tưởng AI chỉ chat; voice chưa nghe vì `soundcard.default_microphone()` có thể chọn nhầm hoặc mức micro WSLg quá nhỏ. Đo trên máy: chỉ có `RDP Source`, RMS ~0.005, peak ~0.085 trong 3 s.
**Quyết định:**
1. Xoá ChatView, ô nhập, nút gửi, Telex và toàn bộ lịch sử chat khỏi tab AI. Tab chỉ còn trạng thái nghe, sóng âm, câu vừa nghe, micro/TTS; YOLO + map mirror giữ ở cột phải.
2. `on_ai_reply` chỉ cập nhật chip/trạng thái; câu trả lời vẫn qua `/ai/reply` để voice_node đọc, không vẽ chat.
3. `voice_node` chọn micro theo `MECANUM_MIC_DEVICE` hoặc `MECANUM_MIC_INDEX`, fallback default; thêm `MECANUM_MIC_GAIN` (0.1–20) trước VAD. Lỗi micro phát `/ai/voice/state` để UI hiện.
4. Giữ answer-only + voice-first của ADR-099/100; không đổi model, Nav2, costmap.
**Hệ quả:** Người dùng chỉ nói, không còn chat; nếu micro vẫn không lên, UI chỉ rõ lỗi/mức tín hiệu và có thể đổi thiết bị/gain. Chưa kiểm live việc nghe bằng giọng thật.

---

## ADR-102 — Chẩn đoán micro/VAD/TTS cho AI voice-only
**Trạng thái:** ACCEPTED · 2026-12-03
**Bối cảnh:** Tab AI đã voice-only nhưng robot vẫn không đáp bằng âm thanh. Đo trên máy: chỉ có `RDP Source`, RMS ~0.005, peak ~0.085; VAD cũ `min_rms=0.004`, ratio 3.0 nên ngưỡng có thể cao hơn giọng nói. TTS server tổng hợp OK (~1.08 s) nhưng chưa chứng minh phát loa.
**Quyết định:**
1. `voice_node` thêm `MECANUM_MIC_GAIN` (mặc định 2.0), `MECANUM_VAD_MIN_RMS` (0.0025), `MECANUM_VAD_RATIO` (2.5); vẫn chọn micro bằng `MECANUM_MIC_DEVICE`/`MECANUM_MIC_INDEX`.
2. `/ai/voice/state` phát thêm `rms`, `threshold`, `vad`, `mic`, `gain`; dashboard hiển thị `mic rms/threshold` để biết VAD có mở.
3. TTS preload phát `tts_ready` hoặc `error`; lỗi synth/play hiện rõ. `on_ai_reply` không còn khẳng định “đã trả lời bằng giọng nói” trước khi voice node báo `speaking`.
4. Không đổi model AI/Nav2/costmap. Không fallback TTS local trong bước này.
5. Chẩn đoán thêm: UI hiện detail khi `ignored` (Silero), `tts_ready`, `error`; có `MECANUM_MIN_SPEECH_RATIO` (mặc định 0.3) và `MECANUM_SKIP_SILERO=1` để thử bỏ cổng Silero khi cần xác định lỗi ASR.
**Hệ quả:** Có thể xác định lỗi ở mic, VAD, ASR hay TTS bằng trạng thái UI. Cần khởi động lại app và nói thử; nếu mic vẫn thấp, tăng `MECANUM_MIC_GAIN`.

---

## ADR-103 — Assistant tự bật khi AI=1; log rõ VAD/ASR/TTS
**Trạng thái:** ACCEPTED · 2026-12-03
**Bối cảnh:** App chạy với `MECANUM_AI=1`, voice node báo “đang nghe” nhưng log `ai_assistant` chỉ ghi “chờ nút AI”; nếu dashboard không gửi `/ai/enabled=true`, AI trả `"off"` và voice node không đọc status `off` nên người dùng chỉ thấy “đang nghe”.
**Quyết định:**
1. `AiAssistantNode` tự bật + nạp model khi `MECANUM_AI=1` và `MECANUM_AI_ALWAYS_LISTEN != 0`; nếu nhận request khi chưa bật thì tự bật lại (trừ khi người dùng đã tắt bằng `/ai/enabled=false`/DỪNG KHẨN).
2. Thêm log terminal cho: AI request/reply, VAD mở/đóng + rms/threshold/gain/mic, Silero %, ASR text/bị lọc/lỗi, TTS nhận câu/synth/play.
3. Giữ nguyên model, Nav2/costmap; không đổi hành vi answer-only/voice-only.
**Hệ quả:** Khi app chạy, terminal sẽ chỉ rõ pipeline dừng ở đâu. Nếu AI vẫn không trả lời, xem dòng `AI reply`/`ASR`/`TTS` thay vì chỉ nhìn “đang nghe”.

---

## ADR-104 — Chống ồn cho voice: Silero strict, band-pass, ASR confidence, chặn echo TTS
**Trạng thái:** ACCEPTED · 2026-12-03
**Bối cảnh:** Log thật với `MECANUM_SKIP_SILERO=1`, gain 4 cho thấy tiếng ồn phòng được ASR “bịa” thành câu dài (“từng ngày tôi lại mệt mỏi…”, “con gà ghé…”). TTS synth xong nhưng vài giây sau mới phát; trong khoảng đó VAD vẫn mở và ASR xử lý tiếng ồn/echo.
**Quyết định:**
1. Silero là cổng bắt buộc khi vận hành; `MECANUM_SKIP_SILERO=1` chỉ để chẩn đoán, không dùng bình thường. Ngưỡng mặc định `MIN_SPEECH_RATIO=0.45`.
2. Thêm `voice_audio.preprocess_audio()`: band-pass 80–7000 Hz + notch 50/60 Hz trước Silero/ASR; không thêm model/dependency.
3. ASR: beam mặc định 3, `initial_prompt` từ vựng robot, `no_speech_threshold=0.5`, `log_prob_threshold=-0.8`, bỏ timestamp; `accept_transcript` siết nsp ≤ 0.4, avg_logprob ≥ -0.8.
4. Chặn ASR trong toàn bộ thời gian TTS synth+play; đặt `speaking_until` trước synth, xả `audio_q`, tránh echo loa.
5. Gain mặc định 2.0; VAD min RMS 0.004; giữ `MECANUM_MIC_GAIN`/`MECANUM_VAD_*` để tune.
**Hệ quả:** Ít nhận nhầm tiếng ồn hơn; có thể bỏ sót câu quá nhỏ. Log `Silero`, `ASR bị lọc`, `Bỏ đoạn ASR vì TTS` giúp chỉnh. Chưa đo live với phòng ồn thật.

---

## ADR-105 — Trả lời xã giao tức thời; ASR chặt hơn trong phòng ồn
**Trạng thái:** ACCEPTED · 2026-12-03
**Bối cảnh:** Log thật cho thấy ASR nhận tiếng ồn/giọng nền thành câu dài hoặc lặp (“sữa chua…”, “xỉn dào xỉn dào…”); câu “xin chào” có thể bị gửi vào LLM và trả lời máy móc. Silero 100% không đủ phân biệt giọng người dùng với TV/người xung quanh.
**Quyết định:**
1. Thêm `fast_reply()` cho xã giao ngắn (xin chào, bạn là ai, cảm ơn, tạm biệt): trả lời ngay, không gọi LLM/cảm biến, không kèm cảnh báo.
2. `voice_audio.preprocess_audio()` thêm spectral gate mềm (20th percentile noise) sau band-pass/notch; ASR nhận tín hiệu sạch hơn.
3. ASR beam 5, `compression_ratio_threshold=2.0`, `temperature=0`, `no_speech_threshold=0.5`, `log_prob_threshold=-0.6`, initial prompt có xã giao.
4. `accept_transcript` siết `nsp≤0.4`, `avg_logprob≥-0.6`, loại câu lặp từ và câu dài không có từ khoá robot.
5. Không bật `MECANUM_SKIP_SILERO` khi vận hành; gain mặc định 2.0.
**Hệ quả:** “Xin chào” có câu trả lời tự nhiên ngay; tiếng ồn ít vào LLM hơn. Nếu phòng có TV/người nói nền, vẫn nên dùng micro gần miệng hoặc wake word/push-to-talk (chưa thêm mặc định).

---

## ADR-106 — Chat tự nhiên tách khỏi action; sửa phủ định cảm biến
**Trạng thái:** ACCEPTED · 2026-12-03
**Bối cảnh:** Câu chat có chữ "phía trước" trong cụm phủ định (“không phải hỏi vật cản phía trước”) bị `needs_obstacle_context` hiểu là hỏi vật cản; `needs_vision` coi "cái gì" là thị giác; mọi câu bị ép JSON nên AI trả lời như báo cáo robot.
**Quyết định:**
1. Thêm `needs_action`; câu không phải action/không cần cảm biến đi đường **chat tự nhiên**: `CHAT_SYSTEM_PROMPT`, không JSON, không LiDAR/map.
2. `_is_negated_sensor_question` chặn “không hỏi/đâu phải/không cần/đang nói chuyện…” trước khi bật context.
3. `needs_vision` bỏ “cái gì” trần; chỉ giữ từ ngữ thị giác thật.
4. `needs_fusion_context` cho câu về 3D/calibration; AI đọc `/camera/depth_3d/status` qua `fusion_quality`.
5. Action/obstacle/map vẫn dùng JSON nhưng chỉ nạp đúng nguồn; chat thường không có mode/cảm biến.
**Hệ quả:** “Xin chào”, “tôi đang nói chuyện với bạn” không bị chèn LiDAR; “phía trước có gì” mới có cảm biến. Chưa đo chất lượng hội thoại live.

---

## ADR-107 — AI đọc chất lượng fusion 3D, không đọc raw cloud
**Trạng thái:** ACCEPTED · 2026-12-03
**Bối cảnh:** Dự án fusion camera+LiDAR tạo `/camera/points_3d`; AI cần giúp chẩn đoán nhưng raw point cloud/grid không phù hợp prompt và không được gửi cloud.
**Quyết định:**
1. Thêm `fusion_quality.py` tóm tắt `/camera/depth_3d/status`: points/anchors/inliers/RMS/pair_delta/frame_age/leveling.
2. AI chỉ đưa tóm tắt này vào prompt khi hỏi 3D/fusion/calibration.
3. Không tự sửa calibration/extrinsics; chỉ cảnh báo. Không gửi raw cloud/ảnh/map lên Internet.
4. Navigation vẫn dùng pipeline tất định; AI không lái motor.
**Hệ quả:** AI có thể trả lời “3D đang tốt/lệch vì…”, nhưng mọi thay đổi calibration vẫn do người dùng xác nhận.

---

## ADR-108 — Trả lời vật cản theo mode bằng camera/YOLO + LiDAR; sửa QoS fusion
**Trạng thái:** ACCEPTED · 2026-12-03
**Bối cảnh:** Log cho thấy AI nhận câu hỏi khoảng cách nhưng trả lời vị trí cũ; `/camera/depth_3d/status` bị QoS incompatible nên AI không đọc được fusion. Camera chỉ nhìn phía trước; LiDAR 360° biết có vật/khoảng cách nhưng không biết tên/hình dạng.
**Quyết định:**
1. `/camera/depth_3d/status` subscribe BEST_EFFORT (đúng publisher).
2. Thêm `nav_state()` NAV2/FREE/STOP/UNKNOWN và `sensor_answer()` trả lời trực tiếp từ `/scene` + LiDAR, không gọi LLM cho câu vật cản/khoảng cách.
3. Camera/YOLO chỉ gán nhãn phía trước; LiDAR chỉ báo hiện diện/hướng/khoảng cách, không bịa tên/hình dạng. Vật ngoài camera chỉ nói “vật không rõ loại”.
4. Prefix câu trả lời theo mode: “đang chạy Nav2”, “đang ở chế độ tự do”, “đang dừng”.
5. Vẫn không tự cảnh báo; chỉ trả lời khi hỏi. Không dùng LLM/history vị trí cho câu vật cản.
**Hệ quả:** AI trả lời khoảng cách/vật cản đúng nguồn hơn; fusion status đến được AI. Chưa đo live với vật thật ngoài camera.

---

## ADR-109 — TTS warm + không gọi tên vật YOLO chưa chắc
**Trạng thái:** ACCEPTED · 2026-12-03
**Bối cảnh:** Log thật cho thấy TTS synth xong nhưng phát trễ vài giây; YOLO uncertain vẫn bị gọi tên (“có thể là người”) nên người dùng thấy AI đoán bừa.
**Quyết định:**
1. `preload_tts()` warm một lần: start tts_server, start WindowsPlayer, synth sẵn “Xin chào.” để cache.
2. `sensor_answer()`: nếu `certain=false`, không dùng `label_vi`; trả “vật chưa xác nhận loại” + khoảng cách từ LiDAR/depth.
3. Giữ nguyên AI không gửi cmd_vel, không đọc raw cloud/ảnh lên Internet.
**Hệ quả:** Câu đầu có thể phát nhanh hơn; AI không gọi tên vật khi YOLO chưa chắc. Chưa đo live.

---

## ADR-110 — YOLO là nguồn nhãn phía trước; status thô phân biệt “không thấy” với “bị lọc”
**Trạng thái:** ACCEPTED · 2026-12-04
**Bối cảnh:** Log thật: người dùng hỏi “nhìn vào khung ảnh camera và cho biết phía trước có gì”; AI trả lời “Camera/YOLO chưa gọi được tên vật, nhưng LiDAR thấy vật cách 1.17 m”. YOLO đã nạp model và có thể đã detection, nhưng `sensor_answer()` cũ chỉ nhận object khi có `x_m > 0`, còn AI chưa subscribe `/scene/status` để biết `raw_detections`. Vì vậy “bị lọc/thiếu 3D” bị nói thành “YOLO không thấy” — sai nguồn.
**Quyết định:**
1. Vai trò nguồn: camera + YOLO là nguồn **nhãn vật phía trước duy nhất**; LiDAR 360° chỉ cho hiện diện/hướng/khoảng cách, không cho tên/hình dạng. Mọi box YOLO trong `/scene` đều là vật phía trước (camera chỉ nhìn tới trước).
2. `scene_perception` phát `raw_detections` trong `/scene` và `/scene/status`; ảnh bị bỏ (tối/nhòe) trả `raw_detections=0`, `objects=0`. AI subscribe `/scene/status` BEST_EFFORT và log khi `raw`/`error` đổi.
3. `sensor_answer()` không lọc object theo `x_m/y_m` nữa. Có nhãn YOLO nhưng thiếu `distance_m` ⇒ vẫn nói “Camera/YOLO thấy <nhãn>”, chỉ nói “chưa có khoảng cách 3D”. Nếu chỉ có LiDAR trong khung, được nêu số mét nhưng phải nói “chưa chắc cùng một vật”.
4. `raw_detections=0` mới được nói “không phát hiện vật nào”; `raw_detections>0` + `objects=0` là “có detection nhưng chưa qua lọc/xác nhận”. `certain=false` vẫn không gọi tên.
5. Câu hỏi “camera/YOLO thấy gì” đi đường tất định (`sensor_answer`), không để LLM đoán; câu kỹ thuật “camera của bạn là gì” vẫn là chat/tài liệu. Prompt JSON thêm quy tắc này.
6. Thêm tuỳ chọn `MECANUM_WAKE_WORD` (mặc định rỗng = nói trực tiếp như cũ), so khớp bỏ dấu/hoa thường, để giảm giọng nền/TV khi phòng ồn.
7. Không đổi model, Nav2/costmap/controller/planner, motor/STM32, TF/EKF, URDF; không gửi ảnh/LiDAR/map lên Internet.
**Hệ quả / verification:** `pytest src/mecanum_robot/test src/mecanum_ai/test` **806 passed, 3 skipped**; build `mecanum_robot` + `mecanum_ai` **2 packages finished**; targeted AI/sensor/UI/voice PASS. `nav2_params.yaml` vẫn `22bf75ce…64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi. Camera/YOLO live với vật thật, raw status trên robot và wake word bằng giọng thật **NOT TESTED**.

---

## ADR-111 — Hiệu chỉnh YOLO theo tầng; tách ngưỡng nhãn AI và vật cản Nav2
**Trạng thái:** ACCEPTED · 2026-12-04
**Bối cảnh:** Log thật sau ADR-110 có `raw=1–2`, `objects=0`, YOLO `model_ms=25–38`, `frame_age≈0.05 s`. YOLO không chậm; detection rơi ở `prefilter` (score/lớp/box) hoặc `TemporalConfirm 3/5`. Status cũ chỉ có raw/objects nên không biết rơi ở đâu. `detect.conf=0.35` thấp hơn `filter.conf_default=0.40`; `FilterConfig` default 2/3 lệch YAML 3/5. Hạ threshold bừa có thể làm Nav2 thấy vật cản giả.
**Quyết định:**
1. Giữ YOLO11n làm model mặc định; không fine-tune, không đổi YOLOE trong build này.
2. Thêm chẩn đoán từng tầng: `prefilter_detections`, `confirmed_detections`, `certain_objects`, `filter_reasons`, `best_raw`, `pending_confirmation` trong `/scene` + `/scene/status`; log AI có raw/pre/confirm/best.
3. `filter_reason` + `prefilter_with_reason` phân biệt `outdoor_class`, `low_score`, `tiny_box`; `TemporalConfirm.update_with_debug` báo `seen/needed`.
4. Baseline test: `detect.conf=0.20`; `conf_person=0.40`, `conf_small=0.45`, `conf_default=0.32`, `min_box_px=20`, `confirm_hits/window=2/3`, `match_iou=0.20`.
5. Tách ngưỡng an toàn: `/scene/obstacles` + `person_near` chỉ dùng vật `certain` và score ≥ `obstacle_min_score=0.45`; AI vẫn có thể thấy nhãn mềm hơn nhưng không gọi tên `certain=false`.
6. Đồng bộ `FilterConfig` default với YAML để unit test đại diện runtime.
7. Thêm `scripts/capture_yolo_dataset.py` (snapshot + meta sequence) và `scripts/eval_yolo_params.py` (cache theo IoU, sweep offline, CSV/JSON/Markdown). Không gửi ảnh ra ngoài; không sửa runtime config.
8. YOLOE11s indoor chỉ là Build 2/opt-in nếu coverage chứng minh vật mục tiêu ngoài COCO; không trộn hai model.
**Hệ quả / verification:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **809 passed, 3 skipped**; `colcon build --symlink-install --packages-select mecanum_robot mecanum_ai` **2 packages finished**; `py_compile` 2 script PASS; capture 2 snapshot + eval smoke PASS. Live `--no-ai`: `/scene/status` `raw=1 pre=1 confirm=1 objects=1 best=clock:0.604`, `model_ms=26.2`, `image_quality=tốt`; đã `--stop`, không gửi cmd_vel/Nav2. `nav2_params.yaml` `22bf75ce…64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi. Sweep dataset vật thật, FP/phút, YOLOE A/B, AI/Nav2 live sau tune **NOT TESTED**.

---

## ADR-112 — Speaker verification local: chỉ nhận giọng đã đăng ký
**Trạng thái:** ACCEPTED · 2026-12-04
**Bối cảnh:** Log thật cho thấy Silero phát hiện đúng “có tiếng người” (66–79%) nhưng ASR nhận câu vô nghĩa từ TV/người nền. VAD/gain không phân biệt người nói; wake word dạng text cũng không chặn được người khác.
**Quyết định:**
1. Thêm `voice_speaker.py` dùng speaker embedding ONNX local (sherpa-onnx CPU, model CAM++ 192 chiều, 27 MB). Không gửi audio/embedding ra Internet.
2. Profile `~/.config/mecanum_robot/speaker_profile.npz` chỉ lưu embedding + mean + metadata, quyền `0600`; không lưu audio thô. Cần đăng ký 6+ câu cùng micro.
3. `voice_node`: `MECANUM_SPEAKER_ID=auto|1|0` (auto bật khi có profile), `MECANUM_SPEAKER_THRESHOLD` (mặc định 0.72), `MECANUM_SPEAKER_MIN_S` (0.8). Kiểm tra speaker sau Silero, trước ASR; sai giọng thì bỏ, không gửi `/ai/request`.
4. Câu ngắn dưới `min_s` chưa đủ embedding: vẫn cho ASR nhưng chỉ chấp nhận nếu là lệnh dừng (an toàn); lệnh khác bị bỏ.
5. Lỗi/thiếu model/profile ⇒ fallback tắt, ghi warning, không làm chết voice. `MECANUM_SPEAKER_ID=0` là kill switch.
6. Script `enroll_speaker.py` (micro/WAV), `capture_voice_dataset.py` (audio môi trường + meta), `eval_voice_params.py` (VAD/Silero/speaker score, CSV/JSON/Markdown) để chọn threshold bằng FAR/FRR, không đoán.
7. `install_voice.sh` cài `sherpa-onnx==1.13.8` + model; `run_robot.sh` báo voiceprint; dashboard hiện `speaker ON/OFF` + `giọng chủ <score>`.
**Hệ quả / verification:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **813 passed, 4 skipped**; build 2 package PASS; model smoke `dim=192` PASS; voice node live với profile test báo `BỎ giọng lạ score=0.341 < 0.500`, dừng sạch. `nav2_params.yaml` `22bf75ce…64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi. Đăng ký giọng thật, FAR/FRR, TV/người khác live, threshold tối ưu và headset **NOT TESTED**.

---

## ADR-113 — Đăng ký giọng có hướng dẫn, test nhanh và chọn ngưỡng từ đo thật
**Trạng thái:** ACCEPTED · 2026-12-04
**Bối cảnh:** `enroll_speaker.py --seconds 40` cắt VAD thành 4 đoạn ~10 s (giọng nền làm VAD không ngắt) ⇒ "chỉ có 4 câu, cần ≥ 6"; người dùng không có cách thử giọng độc lập với robot/AI.
**Quyết định:**
1. `voice_record.py` tách phần thu/cắt im lặng/thống kê dùng chung cho các script.
2. `enroll_speaker.py --guided`: từng câu một — in câu mẫu, người dùng nhấn Enter, ghi đúng `--sample-seconds`, tự cắt im lặng, đo RMS/tỉ lệ tiếng, bỏ mẫu quá nhỏ và yêu cầu nói lại tối đa `--max-tries`. Yêu cầu ≥ 6 mẫu hợp lệ.
3. `test_speaker.py`: ghi 1 câu → in `score` + CHẤP NHẬN/TỪ CHỐI; `--repeat N` để lấy độ ổn định; `--wav` để đo file; không gọi AI, không TTS, không điều khiển robot.
4. `measure_noise_floor.py`: đo nhiễu nền phòng và score của nhiễu nền so với profile nền ⇒ biết sàn nhiễu của phòng.
5. `calibrate_speaker.py`: đo nhiễu nền + giọng người khác (micro hoặc WAV) ⇒ ngưỡng đề xuất = max(score mẫu "không phải mình") + `--margin` (mặc định 0.07); `--save` ghi ngưỡng vào profile.
6. `voice_speaker.profile_threshold()/set_profile_threshold()`: ngưỡng đã calibration nằm trong profile ⇒ `voice_node` tự dùng; biến `MECANUM_SPEAKER_THRESHOLD` vẫn ưu tiên cao hơn.
7. Không đổi ADR-112 (vẫn chặn trước ASR, câu ngắn chỉ cho lệnh dừng, fallback tắt an toàn); không sửa Nav2/motor/TF.
**Hệ quả / verification:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **824 passed, 4 skipped**; build 2 package PASS. Live micro thật (RDP Source): `enroll --guided` 3/3 mẫu OK (consistency mean 0.858 / min 0.841); `measure_noise_floor` (5/5) cho score nhiễu nền mean 0.728 / max 0.772; `calibrate --noise 4 --save` ⇒ ngưỡng 0.85 lưu vào profile; `voice_node` log `Speaker ID: BẬT | threshold=0.85 | dim=192`. `nav2_params.yaml` `22bf75ce…64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi. Đăng ký GIỌNG THẬT, FAR/FRR và ngưỡng cuối **NOT TESTED**.

---

## ADR-114 — Static Costmap Preview padding ngoài biên map (display-only)
**Trạng thái:** ACCEPTED · 2026-12-04
**Bối cảnh:** Tường/obstacle sát biên PGM bị thiếu band cyan/hồng ở phía ngoài. `buildPreviewImage` tạo canvas đúng `W×H`, `distanceField`/`staticSeed` chỉ có ô trong PGM, `drawImage` chỉ vẽ `W×H`; canvas `#canvas-pre-nav` không cắt (chỉ `canvas-area` overflow theo viewport). Vì vậy external inflation không được tính, không phải bị CSS che.
**Quyết định:**
1. Chỉ mở rộng **raster preview** static/combined thêm `pad = ceil(static inflation_radius / map_resolution) + 2` ô mỗi phía; virtual/edited/original/dynamic giữ nguyên W×H.
2. Seed gốc đặt tại offset `(pad,pad)`; padding ngoài **không seed**, không tự biến biên ảnh thành vật cản. Distance transform + inflation cost tính trên grid `Wp×Hp`.
3. Ô padding chỉ vẽ màu inflation nếu cost > 0; cost 0 → alpha 0 (trong suốt), nền ngoài map vẫn đọc được. Ô unknown/free/obstacle gốc giữ nguyên logic/palette.
4. `drawImage` dùng offset `(-pad,-top)`; cache key thêm resolution/pad; `autoFit` cộng padding khi costmap bật nhưng **không đổi** transform map px ↔ world.
5. An toàn: `PREVIEW_MAX_PAD_CELLS=256`, `PREVIEW_MAX_PIXELS=32M`, fallback W×H nếu padding lỗi, kill switch `PN.previewPaddingEnabled=false`.
6. Không đổi palette/alpha, Virtual Layer/Polygon, PGM/YAML, `state.map`, `basePayload`, Nav2/controller; padding không được lưu/publish.
7. Thêm `PAL.previewPaddingCells()`; test headless synthetic wall 4 biên + unknown + map sum.
**Hệ quả / verification:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **828 passed, 4 skipped**; `test_sas_costmap_palette.py` **28 passed** gồm headless synthetic padding; `node --check` PASS; `sha256sum -c SHA256SUMS` PASS. `nav2_params.yaml` `22bf75ce…64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac`. GUI browser thật/zoom-pan bằng mắt và Nav2 runtime **NOT TESTED**.

---

## ADR-115 — Nhớ map SAS vừa lưu; tách con trỏ editor khỏi runtime map
**Trạng thái:** ACCEPTED · 2026-12-04
**Bối cảnh:** Map đã chỉnh sửa vẫn tồn tại (`..._pre_nav_20261203_030612/map.yaml`, PGM khác bản gốc), nhưng `virtual_layer_meta.json` vẫn trỏ map cũ. `_preferred_saved_map_path()` đọc meta cũ ⇒ app restart chọn map gốc; `SAVE ALL` backup không callback dashboard nên càng dễ mở lại map cũ. Save không mất dữ liệu; lỗi là chọn map ưu tiên.
**Quyết định:**
1. Thêm `~/.config/mecanum_robot/sas_last_saved.json` (ADR-115) làm con trỏ map SAS lưu gần nhất; ghi atomic, giữ key lạ, quyền 0600.
2. `/api/save-all` ghi con trỏ sau khi 8 artifact ghi xong, kể cả `SAVE ALL` backup; lỗi ghi con trỏ chỉ warning, không làm fail save.
3. `virtual_layer_meta.json` vẫn là runtime AMCL/Nav2. Chỉ `Lưu & gửi` khi không active hoặc “Dừng & nạp map mới” mới `publish_forms()` cập nhật runtime; “Chỉ lưu”/backup không đổi runtime.
4. `_preferred_saved_map_path()` thứ tự: last-saved → runtime meta → migration `pre_nav` mới nhất có `map_manifest.json` → normalized_4x. Migration cứu map Dec 3 hiện có.
5. `_on_sas_map_saved`: không active → publish forms/profile + `refresh_saved_maps(path, exact=True)`; active “Chỉ lưu” → chỉ `_refresh_sas_combo`; “Dừng & nạp” → STOP/dừng Nav2-AMCL → publish forms/profile → chọn exact → bật lại AMCL nếu trước đó chạy.
6. `open_sas_map_editor(map_path=None)` dùng `_selected_sas_map()` hoặc `_preferred_saved_map_path()`, không mở rỗng/map cũ.
7. Không đổi PGM/YAML đã lưu, `nav2_params.yaml`, Virtual Layer plugin, planner/controller. Thư mục save vẫn new-directory-only.
**Hệ quả / verification:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **832 passed, 4 skipped**; targeted `test_sas_map_editor.py`, `test_sas_map_editor_ui.py`, `test_virtual_wkt_runtime_compat.py`, `test_sas_pre_nav.py` **35 passed**; build 2 package PASS. `_preferred_saved_map_path()` thực tế trả `~/maps/map3_map_normalized_4x_pre_nav_20261203_030612/map.yaml`; `virtual_layer_meta.json` vẫn `b4381c1f…fd2`, forms `a00774c5…0ac`, `nav2_params` `22bf75ce…64770`; không tạo `sas_last_saved.json` thật trong test. GUI restart và hộp thoại “Chỉ lưu/Dừng & nạp” live **NOT TESTED**.

---

## ADR-116 — Costmap RViz không hiện: retry lifecycle + trạng thái `show_pending`
**Trạng thái:** ACCEPTED · 2026-12-04
**Bối cảnh:** Map SAS mới đã được `map_server` nạp (`DoAn_map_normalized_4x_pre_nav_20261204_161439`), AMCL active, nhưng log cho thấy `controller_server`/costmap lifecycle kẹt inactive. `costmap_visualizer` chỉ vẽ từ `/global_costmap/costmap` và `/local_costmap/costmap`; không có dữ liệu mới thì nó xoá layer. Nút “Bật costmap trong RViz” chỉ đổi cờ hiển thị, không tạo costmap. `laptop_controller` lại phát `show` ngay, khiến dashboard tưởng đã hiện.
**Quyết định:**
1. Dashboard retry lifecycle recovery cho navigation ở 6/15/30/45/60 s; recovery idempotent, không restart tiến trình, không gửi goal.
2. `laptop_controller` khi nhận `show`: nếu global/local costmap còn mới → `show`; nếu chưa có → `show_pending`, vẫn giữ cờ để layer hiện khi dữ liệu tới. Khi costmap tới, phát `show`.
3. `costmap_visualizer` hiểu `show`/`show_pending`, log cảnh báo một lần nếu chưa có layer costmap mới, reset cảnh báo khi có dữ liệu.
4. Không đổi `nav2_params.yaml`, controller/planner/costmap runtime, map/PGM, màu costmap. Không tạo costmap giả.
**Hệ quả / verification:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **832 passed, 4 skipped**; targeted lifecycle/ros bridge **14 passed**; build 2 package PASS. `nav2_params` `22bf75ce…64770`; map đã lưu giữ nguyên. `virtual_layer_meta.json`/forms hiện trỏ map user lưu `DoAn_map_normalized_4x_pre_nav_20261204_161439` (16:14:39) — thay đổi hợp lệ do save/load, không phải test. Chưa xác minh live: Nav2 active sau retry, costmap hiện trong RViz **NOT TESTED**; nếu vẫn inactive cần log lifecycle/DDS.
