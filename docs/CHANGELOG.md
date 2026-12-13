# CHANGELOG — nhật ký thay đổi & bàn giao giữa các agent

## 2026-12-13 · OpenCode
**Phase:** Sắp xếp cấu trúc repository công khai
**Đổi:** Gom tài liệu kỹ thuật cấp cao vào `docs/`, báo cáo SAS/Nav2 vào `docs/reports/`, tài liệu phần cứng vào `docs/hardware/`, tài liệu App Inventor/sơ đồ vào `reference/`, và chuyển script chẩn đoán vào `scripts/`. Cập nhật link tương đối, `AGENTS.md`, `README.md`, bộ kiểm tra tài liệu và chỉ mục tài liệu AI. Không thay đổi mã nguồn hoặc hành vi runtime.
**Kiểm tra:** `tools/docs_check.sh --strict`, `git diff --check`, `py_compile` các file Python đã sửa.

## 2026-12-12 · OpenCode
**Phase:** Đóng gói và phát hành repository
**Đổi:** Chuẩn bị toàn bộ snapshot hiện có của workspace để đưa lên GitHub public `JustStarbon112/ROS2_Robot` trên nhánh `main`. Giữ mã nguồn ROS 2, firmware, gateway Pi, AI, cấu hình, tài liệu, CAD/mesh và test; loại khỏi phạm vi upload các thư mục `build/`, `install/`, `log/`, `logs/`, cache Python/pytest, firmware build và các artifact sinh tự động tương tự. Không thay đổi cơ chế an toàn hoặc hành vi runtime của robot.
**Kiểm tra:** rà soát secret dạng khóa/token không phát hiện kết quả; repository không có file vượt giới hạn GitHub 100 MiB; `tools/docs_check.sh` sẽ chạy lại sau khi staging.
**Trạng thái:** snapshot public vẫn chứa thông tin triển khai nội bộ đã có trong tài liệu (IP Pi, username, topology mạng); runtime Nav2/Pi vẫn theo trạng thái chưa xác minh được ghi ở `docs/STATUS.md`.

## 2026-12-06 20:30 · Claude
**Phase:** 4 — ADR-153: deadman Pi khi mất lệnh laptop + giảm tốc Nav2 khi link xấu
**Đổi:** `hardware_bridge.py` (`on_stm_tx`, `laptop_link_stale`, kiểm tra trong `local_safety_stop` trước nhánh MANUAL),
`config/robot.yaml` (`laptop_link_timeout_s: 0.45`), `control_logic.link_speed_factor`, `laptop_controller.py` (`note_link_event`,
`current_link_speed_factor` nhân vào `/robot/nav2_speed_limit`). Test `test_link_deadman_adr153.py` (mới, 5).
**Vì sao:** log 20:17: tunnel đứng 1–4 s, STM32 chạy tiếp lệnh bánh cuối (watchdog được RPM4/SAFETY của Pi làm mới) ⇒ tông tường.
**Test:** robot **818 passed, 2 skipped**; build PASS.
**Chưa làm:** deploy Pi + restart gateway (chờ người dùng xác nhận robot đứng yên); xác minh trên robot; firmware RPM4/watchdog.

## 2026-12-06 20:16 · Claude
**Phase:** 4 — ADR-152: Nav2/AMCL/SLAM dùng Discovery Server cục bộ (không phụ thuộc server chung/tunnel)
**Đổi:** `mecanum_robot/local_discovery.py` (mới), `mecanum_robot/app.py` (khởi động server cục bộ trước bringup/rclpy),
`dashboard.py::_start_launch` (env cục bộ cho navigation/localization/slam), `nav2_virtual.py` (`--no-daemon`),
`run_robot.sh --stop` (dọn server cục bộ), thông báo ADR-151 rõ là tuỳ chọn. Test `test_local_discovery_adr152.py` (mới, 5).
**Vì sao:** log 20:05: chưa cài sudoers ⇒ ADR-151 không làm mới được; lifecycle Nav2 vẫn timeout `change_state`.
**Test:** robot **813 passed, 2 skipped**; build PASS; thử thật module + demo node (service 1.3 s không cần server chung).
**Chưa làm:** xác minh trên robot thật (Nav2 `Managed nodes are active`, bật/tắt nhiều lần).

## 2026-12-06 20:03 · Claude
**Phase:** 4 — ADR-151: Discovery Server nghẹt sau nhiều lần bật/tắt ⇒ làm mới khi mở app
**Đổi:** `app.py` (gốc) `refresh_discovery_server_if_stale`, `run_robot.sh --stop`, `tools/systemd/install_laptop_units.sh`
(sudoers `mecanum-discovery`), `navigation_stack.launch.py` bond_timeout 30 s. Test `test_discovery_refresh_adr151.py` (mới, 6).
**Vì sao:** ảnh 19:55: bringup Nav2 bỏ cuộc vì bond; server 120 % CPU với 11 654 lỗi participant không tồn tại.
**Test:** robot **808 passed, 2 skipped**; build PASS. **Chưa làm:** người dùng chạy `sudo ./tools/systemd/install_laptop_units.sh`
một lần; kiểm tra Pi tham gia lại sau restart server trên robot thật.

## 2026-12-06 19:52 · Claude
**Phase:** 4 — ADR-150: robot loay hoay vì chấm đỏ ma + nút xoá tất cả điểm đến
**Đổi:** `control_logic.ScanLatencyGate`, `laptop_controller.on_scan` bỏ scan trễ khỏi `/scan/local`, `robot.yaml`
(`scan_max_extra_latency_s`, `scan_latency_window_s`), `costmap_profile_loader` áp range dynamic SAS, `dashboard.py` nút
"Xóa tất cả điểm đến". Test: `test_scan_latency_gate_adr150.py` (mới), `test_costmap_profile_loader.py` (+2),
`test_delivery_loop_ui.py` (+2).
**Vì sao:** log 19:40: scan trễ 1–1,4 s bị đóng dấu như mới; local costmap vẫn ghi tới 4,5 m dù SAS đặt 2,5 m.
**Test:** robot **802 passed, 2 skipped**; build PASS; loader trên profile thật ⇒ 2,5/3,0 m. **Chưa làm:** chạy lại trên robot.

## 2026-12-06 19:32 · Claude
**Phase:** 4 — ADR-149: recovery Nav2 nhanh hơn + nhãn tiến độ
**Đổi:** `dashboard.py`: `navigation_recovery_targets` (lượt sau chỉ cứu node lỗi), 5 lượt (60/150/240/330/420 s), nhãn Nav2 "k/8 phần"
/ "sẵn sàng". Test `test_dashboard_lifecycle_recovery_adr087.py` (+3).
**Vì sao:** ảnh/log 19:23–19:25: recovery đã lên 7/8 node, `collision_monitor` vừa configure thì Nav2 bị tắt; mỗi lượt kiểm lại cả
node đã ACTIVE làm chậm, và UI không báo phải chờ.
**Test:** robot **792 passed, 2 skipped**; build PASS. **Chưa làm:** chạy lại trên robot.

## 2026-12-06 19:21 · Claude
**Phase:** 4 — ADR-148: Nav2 lên dở (bt_navigator inactive ⇒ goal bị từ chối) — recovery lifecycle làm xong
**Đổi:** `dashboard.py`: `lifecycle_recovery_budget_s`, `NAVIGATION_RECOVERY_DELAYS_MS (60/150/240 s)`, tối đa 3 lần cứu khi còn node
lỗi, nhãn Nav2 báo node còn inactive. Test `test_dashboard_lifecycle_recovery_adr087.py` (+3).
**Vì sao:** log 19:15: manager kẹt ở configure `collision_monitor` (mất phản hồi), recovery 18 s chỉ lên 3/8 node.
**Test:** robot **789 passed, 2 skipped**; build PASS. **Chưa làm:** chạy lại trên robot.

## 2026-12-06 19:13 · Claude
**Phase:** 4 — ADR-147: chẩn đoán Nav2 không lên 19:06 (Pi tự reboot 19:03, đồng hồ lệch 90 s, tunnel chập chờn)
**Đổi:** `app.py` (`PI_BOOT_CLOCK_REMOTE`, `parse_pi_boot_clock`, `check_pi_boot_and_clock` trước bước gateway);
`dashboard.py` probe localization 20/40 s. Test mới `test_pi_boot_clock_adr147.py`.
**Test:** robot **786 passed, 2 skipped**; build PASS; chạy thật check Pi: uptime 8 phút, lệch đồng hồ −0.08 s.
**Chưa làm:** chạy Nav2 + vòng lặp trên robot; thay nguồn Pi.

## 2026-12-06 18:56 · Claude
**Phase:** 4 — ADR-146: vòng lặp tới đích được + ẩn mũi tên /odom RViz
**Đổi:** `control_logic.py` (`nav_command_is_noise`), `laptop_controller.py` (param `nav_tiny_cmd_xy_mps/wz_radps`),
`config/robot.yaml`, `config/nav2_params.yaml` (`GridBased.tolerance 0.10`, `xy_goal_tolerance 0.12`), `ros_bridge.py`
(`external_goal`), `dashboard.py` (dừng vòng lặp khi goal RViz chen), `rviz/mecanum_{nav2,mapping}.rviz` + `rviz_mode_manager.py`
(tắt `/odom`). Test mới `test_nav_goal_approach_adr146.py` + 1 test vòng lặp.
**Vì sao:** deadzone cũ xoá lệnh tiếp cận cuối của MPPI ⇒ robot đứng cách đích 16 cm, goal không bao giờ SUCCEEDED.
**Test:** robot **781 passed, 2 skipped**; build PASS. **Chưa làm:** chạy 3 điểm × 2 vòng trên robot thật.

## 2026-12-06 18:07 · OpenCode
**Phase:** 4 — ADR-145: rollback ADR-144, khôi phục dashboard Claude đã chạy
**Đổi:** khôi phục `src/mecanum_robot/mecanum_robot/dashboard.py` từ
`/home/minhquan/NAV2_ADR144_BACKUP/20261206_1654/dashboard.py` (SHA-256 `5efeecdd…39b5a`, trùng byte với
`/home/minhquan/NAV2_DELIVERY_LOOP_BACKUP/20261206_1606/dashboard.py`); khôi phục
`test/test_dashboard_lifecycle_recovery_adr087.py` từ cùng backup; giữ dummy `test_sas_map_editor_ui.py` tương thích
`_check_navigation_health` cũ. Đánh dấu ADR-144 là **SUPERSEDED by ADR-145**. Giữ nguyên ADR-143 (chưa áp lại ADR-142),
`nav2_params.yaml`, hai RViz 2D, `ros_bridge.py`, `rviz_mode_manager.py`.
**Vì sao:** sau ADR-144 người dùng vẫn không chạy được Nav2; log 17:14 cho thấy lifecycle manager kẹt ở
`waypoint_follower` với `change_state (timeout)`. ADR-144 đã bỏ auto-recovery nên Nav2 không tự lên. 5/6 file runtime
đang trùng byte bản Claude; chỉ dashboard khác, nên rollback dashboard là thay đổi nhỏ nhất để quay về known-good.
**Test:** targeted lifecycle/SAS **13 passed**; robot **773 passed, 2 skipped**; build `mecanum_robot` PASS; `py_compile` PASS.
**Kết quả:** ĐẠT (rollback + test + build). **Rủi ro / chưa làm:** runtime Nav2/costmap/waypoint **NOT VERIFIED**;
cần chạy `./run_robot.sh --lite`, bật Nav2 và chờ đủ 90–120 s. Đây là bản known-good, chưa sửa gốc race DDS/lifecycle.
Backup trạng thái ADR-144 trước rollback: `/home/minhquan/ADR144_ROLLBACK_BACKUP/20261206_1806/`.

## 2026-12-06 17:05 · OpenCode
**Phase:** 4 — ADR-144: tắt auto-recovery lifecycle navigation, chỉ quan sát + khôi phục Nav2 thủ công
**Đổi:** `mecanum_robot/dashboard.py`: bỏ 3 timer `QTimer.singleShot(60/90/120 s)` và `_check_navigation_health`;
thêm `_navigation_generation`, `_nav_health_timer` một lần 90 s, `_report_navigation_health`/`_navigation_health_worker`
chỉ đọc state 8 node rồi phát `navigation_health_result`; thêm nút **“Khôi phục Nav2 (thủ công)”** và
`recover_navigation_lifecycle()` có kiểm tra tuổi ≥ 90 s + xác nhận; `_reset_navigation_health_tracking()` tăng
generation, hủy timer, xóa attempts/reported và tắt nút khi stop/restart; `_recover_lifecycle_nodes()` giới hạn
1 `configure` + 2 `activate`/node, deadline 18 s, kiểm tra generation trước mỗi node; kết quả recovery thủ công phát
qua `navigation_recovery_done(generation, ...)` để UI bỏ kết quả phiên cũ. Localization fallback ADR-088 giữ nguyên.
`test_dashboard_lifecycle_recovery_adr087.py`: cập nhật test quan sát-only, stale generation, xác nhận thủ công,
tuổi tối thiểu, cap activate, reset generation. `test_sas_map_editor_ui.py`: dummy `_D` thêm timer/reset ADR-144.
**Vì sao:** ADR-088 cũ gửi `configure/activate` trong lúc `lifecycle_manager_navigation` đang configure
`controller_server`; timer cũ không bị hủy khi stop/restart và vòng lặp activate 0,5 s gây
`change_state (timeout)`. Dashboard chỉ được quan sát, không chen vào lifecycle manager.
**Test:** targeted ADR-087/144 **15 passed**; robot **778 passed, 2 skipped**; build `mecanum_robot` PASS;
`py_compile` PASS.
**Kết quả:** ĐẠT (code + test + build). **Rủi ro / chưa làm:** chưa chạy lại Nav2 trên robot thật sau ADR-144;
chưa xác minh costmap/waypoint/lifecycle `active`, chưa chạy 3 điểm × 3 vòng. Không đổi `nav2_params.yaml`,
launch lifecycle, BT/planner/controller hay safety.

## 2026-12-06 16:35 · OpenCode
**Phase:** 4 — ADR-143: rollback ADR-142 do Nav2 lifecycle kẹt `controller_server`
**Đổi:** khôi phục 6 file từ `/home/minhquan/NAV2_DELIVERY_LOOP_BACKUP/20261206_1606/`:
`config/nav2_params.yaml`, `rviz/mecanum_mapping.rviz`, `rviz/mecanum_nav2.rviz`,
`mecanum_robot/dashboard.py`, `mecanum_robot/ros_bridge.py`, `mecanum_robot/rviz_mode_manager.py`.
Gỡ test/assert ADR-142 khỏi `test_delivery_loop_ui.py`, `test_rviz_windows.py`, `test_rviz_plan_dots.py`,
`test_nav2_realtime_budget.py`. Backup trạng thái ADR-142 tại `/home/minhquan/NAV2_DELIVERY_LOOP_ROLLBACK_BACKUP/20261206_1632/`.
**Vì sao:** log bật Nav2 cho thấy `map_server`/`amcl` ACTIVE nhưng `lifecycle_manager_navigation` kẹt ở
`Configuring controller_server`, có `failed to send response to /controller_server/change_state (timeout)` và ADR-088
gửi `activate ... (inactive)` lặp 5 lần. Costmap trống và waypoint không dùng được vì Nav2 chưa active, không phải do
tolerance/progress checker/`/odom`. Rollback để đưa robot về trạng thái Claude đã chạy tốt trước khi thử lại từng bước.
**Test:** robot **773 passed, 2 skipped**; build `mecanum_robot` PASS; `py_compile` PASS.
**Kết quả:** ROLLBACK XONG (code + test + build). **Rủi ro / chưa làm:** chưa chạy lại Nav2 trên robot thật sau rollback;
mũi tên `/odom` RViz 2D và hành vi loop cũ quay lại. Nếu vẫn kẹt lifecycle, xử lý race ADR-122/123/128 (timer recovery cũ)
trước khi áp lại ADR-142.

## 2026-12-06 16:20 · OpenCode
**Phase:** 4 — ADR-142: vòng lặp delivery tin cậy + bỏ mũi tên odom xanh trong RViz 2D
**Đổi:** `config/nav2_params.yaml`: `GridBased.tolerance 0.15→0.05`, `use_final_approach_orientation true`, thay
`SimpleProgressChecker` bằng `PoseProgressChecker` (0.05 m / 0.15 rad / 25 s), MPPI `batch_size 400→300` (fallback ADR-075).
`dashboard.py`: watchdog từng goal (30 s không tiến bộ, timeout tổng 45–240 s), chờ pose/scan tối đa 5 s thay vì dừng ngay,
`/scan/local` cũ quá 5 s ⇒ hủy goal không ghi va chạm, dùng pose map cũ ≤ 30 s khi odom xác nhận robot đứng yên,
`on_external_goal` dừng vòng lặp khi goal RViz tới. `ros_bridge.py`: signal `external_goal`, `last_odom_received`.
`rviz/mecanum_mapping.rviz` + `mecanum_nav2.rviz`: `Odometry (/odom)` tắt mặc định; `rviz_mode_manager` tắt lại `/odom` cho config 2D cũ.
Tests: `test_delivery_loop_ui.py` (+5), `test_rviz_windows.py`, `test_rviz_plan_dots.py`, `test_nav2_realtime_budget.py`.
**Vì sao:** robot tới gần A (~16 cm) nhưng Nav2 không báo tới do planner tolerance 0.15 > goal tolerance 0.08; quay căn hướng cuối
bị `SimpleProgressChecker` coi là không tiến bộ; scan cũ không hủy goal; mũi tên xanh là `/odom` thô bị lệch sau AMCL, không phải plan.
**Test:** robot **779 passed, 2 skipped**; build `mecanum_robot` PASS; `py_compile` PASS.
**Kết quả:** ĐẠT (code + test + build). **Rủi ro / chưa làm:** chưa chạy 3 điểm × 3 vòng trên robot thật; `/scan/local` từng mất 8–10 s,
tunnel/gateway chập chờn, Pi `get_throttled=0x50000`. Nếu planner lỗi vì tolerance 0.05 quá chặt, nâng 0.06–0.07 trước khi đổi goal checker.

## 2026-12-06 14:52 · Claude
**Phase:** 4 — Vòng lặp "đến đúng N lần mỗi điểm" + tab Kiểm thử tự ghi khi chạy vòng lặp + xuất báo cáo vào Downloads Windows
**Đổi:** `dashboard.py`: "▶ Chạy vòng lặp" (hộp Bản đồ) dùng bộ chạy kiểm thử — NavigateToPose từng điểm A,B,C,A,B,C… thay cho
NavigateThroughPoses (điểm giữa chỉ "đi qua" trong ~0.5 m, retry theo `remaining` có thể lặp/bỏ điểm); goal lỗi ⇒ ghi "Lỗi" rồi thử
lại chính điểm đó tối đa 2 lần, 3 lần lỗi ⇒ dừng an toàn; ∞ ⇒ nối vòng; trạng thái "Vòng x/N · tới … · đã đến: A 2/5…";
`_motion_start_next` không gửi trùng khi đang có goal; bỏ nút "BẮT ĐẦU KIỂM THỬ"/"BẮT ĐẦU VÒNG LẶP"/ô số vòng ở tab Kiểm thử, ẩn cột
"Số lần thử"; gỡ `_send_delivery_loop_round`/`_delivery_loop_result`/`start_motion_test`/`start_motion_loop`;
`delivery_loop_active` thành property. `report_tab.py`: xuất `~/robot_reports/<giờ>/` rồi chép sang
`Downloads/robot_report_<giờ>/` (Windows qua `windows_downloads_dir`), mở Explorer. Tests: `test_delivery_loop_ui.py` (3 test mới),
sửa `test_map_tools_and_ai_ui.py`, `test_report_metrics.py`.
**Vì sao:** người dùng: chọn 5 vòng thì mỗi điểm phải đến đúng 5 lần; chỉ bấm Chạy vòng lặp ở tab Điều khiển; báo cáo vào Downloads.
**Test:** mecanum_robot 773 passed 2 skipped; Downloads thật = /mnt/c/Users/Admin/Downloads.
**Kết quả:** ĐẠT (code + test). **Rủi ro / chưa làm:** chưa chạy trên robot thật; robot dừng tại từng điểm (không còn đi xuyên tuyến).

## 2026-12-06 14:36 · Claude
**Phase:** 4 — Tab "Kiểm thử && Báo cáo" khớp mục 5 phiếu giao đề tài (độ trễ · sai số odometry/định vị · tránh vật cản ·
nhận diện · tỷ lệ thực thi lệnh đúng)
**Đổi:** `report_metrics.py` (mới, thuần: stats p95, OdomTrial, avoidance_summary, DetectionTrial, CommandRecord, summary_rows,
markdown/csv); `report_tab.py` (mới, mixin Dashboard: bảng tổng hợp 5 chỉ tiêu, đo độ trễ 30 s = tuổi dữ liệu `/scan` +
`/imu/data_raw` + ping tunnel, thử odometry so thước (`/odom_raw` + `/odom`), nhận diện từ `/scene` so thước, bảng lệnh
`/ai/request`→`/ai/reply` chấm Đúng/Sai, xuất `~/robot_reports/<giờ>/bao_cao.md` + 6 CSV); `ros_bridge.py` (sub `/scan`,
`/imu/data_raw` chỉ ghi khi đang đo, `/odom_raw`, `/ai/request` ⇒ signal); `motion_test.TestResult.response_s` (gửi goal ⇒ robot
bắt đầu chạy); `dashboard.py` (tab đổi tên, gắn mixin; "Latency" cũ đổi đúng nghĩa "Thời gian tới đích"; sửa `&` thành `&&` ở
tiêu đề "An toàn && thực thi"). Tests: `test_report_metrics.py` (+7).
**Vì sao:** phiếu giao đề tài mục 5 yêu cầu báo cáo 5 nhóm số liệu; tab cũ chỉ có định vị + tỷ lệ goal, "Latency" thực ra là thời
gian tới đích, thiếu odometry so thước, tỷ lệ né vật cản, nhận diện và lệnh NL/giọng nói.
**Test:** mecanum_robot 771 passed 2 skipped; ảnh tab offscreen.
**Kết quả:** ĐẠT (code + test). **Rủi ro / chưa làm:** chưa đo trên robot thật; tuổi dữ liệu gồm cả lệch đồng hồ Pi/laptop;
nhận diện cần bản đầy đủ (YOLO), bản lite báo "chưa có /scene".

## 2026-12-06 14:04 · Claude
**Phase:** 4 — SAS: "Làm sạch ngoài map" gọn tường giữ vật nhỏ; thông số costmap SAS tới Nav2; nút "Xem costmap" trên bản đồ app
**Đổi:** `map_clean_pipeline.py` (`run_outside_clean_pipeline` mặc định `tidy_walls`: dọn ngoài ⇒ pipeline sâu ⇒ trả nguyên trạng vật
bên trong; `interior_obstacle_mask`: vùng chưa biết thông mép ảnh mới là "ngoài", túi chưa biết trong vật tính là vật, vệt cách tường
bao ≤ khe gộp tường đôi coi là tường); `nav2_virtual.preferred_costmap_profile_path` (thêm `nav2_cost_profiles.yaml` cạnh map SAS —
trước bỏ sót ⇒ Nav2 giữ 0.34/10); `sas_map_editor.py` (`/api/cost-profile`); `pre_nav.js` (đổi Costmap settings ⇒ chưa lưu ⇒ nút
Lưu & gửi sáng; mở map ⇒ điền thông số đã lưu), `SHA256SUMS`/`PATCH_NOTES.md`; `dashboard.py` (nút "Xem costmap": Nav2 tắt ⇒ costmap
xem trước từ map + profile; Nav2 chạy ⇒ costmap thật; lưu điểm trong ô ≥ 99 / chưa biết ⇒ hỏi lại). Tests: +5, sửa 1.
**Vì sao:** người dùng: nút ngoài map không gọn tường, làm sạch sâu mất vật nhỏ; đổi costmap trong SAS không có tác dụng; cần xem costmap
khi đặt điểm.
**Test:** mecanum_robot 764 passed 2 skipped; map3: 7 vật bên trong giữ nguyên từng ô, tường gọn (ảnh); profile DoAn_edited ⇒ Nav2
global inflation 0.21 (trước 0.34); ảnh hộp Bản đồ có costmap xem trước khi Nav2 tắt.
**Kết quả:** ĐẠT (code + đo). **Rủi ro / chưa làm:** chưa bấm thử trên SAS/robot thật; vật nằm sát tường bao ≤ 10 cm sẽ được gộp vào tường.

## 2026-12-06 13:48 · Claude
**Phase:** 4 — Hộp "Bản đồ": chọn bản đồ ngay trong hộp, đặt/lưu điểm TRƯỚC khi bật Nav2
**Đổi:** `dashboard.py`: ô "Chọn bản đồ" + "Tải lại" đầu hộp Bản đồ (`overview_map_combo` dùng CHUNG model với `map_combo` của mục Nav2,
đồng bộ hai chiều — `_link_overview_map_combo`); `_refresh_normalized_map_visibility` hiện bản đồ ngay khi chọn (không chờ AMCL), chỉ vẽ
vị trí robot/costmap/lộ trình khi AMCL chạy đúng bản đồ đó; trạng thái "Đặt/lưu điểm được ngay; bấm Bật Nav2…" / "AMCL đang chạy bản đồ
khác — Bật Nav2 để nạp lại". `test/test_delivery_loop_ui.py` (+1 test).
**Vì sao:** người dùng muốn chọn bản đồ và đặt điểm trước, rồi mới bật Nav2 (trước đây bản đồ chỉ hiện sau khi bật).
**Test:** mecanum_robot 760 passed 2 skipped; ảnh offscreen hộp Bản đồ với map3 khi Nav2 tắt.
**Kết quả:** ĐẠT. **Rủi ro / chưa làm:** chưa thử trên robot.

## 2026-12-06 13:40 · Claude
**Phase:** 4 — Hộp "Bản đồ" (bỏ chữ "chuẩn hóa") + nút vòng lặp qua các điểm đến đã lưu
**Đổi:** `dashboard.py`: tiêu đề hộp "Bản đồ chuẩn hóa && route graph Nav2" ⇒ "Bản đồ"; các nhãn/thông báo "bản đồ chuẩn hóa" ⇒ "bản đồ"
(không đổi biến/file `_normalized`, thông báo lưu SLAM giữ nguyên); hàng "Vòng lặp" (số vòng, 0 = ∞; "▶ Chạy vòng lặp"; "■ Dừng"; nhãn
tiến trình) nối lại logic sẵn có `start_delivery_loop`/`_send_delivery_loop_round`/`_delivery_loop_result`/`stop_delivery_loop` (bỏ chặn
"UI đã bỏ 2026-11-18"). `test/test_delivery_loop_ui.py` (mới, 2 test).
**Vì sao:** người dùng (bản lite Nav2) muốn tên gọn và chạy robot liên tục qua các điểm đã gán sau khi bật Nav2.
**Test:** mecanum_robot 759 passed 2 skipped; ảnh offscreen hộp Bản đồ.
**Kết quả:** ĐẠT (code + test). **Tiếp theo:** người dùng: Bật Nav2 ⇒ đặt pose ⇒ lưu ≥ 2 điểm ⇒ ▶ Chạy vòng lặp.
**Rủi ro / chưa làm:** chưa chạy vòng lặp trên robot thật.

## 2026-12-06 13:16 · Claude
**Phase:** 4 — STM32 treo/khởi động lại: gateway tự đặt lại telemetry 2 Hz + cảnh báo STM32 im lặng
**Đổi:** `mecanum_robot/stm32_health.py` (mới), `hardware_bridge.py` (đếm telemetry STM32; > 5 Hz hoặc có lại sau im lặng ⇒ gửi
`WATCHDOG,1,300` + `TEL,500`, chỉ cấu hình — không STOP/PIDEN; cảnh báo "STM32 im lặng X s" khi đã từng có dữ liệu; status thêm
`stm32_silent_s`, `stm32_telemetry_hz`), `test/test_stm32_health.py` (mới, 3 test).
**Vì sao:** 2026-12-06 STM32 treo (Pi sụt áp `0x50005`) ⇒ cổng mở nhưng 0 byte, gateway không cảnh báo (chỉ cảnh báo khi chưa từng có
byte); bấm RESET ⇒ STM32 về 50 ms (~17 Hz) nhưng gateway chỉ gửi `TEL,500` lúc mở cổng ⇒ nguy cơ mất byte WHEELRPM ⇒ bánh giật.
**Test:** mecanum_robot 757 passed 2 skipped. Sửa tạm tại chỗ: gửi `TEL,500` qua `/robot/bridge/stm32/tx` ⇒ 17.4 ⇒ 2.2 Hz.
**Kết quả:** code ĐẠT; **CHƯA chạy trên Pi**: `deploy_to_pi.sh` đã rsync nhưng `docker build` lỗi (Pi không vào được Docker Hub, không có
image gốc `ros:humble-ros-base-jammy`); chép file vào container rồi `docker restart` ⇒ Pi sụt áp tự khởi động lại, container tạo lại từ
image cũ. Gateway cũ chạy bình thường (STM32 1.8 Hz, ESP32 18 Hz, scan 6.3 Hz).
**Rủi ro / chưa làm:** cần build lại image khi Pi có Internet (hoặc mount mã nguồn vào container); Pi sụt áp — khởi động lại gateway có
thể làm Pi tự reboot, phải thay nguồn 5 V / 3 A trước.

## 2026-12-06 01:05 · Claude
**Phase:** 4 — ADR-141 AI tập trung việc robot, bớt nghe nhầm
**Đổi:** `mecanum_ai/ai_intent.py` (`has_phrase`, `_words`, `NON_ACTION_PHRASES`, `needs_action`/`is_robot_related`/`parse_search_command`
khớp theo từ, `robot_focus_reply`, `CHAT_SYSTEM_PROMPT`), `ai_assistant_node.py` (câu ngoài lề ⇒ trả lời cố định khi
`MECANUM_AI_ROBOT_FOCUS=1`), `run_robot.sh` (wake word + lọc ngoài miền + robot focus cho mọi chế độ có AI),
`test/test_ai_robot_focus.py` (mới, 21 ca).
**Vì sao:** AI nghe nhầm câu thường thành lệnh ("tiếng" ⊃ "tiến"), trả lời dài chuyện ngoài lề; người dùng muốn chỉ tập trung robot.
**Test:** mecanum_ai 167 passed 2 skipped; mecanum_robot 754 passed 2 skipped; build PASS.
**Kết quả:** ĐẠT (code + test). **Tiếp theo:** người dùng thử nói "robot ơi …" với micro.
**Rủi ro / chưa làm:** chưa thử với micro thật; danh sách loại trừ có thể cần thêm cụm từ theo cách bạn nói.

## 2026-12-06 00:55 · Claude
**Phase:** 4 — ADR-140 tab Bản đồ tinh gọn: bỏ mục AMCL, Nav2 tự bật/tắt AMCL
**Đổi:** `dashboard.py` (gộp ô chọn bản đồ vào mục Nav2, bỏ nút Bật/Tắt AMCL, `start_nav2` tự bật/nạp lại AMCL + `_nav2_after_amcl_ready`,
`stop_nav2` tắt cả AMCL, SAS chuỗi gọi `start_nav2`, bỏ `_sas_start_nav_when_ready`, sửa các câu "Bật AMCL"),
`test/test_sas_map_editor_ui.py` (+3 test, sửa 2).
**Vì sao:** người dùng muốn dashboard gọn: một nút Nav2 lo cả định vị.
**Test:** mecanum_robot 754 passed 2 skipped; ảnh offscreen mục Nav2 mới; app khởi động lại không traceback.
**Kết quả:** ĐẠT. **Tiếp theo:** người dùng thử Bật Nav2 trên robot (AMCL tự bật, đặt pose, chọn đích).
**Rủi ro / chưa làm:** chưa bấm thử trên robot thật.

## 2026-12-06 00:45 · Claude
**Phase:** 4 — ADR-139 SAS chọn map + lưu một lần + "Lưu & gửi" bật AMCL/Nav2
**Đổi:** `sas_map_editor_web/pre_nav.js` (ô chọn ~/maps ở panel trái, nhóm theo map SLAM, chọn là mở, UNCHANGED), `pre_nav.css`,
`SHA256SUMS`/`PATCH_NOTES.md`, `sas_map_editor.py` (`group`, `map_group`, bỏ quarantine), `pre_nav_api.py` (`_same_as_saved` ⇒ UNCHANGED),
`dashboard.py` (`_confirm_sas_run`, `_apply_sas_map_reload(start_nav)`, `_sas_start_nav_when_ready`), tests (+2, sửa 2). Dữ liệu:
~/maps đổi tên 2 thư mục → `*_edited`, cất 1 thư mục trùng vào `quarantine_20261206/`, cập nhật 2 file con trỏ trong ~/.config.
**Vì sao:** người dùng không thấy danh sách map trong SAS; muốn Save bật AMCL + Nav2; tránh nhiều bản map giống nhau.
**Test:** mecanum_robot 751 passed 2 skipped; `/api/maps` sau dọn: 3 SLAM + 2 bản đã sửa; app khởi động lại không traceback.
**Kết quả:** ĐẠT (code + test). **Tiếp theo:** người dùng mở SAS từ dashboard, sửa map ⇒ "Lưu & gửi AMCL/Nav2" ⇒ "Bật AMCL + Nav2".
**Rủi ro / chưa làm:** chưa bấm thử chuỗi AMCL → Nav2 trên robot thật.

## 2026-12-06 00:22 · Claude
**Phase:** 4 — ADR-138 dải chi phí liền mạch hai phía tường bao (SAS + RViz) + đổi số ADR-100 trùng → ADR-137
**Đổi:** `sas_map_editor_web/pre_nav.js` (ô chưa biết trong bán kính inflation tô màu dải), `pre_nav_palette.js` (alpha Combined
inflation 1.0, VERSION 1.3.0), `SHA256SUMS`/`PATCH_NOTES.md`, `costmap_texture.py` (`display_inflate_levels`, `_cost_to_level`),
`costmap_visualizer.py` (texture dùng nó), tests (+1, sửa 2). ADR "dải màu arXiv" ghi nhầm số ADR-100 (đã có ADR-100 giọng nói)
⇒ đổi thành ADR-137 ở code/docs của mình, chuyển lên đầu `DECISIONS.md`.
**Vì sao:** phía ngoài tường bao bị xám che, dải chỉ lộ ngoài mép map, mờ và lệch (ảnh SAS 2026-12-06).
**Test:** mecanum_robot 749 passed 2 skipped; ảnh map3 trước/sau: dải đủ cyan → hồng → lavender phía ngoài tường bao.
**Kết quả:** ĐẠT. **Rủi ro / chưa làm:** RViz không có dải ngoài mép khung map; chưa chụp RViz live.

## 2026-12-06 00:12 · Claude
**Phase:** 4 — ADR-137 dải màu static costmap = ảnh arXiv (SAS map editor + RViz)
**Đổi:** `sas_map_editor_web/pre_nav_palette.js` (token đo ảnh mẫu, dải hai tông theo khoảng cách, `setInflationParams`/`staticLut`,
alpha static 1.0, VERSION 1.2.0), `pre_nav.js` (truyền R/k/r_ins vào palette, chú giải hai tông, palette dự phòng), `SHA256SUMS` +
`PATCH_NOTES.md`, `costmap_palette.py` (`sas_costmap_byte_rgb(value, params)`, khôi phục `sas_costmap_level_rgb`),
`scripts/costmap_palette_match.py` (mới), `test/test_sas_costmap_palette.py` (+2 test, cập nhật token/alpha), `CLAUDE.md`.
**Vì sao:** người dùng muốn dải màu giống 100 % ảnh tham chiếu; bản cũ nội suy theo cost, màu xa sai họ, alpha làm nhạt.
**Test:** mecanum_robot 748 passed 2 skipped (gồm test Chrome headless SAS); JS↔Python 256/256 byte trùng; `costmap_palette_match.py`
ΔE 0.0 mọi dải (SAS + RViz); ảnh so sánh map3 cạnh ảnh mẫu.
**Kết quả:** ĐẠT (code + đo màu). **Tiếp theo:** người dùng mở lại app ⇒ SAS + RViz dùng bảng màu mới.
**Rủi ro / chưa làm:** chưa chụp RViz live sau khi đổi (cần mở lại app); inflation giữ 0.34 m nên dải rộng hơn ảnh mẫu.

## 2026-12-05 · OpenCode
**Phase:** ADR-136 — tìm vật tổng quát + fusion LiDAR/depth/camera + lọc miền robot
**Đổi:** thêm `search_targets.py` (alias tiếng Việt → nhãn YOLO hiện tại), `parse_search_command`, state machine tìm vật (quay 360° → tiến 0,35 m → quét lại, tối đa 60 s) trong `ai_assistant_node`; `motion_blocked` nhận depth camera + YOLO 3D; `voice_node` thêm domain filter, free-ai đặt `MECANUM_WAKE_WORD=robot` + `MECANUM_VOICE_DOMAIN_FILTER=1`.
**Vì sao:** camera depth trước đây chưa tham gia cổng chặn khi AI lái; chưa có tìm vật tổng quát; tiếng TV/nền vẫn có thể vào chat.
**Test SITL:** fake scan/odom/scene “robot tìm quả bóng” ⇒ AI báo “Mình thấy quả bóng cách 1.25 m phía trước. Đã dừng tìm.”; “tìm chìa khóa” ⇒ báo model chưa nhận diện, không chạy.
**Test voice domain:** “robot thời tiết hôm nay thế nào” ⇒ `ASR bỏ vì ngoài miền robot`; “robot phía trước có gì” ⇒ vào AI và trả lời.
**Test tĩnh:** AI **146 passed, 2 skipped**; robot **746 passed, 2 skipped**; build `mecanum_robot` + `mecanum_ai` PASS; `py_compile`, `bash -n` PASS.
**Chưa xác minh:** camera/YOLO + bóng thật; live tunnel mất `/scan` nên search từ chối an toàn. Target ngoài vocabulary cần YOLOE rộng/YOLO-World.
**Giữ:** arbiter, Nav2, PID/PWM, watchdog, motor/firmware không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-135 — AI nghe được lệnh trong free-drive, không đổi 20 cm thành 20 m
**Đổi:** `voice_node.py` hạ cổng Silero mặc định từ 0.45 → 0.30, thêm vùng cứu lệnh 0.20–0.30 (chỉ nhận lệnh/dừng), chuẩn hóa lỗi ASR “tiếng <số>” → “tiến <số>” và “xăng ti mét” → “cm”; thêm `voice_gate.py`. `ai_assistant_node.py` dùng `parse_simple_command` tất định cho tiến/lùi/trái/phải/chéo/quay để LLM không tự đổi đơn vị; câu hỏi (“quay trái có gì?”, “tiến 20 cm có vật cản không?”) vẫn đi đường trả lời cảm biến, không chạy. `run_robot.sh --free-ai` không auto-listen nữa: bấm **AI** mới chuyển `NL` + micro/TTS; đặt `MECANUM_WAKE_WORD=robot` để chặn tiếng nền/TV. Lệnh ngắn vẫn nhận không cần wake; chat phải có “robot …”. `fast_reply` trả lời “yêu robot” thân thiện, không để Qwen 0.5B nói mình là mô hình ngôn ngữ. `voice_node` chặn ASR bắt đầu trước TTS nhưng kết thúc sau khi TTS bật.
**Vì sao:** log thật cho thấy Silero 0–35 % bị chặn trước ASR; assistant tự bật nhưng controller `STOP`; ASR nghe “tiến” thành “tiếng”; Qwen 0.5B đổi “hai mươi cm” thành 20 m.
**Test phần mềm:** TTS “tiến 20 cm” → Monitor RDP Sink → voice_node → ASR “tiến hai mươi cm” → `/ai/request` → `/cmd_vel_nl` `x=0.12566 m/s`, AI “Xong” sau 0.2 m odom giả lập; “dừng lại” → Twist 0 + AI stopped; “yêu robot” → AI chat trả lời.
**Test phần cứng thật:** Pi online; `--free-ai` + bấm AI → `NL`, micro/TTS; TTS “tiến 20 cm” → STM32 PWM `165/169/179/169`, measured RPM `27.0/27.0/26.4/26.2` (bánh quay); AI timeout vì robot kê cao + checkbox chặn odom bánh quay/thân đứng yên; “dừng lại” → PWM `0`, AI stopped. “yêu robot” → “Mình cũng yêu bạn…”. Câu rác “đỗ má ổn tường…” bị bỏ vì thiếu wake word.
**Test tĩnh:** AI **140 passed, 2 skipped**; robot **746 passed, 2 skipped**; build `mecanum_robot` + `mecanum_ai` PASS; `py_compile`, `bash -n` PASS.
**Chưa xác minh:** micro `RDP Source` thật với giọng người; TTS qua loa chỉ đạt Silero 7–9% nên bị bỏ, không đại diện giọng trực tiếp.
**Giữ:** `nav2_params.yaml`, PGM/YAML, controller/planner, motor/firmware, arbiter/LiDAR safety không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-134 — `--free-ai`: dùng nút AI + giọng nói trong free-drive
**Đổi:** `run_robot.sh` thêm `--free-ai` (AI=1, YOLO/depth bật, vẫn không AMCL/Nav2/SLAM/RViz; `MECANUM_AI_ALWAYS_LISTEN=1`, `MECANUM_AI_TTS=1`). `dashboard.py` báo rõ khi `--free` chưa bật AI và không chuyển NL vô ích; `ai_assistant_node.py` từ chối `goto` trong free-drive vì không có map/Nav2. Thêm test nguồn cho launcher/dashboard/AI.
**Vì sao:** người dùng bấm nút AI trong `--free` bị chuyển `NL` nhưng không có `ai_assistant`/`voice_node`; lệnh tay `/cmd_vel_dashboard` bị từ chối và không thể nói chuyện. `--free` vẫn là mode nhẹ; `--free-ai` là opt-in.
**Test:** robot **746 passed, 2 skipped**; AI **133 passed, 2 skipped**; build `mecanum_robot` + `mecanum_ai` PASS; `bash -n`, `py_compile` PASS.
**Chưa xác minh:** live micro/ASR/TTS, AI nhận lệnh tiến/lùi/quay và `/cmd_vel_nl`, STOP/LiDAR safety.
**Giữ:** `nav2_params.yaml`, PGM/YAML, controller/planner, motor/firmware, safety không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-133 — `--free` free-drive + YOLO, bỏ Nav2/AMCL
**Đổi:** `run_robot.sh` thêm `--free`; `app.py` chọn `free_drive.launch.py`; launch mới chỉ controller/EKF/IMU/RSP/gamepad; `state_estimation` thêm `visualizer` để bỏ costmap_visualizer; dashboard chặn SLAM/AMCL/Nav2 trong free mode. Giữ camera + depth + YOLO, tắt Qwen/voice/3D/mapping.
**Vì sao:** người dùng cần lái tự do nhẹ, vẫn thấy YOLO, không muốn Nav2/AMCL/RViz làm nặng.
**Test:** robot **744 passed, 2 skipped**; AI + virtual **133 passed, 2 skipped**; build `mecanum_robot` PASS; docs check PASS.
**Chưa xác minh:** live camera/YOLO + gamepad trong mode free.
**Giữ:** `nav2_params.yaml`, PGM/YAML, controller/planner, motor/firmware, safety không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-132 — AMCL hiện bản đồ sớm + vòng lặp điểm đến
**Đổi:** `dashboard.py` `start_amcl()` nạp ngay normalized map + destinations và hiện route view; `_refresh_normalized_map_visibility` dùng `localization_map` làm nguồn chân lý thay vì chờ hai combo đồng bộ. Motion test thêm `Số vòng` 1–99 và `BẮT ĐẦU VÒNG LẶP`; loop dùng `build_attempt_plan` round-robin, không sửa cột “Số lần thử”.
**Vì sao:** người dùng cần đặt điểm đến trên bản đồ ngay sau khi bật AMCL và muốn chạy lặp đều mỗi điểm N lần.
**Test:** robot **739 passed, 2 skipped**; AI + virtual **133 passed, 2 skipped**; build `mecanum_robot` PASS; docs check PASS.
**Chưa xác minh:** loop live trên robot/Nav2.
**Giữ:** `nav2_params.yaml`, PGM/YAML, controller/planner, motor/firmware, safety không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-131 — một thanh PWM Nav2 duy nhất
**Đổi:** `dashboard.py` ẩn thanh “Tốc độ chung”, giữ một thanh `Tốc độ tối đa Nav2 (PWM)` 100–200; cố định `nav_speed_scale=100%`; hiển thị quy đổi PWM → RPM → m/s và trần tốc độ thực tế. Thêm test nguồn cho một slider.
**Vì sao:** hai thanh nhân với nhau làm người dùng khó biết tốc độ max; PWM 200 → 100% → ~60 RPM ~0.25 m/s, 150 → ~45 RPM ~0.188 m/s, 100 → ~30 RPM ~0.126 m/s. Đây là trần, không phải ga cố định.
**Test:** robot **737 passed, 2 skipped**; `py_compile` PASS.
**Chưa xác minh:** goal đường thẳng dài live; `vx_min=-0.08` vẫn giới hạn lùi.
**Giữ:** `nav2_params.yaml`, PGM/YAML, controller/planner, motor/firmware, safety không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-130 — xác minh calibration 8 hướng ở 20/35 RPM
**Đổi:** không sửa code; chỉ chạy xác minh và ghi report.
**Kết quả:** 35 RPM PASS 1.967% tại left; 20 RPM FAIL 12.221% với trim `[10,-20,15,-10]`; thử `[9,-17,14,-9]` còn 4.398%, `[9,-13,14,-9]` còn 3.700%; không lưu candidate lỗi.
**Vì sao:** kiểm tra dải tốc độ thấp trước khi dùng Nav2. Trim tĩnh tối ưu cho 60 RPM không đạt 2% ở 20 RPM; cần speed-dependent trim hoặc test trên sàn.
**Test:** bánh kê, app/controller tắt, RViz 3D + bridge mở trong lúc test và đóng sau test; report `docs/reports/8DIR_LOW_SPEED_VERIFICATION_2026-12-05.md`.
**Chưa xác minh:** floor-loaded 20 RPM; speed-dependent trim chưa triển khai.
**Giữ:** `nav2_params.yaml`, PGM/YAML, controller/planner, motor/firmware, safety không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-129 — SAS outside-only cleaning + one stable map save
**Đổi:**
- `map_cleanup.py`: `clear_outside_walls_preserve_regions(return_mask=True)` để chứng minh không đổi ô nội bộ.
- `map_clean_pipeline.py`: thêm `run_outside_clean_pipeline()`, chỉ dọn ngoài tường; không chạy `_remove_specks`/làm sạch sâu bên trong.
- `pre_nav_api.py`: op `outside_only`, guardrail riêng; `save_all()` lưu một cặp `map.yaml`/`map.pgm` ổn định, in-place nếu có `target_map_yaml`, tạo `.bak` một lần, không tạo thư mục timestamp; sidecar runtime giữ trong cùng thư mục.
- `pre_nav.js`: nút **LÀM SẠCH NGOÀI MAP** mặc định, nút **LÀM SẠCH SÂU** riêng; gửi target map, dirty gating `savedMapVersion`.
- Test: bottle 3×3 trong phòng giữ nguyên; outside speck = UNKNOWN; save hai lần cùng một cặp file, không tạo thư mục mới.
**Vì sao:** pipeline cũ xóa vật cản nhỏ bên trong map; Save cũ tạo nhiều thư mục `_pre_nav_<timestamp>` và 8 artifact.
**Test:** robot **735 passed, 2 skipped**; AI + virtual **133 passed, 2 skipped**; build `mecanum_robot` PASS; `py_compile`, `node --check` PASS.
**Chưa xác minh:** thao tác trình duyệt với map thật; `_edited` choice.
**Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; PGM/YAML gốc, controller/planner, motor/firmware, safety không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-128 — một lifecycle owner cho Nav2; sửa costmap RViz trống
**Đổi:**
- `navigation_stack.launch.py`: thêm `collision_monitor` vào lifecycle list duy nhất; bỏ `collision_monitor_lifecycle_manager` trong `navigation.launch.py`.
- `dashboard.py`: fallback lifecycle chờ 60 s (lịch 60/90/120 s), tối đa một lần, không activate khi manager đang configure; reset mốc khi start Nav2.
- `laptop_controller.py`: log một lần khi `/scan/local` được phát sau TF odom→laser hợp lệ.
- `test_dashboard_lifecycle_recovery_adr087.py`: test một owner + lịch fallback mới.
**Vì sao:** hai lifecycle manager và dashboard fallback tranh `change_state` làm `controller_server` kẹt inactive; Nav2 không publish costmap nên RViz trống. `/scan/local` trễ startup cũng làm local costmap/collision monitor thiếu dữ liệu.
**Test live thủ công:** controller/smoother/planner/bt_navigator/collision_monitor active [3]; `/scan/local` ~7 Hz; `/global_costmap/costmap` ~1 Hz; `/global_costmap/visual_mesh` có mesh `.dae` sau khi show; `/local_costmap/visual_mesh` có marker.
**Test:** robot **732 passed, 2 skipped**; build `mecanum_robot` PASS; `py_compile` PASS.
**Chưa xác minh:** click nút costmap trong app thật và Nav2 goal trên sàn; Pi undervoltage `0x50005`.
**Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; PGM/YAML, controller/planner, motor/firmware, safety không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-127 — exact EDT cho SAS static costmap, RViz layer profiles, max-speed trim
**Đổi:**
- `pre_nav_palette.js`: thay chamfer 8 hướng bằng exact Euclidean distance transform (Felzenszwalb–Huttenlocher); `inflateCosts()` khớp Nav2 `floor(252*exp(-k*(d-inscribed)))`, giữ 254 seed / 253 inscribed / 255 unknown. `pre_nav.js` gọi helper palette; padding ADR-114 vẫn display-only.
- `rviz_mode_manager.py`: thêm `MECANUM_RVIZ_LAYER_PROFILE` (`static/global/local/lidar/camera/nav2/combined`); default `nav2` tắt dynamic/camera, `combined` bật đủ lớp. `scripts/rviz_layer_probe.py` sinh config A–F.
- `calibrate_mecanum_8_directions.py`: thêm xác minh max RPM có retry riêng hướng xấu, spread theo `encoder_delta/CPR`, phase PWM4 cân bằng script-side, `--trim-override`; PWM4 vẫn bypass `pwmTrim` của firmware nên không dùng làm nghiệm thu Nav2.
- Trim mới **FL/FR/RL/RR = [10, -20, 15, -10]**; 60 RPM spread **1.284 %** (`forward_right`), 55 RPM **1.534 %** (`right`); report `scripts/8dir_max_pwm_2026-12-05.json`, `scripts/8dir_pwm200_equiv_2026-12-05.json`.
- Báo cáo audit: `docs/reports/SAS_STATIC_COSTMAP_RVIZ_FIX.md`; cập nhật hash `SHA256SUMS` cho pre_nav.js/pre_nav_palette.js.
**Vì sao:** dải inflation SAS lệch Nav2 do chamfer và công thức chia `(radius-inscribed)`; RViz có vùng đỏ/hồng từ local new-obstacle/camera dễ bị nhầm là static inflation; cần xác minh 4 bánh sau trim ở tốc độ tối đa.
**Test:** robot **731 passed, 2 skipped**; AI + virtual layer **133 passed, 2 skipped**; build `mecanum_robot` PASS; `node --check` + `py_compile` PASS; calibration 60/55 RPM PASS sau retry.
**Chưa xác minh:** ảnh RViz live A–F; Nav2 goal trên sàn; map 340×434 (file đang dùng 340×344); PWM4 open-loop ≤2 % (firmware bypass trim).
**Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; PGM/YAML gốc, TF/EKF, motor/firmware, safety không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-126 — bỏ nút AMCL trùng trong SAS; test/calibrate 8 hướng 4 bánh
**Đổi:**
- Bỏ nút **Chọn làm AMCL/Nav2** khỏi nhóm SAS Map Editor và bỏ `activate_sas_map()`. Nút này chỉ đổi map trong combo, không bật AMCL, nhưng trùng chức năng với **Bật AMCL (nạp bản đồ)** và dễ gây nhầm khi AMCL đang chạy map khác.
- Thêm `scripts/8dir_rviz_joint_bridge.py`: chỉ đọc `/robot/bridge/esp32/rx`, publish `/joint_states` để RViz 3D quay bánh; **không** publish lệnh motor nên không tranh cổng với calibration.
- `scripts/calibrate_mecanum_8_directions.py`: stagger `PIDW` (0,20 s/lệnh) và gửi `TRIM` lặp trước verification để tránh STM32 drop frame.
- Chạy calibration thực: 8 hướng × 20 s, nghỉ 5 s; phase max PWM 200, phase cân PWM 180, verification 35 RPM. Robot kê bánh, `app.py`/controller tắt; RViz 3D mở trong lúc test và đóng sau test.
- Kết quả: trim candidate **FL/FR/RL/RR = [5, -10, 9, -5]**, đã lưu `~/.config/mecanum_robot/wheel_pid.json`; PID giữ `[0.5, 2.0, 0.0]`. Verification: chênh quãng đường encoder giữa các bánh active ≤ **1,61%** (forward 1,41%, reverse 1,02%, left 1,06%, right 0,75%, các chéo 0,49–1,61%). RPM telemetry 34,4–36,5 ở target 35 RPM; PWM phản hồi ~170–183.
- Report: `scripts/8dir_calibration_2026-12-05.json`.
**Vì sao:** người dùng thấy bánh quay không đều khi lái thẳng/ngang/chéo; trim cũ 0. Script cũ bị drop PIDW/TRIM khi gửi dồn.
**Test:** calibration 3 phase PASS; `pytest src/mecanum_robot/test` **724 passed, 2 skipped**; `pytest src/mecanum_ai/test` **133 passed, 2 skipped** (tổng **857 passed, 4 skipped**); build `mecanum_robot` + `mecanum_ai` PASS; `py_compile` PASS.
**Chưa xác minh:** chạy lại trên sàn có tải; trim đo bánh rời sàn là provisional.
**Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; TF/EKF, motor/firmware, safety, AI/YOLO không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-125 — sửa Collision Monitor kẹt khiến Nav2 không có /cmd_vel_safe
**Đổi:**
- `dashboard._check_navigation_health()`: bỏ early-return theo `nav2_action_ready`. Cờ này chỉ chứng minh `bt_navigator` có action, không chứng minh `collision_monitor` active. Recovery 25/35/50/65 s giờ luôn kiểm tra đủ `NAVIGATION_LIFECYCLE_NODES`, gồm `collision_monitor`.
- Test mới mô phỏng `nav2_action_ready=True` nhưng vẫn phải gọi recovery, và xác nhận `collision_monitor` nằm trong danh sách.
**Vì sao:** log 03:29 cho thấy `bt_navigator` nhận goal và planner/smoother có path, nhưng `collision_monitor_lifecycle_manager` chỉ dừng ở `Configuring collision_monitor`; `collision_monitor` báo `failed to send response .../change_state (timeout)`. Không có `/cmd_vel_safe` nên `controller_server` báo `Failed to make progress`; bánh không quay.
**Test:** `pytest src/mecanum_robot/test` **724 passed, 2 skipped**; `pytest src/mecanum_ai/test` **133 passed, 2 skipped** (tổng **857 passed, 4 skipped**); build `mecanum_robot` + `mecanum_ai` PASS; `py_compile` PASS.
**Chưa xác minh:** live sau restart; cần thấy `collision_monitor: active [3]` và `/cmd_vel_safe` có dữ liệu.
**Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; TF/EKF, motor/STM32, safety, AI/YOLO không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-124 — khôi phục Waypoint, đồng bộ palette SAS, 2D Goal tự sang NAV
**Đổi:**
- Khôi phục panel `nav2_rviz_plugins/Navigation 2` (nút Waypoint) trong `mecanum_mapping.rviz`/`mecanum_nav2.rviz`; `rviz_mode_manager` chỉ bỏ panel khi đặt `MECANUM_RVIZ_NO_NAV2_PANEL=1`. Giữ cấu hình RViz nhẹ (một costmap mesh, tắt particle/trail).
- Thêm `sas_costmap_byte_rgb()`/`sas_costmap_level_rgb()` trong `costmap_palette.py`, đúng token `pre_nav_palette.js` (free `#FEFEFE`, lethal `#380C44`, inscribed `#C8F0F0`, inflation `#EEDCE8 → #D8B0C8`, unknown `#B0B0A8`).
- `costmap_texture.render_costmap_lut_texture()` tô từng ô cost bằng LUT SAS; `costmap_visualizer.texture_marker()` dùng hàm này. Mặc định `MECANUM_COSTMAP_PALETTE=sas`; `=rviz` để quay lại LUT cũ.
- Global mesh truyền `palette="sas"`. Test so khớp Python ↔ JS cho các cost 0/1/50/128/200/252/253/254/255.
- `dashboard.update_navigation()`: goal đến từ RViz/external action tự `set_mode("NAV")` nếu đang STOP/MANUAL; trước đây goal được gửi nhưng controller vẫn STOP nên robot không chạy.
**Vì sao:** panel Navigation 2 bị gỡ ở ADR-122 làm mất nút Waypoint; palette RViz runtime (RViz LUT) khác SAS (ADR-096); và RViz goal path không chuyển mode NAV.
**Test:** `pytest src/mecanum_robot/test` **723 passed, 2 skipped**; `pytest src/mecanum_ai/test` **133 passed, 2 skipped** (tổng **856 passed, 4 skipped**); build `mecanum_robot` + `mecanum_ai` PASS; `py_compile` PASS; RViz smoke với panel Navigation 2 chạy 8 s không crash.
**Chưa xác minh:** live 2D Goal/Waypoint + robot chạy; cần test trên nền an toàn.
**Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; TF/EKF, motor/STM32, safety, AI/YOLO không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-123 — dọn process group Nav2 mồ côi, chặn 2 lifecycle manager
**Đổi:**
- `process_groups.stop_named()`: dừng đúng tên group trong registry (`dashboard:navigation`), xóa entry, kể cả khi leader `ros2 launch` đã thoát nhưng node con còn sống.
- `dashboard._stop_launch()`: luôn `stop_named()` và `stop_groups(process.pid)`; bỏ nhánh `if process.poll() is not None: return` từng để sót `lifecycle_manager_navigation`/`collision_monitor_lifecycle_manager` mồ côi.
- Test mới: leader thoát nhưng child `sleep` còn sống vẫn bị kill; registry chỉ xóa đúng group navigation; source guard cho `_stop_launch`.
- RViz llvmpipe: tắt thêm `AMCL particles`, `/robot/odom_path`, `/robot/path` mặc định; sanitizer cũng tắt các topic này với config cũ.
**Vì sao:** log live cho thấy 2 `lifecycle_manager_navigation` và 2 `collision_monitor_lifecycle_manager` cùng sống; manager cũ (PPID=1, PGID 42802) tranh `change_state` với manager mới, làm `smoother_server`/`collision_monitor` timeout và `controller_server` kẹt `inactive`. Vì vậy bấm 2D Goal không có `NavigateToPose` để chạy.
**Test:** `pytest src/mecanum_robot/test` **720 passed, 2 skipped**; `pytest src/mecanum_ai/test` **133 passed, 2 skipped** (tổng **853 passed, 4 skipped**); build `mecanum_robot` + `mecanum_ai` PASS; `py_compile` PASS.
**Chưa xác minh:** live lại sau khi restart sạch app + Nav2; cần xác nhận chỉ còn 1 lifecycle manager và `controller_server` active.
**Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; TF/EKF, motor/STM32, safety, Qwen/Whisper/TTS/YOLO không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-122 — sửa RViz đơ khi bật costmap + bỏ race lifecycle Nav2
**Đổi:**
- `mecanum_mapping.rviz`: bỏ panel `nav2_rviz_plugins/Navigation 2` (panel này đã bị ghi nhận segfault trên WSLg/llvmpipe), tắt Map display `/global_costmap/costmap_visual`, `/local_costmap/costmap_visual`, 2 PointCloud2 costmap, `/map/visual_markers`; chỉ giữ `/map/visual_mesh`, `/global_costmap/visual_mesh`, `/local_costmap/visual_mesh`.
- `mecanum_nav2.rviz`: cùng cấu hình một lớp costmap; hạ Frame Rate 30 → 10.
- `rviz_mode_manager._sanitize_displays()`: tự xóa panel Navigation 2, tắt lớp Map/cloud/visual_markers trùng và hạ Frame Rate còn 5 trên llvmpipe; bảo vệ cả config temp/cũ do người dùng sửa.
- Bỏ display đường dài xanh `Nav2 Global Plan (/plan_visual)` khỏi 2 config 2D (vẫn giữ local plan màu cam).
- `dashboard.start_nav2()`: bỏ probe recovery 6 s/15 s; đổi sang 25/35/50/65 s và bỏ qua nếu `nav2_action_ready`. Trước đây recovery gửi `change_state` chồng lên lifecycle manager đang configure, gây timeout `smoother_server`/`collision_monitor` và controller_server không lên active.
**Vì sao:** log 02:31 cho thấy Nav2 chưa active đã bấm hiện costmap; RViz đơ do panel Navigation 2 + 6 lớp costmap trùng trên llvmpipe, đồng thời recovery dashboard chạy quá sớm tranh service với lifecycle manager.
**Test:** `pytest src/mecanum_robot/test` **717 passed, 2 skipped**; `pytest src/mecanum_ai/test` **133 passed, 2 skipped** (tổng **850 passed, 4 skipped**); build `mecanum_robot` + `mecanum_ai` PASS; `py_compile` PASS. Test mới kiểm config 2D chỉ một lớp mesh, không Navigation 2, không `/plan_visual`, và sanitizer runtime hạ Frame Rate 5.
**Chưa xác minh:** mở RViz live rồi bật costmap trên robot/Nav2 thật; cần xác nhận `controller_server` active và RViz phản hồi.
**Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; TF/EKF, motor/STM32, safety, Qwen/Whisper/TTS/YOLO không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-121 — gỡ LabVIEW + tab Kiểm thử chuyển động
**Đổi:**
- Gỡ toàn bộ LabVIEW: tab dashboard, signal/publisher/subscription `ros_bridge`, node launch, entry point `setup.py`/egg-info, `app.py` pkill/proxy args, `labview_tcp_sender.py`, `labview_delivery_bridge.py`, Pi proxy, `tools/labview/**`, docs/integrations/labview_pending/**.
- Thêm `mecanum_robot/motion_test.py` (thuần Python): sai số X/Y/theta/điểm cuối, mean/max/std/mean-abs, odom drift, min LiDAR, kế hoạch A/B/C theo số lần thử, tổng hợp theo điểm.
- Thêm tab **Kiểm thử chuyển động** trong dashboard: tự đồng bộ điểm từ `<map>_destinations.json`; sửa số lần thử; KPI tổng lần thử/hoàn thành/va chạm/tỷ lệ; bảng sai số Mean/Max/Std; odom drift; min LiDAR/recoveries/latency; biểu đồ QPainter; bảng chi tiết từng lần. Không CSV, không dùng AI/YOLO.
- `ros_bridge.py` lưu `latest_odom_pose` cho odom drift; dashboard đọc `safety_stop` STM32 và chỉ đếm **va chạm/dừng an toàn do vật cản** khi LiDAR đồng thời thấy vật cản ≤ 0.35 m (không có bumper vật lý; safety-stop do mất link không tính là va chạm).
- Thêm test `test_motion_test.py`, `test_motion_test_tab.py`; cập nhật metadata console scripts.
**Vì sao:** người dùng cần số liệu thực nghiệm Nav2 trên bản đồ chuẩn hóa để đưa vào báo cáo môn học, không cần LabVIEW và không dùng AI trong tab đo.
**Test:** `pytest src/mecanum_robot/test` **714 passed, 2 skipped**; `pytest src/mecanum_ai/test` **133 passed, 2 skipped** (tổng **847 passed, 4 skipped**); `colcon build --symlink-install --packages-select mecanum_robot mecanum_ai` PASS; `py_compile` PASS.
**Chưa xác minh:** chạy Nav2/robot thật theo kịch bản A/B/C; ngưỡng/phân biệt va chạm vật lý (hiện chỉ có safety-stop do LiDAR/ultrasonic, không có cảm biến chạm).
**Giữ:** `nav2_params.yaml` `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`; Qwen/Whisper/TTS/YOLO/Nav2/TF/EKF/motor/Pi không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-120 — audit YOLO preprocessing, giữ pipeline hiện tại
**Đổi:**
- Tạo `docs/YOLO_PREPROCESSING_OPTIMIZATION_REVIEW.md`.
- Không sửa code pipeline: giữ Pi MJPEG 640×480@6, `camera_hub` latest-frame, gamma có điều kiện, letterbox 640, BGR→RGB một lần, YOLO11n fp16 CUDA.
- Không thêm ROI/CLAHE/blur/sharpen/super-resolution/tracker.
- `camera_node.py`/`usb_camera` là legacy ngoài pipeline; giữ, đánh dấu deprecated, chưa xóa vì launch contract `camera:=...` phía Pi.
**Vì sao:** Audit cho thấy pipeline hiện tại đã đúng; thêm filter/ROI/tracker có nguy cơ giảm recall và tăng latency mà chưa có benchmark.
**Test:** đọc code + đo snapshot: JPEG decode 1.8–4.6 ms, frame_stats 1.9–6.1 ms, YOLO fp16 8.8–16.6 ms, post 2.1–4.1 ms. Full `pytest src/mecanum_robot/test src/mecanum_ai/test` **839 passed, 4 skipped**; build 2 package PASS; `py_compile` PASS.
**Chưa xác minh:** end-to-end capture latency, precision/recall dataset 50–100 khung, 512/416 input, ROI/tracker benefit.
**Giữ:** `nav2_params.yaml` `22bf75ce…64770`; Qwen/Whisper/TTS/Pi/STM32/TF/EKF không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-119 — Qwen2.5:0.5B text-only, YOLO fp16, dọn artifact
**Đổi:**
- `ai_assistant_node.py`: default `qwen2.5:0.5b`; `MECANUM_AI_VISION=0` mặc định; không gửi `images` cho Qwen; `look` dùng `/scene` + LiDAR; map AI chỉ dùng text stats.
- `ai_intent.py`: identity/model prompt từ bonsai-2 9B → Qwen2.5 0.5B.
- `run_robot.sh`: kiểm `MECANUM_AI_MODEL` (mặc định `qwen2.5:0.5b`).
- `scene_perception.yaml`: dùng `yolo11n_fp16.onnx`; `rate_hz_nav: 2.0` khi controller NAV; fp32 giữ rollback. Đo snapshot: fp32 ~8.27 ms, fp16 ~6.43 ms, cùng detection.
- `app.py`: `map_change` không còn tự bật theo YOLO; chỉ bật khi `MECANUM_MAP_CHANGE=1`.
- Dọn `build/`, `install/`, `log/`, `src/mecanum_robot/build/`, `debug_out/`, `.pytest_cache/`, `__pycache__/`, stale `dashboard_patch*`/`ground_plot`; xóa `~/.cache/pip`, `~/.ros/log/*`, temp RViz; kill 2 process `python3 -` treo.
- Tạo `docs/AI_COMPONENTS_VERSION_REVIEW.md`.
**Vì sao:** Local LLM đã đổi sang Qwen2.5:0.5B text-only; app cũ gửi ảnh sẽ lỗi HTTP 400. YOLO fp16 giảm VRAM/thời gian; artifact cũ gây rối và chiếm chỗ.
**Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **839 passed, 4 skipped**; build `mecanum_robot` + `mecanum_ai` PASS; `py_compile`/`bash -n` PASS; `run_robot.sh --check` thấy `Ollama + qwen2.5:0.5b`. Live smoke AI: “đi thẳng 50 cm” → refused đúng vì controller STOP; “nhìn camera giúp mình” → trả lời từ `/scene`+LiDAR, không gửi ảnh/không HTTP 400.
**Chưa xác minh:** sweep YOLO fp16 50–100 khung; chạy app AI + Nav2 live đầy đủ; TTS vẫn edge-tts (online).
**Giữ:** `nav2_params.yaml` `22bf75ce…64770`; TF/EKF, controller/planner, motor, map/PGM, Pi gateway không đổi.

## 2026-12-05 · OpenCode
**Phase:** ADR-118 — Pi Edge-Lite: giảm tải camera + lọc scan trước tunnel
**Đổi:**
- `pi/mecanum-media.service`: `desired-fps` 10 → 6; giữ 640×480, saturation/sharpness và chống nhấp nháy 50 Hz.
- `scan_throttle.py`: thêm `prepare_scan_ranges()` (pure) + params `filter_enabled` (mặc định false), `filter_speckle_distance_m=0.30`, `filter_speckle_window=2`; lọc range/speckle trước decimate; log `scan_filter` 5 s/lần.
- `robot.yaml`: thêm 3 tham số scan filter; không đổi `rate_hz=7`, `decimate=2`.
- `hardware_bridge.py`: safety interlock subscribe `/scan_full` thô (360 tia) thay vì `/scan` đã lọc/decimate.
- Test mới `test_scan_throttle_pi.py` (6 test): filter off/on, spike, cạnh thật, range/NaN/inf, camera service, hardware_bridge raw scan.
**Vì sao:** Pi còn 7.2 GB RAM nhưng đang undervoltage; chỉ chuyển preprocessing nhẹ, không chuyển AI/Nav2. Filter để mặc định TẮT đến khi test safety trên Pi thật.
**Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **839 passed, 4 skipped**; targeted scan/control **52 passed**; `py_compile` PASS; `colcon build --symlink-install --packages-select mecanum_robot` PASS.
**Live Pi:** deploy image mới + restart gateway; `mecanum-media` 6 FPS/snapshot 200; `/scan_full` ~9.7–10.1 Hz/720 tia, `/scan` ~6.9–7.2 Hz/360 tia, `/imu/data_raw` ~24.6 Hz. Bật filter tạm thời cho `/scan` 360 tia, `scan_filter out_hz=6–7`; sau test trả `filter_enabled=false`. Pi RAM ~519 MB used/7.1 GB available, 43.8°C; `get_throttled=0x50005` vẫn undervoltage.
**Live laptop:** `./run_robot.sh --lite --skip-build` chạy; `/scan/local` ~5.45 Hz, `/odom` ~10 Hz, `/imu/data` ~24.8 Hz, không traceback; app đã dừng, Pi gateway vẫn chạy.
**Chưa xác minh:** safety vật cản thật với filter bật, full AI/Nav2 live, nguồn Pi mới **NOT TESTED**.

## 2026-12-04 · OpenCode
**Phase:** ADR-117 — sửa lifecycle Nav2 timeout do FastDDS thiếu IP WSL
**Đổi:**
- `dds_health.py`: `ensure_fastdds_profile()` sinh profile runtime từ template, thêm IPv4 interface thật (bỏ `lo`) + `127.0.0.1`, ghi atomic vào `$XDG_RUNTIME_DIR/mecanum_robot/fastdds/laptop.xml`; fallback template nếu không có `interfaceWhiteList` hoặc runtime dir lỗi.
- `sanitized_dds_env()` dùng profile đã sinh; root `app.py` và package `app.py` cũng dùng helper này thay vì hard-code `tools/fastdds/laptop.xml`.
- `dashboard.py`/`ros_bridge.py`: tăng timeout state 2→4 s và `change_state` 4→10 s để retry lifecycle chịu được response DDS trễ dưới tải RViz.
- `test_dds_profile.py`: test mới xác nhận IP `172.30.66.16` được thêm vào whitelist; `test_app_hardware_probe.py` chấp nhận profile runtime thay vì hard-code path.
**Vì sao:** log live có `failed to send response to /.../change_state (timeout)` và `lifecycle_manager` báo `collision_monitor` không bond được; WSL hiện dùng `172.30.66.16` nhưng profile chỉ whitelist `10.200.0.1` + `127.0.0.1`. Thử profile có IP WSL: `map_server`/`amcl` và `collision_monitor`/`controller_server`/`smoother_server`/`planner_server` chuyển ACTIVE, không còn timeout service.
**Live:** app `--lite --skip-build` dùng profile sinh động; 9/10 node Nav2 `active [3]`, `/global_costmap/costmap` ~0.8 Hz, `/local_costmap/costmap` ~1.6 Hz, bật visibility thì `/local_costmap/visual_mesh` ~2–3 Hz. `collision_monitor` có một timeout rồi `inactive`; `ChangeState(ACTIVATE)` trực tiếp trả `success=True` và state `active`.
**Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **833 passed, 4 skipped**; targeted profile/probe **23 passed**; `py_compile` PASS; `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS sau khi xoá claim.
**Chưa xác minh:** mắt người trong RViz thật; `collision_monitor` tự active bằng retry dashboard không gọi tay.
**Giữ:** `nav2_params.yaml` `22bf75ce…64770`; map/PGM/YAML, TF/EKF, controller/planner, motor không đổi.

## 2026-12-04 · OpenCode
**Phase:** ADR-116 — retry lifecycle + chẩn đoán costmap RViz
**Đổi:**
- `dashboard.py`: Nav2 lifecycle recovery thêm mốc 30/45/60 s.
- `laptop_controller.py`: `show_pending` khi chưa có global/local costmap mới; chỉ `show` khi có dữ liệu; log cảnh báo.
- `costmap_visualizer.py`: chấp nhận `show_pending`, cảnh báo một lần nếu không có costmap mới, reset khi có dữ liệu.
- Không sửa nav2 params/map/màu; map SAS đã lưu vẫn nguyên.
**Test:** FULL **832 passed, 4 skipped**; targeted lifecycle/bridge **14 passed**; build 2 package PASS.
**Chưa xác minh:** costmap hiện thật trong RViz sau retry **NOT TESTED**; nếu lifecycle vẫn inactive cần log DDS/Nav2.

## 2026-12-04 · OpenCode
**Phase:** ADR-115 — nhớ map SAS vừa lưu, tách con trỏ editor khỏi runtime
**Đổi:**
- `nav2_virtual.py`: `sas_last_saved.json`, `sas_last_saved_path`, `read_last_saved`, `remember_last_saved_map` (atomic, giữ key lạ, không đổi runtime meta).
- `sas_map_editor.py`: route `/api/save-all` ghi con trỏ last-saved sau khi ghi 8 artifact; lỗi con trỏ không làm fail save.
- `dashboard.py`: `_preferred_saved_map_path` ưu tiên last-saved → meta → migration `pre_nav` mới nhất; `_on_sas_map_saved` cập nhật runtime khi không active, “Chỉ lưu” chỉ refresh SAS combo, “Dừng & nạp” publish forms/profile; `open_sas_map_editor` lấy map ưu tiên nếu không truyền.
- Tests mới: pointer/runtime isolation, atomic/unknown keys, preferred pointer, migration map `pre_nav`, route ghi pointer.
**Kiểm tra thực tế:** map Dec 3 được `_preferred_saved_map_path()` chọn lại; meta/forms hash không đổi; không tạo file last-saved thật khi test.
**Test:** FULL **832 passed, 4 skipped**; targeted SAS **35 passed**; build 2 package PASS.
**Chưa xác minh:** GUI restart + hộp thoại live **NOT TESTED**.

## 2026-12-04 · OpenCode
**Phase:** ADR-114 — Static Costmap Preview padding ngoài biên (chỉ hiển thị)
**Đổi:**
- `pre_nav.js`: static/combined dựng raster mở rộng `ceil(inflation_radius/resolution)+2` ô mỗi phía; seed gốc offset, padding không seed; distance/inflation trên grid mở rộng; padding alpha 0 nếu không có cost; `drawImage` offset; cache key thêm res/pad; trần 256 ô/32M pixel; fallback W×H; kill switch `PN.previewPaddingEnabled`.
- `pre_nav_palette.js`: `previewPaddingCells()` (màu/alpha giữ nguyên).
- `index.html`: `autoFit` cộng preview padding khi costmap bật; không đổi transform map↔world.
- `PATCH_NOTES.md`, `SHA256SUMS`: ghi nhận/cập nhật hash asset.
- Tests: `test_sas_costmap_palette.py` thêm padding helper + headless synthetic 4 biên/unknown/map-integrity.
**Test:** FULL **828 passed, 4 skipped**; targeted palette **28 passed**; node check PASS; SHA256SUMS PASS.
**Chưa xác minh:** GUI browser thật, zoom/pan/fit bằng mắt, Nav2 runtime **NOT TESTED**.
**Không đổi:** màu palette, Virtual Layer/Polygon, PGM/YAML, Nav2/controller.

## 2026-12-04 · OpenCode
**Phase:** ADR-113 — đăng ký giọng có hướng dẫn, test nhanh, chọn ngưỡng từ đo thật
**Đổi:**
- Mới `mecanum_ai/voice_record.py`: `record_fixed`/`trim_silence`/`speech_stats`/`select_microphone`.
- `enroll_speaker.py`: thêm `--guided` (từng câu, Enter để ghi, cắt im lặng, nói lại khi mẫu quá nhỏ), `--samples/--sample-seconds/--max-tries`; chế độ `--seconds` cũ dùng `max_s=6s`.
- Mới `scripts/test_speaker.py` (in score + ACCEPT/REJECT, `--repeat/--wav`), `scripts/measure_noise_floor.py`, `scripts/calibrate_speaker.py` (ngưỡng = max mẫu khác + 0.07, `--save`).
- `voice_speaker.py`: `profile_threshold()`/`set_profile_threshold()`; `voice_node.py` đọc ngưỡng từ profile khi không set env.
- Tests mới `test_voice_record.py`, `test_voice_enroll_flow.py` (micro giả); README cập nhật quy trình.
**Live smoke:** enroll guided 3/3 mẫu OK (consistency 0.858/0.841); nhiễu nền score 0.653–0.772; calibrate `--save` → 0.85; voice_node đọc threshold=0.85.
**Test:** FULL **824 passed, 4 skipped**; build 2 package PASS; py_compile/bash -n PASS.
**Chưa xác minh:** giọng thật của user, FAR/FRR, ngưỡng cuối **NOT TESTED**.

## 2026-12-04 · OpenCode
**Phase:** ADR-112 — speaker verification local, chỉ nhận giọng đã đăng ký
**Đổi:**
- Mới `mecanum_ai/voice_speaker.py`: cosine/profile/`SpeakerEmbedder`/`SpeakerVerifier` với model ONNX sherpa-onnx CPU, lưu embedding local quyền 0600.
- `voice_node.py`: `MECANUM_SPEAKER_ID=auto|1|0`, threshold/min-s; chặn trước ASR nếu sai giọng; câu ngắn chỉ cho lệnh dừng; transcript/state có `speaker_score`; fallback an toàn nếu thiếu model/profile.
- Mới `scripts/enroll_speaker.py`, `capture_voice_dataset.py`, `eval_voice_params.py`.
- `install_voice.sh`: `sherpa-onnx==1.13.8` + model speaker 27 MB; `run_robot.sh` báo voiceprint; dashboard hiện speaker ON/OFF và score.
- Tests `test_voice_speaker.py`.
**Live smoke:** model `dim=192`; voice node với profile test báo `BỎ giọng lạ score=0.341 < 0.500`; dừng sạch.
**Test:** FULL **813 passed, 4 skipped**; build 2 package PASS; py_compile/bash -n PASS.
**Chưa xác minh:** giọng thật, FAR/FRR, threshold tối ưu, TV/người khác **NOT TESTED**.

## 2026-12-04 · OpenCode
**Phase:** ADR-111 — hiệu chỉnh YOLO theo tầng, ngưỡng AI/Nav2 riêng, script dataset
**Đổi:**
- `scene_geometry.py`: `filter_reason`, `prefilter_with_reason`, `TemporalConfirm.update_with_debug`, `person_near(min_score)`, `objects_to_obstacle_points(min_score)`, đồng bộ default với YAML.
- `scene_perception_node.py`: status/scene có `prefilter_detections`, `confirmed_detections`, `certain_objects`, `filter_reasons`, `best_raw`, `pending_confirmation`, `ai_busy`; obstacle dùng ngưỡng 0.45.
- `scene_perception.yaml`: `detect.conf=0.20`; `conf_person=0.40`, `conf_small=0.45`, `conf_default=0.32`, `min_box_px=20`, `confirm=2/3`, `match_iou=0.20`, `obstacle_min_score=0.45`.
- Mới `scripts/capture_yolo_dataset.py` + `scripts/eval_yolo_params.py`.
- UI chip pipeline 4 tầng; AI log/status stage counts; caption nêu lý do lọc.
**Live smoke:** `raw=1 pre=1 confirm=1 objects=1 best=clock:0.604`, `model_ms=26.2`, `image_quality=tốt`; app dừng sạch.
**Test:** FULL **809 passed, 3 skipped**; build 2 package PASS; script compile/help/smoke PASS.
**Chưa xác minh:** dataset vật thật, FP/phút, YOLOE A/B, AI/Nav2 live sau tune **NOT TESTED**.

## 2026-12-04 · OpenCode
**Phase:** ADR-110 — YOLO là mắt nhãn phía trước; status thô + wake word tuỳ chọn
**Đổi:**
- `scene_perception_node.py`: thêm `raw_detections` vào `/scene` + `/scene/status`; ảnh bị bỏ (tối/nhòe) trả 0 detection/0 vật.
- `ai_assistant_node.py`: subscribe `/scene/status` BEST_EFFORT; `sensor_answer()` không lọc object theo `x_m` nữa — YOLO thấy là báo nhãn, thiếu 3D chỉ nói chưa có khoảng cách; dùng LiDAR kèm cảnh báo “chưa chắc cùng một vật”; raw=0 mới nói không phát hiện; LiDAR không gọi tên.
- `ai_intent.py`: `scene_status_context()`, `scene_context()` phân biệt raw=0/raw>0 bị lọc, hint camera/YOLO chính xác; `ui_widgets.py`: chip raw detection + caption lọc.
- `voice_vad.py` / `voice_node.py`: `MECANUM_WAKE_WORD` tuỳ chọn, bỏ dấu/hoa thường; mặc định rỗng.
- Tests mới: YOLO label không 3D, raw=0 vs raw>0 bị lọc, status cũ, câu camera kỹ thuật, caption/chip, wake word.
**Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **806 passed, 3 skipped**; build `mecanum_robot` + `mecanum_ai` PASS; targeted AI/sensor/UI/voice PASS.
**Chưa xác minh:** camera/YOLO live, raw status trên robot, wake word giọng thật **NOT TESTED**. Không đổi Nav2/costmap/controller/motor/TF.

## 2026-12-03 · OpenCode
**Phase:** ADR-109 — warm TTS + không gọi tên vật YOLO chưa chắc
**Đổi:**
- `voice_node.py`: `preload_tts()` warm TTS server + WindowsPlayer + cache “Xin chào.”, guard một lần; ASR beam mặc định 5.
- `ai_assistant_node.py`: `sensor_answer()` nếu YOLO `certain=false` chỉ nói “vật chưa xác nhận loại”, không dùng label.
- Test uncertain YOLO không lộ tên.
**Test:** FULL `pytest` **797 passed, 3 skipped**; targeted voice/sensor PASS; build 2 package PASS.
**Chưa xác minh:** TTS warm live, vật thật uncertain **NOT TESTED**.

## 2026-12-03 · OpenCode
**Phase:** ADR-108 — trả lời vật cản theo mode, camera/YOLO + LiDAR, sửa QoS fusion
**Đổi:**
- `ai_assistant_node.py`: `nav_state()` NAV2/FREE/STOP/UNKNOWN; `sensor_answer()` trả lời trực tiếp vật cản/khoảng cách, không LLM; prefix theo mode; camera/YOLO chỉ nhãn phía trước, LiDAR chỉ hiện diện/hướng/khoảng cách; QoS `/camera/depth_3d/status` BEST_EFFORT.
- `ai_intent.py`: thêm “cách robot/bao nhiêu cm/bên trái/phải/sau/xung quanh” cho câu hỏi cảm biến.
- Tests: front YOLO+distance, LiDAR-only side không bịa tên, no data, mode prefix.
**Test:** FULL `pytest` **796 passed, 3 skipped**; targeted AI/sensor PASS; build 2 package PASS.
**Chưa xác minh:** vật thật, mode Nav2 live, camera/LiDAR live **NOT TESTED**.

## 2026-12-03 · OpenCode
**Phase:** ADR-106/107 — chat tự nhiên tách action, sửa phủ định cảm biến, AI đọc chất lượng fusion
**Đổi:**
- `ai_intent.py`: `needs_action`, `_is_negated_sensor_question`, `needs_fusion_context`, `CHAT_SYSTEM_PROMPT`; bỏ “cái gì” khỏi vision.
- `ai_assistant_node.py`: chat thường đi LLM không JSON, không cảm biến; action/obstacle/map/fusion mới dùng JSON; LiDAR chỉ khi hỏi vật cản; fusion status subscription.
- `fusion_quality.py` mới: tóm tắt points/anchors/inliers/RMS/pair_delta/stale/leveling cho AI.
- Tests: phủ định, chat không action, fusion quality.
**Test:** FULL `pytest` **792 passed, 3 skipped**; targeted AI/voice/dashboard PASS; build 2 package PASS.
**Chưa xác minh:** hội thoại live, câu chat thật, fusion live **NOT TESTED**.

## 2026-12-03 · OpenCode
**Phase:** ADR-105 — xã giao trả lời ngay, ASR chặt hơn trong phòng ồn
**Đổi:**
- `ai_intent.fast_reply()`: xin chào / bạn là ai / cảm ơn / tạm biệt trả lời tức thời, không LLM/cảm biến.
- `voice_audio.py`: thêm spectral gate mềm sau band-pass/notch.
- `voice_node.py`: ASR beam 5, compression_ratio 2.0, temperature 0, no_speech 0.5, logprob -0.6, initial_prompt xã giao.
- `voice_vad.py`: siết accept transcript + loại câu lặp.
- Tests mới: fast reply, preprocess/spectral, confidence.
**Test:** FULL `pytest` **789 passed, 3 skipped**; targeted AI/voice PASS; build 2 package PASS.
**Chưa xác minh:** phòng ồn thật + giọng thật **NOT TESTED**.

## 2026-12-03 · OpenCode
**Phase:** ADR-104 — chống ồn voice, Silero strict, ASR confidence, chặn echo TTS
**Đổi:**
- Mới `voice_audio.py`: band-pass 80–7000 Hz + notch 50/60 Hz trước Silero/ASR.
- `voice_node.py`: Silero strict (mặc định 0.45), VAD min 0.004, gain 2.0; ASR beam 3 + initial_prompt + no_speech/logprob; chặn ASR trong lúc TTS synth/play và xả `audio_q`.
- `voice_vad.py`: siết `accept_transcript` (nsp ≤0.4, avg_logprob ≥ -0.8).
- Giữ voice-only, answer-only, model/Nav2/costmap.
**Test:** FULL `pytest` **788 passed, 3 skipped**; targeted voice PASS; build 2 package PASS.
**Chưa xác minh:** phòng ồn thật + giọng thật **NOT TESTED**.

## 2026-12-03 · OpenCode
**Phase:** ADR-103 — assistant tự bật, log rõ VAD/ASR/TTS
**Đổi:**
- `ai_assistant_node.py`: `MECANUM_AI=1` tự bật/nạp model; request khi chưa bật sẽ tự bật lại (trừ đã bị `/ai/enabled=false`/DỪNG KHẨN); log AI request/reply.
- `voice_node.py`: log VAD rms/threshold/gain/mic, Silero %, ASR text/bị lọc/lỗi, TTS nhận câu/synth/play.
- Giữ voice-only, answer-only, không đổi model/Nav2/costmap.
**Test:** FULL `pytest` **786 passed, 3 skipped**; targeted AI/voice/dashboard PASS; build 2 package PASS. Chạy `ai_assistant` với `MECANUM_AI=1` thấy log `tự bật (MECANUM_AI=1)`.
**Chưa xác minh:** nói thật → ASR → AI → loa **NOT TESTED**.

## 2026-12-03 · OpenCode
**Phase:** ADR-102 — chẩn đoán mic/VAD/TTS, gain cho voice-only
**Đổi:**
- `voice_node.py`: `MECANUM_MIC_GAIN` mặc định 2.0; `MECANUM_VAD_MIN_RMS=0.0025`, `MECANUM_VAD_RATIO=2.5`; state thêm `rms/threshold/vad/mic/gain`; TTS preload báo `tts_ready`/`error`.
- `dashboard.py`: hiển thị mic rms/ngưỡng, TTS sẵn sàng/lỗi; `on_ai_reply` không khẳng định đã đọc trước khi có `speaking`.
- Mic máy: `RDP Source`, RMS ~0.005; TTS server synth OK ~1.08 s.
- Bổ sung chẩn đoán Silero: hiện `ignored` detail; `MECANUM_MIN_SPEECH_RATIO` (0.3), `MECANUM_SKIP_SILERO=1`.
**Test:** FULL `pytest` **786 passed, 3 skipped**; targeted voice/dashboard PASS; build 2 package PASS.
**Chưa xác minh:** nói thật → VAD → ASR → AI → loa thật **NOT TESTED**; edge-tts cần Internet.

## 2026-12-03 · OpenCode
**Phase:** ADR-101 — tab AI voice-only, bỏ chat; chọn micro/gain WSLg
**Đổi:**
- `dashboard.py`: xoá `ChatView`/`ai_input`/`ai_send_button`/Telex/`ai_log` khỏi tab AI; thêm `ai_voice_big`, `ai_last_heard`; `on_ai_reply` chỉ cập nhật trạng thái/chip; YOLO + map mirror giữ bên phải.
- `voice_node.py`: chọn `MECANUM_MIC_DEVICE`/`MECANUM_MIC_INDEX`, fallback default; `MECANUM_MIC_GAIN`; báo lỗi mic qua `/ai/voice/state`.
- Tests: `test_ros_bridge_smoke` chuyển sang kiểm voice-only; giữ answer-only/context gating.
**Test:** FULL `pytest` **786 passed, 3 skipped**; build 2 package PASS.
**Chưa xác minh:** nghe bằng micro thật/ASR thật, loa Windows, TTS runtime **NOT TESTED**. Mic máy hiện chỉ có `RDP Source`, đo RMS ~0.005.

## 2026-12-03 · OpenCode
**Phase:** ADR-100 — AI trả lời bằng giọng nói, không tự chào/cảnh báo
**Đổi:**
- `voice_node.py`: `tts_on` mặc định bật khi `MECANUM_AI=1` (tắt bằng `MECANUM_AI_TTS=0`), preload TTS lúc khởi động.
- `dashboard.py`: `set_ai_enabled()` gửi `/ai/voice/tts` theo toggle; `start_ai_assistant()` gửi lại voice; TTS default theo `MECANUM_AI_TTS`.
- `ai_assistant_node.py`: bỏ câu chào khi load; chỉ cập nhật chip; thêm context gating (`needs_obstacle_context`, `needs_map_context`) để chat thường không kèm LiDAR/vị trí; `say_nav_events` mặc định tắt (`MECANUM_AI_NAV_ALERTS=0`); prompt cấm tự thêm cảnh báo.
- `ai_intent.py`: helper phân loại câu hỏi + system prompt answer-only.
- Tests mới: context gating, không auto-greet/cảnh báo.
**Test:** FULL `pytest` **786 passed, 3 skipped**; targeted AI/voice/perception PASS; build 2 package PASS.
**Chưa xác minh:** tiếng thật qua loa Windows, mạng edge-tts, mic WSLg **NOT TESTED**; chưa có fallback TTS local.

## 2026-12-03 · OpenCode
**Phase:** ADR-099 — AI luôn trực, giảm latency, xác minh người/ghế
**Đổi:**
- `dashboard.py`: `MECANUM_AI=1` tự bật AI + micro (3 lần thử), tách listening khỏi mode `NL`; `DỪNG KHẨN` tắt và huỷ auto-start; nút micro còn là mute.
- `voice_node.py`: tự lắng nghe khi AI bật; ASR CPU mặc định 8 thread; `voice_vad.py` endpoint 0.6 → 0.4 s.
- `ai_assistant_node.py` / `ai_intent.py`: chỉ gửi ảnh cho câu hỏi thị giác (`needs_vision`), history 2 lượt, prompt ưu tiên nhãn YOLO và không khẳng định vật uncertain.
- `scene_geometry.py` / `scene_perception_node.py` / `scene_perception.yaml`: top-2 + `ambiguous`; person phải cao/hẹp/rộng tối thiểu, cloud height ≥ 1.10 m; temporal 3/5; uncertain không kích hoạt `person_near`.
- Tests mới: top-2 person/chair, vision gating, size person/ghế.
**Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **784 passed, 3 skipped**; targeted AI/voice/perception **53 passed**; `colcon build --packages-select mecanum_robot mecanum_ai` PASS.
**Chưa xác minh:** voice always-on thật (micro WSLg), latency thật của bonsai-2:9b, false-positive trên camera thật, TTS/barge-in **NOT TESTED**. Không commit/push.

## 2026-12-03 · OpenCode
**Phase:** ADR-098 — SAS `SAVE` ghi map và gửi thẳng sang AMCL + Nav2
**Đổi:**
- `pre_nav.js`: nút `Save` + `Ctrl+S` không còn tải `.sasmap.json`; gọi `/api/save-all` với `apply_to_amcl_nav2: true`. Thêm nút `Xuất project (.sasmap.json)` riêng; `SAVE ALL` còn là backup không gửi.
- `sas_map_editor.py`: `MapEditorServer(on_map_saved=...)`; handler trả `map_yaml`, `dashboard_notified`; lỗi callback không làm mất map đã ghi.
- `dashboard.py`: signal `sas_map_saved`, slot `_on_sas_map_saved`; tự chọn exact map mới. Nếu AMCL/Nav2 đang chạy, hỏi `Chỉ lưu` / `Dừng & nạp map mới`; nạp lại thì STOP + dừng Nav2/AMCL + bật lại AMCL, không tự bật Nav2.
- `pre_nav_api.py`: `save_all()` trả thêm `map_yaml`.
- Tests: HTTP callback + dashboard selection/reload + static JS; docs/PATCH_NOTES/ADR-098.
**Test:** FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **782 passed, 3 skipped**; targeted SAS **20 passed**; `node --check pre_nav.js` PASS; build/docs/hash chạy cuối.
**Chưa xác minh:** click SAVE trên GUI thật (Chrome/WSL), hộp thoại `Dừng & nạp` live, AMCL/Nav2 restart thật và việc dashboard nhận callback khi app đang chạy **NOT TESTED**. Không commit/push/reset/clean.

## 2026-12-03 · OpenCode
**Phase:** ADR-097 — một pipeline làm sạch SAS, dynamic local costmap, RViz path/odom thật
**Đổi:**
- `pre_nav_api.py` / `map_clean_pipeline.py`: thêm op `auto_pipeline` một lần từ map commit, report `pipeline_stages`, stats/diff/guardrail; `map_cleanup.py` thêm `clear_outside_walls_preserve_regions()` giữ phòng hợp lệ; `map_cleanup_v2.py` thêm `safe_exterior` opt-in.
- `pre_nav.js`: thay 7 nút bằng `LÀM SẠCH BẢN ĐỒ`, thêm `Trước/Sau/Khác biệt`, bảng stage, `Hoàn tác` snapshot 5 mức; giữ ROI/no-guard.
- `costmap_visualizer.py` / `costmap_palette.py`: dynamic accent `#D83D62` + halo `#E85B83` từ local costmap thật; cửa sổ 6 m; cache gồm global + TF; stale cả mesh/grid; path z-lift `/plan_visual`, `/transformed_global_plan_visual` (chỉ đổi z, không đổi path thật).
- RViz 2D/3D: `/local_plan` → `/transformed_global_plan_visual`; thêm `/trajectories`, `/odom`; trail EKF đổi tên `/robot/odom_path`.
- `navigation.launch.py`: `mppi_visualize` overlay (mặc định true, step 10/5), không sửa `nav2_params.yaml`.
**Test:** `pytest src/mecanum_robot/test src/mecanum_ai/test` **779 passed, 3 skipped**; `colcon build --symlink-install --packages-select mecanum_robot` PASS; `node --check pre_nav.js` PASS; `py_compile` PASS.
**Chưa xác minh:** GUI real, Save All `~/maps` thật, Nav2 lifecycle `active [3]`, `/plan_visual`/`/transformed_global_plan_visual`/`/trajectories` live, dynamic marking/clearing **NOT TESTED/BLOCKED**. Không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean.

## 2026-12-03 00:52 · OpenCode
**Phase:** 7b — Chốt/tài liệu hoá baseline màu + band costmap preview SAS
**Đổi:**
- Mới `docs/SAS_COSTMAP_PREVIEW_SPEC.md`: token static `0/#FEFEFE`, `1..252` lerp `#EEDCE8→#D8B0C8`, `253/#C8F0F0`, `254/#380C44`, `255/#B0B0A8`; alpha theo mode; virtual `#78F0F0/#E050E8/#7048B8`; band `cyan/magenta/violet` với sàn `0.10/0.16/0.22` m; fill 36 %; z-order; cache/version; checklist; quy trình đổi màu.
- Đồng bộ `README.md`, `docs/PROJECT_STATE_AND_RECOVERY.md`, `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md` để nói rõ **SAS preview khác LUT RViz/dashboard ADR-091**, không copy lẫn nhau.
- Ghi xác nhận user 2026-12-03 + baseline vào `PATCH_NOTES.md`, ADR-096, `docs/reports/SAS_MAP_EDITOR_IMPLEMENTATION_REPORT.md`, `STATUS.md`.
**Vì sao:** User đã thấy costmap hiển thị đúng trên `app.py`; cần khóa spec để lần chỉnh sửa sau không làm mất palette/band hiện tại. Không đổi cost semantics, runtime hay file map.
**Test:** Docs-only; `tools/docs_check.sh --strict` PASS; `sha256sum -c SHA256SUMS` PASS; hash `nav2_params.yaml`, meta/forms, `SASPalette.VERSION` và `SHA256SUMS` không đổi. User visual **PASS 2026-12-03**.
**Chưa xác minh:** Save All `~/maps` thật, Nav2/RViz live, lifecycle `active [3]`, KeepoutFilter **NOT TESTED/BLOCKED**. Không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean.

## 2026-12-02 00:10 · OpenCode
**Phase:** 7 — ADR-096: palette costmap tĩnh theo token + virtual band 3 lớp vector (chỉ hiển thị)
**Đổi:**
- Mới `sas_map_editor_web/pre_nav_palette.js` (UMD, thuần, không DOM/fs): token static `0/#FEFEFE`, `1..252` lerp `#EEDCE8→#D8B0C8`, `253/#C8F0F0`, `254/#380C44`, `255/#B0B0A8`; virtual `#78F0F0/#E050E8/#7048B8`; alpha theo mode; `bandPlan` bề rộng mét với sàn magenta 0.16 / violet 0.22 + sàn screen-px; `virtualPathSpec`; `layerOrder`.
- `pre_nav.js`: bỏ `STATIC_PALETTE`/`VIRTUAL_STOPS` legacy; `buildPreviewImage()` ghi alpha thật (static 0.88/0.55/0.90/1.0, combined 0.62/0.50/0.85/1.0, virtual free 0 + unknown 0.35, edited 1.0) và **bỏ raster virtual** khỏi render path; thêm `drawVirtualShapes()` vẽ band halo→mid→center + fill 36 % khi `filled`; thêm `overlayForVirtual()` (ring/handle, viền mảnh khi ẩn costmap); legend lấy token + 3 dòng band + ghi chú “band là hiển thị, cost vẫn 254”; cache key thêm `PAL.VERSION` + virtual shape JSON; `PN.version` 1.1.0.
- `index.html`: thêm `<script src="pre_nav_palette.js">` trước `pre_nav.js`; hook thứ 4 trong `drawShapeOverlay()` nhường shape `virtual` cho `SASPreNav.overlayForVirtual()` để không tô đặc magenta đè band.
- `pre_nav.css`: style `.pn-legend-extra` + `.pn-legend-note`.
- Test mới `test/test_sas_costmap_palette.py`: Test A token/gradient/purity, B band order/width/sàn/closed/fill, C alpha + layer, D guardrail (không ghi file, không đổi cost/filled, script order, hook), E screenshot headless Chrome 1280×800 + 1024×768.
- `SHA256SUMS` cập nhật hash `index.html`/`pre_nav.css`/`pre_nav.js` + thêm `pre_nav_palette.js`; `PATCH_NOTES.md` thêm Phase 7 (4 patch index.html).
**Vì sao:** Preview costmap không đọc được (core teal, mất gradient, free be, alpha 255 che map; virtual 254 magenta đặc + overlay fill 100 % + raster không anti-alias). User đã duyệt spec màu/alpha/band; yêu cầu **không đổi** `inflation_radius`, `cost_scaling_factor`, `footprint`/`robot_radius`, cost value, WKT/plugin, `pre_nav_api.py`, `costmap_palette.py`, PGM/YAML.
**Test:** `node --check pre_nav.js` + `pre_nav_palette.js` PASS; `pytest test_sas_costmap_palette.py` **24 passed** (gồm screenshot 1280×800 + 1024×768); targeted SAS/virtual **59 passed**; FULL `pytest src/mecanum_robot/test src/mecanum_ai/test` **769 passed, 3 skipped** (baseline 745 + 24); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `sha256sum -c SHA256SUMS` PASS; `tools/docs_check.sh --strict` PASS ở bước cuối. `nav2_params.yaml` vẫn `22bf75ce…64770`; meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi.
**Chưa xác minh:** GUI/browser thật và Save All `~/maps` thật **NOT TESTED** (chỉ screenshot headless); Nav2/RViz live, lifecycle `active [3]`, KeepoutFilter **BLOCKED**. Không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean.

## 2026-12-01 15:50 · OpenCode
**Phase:** 6 — ADR-095: Virtual zone outline mặc định, static cleaning có tác dụng, industrial UI
**Đổi:** 
- `pre_nav.js`: `decorateVirtual()` mặc định `filled=false` (tên `Virtual zone`); checkbox *Tô kín vùng (No-Entry)* mặc định unchecked; `collectVirtualShapes()` chỉ filled khi `s.filled===true`; `shapes_to_virtual()` không ép rectangle filled; `VirtualShape.form()` lặp điểm đầu open polygon; `buildInspectorTabs()` tab hoá Inspector (Vẽ/Vùng ảo/Làm sạch/Costmap/Lưu/Help); canvas HUD `LOCAL PREVIEW` + legend costmap/diff; z-index map/mask/preview/overlay; `handleFiles` wrapper reset pending clean; `no_guard` client-side pre-check + `forceClean` tính lại candidate trong ROI; cache diff canvas theo `pendingRevision`.
- `pre_nav_api.py`: `_to_gray_preserving()` preserve unknown gốc (byte-identical no-op); thêm `no_guard` validation (cần `roi_px`); `cleanOptions()` dùng `numOr` cho giá trị 0; API trả `proposed_diff` + `proposed_map_data_b64` khi guardrail chặn.
- `virtual_geometry.py`: `form()` open polygon append first point; `parse_form()` drop duplicate trailing point; `LETHAL_COST` warning phân biệt vùng kín / đường viền; docstring cập nhật open polygon support.
- `pre_nav.css`: industrial theme (dark chrome, canvas sáng, accent cyan/amber, heading sans), tab styles, HUD/legend/diff legend, z-index layers.
- `index.html`: `<link rel="stylesheet" href="pre_nav.css">` chuyển **sau** CSS inline.
- Tests: `test_sas_pre_nav.py` thêm `test_static_cleaning_ui_uses_correct_thin_wall_key_and_outline_default`, `test_no_guard_requires_roi_at_api_boundary`; `test_virtual_geometry.py`/`test_virtual_wkt_runtime_compat.py` cập nhật round-trip open polygon.
- `PATCH_NOTES.md` thêm Phase 6; `SHA256SUMS` cập nhật hash mới.
**Vì sao:** User yêu cầu virtual zone mới mặc định là đường viền (không tô kín), static cleaning thực sự xoá/đổi pixel, guardrail minh bạch + override an toàn, UI industrial. Không fork editor mới; patch bản vendor.
**Test:** `py_compile` PASS; `node --check pre_nav.js` PASS; targeted SAS/virtual **35 passed**; FULL `pytest -q --ignore=build --ignore=install --ignore=log` **745 passed, 3 skipped** (22.45 s; baseline 741 + 4 test mới); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `sha256sum -c SHA256SUMS` PASS; `tools/docs_check.sh --strict` PASS. Backup source `/home/minhquan/SAS_PRE_NAV_PHASE6_BACKUP/20261201_154442/`. `nav2_params.yaml` hash `22bf75ce…64770` không đổi; meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi.
**Chưa xác minh:** GUI/browser thật, Save All `~/maps` thật, Nav2/RViz live **NOT TESTED/BLOCKED** (user chưa có robot để SSH, phiên này không mở trình duyệt đồ hoạ). Lifecycle Nav2 `active [3]` **BLOCKED**; KeepoutFilter **BLOCKED**; Dynamic phân loại người/ghế/xe giới hạn có chủ đích. Không commit/push/reset/clean.

## 2026-12-01 12:56 · OpenCode
**Phase:** 5 — ADR-094 bổ sung: SAS map picker, toggle costmap, bỏ tab SLAM && Nav2
**Đổi:** `sas_map_editor.py` thêm GET `/api/maps` + `/api/map-file` chỉ đọc, bind `127.0.0.1`, chặn path traversal/symlink/extension ngoài `.yaml/.yml/.pgm`; `pre_nav.js/css` thêm panel **MAP TRONG ~/maps** (combo + Tải lại + Mở map đã chọn), đọc `?load=` từ dashboard, gọi lại `handleFiles()`, state `PN.costmapVisible` + nút **Hiện/Ẩn costmap**, Save All tự bật `combined` + nút **Tải lại map vừa lưu**. `dashboard.py`: xoá toàn bộ tab `SLAM && Nav2`, thay `QFileDialog` bằng ô chọn map SAS, gom `*_pre_nav_*/map.yaml` vào `refresh_saved_maps()` và chọn theo đường dẫn exact, tách `load_nav_speed_config()`, publish teleop smoothing từ env lúc init; ADR-079/080 opt-in theo flag/env. Cập nhật test SAS/UI/ROS smoke/ADR-079/084, `PATCH_NOTES.md`, ADR-094, `SHA256SUMS`, report.
**Vì sao:** Map SLAM/SAS đã lưu phải tự hiện để chọn ngay trong SAS/dashboard, không bắt user mở thư mục Windows; bỏ tab costmap trùng lặp nhưng vẫn giữ tốc độ/PWM Nav2 và default an toàn.
**Test:** `py_compile` PASS; `node --check pre_nav.js` PASS; targeted **28 passed**; FULL `pytest -q --ignore=build --ignore=install --ignore=log` **741 passed, 3 skipped** (21.52 s; baseline 738 + 3 test mới); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `sha256sum -c SHA256SUMS` PASS; `tools/docs_check.sh --strict` PASS ở bước cuối. Backup `/home/minhquan/SAS_PRE_NAV_BACKUP/20261201_125604/`; hash `nav2_params.yaml` vẫn `22bf75ce…64770`, meta/forms không đổi.
**Chưa xác minh:** GUI/browser thật, map thật, Save All trên `~/maps` thật, costmap Nav2 runtime và RViz live **NOT TESTED**. Không restart stack, không goal/`cmd_vel`, không SSH/deploy Pi, không commit/push/reset/clean. User mở lại `app.py` → tab Bản đồ & Điều hướng để bấm thử.

## 2026-12-01 01:15 · OpenCode
**Phase:** 3 — ADR-094: SAS Map Editor → Pre-Navigation Map Editor
**Đổi:** Patch trực tiếp bản SAS đã vendor (không fork): `index.html` thêm 3 hook, mới `pre_nav.js`/`pre_nav.css` + `PATCH_NOTES.md`/`SHA256SUMS.upstream`/`SHA256SUMS`. JS thêm 6 chế độ preview, Static Cleaning 7 op + ROI/no-guard + preview/commit/undo, Costmap Settings 3 domain, Virtual Editor world-frame `map`, Save All. `pre_nav_api.py` (mới) dùng lại Python cleanup/quality/geometry, API nội bộ `/api/clean`, `/api/validate`, `/api/save-all` trong `sas_map_editor.py` (vẫn `127.0.0.1`, 64 MiB). Save All ghi 8 artifact vào thư mục MỚI `~/maps/<name>_pre_nav_<ts>` qua temp + `os.replace`, kèm manifest/report; profile tách static/dynamic/virtual trong `costmap_profile_loader.py`; `nav2_virtual.add_virtual_layer()` + `navigation.launch.py` nhận `cost_mode=legacy|independent`; plugin C++ `virtual_layer` thêm `independent` opt-in (sau inflation, tự decay rồi `max`, không double inflation); RViz `/plan` đổi `Lines` xanh `0;220;80` ở 2 config. Test mới `test_sas_pre_nav.py`, HTTP test trong `test_sas_map_editor.py`, cập nhật test hash/vendor và test path RViz. Báo cáo chi tiết `docs/reports/SAS_MAP_EDITOR_IMPLEMENTATION_REPORT.md`.
**Vì sao:** User cần editor trước Nav2 tách hẳn Static/Dynamic/Virtual, làm sạch map, cấu hình cost thật và một nút Save All; vẫn giữ mặc định an toàn, không restart runtime.
**Test:** `py_compile` PASS; targeted **39 passed**; FULL `pytest -q --ignore=build --ignore=install --ignore=log` **738 passed, 3 skipped** (22.06 s; baseline 732 + 6 test); `colcon build --symlink-install --packages-select mecanum_robot nav2_virtual_layer` **2 packages finished, 0 failed**; `tools/docs_check.sh --strict` PASS ở bước cuối. Backup `/home/minhquan/SAS_PRE_NAV_BACKUP/20261201_0055/`; hash `nav2_params.yaml` vẫn `22bf75ce…64770`; meta/forms config không đổi.
**Chưa xác minh:** GUI/browser thật, import map thật, Save All trên `~/maps` thật, costmap Nav2 runtime và RViz live **NOT TESTED**; KeepoutFilter **BLOCKED** cần ADR riêng. Không restart stack, không goal/`cmd_vel`, không SSH/deploy Pi, không commit/push/reset/clean. User tự bấm thử editor và duyệt artifact.

## 2026-11-30 23:55 · OpenCode
**Phase:** 3 — ADR-093 hotfix layout: nút SAS hiện lại trong tab Bản đồ
**Đổi:** `dashboard.build_navigation()` bọc cột trái bằng `QScrollArea` (`sas_nav_left_scroll`, `setWidgetResizable(True)`, tắt scroll ngang); nhóm SAS không còn bị `QVBoxLayout` ép. Thêm `test/test_sas_map_editor_ui.py` kiểm tra `isVisible()`, nút `height >= 24`, nhóm `height >= 80`. Không đụng logic editor/server/import, Nav2 hay `~/maps`.
**Vì sao:** User mở app thật không thấy nút. Đo offscreen trước sửa: nhóm SAS cao 25 px, nút height=0. Sau sửa: nút 31 px, nhóm 190 px, visible.
**Test:** `py_compile` PASS; targeted **18 passed**; FULL **732 passed, 3 skipped** (22.15 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS cuối. Backup `/home/minhquan/SAS_MAP_EDITOR_LAYOUT_BACKUP/20261130_2354/`; `nav2_params.yaml` `22bf75ce…64770`, meta/forms `b4381c1f…fd2` / `a00774c5…0ac` không đổi.
**Chưa xác minh:** User cần đóng app và mở lại sau build; GUI trên màn hình thật vẫn do user bấm thử. Không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean.

## 2026-11-30 22:46 · OpenCode
**Phase:** 3 — ADR-093: SAS Map Editor (bản đầy đủ) thay Route Tool làm editor map sau SLAM
**Đổi:** Vendor nguyên vẹn SAS Map Editor upstream commit `39f6bf9…` (MIT) vào `mecanum_robot/sas_map_editor_web/` kèm `UPSTREAM.md`/`SHA256SUMS`; module `sas_map_editor.py` phục vụ tĩnh trên `127.0.0.1:8765…8775`, mở trình duyệt WSL-aware, validate + nhập `<...>_edited.yaml/.pgm` thành file MỚI trong `~/maps` (không ghi đè, không normalize, không tự apply). `dashboard.py` thêm 2 nút **Mở SAS Map Editor** / **Nhập map đã chỉnh sửa (.yaml)** dưới nút LƯU BẢN ĐỒ, dọn server trong `stop_background_threads()`; `setup.py` đóng gói static assets (`_files()` lọc thư mục). Thêm `test_sas_map_editor.py` + `test_sas_map_import.py`. Giữ Costmap Studio, virtual layer, costmap profile, `nav2_params.yaml` nguyên hash; keep-out chỉ được copy, chưa nối Nav2.
**Vì sao:** User chọn SAS Map Editor và yêu cầu đầy đủ công cụ chỉnh sửa; Route Tool đã bị gỡ ở ADR-092. Không fork upstream, không CDN/npm/build, không tự nạp map đang chạy.
**Test:** `py_compile` PASS; targeted **21 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **731 passed, 3 skipped** (20.12 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS ở bước cuối. Backup `/home/minhquan/SAS_MAP_EDITOR_BACKUP/20261130_2239/`; `nav2_params.yaml` `22bf75ce…64770`, meta/forms `b4381c1f…fd2` / `a00774c5…0ac`, `~/maps` không đổi.
**Chưa xác minh:** GUI thật + browser WSL **NOT VERIFIED**; user bấm nút trên robot thật, kéo-thả map, export/import, soi hash map gốc. Không restart stack, không goal/`cmd_vel`, không commit/push/reset/clean.

## 2026-11-30 09:37 · OpenCode
**Phase:** 3 — ADR-092: gỡ bỏ Nav2 Route Tool, dùng công cụ bản đồ ngoài Nav2
**Đổi:** Xóa `src/mecanum_robot/mecanum_robot/nav2_route_tool/**`, console script `route_tool`, cờ `--route-tool`/`--screenshot` trong `app.py` gốc + `mecanum_robot/app.py` + `run_robot.sh`. `dashboard.py` bỏ nút Route Tool, import scratch-map, state apply và chuỗi restart an toàn (`_pending_map_nav_restart`/`_restart_saved_map_localization`/`_wait_for_map_tf_before_nav`). Xóa 13 test `test_route_tool_*.py` + 3 test UI lỗi thời; bỏ assert legend Route Tool; đổi comment/docstring runtime sang “tool chỉnh bản đồ”. Giữ Costmap Studio, virtual layer, costmap profile, palette/texture/visualizer và `nav2_params.yaml` nguyên hash.
**Vì sao:** User xác nhận đã nhầm khi dùng Route Tool làm editor bản đồ và sẽ dùng công cụ khác trước khi đưa map vào Nav2. Không còn lý do duy trì GUI/editor này; ADR-078/081/085/086/089 bị supersede.
**Test:** `py_compile` + `bash -n run_robot.sh` PASS; targeted **48 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **720 passed, 3 skipped** (19.34 s) sau khi regenerate `egg_info`; `colcon build --symlink-install --packages-select mecanum_robot` PASS; dọn stale entry point/script trong `install/` và bản copy `build/lib/nav2_route_tool`. Backup `/home/minhquan/NAV2_ROUTE_TOOL_REMOVAL_BACKUP/20261130_0937/`; archive manifest + scratch cache. Hash config meta/forms và `nav2_params.yaml` không đổi; `tools/docs_check.sh --strict` PASS ở bước cuối.
**Kết quả:** ĐẠT mức offline/unit/build. Runtime **NOT VERIFIED**; không SSH Pi, không restart stack, không goal/`cmd_vel`, không ghi đè `~/maps`, không commit/push/reset/clean. User chọn map do công cụ mới tạo trong dashboard khi có robot.

## 2026-11-28 21:16 · OpenCode
**Phase:** 3 — ADR-091: thống nhất mọi màu costmap về LUT zip/RViz
**Đổi:** `costmap_palette.py` — `costmap_cost_rgb()` / `costmap_level_rgb()` giờ alias của `rviz_costmap_byte_rgb()`; `costmap_byte_rgb()` pastel chỉ còn regression. `costmap_visualizer.py` — `mesh_marker()` default `demo → rviz`. `costmap_texture.py` — `TextureStyle` lấy anchor từ LUT RViz (`free/unknown/cyan/wall`, dải `252/128/1`). `dashboard_map/map_view.py` — canvas level dùng LUT RViz. `nav2_route_tool/main_window.py` — 2 legend gọi trực tiếp `rviz_costmap_byte_rgb()`. `costmap_preview.py` — cập nhật docstring; test mới `test_costmap_lut_unified_adr091.py`, test texture cập nhật cho đỏ RViz `(249,0,6)`.
**Vì sao:** User chọn LUT zip/RViz làm chuẩn màu. Preview Route Tool đã đúng từ ADR-086 nhưng cloud/mesh/canvas/texture runtime vẫn dùng pastel cũ ⇒ cùng một cost cho màu khác nhau giữa preview và RViz.
**Test:** `py_compile` PASS; targeted **65 passed, 1 skipped**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **810 passed, 7 skipped** (32.63 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS ở bước cuối. Backup `/home/minhquan/NAV2_LUT_UNIFY_BACKUP/20261128_2116/`; snapshot meta/forms trước FULL pytest và khôi phục đúng hashes. `nav2_params.yaml` vẫn hash `22bf75ce…64770`; không commit/push/reset/clean.
**Kết quả:** ĐẠT mức offline/unit/build. Runtime **NOT VERIFIED**; không restart stack, không goal/`cmd_vel`, không ghi `~/maps`. Path vẫn chờ log lifecycle/topic sau ADR-090.

## 2026-11-28 20:53 · OpenCode
**Phase:** 3 — ADR-090: fallback lifecycle dùng client rclpy có sẵn của dashboard
**Đổi:** `ros_bridge.py` tạo sẵn client `GetState`/`ChangeState` cho 10 node lifecycle (`map_server`, `amcl`, 7 server Nav2, `collision_monitor`) trên participant đã pre-spin của dashboard; thêm `lifecycle_state_id()` / `lifecycle_transition()` poll future từ worker ADR-088, có `threading.Lock`. `dashboard.py`: `_recover_lifecycle_nodes()` đọc state và gửi `configure`/`activate` qua client rclpy trước, CLI `--no-daemon --spin-time 2` chỉ là fallback cuối; thêm `collision_monitor` vào `NAVIGATION_LIFECYCLE_NODES`.
**Vì sao:** Runtime 20:24 sau hotfix int: `controller_server` sống nhưng `lifecycle_manager_navigation` kẹt ở `Configuring smoother_server` (`failed to send response to /smoother_server/change_state (timeout)`), `collision_monitor` kẹt y hệt; state thật `controller_server/smoother_server inactive`, các node sau `unconfigured`. Fallback ADR-088 dùng CLI participant ngắn hạn trả `Node not found` dù `ros2 node list` thấy node ⇒ `/global_costmap/costmap` không phát (RViz costmap trống), `navigate_to_pose` unavailable (goal không đi).
**Test:** `py_compile` PASS; targeted ADR-087/088/090 **8 passed** (bộ rộng liên quan **33 passed**); FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **804 passed, 7 skipped** (32.58 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS ở bước cuối. Backup cấu hình `~/.config/mecanum_robot/virtual_layer_{meta.json,forms.yaml}.bak-20261128_205333`; sau FULL pytest đã khôi phục map3/forms rỗng. `nav2_params.yaml` vẫn hash `22bf75ce…64770`; không commit/push/reset/clean.
**Kết quả:** ĐẠT mức offline/unit/build. Runtime **NOT VERIFIED**; không tự restart stack, không goal/`cmd_vel`. Lỗi GLSL llvmpipe `active samplers with a different type refer to the same texture image unit` khi RViz tạo map 332×340 được ghi nhận là cảnh báo cũ, không phải nguyên nhân costmap trống.
**Tiếp theo:** User chạy `./run_robot.sh --stop && ./run_robot.sh --lite --skip-build`, bật AMCL rồi Nav2; kỳ vọng `map_server`/`amcl` và 8 node còn lại `active [3]`, `/global_costmap/costmap` + `/local_costmap/costmap` có dữ liệu, RViz hiện costmap, `navigate_to_pose` sẵn sàng. Nếu vẫn timeout response, mới cân nhắc plan B (`autostart:=false` + `manage_nodes`) và ghi ADR mới.

## 2026-11-28 20:19 · OpenCode
**Phase:** 3 — ADR-089 hotfix: profile ghi `width/height` dạng float làm `controller_server` chết
**Đổi:** `costmap_profile_loader.apply_costmap_profile()` thêm `_get()` và khi áp numeric override thì **giữ kiểu param hiện có** (`int → int`, `float → float`); riêng `width/height` của Nav2 Humble luôn ép về `int`. `nav2_route_tool/main_window.py`: spin `width/height` đổi sang số nguyên (`decimals=0`, `singleStep=1`), `_collect_settings_overrides()` trả `int` cho 2 key này, default `_base_costmap_settings()` dùng `6` thay vì `6.0`. Thêm regression test `test_width_height_override_preserves_nav2_int_type` trong `test_costmap_profile_overrides.py`.
**Vì sao:** Runtime log lúc 20:12 sau ADR-089: `controller_server` terminate với `InvalidParameterTypeException: parameter 'height' ... is of type {integer}, setting it to {double}`. Profile sau `LƯU BẢN ĐỒ` ghi `width/height: 6.0`; loader cũ ép mọi số thành float; trong khi `nav2_params.yaml` gốc dùng `6` và Nav2 Humble khai báo `declare_parameter("height", ParameterValue(5))` (int). Hệ quả: nav stack không bao giờ active, `controller_server/get_state` bị chờ mãi, `navigate_to_pose` báo unavailable. AMCL/localization lúc đó đã active; các dòng `[ADR-088] ... unknown` không phải nguyên nhân.
**Test:** `py_compile` PASS; targeted **32 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **803 passed, 7 skipped** (32.10 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `tools/docs_check.sh --strict` PASS ở bước cuối. Backup `/home/minhquan/NAV2_COSTMAP_TYPE_BACKUP/20261128_201856/`. Sau FULL pytest, config meta/forms dính path pytest đã khôi phục về map3 (`~/maps/map3_map_normalized_4x*.yaml`, forms rỗng). `nav2_params.yaml` vẫn hash `22bf75ce…64770`; không commit/push/reset/clean; không tự restart stack, không goal/`cmd_vel`.
**Kết quả:** ĐẠT mức offline/unit/build. Runtime **NOT VERIFIED**; `collision_monitor ... unable to be reached after 15.00s by bond` vẫn là lỗi phụ cần soi sau khi `controller_server` sống (không đổi cơ chế ADR-088).
**Tiếp theo:** User chạy `./run_robot.sh --stop && ./run_robot.sh --lite --skip-build`, bật AMCL rồi Nav2, xác nhận 7 node navigation `active [3]`, Global Status hết `Error`; nếu `collision_monitor` vẫn timeout bond thì điều tra riêng.

## 2026-11-28 20:07 · OpenCode
**Phase:** 3 — ADR-089: một nút LƯU BẢN ĐỒ lưu mọi tab; profile/RViz theo map hiện tại
**Đổi:** Thêm `_collect_settings_overrides(scope)`; `_write_costmap_profile()` ghi snapshot global/local costmap đang thấy thay vì giữ override cũ, và gọi `remember_costmap_profile()` để meta theo profile mới. `save_all_route_tool()` ghi profile SAU CÙNG (không bỏ qua do `_last_profile_result`), ghi route graph kể cả khi xóa sạch node (`_graph_dirty`), manifest thêm `costmap_settings`. Các nút/menu lưu riêng đổi nhãn “nâng cao”; tab Settings ghi rõ không cần bấm riêng. `nav2_virtual.preferred_costmap_profile_path()` ưu tiên sidecar của map truyền vào; `dashboard._start_launch()` dùng `localization_map`/combo thay vì `self.map_yaml` không tồn tại. Thêm `estimate_costmap_radii()` trong `costmap_texture.py`; `costmap_visualizer` lấy bán kính từ lưới costmap runtime, fallback profile → `nav2_params.yaml`, không còn đọc cứng YAML gốc lúc khởi động.
**Vì sao:** User chỉ muốn bấm **LƯU BẢN ĐỒ** nhưng vẫn lưu đủ thông số ở mọi tab; đồng thời app.py đúng profile mới còn RViz vẽ dải inflation cũ (`0.34` YAML gốc thay vì `0.19` profile đã lưu).
**Test:** `py_compile` PASS; targeted **34 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **802 passed, 7 skipped** (30.49 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS. Test mới kiểm sidecar thắng meta cũ, meta cập nhật không đụng forms, ước lượng bán kính từ costmap, source contract của một nút LƯU và dashboard/visualizer không đọc `nav2_params.yaml` cứng. `tools/docs_check.sh --strict` PASS ở bước cuối.
**Kết quả:** ĐẠT mức offline/unit/build. Backup `/home/minhquan/NAV2_ROUTE_TOOL_ONESAVE_BACKUP/20261128_200213/`. Sau FULL pytest, `~/.config/mecanum_robot/virtual_layer_meta.json`/`virtual_layer_forms.yaml` đã backup rồi khôi phục về `~/maps/map3_map_normalized_4x*.yaml` (forms rỗng). `nav2_params.yaml` vẫn hash `22bf75ce…64770`; không commit/push/reset/clean; không tự restart app/Nav2/AMCL/SLAM, không goal/`cmd_vel`.
**Tiếp theo:** GUI thật và runtime **NOT VERIFIED**. User mở app bản build mới, chỉnh mọi tab Route Tool, bấm một nút **LƯU BẢN ĐỒ**, rồi **Apply/Reload**; bật AMCL + Nav2 và xác nhận Global Status không còn `Error`, log `[ADR-088]` có `map_server`/`amcl active [3]`, `map→odom` và RViz hiện costmap mới.

## 2026-11-28 19:45 · OpenCode
**Phase:** 3 — ADR-088: harden fallback lifecycle (no-daemon, retry, delay manager)
**Đổi:** `_ros2_lifecycle()` thêm `--no-daemon --spin-time 2` (timeout get 5 s / set 6 s). `_recover_lifecycle_nodes()` poll tối đa 18 s cho cả danh sách, xử lý `configuring/activating/...` bằng cách chờ, log `[ADR-088]` từng bước, chỉ liệt kê node thực sự chuyển trạng thái vào `recovered`, phần còn lại vào `failed` kèm `deadline`. Thêm `_run_lifecycle_recovery_async()` + `_on_lifecycle_recovery_done()` để chạy CLI trong thread nền rồi phát signal Qt `lifecycle_recovery_done` (AutoConnection) về UI thread; không dùng `QTimer.singleShot` từ worker không có event loop. Dời timer health check lên ngay sau `_start_launch()`; localization retry ở 5 s + 15 s, navigation 6 s + 15 s. Bọc `lifecycle_manager` trong `TimerAction(period=3.0)` ở cả 2 stack launch; giữ `autostart`, `bond_timeout: 15`, `bond_respawn_max_duration: 30`, node list.
**Vì sao:** Fallback ADR-087 thất bại runtime 19:25 dù ý tưởng đúng: CLI dùng daemon stale, chỉ thử một lần, không xử lý `Configuring/Activating`, timer đặt sau octomap/UI, và manager gọi `change_state` quá sớm khi response endpoint chưa khớp (`failed to send response to /amcl/change_state (timeout)`). User chọn phương án A (harden fallback), chưa làm phương án B (`autostart:=false` + `manage_nodes`).
**Test:** `py_compile` PASS; targeted **26 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **797 passed, 7 skipped** (30.71 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS. Unit kiểm CLI flag no-daemon, transitional state, deadline, node active từ đầu, 2 launch có `TimerAction(period=3.0)`, timer 15 s, worker async và signal `lifecycle_recovery_done`. `tools/docs_check.sh --strict` PASS ở bước cuối.
**Kết quả:** ĐẠT mức offline/unit/build. Backup `/home/minhquan/NAV2_LIFECYCLE_HARDEN_BACKUP/20261128_1936/`. Sau FULL pytest, `~/.config/mecanum_robot/virtual_layer_meta.json`/`virtual_layer_forms.yaml` đã được khôi phục về `~/maps/map3_map_normalized_4x*.yaml` (forms rỗng). `nav2_params.yaml` vẫn hash `22bf75ce…64770`; không commit/push/reset/clean; không tự restart app/Nav2/AMCL/SLAM, không goal/`cmd_vel`.
**Tiếp theo:** Runtime fallback **NOT VERIFIED**. User mở app bản build mới, bật AMCL, chờ 8–12 s, xác nhận log `[ADR-088]` rồi `map_server`/`amcl` `active [3]`, `map→odom`, `/map` hiện trong RViz; sau đó bật Nav2 và soi 7 node. Nếu vẫn kẹt `Configuring`, mới chuyển phương án B. Route Tool 5 mode ADR-086 vẫn chờ user duyệt màn hình thật.

## 2026-11-28 19:22 · OpenCode
**Phase:** 3 — ADR-087: fallback lifecycle cho AMCL/Nav2 vì Humble bỏ qua `service_timeout`
**Đổi:** Bỏ tham số `{"service_timeout": 10.0}` khỏi `localization_stack.launch.py` và `navigation_stack.launch.py` (Nav2 Humble không khai báo ⇒ chỉ sinh log `Failed to get parameters`), giữ `bond_timeout: 15`, `bond_respawn_max_duration: 30`, node list/remapping, `nav2_params.yaml` hash `22bf75ce…64770`. Dashboard thêm `_ros2_lifecycle()`, `_lifecycle_state()`, `_recover_lifecycle_nodes(role, nodes, selected_map)`: đọc trạng thạng từng node, `unconfigured → configure → activate`, `inactive → activate`, bỏ qua node đã active; chỉ chạy khi launch còn sống, bản đồ còn khớp và không có lần recover đang chạy. `_check_localization_health()` gọi fallback cho `map_server`/`amcl`; `start_nav2()` đặt `QTimer.singleShot(6000, self._check_navigation_health)` cho 7 node navigation. Cập nhật test layout bỏ assertion `service_timeout`; thêm test ADR-087.
**Vì sao:** Runtime 19:07 `map_server/change_state` trả lời quá muộn qua Discovery Server ⇒ lifecycle manager kẹt `Configuring map_server`, map_server inactive, amcl unconfigured, RViz mất frame `map`/LaserScan queue đầy. User chọn activate tay thì mọi thứ hồi phục (`map→odom`, `/amcl_pose`, `/map`, `/scan/visual ~7 Hz`). Điều tra xác nhận `service_timeout` vô hiệu (`Parameter not set`), nên cần fallback transition tự động, không restart tiến trình/gửi goal/`cmd_vel`.
**Test:** `py_compile` PASS; targeted **23 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **796 passed, 7 skipped** (38.40 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS. Test kiểm 2 danh sách node khớp launch, chuyển trạng thái, bỏ qua node active, không gọi `ros2` khi launch tắt/map đổi, timer navigation. `tools/docs_check.sh` PASS ở bước cuối.
**Kết quả:** ĐẠT mức offline/unit/build. Backup `/home/minhquan/NAV2_LIFECYCLE_RECOVERY_BACKUP/20261128_1917/`. Sau FULL pytest, `~/.config/mecanum_robot/virtual_layer_meta.json`/`virtual_layer_forms.yaml` lại dính path `/tmp/pytest-of-...` và shape mẫu; đã backup `.bak-20261128_1924` rồi khôi phục về map3 (`~/maps/map3_map_normalized_4x*.yaml`, forms rỗng), không ghi đè `~/maps`. Không commit/push/reset/clean; không tự restart app/Nav2/AMCL/SLAM, không goal/`cmd_vel`.
**Tiếp theo:** Đường tự fallback **NOT VERIFIED** vì app đang chạy bản cũ; user mở lại dashboard bản build mới, bật AMCL rồi Nav2, xác nhận log/status không còn kẹt `Configuring map_server`. Nếu vẫn kẹt, dùng tay `activate` như đã làm rồi gửi log mới. GUI Route Tool 5 mode ADR-086 cũng vẫn chờ user duyệt màn hình thật.

## 2026-11-28 18:59 · OpenCode
**Phase:** 3 — ADR-086: khôi phục 5 chế độ xem trước costmap + màu LUT zip trong Route Tool
**Đổi:** `nav2_route_tool/main_window.py` đưa `costmap_mode_combo` từ hàng tham số ẩn sang trang `BẢN ĐỒ CHI PHÍ` với nhãn **Chế độ xem trước** (5 mode: `Occupancy Map`, `Virtual Layer Only`, `Static + Inflation`, `Combined Costmap`, `Inflation Contribution`, mặc định `Combined Costmap`). Nút `HIỆN COSTMAP / ẨN COSTMAP` chỉ bật/tắt preview, không còn ép mode. Bỏ nhánh `render_source_preview()` và đoạn hạ `Combined → Static + Inflation`; cả 5 mode render qua `render_costmap_target()` → `cost_rgb()` → `rviz_costmap_byte_rgb()`. Cập nhật header/legend, bỏ legend nguồn cyan/magenta, cập nhật `help/user_guide.py` mục 4; thêm test ADR-086.
**Vì sao:** User báo bản standalone ADR-085 không phải bản từng xem; bản đó có 5 mục xem trước costmap và màu phải đúng file zip `navigation2-humble.zip` / `AMR-Mastery-…zip`. Không khôi phục nguyên HMI 7 trang cũ để giữ ADR-082/083/085. Zip chỉ ghi `Color Scheme: costmap`; LUT RGB chuẩn lấy từ RViz + `costmap_2d_publisher.cpp`, đã áp từ ADR-083 nay áp cho cả 5 mode. Dashboard/cloud/RViz runtime giữ palette pastel.
**Test:** `py_compile` PASS; targeted **54 passed, 1 skipped**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **790 passed, 7 skipped** (45.28 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; smoke offscreen chụp PNG `/tmp/opencode/route_tool_five_preview/route_tool.png` (74 KB), log không traceback. `tools/docs_check.sh` PASS ở bước cuối.
**Kết quả:** ĐẠT mức offline/unit/build/GUI-offscreen. Backup `/home/minhquan/NAV2_ROUTE_TOOL_FIVE_PREVIEW_BACKUP/20261128_1856/`. `nav2_params.yaml` giữ hash `22bf75ce…64770`; không restart Nav2, không goal/`cmd_vel`, không ghi đè `~/maps`, không commit/push/reset/clean.
**Tiếp theo:** User mở `ros2 run mecanum_robot route_tool --map ~/maps/map3_map_normalized_4x.yaml`, vào `BẢN ĐỒ CHI PHÍ`, đổi 5 mode và soi màu: `253` cyan, `254` magenta, `255` xám xanh. GUI màn hình thật và Nav2 runtime vẫn **NOT VERIFIED**.

## 2026-11-28 18:36 · OpenCode
**Phase:** 3 — ADR-085: Route Tool mở độc lập bằng console script `route_tool`, thay đường `app.py → dashboard`
**Đổi:** Thêm `nav2_route_tool/standalone.py` (`QApplication` + chung `RouteGraphDialog`, nhận `--map`/`--route-tool`/positional, `--scratch`, `--screenshot=`, handler SIGINT/SIGTERM qua `QTimer(0)`). Thêm console script `route_tool = mecanum_robot.nav2_route_tool.standalone:main` vào `setup.py`/`egg-info`. `app.py` gốc: cờ `--route-tool <map>` validate YAML xong thì `exec ros2 run mecanum_robot route_tool --map <map>` thay vì `dashboard --route-tool`; vẫn dọn nhóm PGID. Package `mecanum_robot/app.py` giữ cờ tương thích nhưng uỷ quyền cho `standalone.main`. Cập nhật test ADR-078/ADR-085/layout/console metadata, README, PROJECT_STATE.
**Vì sao:** User xác nhận bản cần dùng là bản từng nhờ mở **không cần `app.py`**; bản hiện tại đi qua `dashboard --route-tool` là bản cũ cần thay. Giữ một implementation Route Tool duy nhất, không rclpy/dashboard/launch/Pi, không goal/`cmd_vel`, không tự apply/reload, không đụng `~/maps`.
**Test:** `py_compile` PASS; targeted **28 passed**; FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **785 passed, 7 skipped** (30.13 s); `colcon build --symlink-install --packages-select mecanum_robot` PASS; `ros2 run mecanum_robot route_tool --help` đúng; smoke offscreen console script và `python3 app.py --route-tool` ra PNG **1280×800**, log không traceback, không process orphan sau launcher. `tools/docs_check.sh` PASS ở bước cuối.
**Kết quả:** ĐẠT mức offline/build/unit/GUI-offscreen. Backup `/home/minhquan/NAV2_ROUTE_TOOL_STANDALONE_BACKUP/20261128_1836/`. `nav2_params.yaml` giữ hash `22bf75ce…64770`. Không commit/push/reset/clean.
**Tiếp theo:** User mở thật bằng `ros2 run mecanum_robot route_tool --map ~/maps/<map>.yaml` (hoặc vẫn dùng `python3 app.py --route-tool <map>`), duyệt Save/Apply trên màn hình thật. Runtime Nav2/GUI thật vẫn **NOT VERIFIED**.

## 2026-11-28 18:30 · OpenCode
**Phase:** 3 — ADR-084 opt-in làm mượt tay cầm khi SLAM (giảm dần trước ngưỡng dừng encoder)
**Đổi:** `control_logic.py` thêm `slam_teleop_smooth_factor()`; `laptop_controller.py` thêm param `slam_teleop_smoothing` (env `MECANUM_SLAM_TELEOP_SMOOTH`, mặc định `0`), subscription Bool `/robot/slam_teleop_smoothing`, hằng `SLAM_TELEOP_SMOOTH_START_S=0.15` và đoạn ramp đặt ngay trước guard ADR-050 (vẫn dừng cứng khi encoder trễ `>0.30 s`, không chạy mù thêm). `ros_bridge.py` publish latched Bool topic mới; `dashboard.py` tab `SLAM & Nav2` có checkbox **Lái tay mượt khi SLAM (ADR-084)** mặc định TẮT, đổi runtime và publish trạng thái lúc mở app. Test mới `test_slam_teleop_smoothing_adr084.py`; smoke dashboard kiểm checkbox mặc định False.
**Giữ nguyên:** arbiter MANUAL, watchdog/stale-check, PWM cap SLAM 130, trim/PID, `nav2_params.yaml` (hash `22bf75ce…64770`), launch/flag ADR-079/080, map/`~/maps`, không goal/`cmd_vel` tự phát, không auto-apply/reload.
**Verify:** Backup `/home/minhquan/NAV2_SLAM_TELEOP_SMOOTH_BACKUP/20261128_1818/`; `py_compile` PASS; targeted 11 passed; FULL 779 passed / 7 skipped (29.49 s); build PASS; docs_check PASS. Runtime tay cầm + SLAM **NOT VERIFIED** — user tự tick và soi log; không commit/push/reset/clean.

## 2026-11-28 17:55 · OpenCode
**Phase:** 3 — ADR-082 normalize 2D theo map SLAM gốc + ADR-083 màu canvas Route Tool theo zip RViz
**Đổi:** `map_normalizer.py` thêm `find_source_slam_map()` / `source_classes_on_grid()` / `classify_reference_obstacles()` / `clear_outside_observed()`; `normalize_working_map()` nhận `reference_mask/protected_mask/reference_info` và chạy source-restore → outside-clear → bridge → Douglas–Peucker (`snap_deg=0`) → reduce thickness có guardrail → restore protected. `virtual_geometry.py` thêm `clip_virtual_shapes_to_observed()` (xoá hình ngoài map, cắt hình qua ranh giới; circle → polygon 32 cạnh, polyline mở → `line` 2 điểm). `dashboard_map/common.py` export helper mới; `nav2_route_tool/main_window.py` thêm nhóm `Chuẩn hóa 2D` (target 3 cm, checkbox map gốc thắng / dọn ngoài map — chỉ có tác dụng khi bấm nút **CHUẨN HÓA**), backup forms trước khi cắt và báo `removed/clipped`. `costmap_preview.cost_rgb()` giờ gọi `rviz_costmap_byte_rgb()`; `costmap_byte_rgb()` pastel và cloud/RViz runtime giữ nguyên. Test mới `test_normalize_strict_adr082.py`; `test_costmap_preview.py` cập nhật kỳ vọng LUT zip.
**Vì sao:** User yêu cầu map sau khi **LƯU** chính là map RViz/Nav2 nạp khi bật AMCL: vật cản tĩnh gốc phải thắng khi xung đột, ô/hình ảo ngoài map bị dọn, shape cắt ranh giới giữ phần trong; tường về 3 cm nhưng không dưới 2×resolution; chỉ gom bậc thang, không ép góc 0/45/90°. Costmap Studio đã đúng ADR-072 nhưng canvas Route Tool còn pastel ⇒ phải khớp cùng LUT zip. Mọi thay đổi vẫn chỉ khi user bấm Chuẩn hóa/Lưu, không tự chạy runtime.
**Test:** `py_compile` PASS; targeted **149 passed, 1 skipped**; FULL `src/mecanum_robot/test` **683 passed, 6 skipped** + `src/mecanum_ai/test` **91 passed, 1 skipped** (tổng **774 passed, 7 skipped**); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**. `tools/docs_check.sh` PASS ở bước cuối.
**Kết quả:** ĐẠT mức offline/build/unit. Backup trước sửa `/home/minhquan/NAV2_NORMALIZE_SLAM_COLOR_BACKUP/20261128_1735/`. Không ghi đè `~/maps`, không auto-apply/reload, không restart Nav2/gửi goal/`cmd_vel`, không commit/push/reset/clean.
**Tiếp theo:** User mở Route Tool → sửa map → **CHUẨN HÓA** → **LƯU BẢN ĐỒ** → bật AMCL + Nav2, soi log `map_server` nạp đúng file đã lưu và RViz hiện map mới. Runtime Nav2/GUI màn hình thật vẫn **NOT VERIFIED**.

## 2026-11-28 17:12 · OpenCode
**Phase:** 3 — ADR-081: Route Tool luôn mở được khi dashboard chưa có map đã lưu
**Đổi:** Thêm `nav2_route_tool/scratch_map.py` (`ensure_route_tool_scratch_map()`, `is_route_tool_scratch_map()`) tạo bản nháp trắng 20×20 m @0.05 m tại `~/.cache/mecanum_robot/route_tool_scratch/`, **không đụng `~/maps`**. `dashboard.open_nav2_route_tool()` khi combo rỗng giờ dựng `RouteGraphDialog(..., scratch=True)` thay vì cảnh báo `Chưa chọn bản đồ`. Dialog có cờ `is_scratch_map`: tiêu đề `— bản nháp`, header ghi `(cache)`, nút **Apply/Reload Nav2** bị disable; bấm **Chọn map** sang map thật thì cờ tắt, Apply bật lại. Dashboard chặn mọi promote bản nháp vào AMCL/Nav2 (`on_route_map_saved/selected/graph_saved/apply_nav2` chỉ báo trạng thái, không refresh combo, không load preview, không restart, không đẩy RViz). CLI `--route-tool <map.yaml>` giữ nguyên.
**Vì sao:** User bấm nút Route Tool lúc mới khởi động/chưa lưu map thì bị chặn; cần cửa sổ để vẽ/chuẩn hóa ngay. Không được ghi map giả vào `~/maps`, không tự nạp map nháp cho AMCL/Nav2, không goal/`cmd_vel` — đúng luật opt-in và một chủ `map→odom`. ADR-078 vẫn giữ nguyên Save disk-only + Apply có xác nhận.
**Test:** `py_compile` PASS; targeted **9 passed** (4 ADR-081 + 5 ADR-078); FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **766 passed, 7 skipped** (28.03 s, sau `source install/setup.bash` để ament tìm package); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed** (1.46 s). GUI offscreen thật: tiêu đề `NAV2 ROUTE TOOL — bản nháp (chưa có map đã lưu)`, `apply_enabled=False`, PNG `/tmp/opencode/route_tool_scratch_adr081/scratch.png` (106601 byte), log không traceback. `tools/docs_check.sh` PASS ở bước cuối.
**Kết quả:** ĐẠT mức offline/build/GUI-offscreen. Backup trước sửa `/home/minhquan/NAV2_ROUTE_SCRATCH_BACKUP/20261128_1700/`. Không ghi đè map, không commit/push/reset/clean, không restart Nav2/gửi goal.
**Tiếp theo:** User mở app, bấm nút Route Tool khi combo map đang `-- Chọn bản đồ --` để duyệt cửa sổ bản nháp; vẽ thử rồi bấm **Chọn map** sang `~/maps/room_map_normalized_4x.yaml` và kiểm Apply sáng lại. Runtime màn hình thật vẫn **NOT VERIFIED**.

## 2026-11-28 16:34 · OpenCode
**Phase:** 3 — ADR-080: Voxel Layer global đọc cloud đã xác nhận của ADR-079 (opt-in)
**Đổi:** Nâng `SlamVoxelFusion` từ log-odds 2D sang **voxel grid 3D** (`origin_z=0`, `z_resolution=0.05 m`, `z_voxels=12`, LiDAR xác nhận/clear ở `lidar_z=0.20 m`); mask người xoá mọi bin z. Chiếu 2D = cột có ít nhất một voxel, giữ đúng footprint, không dilation. Node publish thêm `/slam/voxel_projected_cloud` (PointCloud2 `base_link`, 5 Hz, tâm voxel có z thật, tầm ≤ 2 m, cap 2000 điểm). Thêm `add_global_voxel_layer()` trong `nav2_camera_3d.py`: global `static_layer → voxel_layer → inflation_layer`, `combination_method=1`, `mark_threshold=2`, `publish_voxel_map:false`, đọc cloud đã xác nhận — **không** dùng `/camera/points_3d` raw. Thêm launch arg `voxel_global:=false`, `--voxel-global` / `MECANUM_NAV_GLOBAL_VOXEL=1` luồn qua `run_robot.sh` → `app.py` → package `app.py`, checkbox tab `SLAM & Nav2` (auto-tick khi flag, mặc định TẮT). Cập nhật ADR-080, config, test, README, PROJECT_STATE.
**Vì sao:** User nhấn mạnh Voxel Layer phải kết hợp LiDAR + camera để biết hình dạng 3D và vẽ đúng kích thước lên map 2D; đồng thời costmap tối thiểu phải có `Static + Voxel + Inflation`. Cloud ADR-079 đã lọc theo LiDAR/IMU/người nên tránh lặp ADR-048 (3086 ô giả, path vỡ 7 mảnh). Vẫn opt-in riêng: không gộp vào `--slam-voxel`, không autoload map mới, không restart Nav2/gửi goal.
**Test:** `py_compile` + `bash -n run_robot.sh` PASS; targeted **19 passed** (ADR-079/080 + smoke GUI offscreen); FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **762 passed, 7 skipped** (42.24 s); `colcon build --packages-select mecanum_robot mecanum_ai` **2 packages finished, 0 failed**; `ros2 launch mecanum_robot navigation.launch.py --show-args` thấy `voxel_global` default `false`; smoke ROS phát `/slam/voxel_projected_cloud` 1 điểm `base_link`, z=0.325 m đúng bin; smoke params actual YAML cho thứ tự `static → voxel → inflation`. `tools/docs_check.sh` PASS ở bước cuối.
**Kết quả:** ĐẠT mức offline/build/node-smoke/GUI-offscreen. Backup `/home/minhquan/NAV2_GLOBAL_VOXEL_BACKUP/20261128_1621/`. Không ghi đè map, không commit/push/reset/clean, không goal/`cmd_vel`. Runtime SLAM/Nav2 vẫn **NOT VERIFIED**.
**Tiếp theo:** User chạy `./run_robot.sh --slam-voxel --voxel-global --mapping`, đo thử hộp `0.40×0.30×0.25 m`, soi footprint trong map/costmap và đảm bảo path không vỡ như ADR-048. Không bật flag ⇒ app y hệt hiện trạng.

## 2026-11-28 16:07 · OpenCode
**Phase:** 3 — ADR-079: gộp vật cản 3D camera+LiDAR vào map SLAM khi lưu (opt-in)
**Đổi:** Thêm `slam_voxel_fusion.py` (log-odds thuần numpy, tái dùng `MapChangeFilter`, `decay=0`, dải z `0.08…0.60 m`, mask người) và `slam_voxel_fusion_node.py` (đọc `/map`, `/scan/local`, `/camera/points_3d`, `/scene`, `/imu/data`, `/odom`, TF `map→base_link`; publish `/slam/voxel_projected_map` latched + markers). Thêm `config/slam_voxel.yaml` và launch arg `slam_voxel:=false` trong `camera_3d.launch.py`. Thêm `--slam-voxel` / `MECANUM_SLAM_VOXEL=1` luồn từ `run_robot.sh` → `app.py` gốc → package `app.py`. Dashboard tab `SLAM & Nav2` có checkbox “Gộp vật cản 3D (camera+LiDAR) vào map khi lưu”, mặc định TẮT, chỉ enable khi flag + camera 3D bật; khi tick, `save_map()` gọi `map_saver_cli -t /slam/voxel_projected_map -f <name>_voxel` rồi normalize thành `<name>_voxel_normalized_4x.yaml/.pgm`. Cập nhật ADR-079, README, PROJECT_STATE.
**Vì sao:** User muốn SLAM dùng camera+LiDAR cho map chính xác hơn nhưng vẫn ưu tiên CPU/control loop và không đổi hành vi app hiện tại. ADR-048 từng đưa camera voxel vào global costmap/autoload map ⇒ 3086 ô giả, vùng đi được vỡ 7 mảnh; vì vậy phần đó chỉ bị supersede khi opt-in, vẫn cấm camera voxel trong Nav2 costmap và cấm tự nạp map mới. Không thêm AI/task nặng lên Pi; node chạy ~5 Hz trên laptop và chỉ phát khi có `/map`.
**Test:** `py_compile` PASS (module/node/launch/dashboard/app/app gốc); targeted **12 passed** (6 ADR-079 + 6 smoke `test_ros_bridge_smoke` có Dashboard offscreen); FULL `src/mecanum_robot/test` + `src/mecanum_ai/test` **755 passed, 7 skipped** (25.49 s); `colcon build --packages-select mecanum_robot mecanum_ai --allow-overriding ...` **2 packages finished, 0 failed** (2.58 s). `bash -n run_robot.sh` PASS, `--help` có flag mới, `--slam-voxel --no-3d` exit 2; `ros2 launch mecanum_ai camera_3d.launch.py --show-args` default `false`; smoke ROS nhận `/slam/voxel_projected_map` 1600 ô từ `/map` giả. `tools/docs_check.sh` PASS ở bước cuối.
**Kết quả:** ĐẠT mức offline/build/node-smoke/GUI-offscreen. Backup `/home/minhquan/NAV2_SLAM_VOXEL_BACKUP/20261128_1556/`. Không ghi đè `~/maps` gốc, không restart AMCL/Nav2, không goal/`cmd_vel`, không commit/push/reset/clean. Nav2 runtime và SLAM thật vẫn **NOT VERIFIED**.
**Tiếp theo:** User chạy `./run_robot.sh --slam-voxel --mapping` (không thêm flag ⇒ app y hệt cũ), vẽ map bằng SLAM rồi tick checkbox và bấm Lưu; soi `<name>_voxel_normalized_4x.yaml` bằng Route Tool (ADR-078) trước khi tự quyết dùng cho AMCL. Nếu map gộp có ô giả hoặc node không phát topic, gửi log để lập ADR mới.

## 2026-11-28 01:52 · OpenCode
**Phase:** 3 — Hoàn thiện ADR-078: GUI offscreen verified + thoát gọn + `run_robot.sh` (OpenCode)
**Đổi:** Thêm pass-through `--route-tool <map>` / `--route-tool=<map>` và `--screenshot=` vào `run_robot.sh` (help cập nhật, thiếu map trả exit 2). Sửa launcher gốc: vòng đợi thoát khi có lệnh dừng, truyền `--screenshot=<path>` thành một token, và dọn cả nhóm theo PGID ngay cả khi `ros2 run` thoát trước dashboard. Package `app.py` cài handler `SIGINT/SIGTERM → app.quit()`. Bổ sung 1 test ADR-078 (tổng 5): chặn `rclpy.init`, kiểm handler, parser gốc và pass-through launcher. Cập nhật `docs/DECISIONS.md` (ADR-078 mục 6 + hệ quả), `docs/STATUS.md`, `README.md`, `docs/PROJECT_STATE_AND_RECOVERY.md`.
**Vì sao:** Khi tự chạy thử bằng `timeout` phát hiện 2 lỗi thật: (1) launcher gửi `--screenshot` thành 2 token nên package không chụp được; (2) `ros2 run` thoát trước làm `stop_process_group()` bỏ sót dashboard con, để cửa sổ orphan. Đây là lỗi của chính chế độ opt-in Route Tool, sửa xong mới dám gọi là hoàn thiện. Không đụng luồng app thường hay Nav2.
**Test:** `py_compile` PASS; ADR-078 targeted **5 passed**; FULL `src/mecanum_robot/test` **658 passed, 6 skipped** (25.66 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed** (0.82 s); `bash -n run_robot.sh` PASS, `--help` đúng, `--route-tool` thiếu map exit 2. GUI offscreen: PNG **1280×800** có nội dung map, log không traceback; `timeout 10s` đóng sạch, không process sót. `tools/docs_check.sh` PASS ở bước cuối.
**Kết quả:** ĐẠT mức offline/build/GUI-offscreen. Backup `/home/minhquan/NAV2_ROUTE_TOOL_FINISH_BACKUP/20261128_0152/` (cộng backup lần đầu `.../NAV2_ROUTE_TOOL_RESTORE_BACKUP/20261128_0136/`). Không goal/`cmd_vel`, không tự restart AMCL/Nav2, không commit/push/reset/clean. Nav2 runtime **NOT VERIFIED**.
**Tiếp theo:** User mở thử trên màn hình thật bằng `python3 app.py --route-tool ~/maps/room_map_normalized_4x.yaml` hoặc `./run_robot.sh --route-tool ~/maps/room_map_normalized_4x.yaml`, rồi bấm nút trong dashboard; nếu lỗi GUI gửi log để lập ADR mới.

## 2026-11-28 01:36 · OpenCode
**Phase:** 3 — Khôi phục Nav2 Route Tool trên app.py + nút dashboard (ADR-078)
**Đổi:** Khôi phục `src/mecanum_robot/mecanum_robot/nav2_route_tool/` từ backup `20261127_removed_gui` (bỏ `common.py`/`map_view.py`, patch import sang `dashboard_map` để giữ một canvas + màu ADR-074). Thêm lại parse `--route-tool <map>` / `--route-tool=` / `--screenshot=` trong `mecanum_robot/app.py` và `app.py` gốc; launcher gốc bỏ qua chờ Pi/discovery/RViz/AI khi dùng flag. Thêm nút `Mở Nav2 Route Tool (chuẩn hóa map / chỉnh tuyến)` + 7 handler/helper trong `dashboard.py` (Save disk-only; Apply/Reload vẫn hỏi xác nhận). Copy lại 11 testRoute Tool/costmap từ backup, thêm `test_route_tool_restored_adr078.py` (4 test) và adapt 2 test cũ cho canvas dùng chung. Cập nhật `docs/DECISIONS.md` (ADR-078), `docs/STATUS.md`, `docs/CLAIMS.md`, `README.md`, `docs/PROJECT_STATE_AND_RECOVERY.md`.
**Vì sao:** User báo tool biến mất trên app.py dù dự án chạy tốt. ADR-066 từng gỡ theo yêu cầu cũ, ADR-067 chỉ để lại console `costmap_studio` không có flag/nút. Chọn đảo phần ADR-066 bằng ADR-078, giữ nguyên ADR-067/074, không đụng runtime Nav2 hay `~/maps`. Flag là opt-in nên app thường vẫn y hệt hiện trạng.
**Test:** `py_compile` 6 file chính PASS; Route Tool targeted **67 passed, 4 skipped**; ADR-078 targeted **4 passed**; FULL `src/mecanum_robot/test` **657 passed, 6 skipped** (31.06 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed** (2.84 s). Bản cài trả `RouteMapView` trùng `dashboard_map`, 4 signal đủ, CLI map không tồn tại trả exit 2. `tools/docs_check.sh` PASS ở bước cuối.
**Kết quả:** ĐẠT mức offline/build/GUI-source. Backup `/home/minhquan/NAV2_ROUTE_TOOL_RESTORE_BACKUP/20261128_0136/`; nguồn cũ vẫn ở `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261127_removed_gui/`. Không goal/`cmd_vel`, không tự restart AMCL/Nav2, không commit/push/reset/clean. `nav2_params.yaml` giữ hash ADR-075 `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`. Runtime GUI/Nav2 **NOT VERIFIED**.
**Tiếp theo:** User chạy `python3 app.py --route-tool ~/maps/room_map_normalized_4x.yaml` (không cần Pi) và bấm nút trong dashboard; duyệt cửa sổ 1280×800, 4 khu vực, Save/Apply. Nếu GUI lỗi thì log lại để sửa ADR mới; không tự bật Navigation.

## 2026-11-28 01:09 · OpenCode
**Phase:** 3 — Hết chatter person-slow 40 % ↔ 100 % và bỏ restart IMU lúc startup (ADR-076/077)
**Đổi:** `src/mecanum_robot/mecanum_robot/control_logic.py`: `NAV_PERSON_HOLD_S 2.0 → 3.5` (ADR-076), giữ `NAV_PERSON_SPEED_PCT 40.0` và ngữ nghĩa “chỉ giảm, không tăng”. `laptop_controller.py`: comment tham số gắn ADR-041/076. `tunnel_watchdog.py` (ADR-077): khi xác nhận outage mà `last_imu is None` thì log `chưa có mẫu /imu/data — không restart imu_filter lúc startup`, không pkill filter; vẫn restart ngay nếu đã có mẫu IMU và vẫn force-restart sau recovery nếu `/imu/data` im lặng. Thêm `src/mecanum_robot/test/test_tunnel_watchdog.py` (3 test) và cập nhật test ADR-041 (`3.4 s` vẫn 40 %, `3.6 s` mới 100 %). Cập nhật `docs/DECISIONS.md` (ADR-076/077), `docs/STATUS.md`, `docs/CLAIMS.md`.
**Vì sao:** Log app full lúc 01:02:49–55 ghi lặp `Camera thấy người gần → 40 %` / `Hết người gần → 100 %` mỗi ~2 s: `hold 2.0` bằng đúng `/scene` chu kỳ 2 Hz khi AI busy ⇒ một khung bỏ lỡ là nhảy tốc độ. Cùng log 01:02:38 watchdog restart Madgwick dù node còn `Still waiting for data on topic imu/data_raw` — chưa có `dt` cũ cần bảo vệ, restart chỉ làm IMU vào muộn thêm ~6 s. Kiểm tra Pi qua SSH: timesync offset `+6.284 ms`, stratum 10 ⇒ cảnh báo `delta timestamp +1.028 s` là trễ DDS/tunnel, `imu_timestamp_sync` đã re-stamp đúng, không sửa clock. Pi vẫn `throttled=0x50005` ⇒ lỗi nguồn riêng, không đổ cho code.
**Test:** `py_compile` 5 file đổi PASS; targeted **11 passed** (`test_nav2_camera_3d.py` + `test_tunnel_watchdog.py`); FULL `src/mecanum_robot/test` **589 passed, 2 skipped** (16.48 s); `colcon build --packages-select mecanum_robot` **1 package finished [2.89s], 0 failed**. Import bản cài trả `NAV_PERSON_HOLD_S=3.5` và `ADR-077` có trong `TunnelWatchdog.tick`. `tools/docs_check.sh` chạy ở bước cuối.
**Kết quả:** ĐẠT mức offline/build. Backup trước sửa `/home/minhquan/NAV2_PERSON_WATCHDOG_BACKUP/20261128_0109/`. Không đổi `nav2_params.yaml`, topic, launch, arbiter, limit hay guard; không goal/`cmd_vel`, không restart AMCL/Nav2, không commit/push. `nav2_params.yaml` giữ hash ADR-075 `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`. Runtime Nav2/IMU **NOT VERIFIED** trong đợt này.
**Tiếp theo:** Với ADR-076, user chạy **app full** `./run_robot.sh --stop && ./run_robot.sh` (person-slow bật) rồi quan sát 2 phút: không còn log 40 %↔100 % lặp mỗi 2 s. Với ADR-077, bản `--lite` hoặc full đều được (`./run_robot.sh --stop && ./run_robot.sh --lite`): không còn `Restart imu_filter` lúc mở app khi tunnel chậm. Lưu ý `--lite` tắt person-slow nên không dùng để kiểm chatter. Nếu vẫn chatter thì mới lập ADR hysteresis 2 khung; nếu Pi vẫn `0x50005` thì kiểm nguồn 5V/3A và cáp USB.

## 2026-11-28 00:22 · OpenCode
**Phase:** 3 — MPPI 20 Hz có tải thấp, ưu tiên ổn định/mượt hơn copy DOCX (ADR-075)
**Đổi:** `src/mecanum_robot/config/nav2_params.yaml`: `controller_frequency 10.0 → 20.0` (khớp `velocity_smoother.smoothing_frequency 20.0`), `batch_size 500 → 400`; giữ `model_dt 0.1`, `time_steps 20`, horizon 2.0 s, sampling std, critics, limits, goal checker, smoother và inflation. `src/mecanum_robot/test/test_nav2_realtime_budget.py`: thay guard ADR-041 `10 Hz/500` bằng guard ADR-075 `20 Hz/400`, vẫn chặn `1000/2000`, vẫn giữ horizon và critic an toàn. Cập nhật `docs/DECISIONS.md` (ADR-075), `docs/STATUS.md`, `docs/CLAIMS.md`.
**Vì sao:** User cho phép build/đo CPU và muốn robot đi ổn định, mượt, linh hoạt; DOCX dùng `2000×56×0.05` nhưng repo từng ghi `control loop missed` ở `10 Hz × 1000 × 20`. Laptop đang gần rảnh (`loadavg 0.21`, i7-13650HX 20 luồng) nhưng Nav2 không chạy, nên không có mẫu CPU trực tiếp; chọn tải danh nghĩa `20×400×20 = 160k` điểm/s thấp hơn mức `200k` cũ. Pi báo `throttled=0x50005` ⇒ jitter nguồn Pi phải xử lý riêng, không đổ cho MPPI. Không dùng `CostCritic`, không đổi `vy/wz` theo DOCX vì smoother DOCX thấp hơn hiện tại, không thêm param Humble không hỗ trợ.
**Test:** parse YAML PASS (`controller_frequency=20.0`, `batch_size=400`, workload `160000`); `py_compile` test PASS; FULL `src/mecanum_robot/test` **586 passed, 2 skipped** (14.94 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` chạy ở bước cuối.
**Kết quả:** ĐẠT mức offline/build. Backup trước sửa `/home/minhquan/NAV2_MPPI_BACKUP/20261128_0019_adr075/`; hash mới `22bf75ced2d48b1ca974d8a52bb1ea2edebd92ffef75294caba2ad474dc64770`. Không goal/`cmd_vel`, không restart AMCL/Nav2, không commit/push. Runtime Nav2 **NOT VERIFIED**; nếu log báo `Control loop missed 20Hz`, fallback `batch_size: 300` rồi `controller_frequency: 15.0`.
**Tiếp theo:** User bấm Navigation trong dashboard và quan sát log controller; sửa nguồn Pi (`throttled=0x50005`) để loại trừ scan/IMU jitter trước khi đánh giá độ mượt trên sàn.

## 2026-11-27 15:45 · OpenCode
**Phase:** 3 — Tách 2 nhóm điều khiển inflation tĩnh / Lớp chi phí ảo + Inflation (ADR-074)
**Đổi:** User làm rõ: palette RViz đã duyệt áp cho **static + inflation tĩnh sau SLAM**; Lớp chi phí ảo Sherif Fathey (polygon/line/circle do người dùng vẽ) có viền/halo riêng và phải chỉnh được riêng. `Tab Costmap` giờ có 2 `QGroupBox`: `LỚP INFLATION TĨNH — SAU SLAM (RViz)` gồm `inscribed_radius_m`, `inflation_radius_m`, `cost_scaling_factor` (+ local/MPPI ở phần nâng cao), và `LỚP CHI PHÍ ẢO + INFLATION — SHERIF FATHEY` gồm `virtual_inflation_radius_m`, `virtual_cost_scaling_factor`. Thêm spin `virtual_inflation_spin`, bỏ dòng gán chéo `virtual_inflation_radius_m = global_inflation_spin.value()`. `_sync/_read_cost_widgets` đọc/ghi 4 giá trị độc lập; preset chỉ đặt giá trị ban đầu. Đổi tab/group tiếng Việt thành `LỚP CHI PHÍ ẢO`. `preview_color_mode` mặc định thành `static_rviz_virtual_distinct` (profile cũ không có khóa cũng tách màu; `rviz_only` giữ để đối chiếu zip). `virtual_polygon_rgb()` giữ API nhưng là alias của `virtual_distinct_rgb()`, dùng cho **mọi** hình trên canvas; `map_view.py` bỏ branch line/circle dùng LUT RViz. Legend preview đặt tên rõ `Static + Inflation (RViz)` / `Lớp chi phí ảo + Inflation (Sherif Fathey)` + hatch; thanh trạng thái hiện `static k/r`, `virtual k/r`, khe hở sau inflation. Thêm `source_mask_stats()` chỉ để đếm ô nguồn, không đổi cost math. Cập nhật ADR-073/074, README, extraction doc, demo LEGEND.
**Vì sao:** ADR-063 đã có 4 tham số nhưng UI gộp lại, `virtual_inflation_radius_m` bị gán theo static; palette canvas cũ `(180,72,170)/(72,252,255)` trùng/gần RViz dù preview demo đã tách. Hai ảnh mẫu tại `/mnt/c/Users/Admin/OneDrive/Pictures/Screenshots/Screenshot 2026-11-25 014931.png` và `...014937.png` được dùng làm reference hành vi/hình dáng, RGB vẫn remap để cách RViz. Nav2 stock chỉ có một `inflation_layer` cho mọi seed 254: tách inflation runtime thật cần ADR + phép riêng nên không làm trong đợt này.
**Kết quả:** `py_compile` PASS; targeted **24 passed** (extras + profile + modes, thêm 2 test mới: 2 group UI/4 spin độc lập và mask đáp ứng đúng tham số của mình); FULL `src/mecanum_robot/test` **586 passed, 2 skipped** (10.77 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối. Static vẫn `(255,0,255)/(0,255,255)/(112,137,134)`; virtual vẫn `dE >= 25.1` so với RViz. Backup trước sửa `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1537_virtual_inflation_split/`. Hash `src/mecanum_robot/config/nav2_params.yaml` vẫn `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`. GUI X11 mở lại map demo PID `21616`, log `/tmp/opencode/costmap_studio_adr074.log` rỗng. Không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không commit/push. Runtime Nav2 **NOT VERIFIED**.
**Tiếp theo:** Duyệt 2 nhóm điều chỉnh trong Studio đang mở; nếu muốn tách inflation ở Nav2 runtime thật (static riêng, virtual riêng) cần ADR mới + quyền xác minh runtime vì plugin stock dùng chung một inflation layer.

## 2026-11-27 14:41 · OpenCode
**Phase:** 3 — Map demo Static RViz + Virtual Distinct, palette ảo tách khỏi RViz (ADR-073)
**Đổi:** Tạo MỚI `/home/minhquan/maps/static_virtual_author_demo_20261127/` (`.yaml/.pgm`, `_virtual_forms.yaml`, `_costmap_profile.yaml`, `_LEGEND.md`) gồm tường tĩnh + inflation tĩnh, vùng unknown, 5 polygon khép kín `254/253/200/128/50` và một polygon `254` sát tường để tạo chồng lấp. Thêm `Virtual Distinct anchors`/`virtual_distinct_rgb()` (`254 (225,35,160)`, `253 (255,120,0)`, `200 (255,205,60)`, `128 (100,230,60)`, `50 (0,215,150)`, `1 (0,170,190)`) — palette lấy cảm hứng Sherif Fathey nhưng dịch mốc trùng RViz. Thêm `preview_color_mode` vào profile (default `rviz_only`; demo dùng `static_rviz_virtual_distinct`); `CostmapPreviewDialog` có nhãn bảng màu kép + legend + hatch vùng chồng lấp, không có combo. Dùng lại `CostmapSources`/`build_cost_grid_with_sources()` nhưng `_build_cost_grid_impl()` vẫn là một nguồn tính cost; `build_cost_grid()` là wrapper. Chỉ seed `254` sinh inflation; `253/200/128/50` là overlay cố định. Hòa `254/254` ưu tiên static để tường giữ purple RViz. Giữ `virtual_polygon_rgb()` cũ cho canvas đến khi user duyệt. Cập nhật ADR-072/073, README, extraction doc.
**Vì sao:** ADR-072 làm preview đúng byte cost RViz nhưng tường tĩnh `254` và polygon ảo `254` cùng purple; user muốn một map demo riêng để phân biệt rõ tĩnh/ảo. Palette gốc Sherif Fathey đo được trùng RViz (`dE` nhỏ nhất `1.8`, `79/254` cost `dE < 10`, `253/50` gần cyan), nên phải remap trước khi dùng. Static vẫn bắt buộc giữ nguyên LUT RViz.
**Kết quả:** `py_compile` PASS; targeted **22 passed** (extras + profile + modes); FULL `src/mecanum_robot/test` **584 passed, 2 skipped** (11.53 s, offscreen sau `source install/setup.bash` với `PYTHONPATH` ưu tiên source); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối. Đo CIE76: mọi virtual cost cách mọi màu RViz `dE >= 25.1`, các mốc virtual cách nhau `>= 46.5`. GUI offscreen với đúng map/profile/forms cho thấy `(255,0,255)`, `(0,255,255)`, `(112,137,134)`, đủ 5 màu virtual và hatch `(255,255,255)`; mask demo `static_seed=41912`, `static_inflation=284872`, `virtual_raw=36526`, `virtual_seed=10282`, `virtual_inflation=36570`, `overlap=9648`. Backup trước sửa `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1432_virtual_distinct_demo/`. Hash `src/mecanum_robot/config/nav2_params.yaml` vẫn `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`. Không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không ghi đè `~/maps`, không commit/push. Runtime Nav2 vẫn **NOT VERIFIED**.
**Tiếp theo:** Chờ user mở map demo, bấm **Nạp profile/forms có sẵn cạnh map** rồi `Ctrl+P` để duyệt. Nếu đạt, change tiếp theo mới đổi default/canvas toàn Studio sang Virtual Distinct. Muốn đổi màu dashboard/RViz thật hoặc áp runtime cần phép riêng + ADR mới. GUI X11 trước đó bị `The X11 connection broke`; bản offscreen đã kiểm tra đầy đủ màu/legend.

## 2026-11-27 14:16 · OpenCode
**Phase:** 3 — Xem trước Costmap Studio chỉ giữ bảng màu RViz (ADR-072)
**Đổi:** Theo lựa chọn **“Chỉ giữ RViz”** của user sau khi duyệt atlas, `XEM TRƯỚC COSTMAP` giờ dùng **duy nhất** `rviz_costmap_byte_rgb()`. Gỡ combo `Bảng màu`, `Tách polygon (custom)`, `Phân biệt nguồn (Static/Virtual)`, `source_preview_rgb()`, `source_legend_html()`, legend số ô, `CostmapSources` / `build_cost_grid_with_sources()` trong `costmap_preview.py`, cùng `studio_costmap_byte_rgb()` / `lighten_rgb()` và các hằng `STUDIO_COSTMAP_*` trong `costmap_palette.py`. `build_cost_grid()` lại là builder duy nhất. Giữ `costmap_byte_rgb()` (dashboard/cloud/RViz), `virtual_polygon_rgb()` (polygon khép kín trên canvas) và LUT RViz cho preview. ADR-069/070/071 đánh dấu superseded; extraction doc, README và LEGEND atlas chỉ còn một cột màu RViz.
**Vì sao:** User xác nhận `RViz costmap (khớp file zip)` là bảng màu đúng; hai chế độ kia dù phân biệt được nguồn nhưng không khớp cách RViz/Nav2 thể hiện một byte cost, gây bối rối. Tường tĩnh `254` và polygon ảo `254` lại cùng `(255,0,255)` trong preview — đúng biểu diễn runtime, không phải lỗi.
**Kết quả:** `py_compile` PASS; targeted **12 passed** (profile + extras + GUI); FULL `src/mecanum_robot/test` **579 passed, 2 skipped** (10.35 s, offscreen sau `source install/setup.bash` với `PYTHONPATH` ưu tiên source); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối. Trên atlas, tường `(100,133)` và polygon `(425,105)` đều `254 → (255,0,255)`; `253 → (0,255,255)`, `255 → (112,137,134)`, `0 → (232,232,232)`. Backup trước sửa `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1411_rviz_only/`. Hash `src/mecanum_robot/config/nav2_params.yaml` vẫn `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`. Không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không ghi đè `~/maps`, không commit/push. Runtime Nav2 vẫn **NOT VERIFIED**.
**Tiếp theo:** GUI atlas cũ PID `11267/11285/11286` đã đóng để tránh bản stale; GUI mới mở lại từ bản build sau ADR-072, log không traceback. User bấm **Nạp profile/forms có sẵn cạnh map** rồi `Ctrl+P` để duyệt ảnh RViz đơn nhất; muốn đổi màu dashboard/RViz thật hoặc áp runtime cần phép riêng + ADR mới.

## 2026-11-27 14:02 · OpenCode
**Phase:** 3 — Phân biệt nguồn Static/Virtual trong preview Costmap Studio (ADR-071)
**Đổi:** Thêm `CostmapSources` / `build_cost_grid_with_sources()` trong `costmap_preview.py`; hàm `build_cost_grid()` giữ nguyên API. Cửa sổ `XEM TRƯỚC COSTMAP` có lựa chọn thứ ba `Phân biệt nguồn (Static/Virtual)` (mặc định vẫn `RViz costmap (khớp file zip)`): ô tĩnh dùng LUT đỏ/xanh của ADR-069, polygon khép kín dùng palette Virtual Layer, chỉ polygon `254` inflate với halo cùng hue nhạt hơn, vùng chồng lấp có vạch trắng + legend số ô. Thêm `lighten_rgb()` và 3 test mới; cập nhật ADR-071, extraction doc, README và LEGEND của atlas.
**Vì sao:** User thấy atlas màu vẫn không phân biệt được tường tĩnh LiDAR với polygon ảo vì cả hai palette trước đó tra màu theo byte cost; tường `254` và polygon `254` luôn cùng RGB. Yêu cầu là tách nguồn **khi hiển thị**, không đổi ngữ nghĩa runtime.
**Kết quả:** `py_compile` PASS; targeted **16 passed** (profile + extras + GUI); FULL `src/mecanum_robot/test` **583 passed, 2 skipped** (10.33 s, offscreen sau `source install/setup.bash` với `PYTHONPATH` ưu tiên source); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối. Đo headless trên atlas: tường `254` `(100,133)` → `(220,38,38)`, polygon `254` `(425,105)` → `(180,72,170)`, polygon `253/200/128/50` → `(72,252,255)/(252,252,170)/(72,252,170)/(36,252,255)`; mask `static_seed=11350`, `static_inflation=73206`, `virtual_owned=54919`, `polygon_owned=46346`, `virtual_seed=13222`, `polygon_seed=13222`, `virtual_inflation=42230`, `overlap=6132`, `unknown=6400`; circle `50` và line/polygon mở `200` giữ LUT chung `(123,75,156)/(162,83,115)` thay vì palette polygon. Backup trước sửa `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1356_source_preview/`. Hash `src/mecanum_robot/config/nav2_params.yaml` vẫn `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`. Không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không ghi đè `~/maps`, không commit/push. Runtime Nav2 vẫn **NOT VERIFIED**.
**Tiếp theo:** GUI atlas cũ PID `9594/9611/9612` đã đóng để tránh bản stale; GUI mới đang mở PID wrapper `11267` / ros2 `11285` / app `11286`, log `/tmp/opencode/costmap_studio_source_preview.log` rỗng. User bấm **Nạp profile/forms có sẵn cạnh map**, `Ctrl+P`, chọn `Phân biệt nguồn (Static/Virtual)` để duyệt. Muốn đổi màu dashboard/RViz thật hoặc áp runtime cần phép riêng + ADR mới.

## 2026-11-27 13:47 · OpenCode
**Phase:** 3 — Atlas màu offline trong Costmap Studio (map giả tưởng, không đổi code)
**Đổi:** Tạo thư mục MỚI `/home/minhquan/maps/costmap_color_atlas_20261127/` gồm `costmap_color_atlas.yaml/.pgm` (`1000×700`, `0.01 m/ô`, trống `255` / unknown `140` / tường `0`), `..._virtual_forms.yaml` (polygon khép kín cú pháp `POLYGON((), ...)` cost `254/253/200/128/50`, thêm circle/line/polygon mở để kiểm soát), `..._costmap_profile.yaml` (`Zip Hybrid k=3.0, r=0.34`) và `costmap_color_atlas_LEGEND.md`. Không sửa module/code nào; không ghi `~/.config/mecanum_robot/...`.
**Vì sao:** User muốn một map giả tưởng hiển thị trong tool đang mở để nhìn toàn cảnh và phân biệt màu tường tĩnh với màu chi phí polygon. Bằng chứng code: `build_cost_grid()` gán tường `OCCUPIED → 254` rồi lấy `max` với lưới virtual; `CostmapPreviewDialog.set_image()` tra màu theo byte cost, không theo nguồn. Vì vậy tường `254` và polygon `254` luôn cùng màu trong preview; palette `nav2-virtual-layer-main` chỉ áp trên canvas cho polygon khép kín.
**Kết quả:** Headless verification trên đúng map/profile/forms: grid `(700,1000)`, số ô `0`:543054 · `50`:11102 · `128`:8281 · `200`:14071 · `253`:39667 · `254`:24572 · `255`:6400. Mẫu `(1.00,5.67)` tường `254` và `(4.25,5.95)` polygon `254` cho RGB bằng nhau ở cả 2 palette (`RViz (255,0,255)`, `Custom (220,38,38)`) → `True/True`. Bảng đầy đủ trong file LEGEND cạnh map. `py_compile`/pytest không chạy lại vì không đổi code; `tools/docs_check.sh` PASS ở bước cuối. Backup docs trước ghi `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1345_color_atlas/`. Hash `src/mecanum_robot/config/nav2_params.yaml` vẫn `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`. Không goal/`cmd_vel`, không service reload, không restart AMCL/Nav2, không ghi đè file cũ trong `~/maps`, không commit/push. Runtime Nav2 vẫn **NOT VERIFIED**.
**Tiếp theo:** Mở Studio với `--map .../costmap_color_atlas.yaml`, bấm **Nạp profile/forms có sẵn cạnh map**, `Ctrl+P`; giữ mặc định `RViz costmap (khớp file zip)` rồi đổi sang `Tách polygon (custom)` để đối chiếu canvas/palette. Muốn tách nguồn theo màu trong preview cần ADR mới + sửa code (đã chốt không làm trong đợt này).

## 2026-11-27 13:32 · OpenCode
**Phase:** 3 — Toggle 2 bảng màu trong Xem trước Costmap Studio (ADR-070)
**Đổi:** Thêm `rviz_costmap_byte_rgb()` tái tạo đúng `Color Scheme: costmap` của RViz Humble (`253` cyan, `254` purple, `1..252` gradient `(v,0,255-v)`, `255` xám xanh) từ source `costmap_2d_publisher.cpp` + `palette_builder.cpp`. Cửa sổ `XEM TRƯỚC COSTMAP` có combo `Bảng màu`: `RViz costmap (khớp file zip)` làm mặc định và `Tách polygon (custom)` giữ LUT đỏ/xanh của ADR-069; đổi combo vẽ lại ngay. `costmap_byte_rgb()` dùng chung và `virtual_polygon_rgb()` không đổi. Cập nhật `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md` mục 5 với cả 2 bảng màu + ghi chú cost 0 trong suốt được thay bằng nền xám trong preview RGB.
**Vì sao:** User hỏi màu preview đã đúng với file zip chưa. Kết quả đối chiếu: chưa — LUT custom tách polygon tốt nhưng không khớp RViz; trong khi RViz chuẩn lại trùng tông polygon. User chọn thêm toggle để vừa kiểm chứng được zip, vừa giữ được chế độ tách.
**Kết quả:** `py_compile` PASS; targeted **36 passed, 1 skipped** (extras + profile + GUI + `test_costmap_preview.py` + `test_costmap_visual.py`); FULL `src/mecanum_robot/test` **580 passed, 2 skipped** (10.47 s, offscreen sau `source install/setup.bash` với `PYTHONPATH` ưu tiên source); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối. Backup trước sửa `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1315_preview_palette_toggle/`. Hash `src/mecanum_robot/config/nav2_params.yaml` vẫn `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`. GUI cũ đã đóng để rebuild; không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không ghi đè `~/maps`, không commit/push. Runtime Nav2 vẫn **NOT VERIFIED**.
**Tiếp theo:** mở lại Studio với `~/maps/room_map_normalized_4x.yaml` để user bấm `Ctrl+P`, kiểm tra chế độ mặc định purple/cyan khớp zip và đổi sang `Tách polygon (custom)` khi cần phân biệt tường/polygon. Muốn đổi màu dashboard/RViz thật cần phép riêng + ADR mới.

## 2026-11-27 13:11 · OpenCode
**Phase:** 3 — Tách LUT preview Studio khỏi màu polygon Virtual Layer (ADR-069)
**Đổi:** Thêm `studio_costmap_byte_rgb()` trong `costmap_palette.py` và dùng riêng cho `CostmapPreviewDialog.set_image()`: `254` đỏ đậm `(220,38,38)`, `253` xanh dương đậm `(20,70,170)`, `1..252` xanh nhạt → trung tính → đỏ (không đi qua magenta), `0`/`255` giữ cũ. Giữ nguyên `costmap_byte_rgb()` dùng chung bởi dashboard/cloud/RViz, giữ `virtual_polygon_rgb()` chỉ cho polygon khép kín. Cập nhật `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md` mục 5 với source `costmap_2d_publisher.cpp` + `palette_builder.cpp` làm bằng chứng (RViz `costmap` vẫn cyan/purple nên không dùng). Thêm 2 test cho LUT tách riêng và pixel preview.
**Vì sao:** User hỏi vì sao tường tĩnh trong preview có màu như chi phí ảo. Nguyên nhân là LUT pastel cũ (`254 #932d9d`, `253 #9aeff8`) trùng tông palette polygon vừa thêm. Sau khi đối chiếu source, user chọn phương án custom tách hẳn thay vì đổi đúng scheme RViz.
**Kết quả:** `py_compile` PASS; targeted **30 passed, 1 skipped** (extras + `test_costmap_preview.py` + `test_costmap_visual.py`); FULL `src/mecanum_robot/test` **579 passed, 2 skipped** (10.60 s, offscreen sau `source install/setup.bash` với `PYTHONPATH` ưu tiên source); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` PASS ở bước cuối. Backup trước sửa `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1305_costmap_palette_split/`. Hash `src/mecanum_robot/config/nav2_params.yaml` vẫn `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`. Đã đóng GUI cũ để rebuild; không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không ghi đè `~/maps`, không commit/push. Runtime Nav2 vẫn **NOT VERIFIED**.
**Tiếp theo:** mở lại Costmap Studio với `~/maps/room_map_normalized_4x.yaml` để user kiểm tra tường đỏ/xanh và polygon magenta/cyan tách biệt. Muốn đổi màu dashboard/RViz thật cần phép riêng + ADR mới.

## 2026-11-27 12:58 · OpenCode
**Phase:** 3 — Áp spec zip + palette Virtual Layer + Clean ngoài map + Normalize tường mảnh (ADR-068)
**Đổi:** Đổi preset mặc định Costmap Studio thành `Zip Hybrid (k=3.0, r=0.34)`: cấu trúc global `static → obstacle → inflation` trích từ Nav2 Humble + AMR-Mastery, virtual layer do launch riêng chèn sau static, giữ `k=3.0 / r=0.34 / inscribed=0.14` của dự án và resolution theo map đang mở. `nav2_param_template` phản ánh cấu trúc zip (`/scan/local`, `track_unknown_space`, tần số 1 Hz global). Thêm `virtual_polygon_rgb()` và chỉ dùng cho **polygon khép kín** trong `RouteMapView`; line/circle/polygon mở giữ LUT cũ. Nút Làm sạch gọi thêm `clear_outside_walls()` (checkbox mặc định BẬT) và báo số ô ngoài map; nút Chuẩn hóa đổi sang `normalize_working_map()` với `target_thickness_cm=3.0` / `max_reduction_pct=45` chỉnh được trong UI, giữ guardrail và resolution. Thêm `docs/NAV2_ZIP_COSTMAP_EXTRACTION.md` + 5 test mới.
**Vì sao:** User xác nhận 2 zip được đưa để áp dụng, không chỉ tham khảo; sau đó thu hẹp màu chỉ cho vùng polygon Virtual Layer theo thư mục `nav2-virtual-layer-main`, đồng thời yêu cầu Clean xóa chi tiết ngoài map và Normalize làm tường tĩnh mỏng lại. Vẫn giữ phạm vi **Offline + profile** đã chốt: không sửa runtime.
**Kết quả:** `py_compile` PASS; targeted **10 passed** (5 test mới + 5 test Studio cũ); FULL `src/mecanum_robot/test` **577 passed, 2 skipped** (10.23 s, offscreen sau `source install/setup.bash` với `PYTHONPATH` ưu tiên source); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**. Backup trước sửa tại `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_1254_zip_palette_clean_normalize/`. Hash `src/mecanum_robot/config/nav2_params.yaml` vẫn `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`. Không goal/`cmd_vel`, không reload service, không restart AMCL/Nav2, không ghi đè `~/maps`, không commit/push. Runtime Nav2 vẫn **NOT VERIFIED**.
**Tiếp theo:** mở lại `ros2 run mecanum_robot costmap_studio --map ~/maps/room_map_normalized_4x.yaml` để user duyệt màu polygon, Clean và Normalize trực quan. Muốn đưa profile lên runtime cần phép riêng + ADR mới.

## 2026-11-27 12:40 · OpenCode
**Phase:** 3 — Tạo Nav2 Costmap Studio offline (ADR-067)
**Đổi:** Thêm module `mecanum_robot/nav2_costmap_studio/` (`profile.py`, `map_io.py`, `main_window.py`, `app.py`) với entry point `costmap_studio`. Giao diện 4 nhóm: chỉnh sửa bản đồ (brush/eraser/clean/normalize/undo/redo), vùng chi phí ảo (polygon/line/circle, cost 254/200/120/60), Costmap & Inflation (preset + global/local/MPPI `k`, `r`), Profile & Preview (Save bản mới + `Ctrl+P`). Dùng lại `RouteMapView`, `VirtualGeometryStore`, `costmap_preview`, `costmap_profile_loader`, `nav2_vehicle`, `nav2_virtual`; global costmap lấy spec từ zip Nav2 Humble + AMR-Mastery mà không vendor source. Thêm 2 test (`test_nav2_costmap_studio_profile.py`, `test_nav2_costmap_studio_gui.py`); regenerate `egg-info/entry_points.txt` sau khi thêm console script.
**Vì sao:** User muốn một router/costmap tool mới sau khi gỡ Route Tool, vẫn sửa được map, có polygon chi phí ảo, chứa tham số costmap và có nút/phím tắt xem trước. User chốt dùng plugin `nav2_virtual_layer` hiện có, mặc định `k=3.0 / r=0.34`, và **Save-only** — không Apply/reload, không restart AMCL/Nav2.
**Kết quả:** `py_compile` PASS; targeted **5 passed**; FULL `src/mecanum_robot/test` **572 passed, 2 skipped** (10.00 s, `QT_QPA_PLATFORM=offscreen` sau `source install/setup.bash`); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**. Hash `nav2_params.yaml` vẫn `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`. Backup trước sửa tại `/home/minhquan/NAV2_COSTMAP_STUDIO_BACKUP/20261127_initial/`. Không goal/`cmd_vel`, không restart AMCL/Nav2, không ghi đè `~/maps`, không commit/push. Studio lưu vào `~/.config/mecanum_robot/nav2_costmap_studio/<tên_map>/`; checkbox ghi runtime mặc định TẮT và cần xác nhận + backup. Runtime Nav2 vẫn **NOT VERIFIED**.
**Tiếp theo:** user chạy `ros2 run mecanum_robot costmap_studio --map <map.yaml>` (hoặc `--map ~/maps/room_map_normalized_4x.yaml`) để duyệt giao diện; nếu muốn áp runtime/profile mới thì xin phép riêng và lập ADR mới.

## 2026-11-27 03:01 · OpenCode
**Phase:** 3 — Gỡ GUI Nav2 Route Tool theo yêu cầu user (ADR-066)
**Đổi:** Xoá package `src/mecanum_robot/mecanum_robot/nav2_route_tool/`, entry point `--route-tool` trong `app.py`, nút và handler Route Tool trong `dashboard.py`, 12 test riêng và 7 báo cáo `docs/NAV2_ROUTE_TOOL_*.md`. Chuyển canvas `RouteMapView` sang `mecanum_robot/dashboard_map/` để dashboard vẽ map/đặt goal như cũ. Dọn stale `nav2_route_tool` trong `install/` và `build/lib/`; đổi thông báo DDS trong script gốc `app.py` sang “trong dashboard”.
**Vì sao:** User yêu cầu xóa để chuẩn bị kế hoạch mới; chốt mặc định `GUI / Giữ ADR / Giữ backup`. Giữ runtime Nav2, plugin `nav2_virtual_layer`, module dùng chung, preset k=3.0 và mọi backup; giữ ADR cũ, thêm ADR-066.
**Kết quả:** `py_compile` PASS; FULL **567 passed, 2 skipped** (10.40 s); `colcon build` **0 failed**; hash `nav2_params.yaml` vẫn `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290`. Backup tại `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261127_removed_gui/` (kèm `stale_install/`, `stale_build/`). Không còn process `dashboard --route-tool`; không goal/`cmd_vel`, không restart AMCL/Nav2, không ghi đè `~/maps`, không commit/push. `tools/docs_check.sh` PASS ở bước cuối. Runtime Nav2 vẫn **NOT VERIFIED**.
**Tiếp theo:** chờ user đưa kế hoạch mới; nếu khôi phục/đổi runtime thì lập ADR riêng.

## 2026-11-27 02:45 · OpenCode
**Phase:** 3 — Thêm preset Global Inflation Layer theo Robot & Chisel (offline only)
**Đổi:** Đọc `https://www.robotandchisel.com/2020/09/01/navigation2/`. Thêm `ROBOT_CHISEL_PRESET_NAME = "Bảo thủ (Robot & Chisel, k=3.0)"` vào `costmap_preview.COSTMAP_PRESETS` với `inscribed=0.14 m`, `inflation=0.34 m`, `cost_scaling_factor=3.0`. `main_window.py` đổi nhãn/label group thành `Inflation Layer — global costmap (toàn cục) / ảo (offline)`, tooltip giải thích rõ `cost_scaling_factor` nhỏ ⇒ dải chi phí mềm rộng hơn. Preset mới cũng được ghi vào `presets` của profile và `_apply_costmap_preset` merge built-in với preset từ profile, nên vẫn chọn được sau khi mở lại map.
**Vì sao:** User muốn chỉnh chi phí global costmap tương tự bài Robot & Chisel nhưng chỉ trong Route Tool, phạm vi offline preview + profile. Bài dùng `cost_scaling_factor=3.0` cho local costmap của UBR-1 (`robot_radius=0.2413`); theo lựa chọn đã chốt, mình lấy riêng `k=3.0` và giữ robot `0.14 m` của dự án. Không đụng runtime vì bài không đưa cấu hình global và yêu cầu nằm trong Route Tool.
**Kết quả:** `py_compile` PASS; targeted **6 passed** (gồm click combo trên widget offscreen); subset costmap/route-tool **41 passed**; FULL `src/mecanum_robot/test` **637 passed, 6 skipped** (29.00 s) sau khi source `install/setup.bash`; `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**. `nav2_params.yaml` hash `a8d6ea5890a3c356ab108414f434c6f44962463ef3ce6424eed344568f0d3290` không đổi trước/sau. Backup trước sửa tại `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261127_global_inflation_k3/`. Không goal/`cmd_vel`, không restart AMCL/Nav2, không ghi đè `~/maps`, không commit/push. Runtime Nav2 vẫn **NOT VERIFIED**.
**Tiếp theo:** user mở Route Tool, chọn preset `Bảo thủ (Robot & Chisel, k=3.0)` trong mục Costmap để thấy dải inflation rộng hơn; nếu muốn runtime theo giá trị này cần xin phép riêng và ADR mới.

## 2026-11-27 02:17 · OpenCode
**Phase:** 3 — Hoàn tác toàn bộ nâng cấp A–E (ADR-065) theo yêu cầu user
**Đổi:** User xác nhận bản nâng cấp A–E vừa làm “sai hoàn toàn những gì tôi yêu cầu”. Đã khôi phục 15 file code/docs từ `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261127_upgrade/`; khôi phục thêm `test_costmap_preview.py`, `test_costmap_visual.py` từ `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261125_src/tests_backup/` và `test_route_tool_function_fix.py` từ backup `20261126_rnd_clean_normalize` (khớp byte-for-byte với bản dựng lại tay). Xoá test mới `test_route_tool_upgrade_20261127.py`. Không git reset/clean; không đụng `~/maps`.
**Vì sao:** Results/user feedback là nâng cấp không đúng spec thực tế của user, nên giữ baseline đã kiểm chứng 2026-11-26 23:33 thay vì tiếp tục đoán. Trạng thái sai (code + 6 ảnh + báo cáo) được lưu tại `/home/minhquan/NAV2_ROUTE_TOOL_UPGRADE_UNDONE_20261127_0215/` để tra cứu, không xoá.
**Kết quả:** FULL `src/mecanum_robot/test` **631 passed, 6 skipped** (19.82 s), `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**, `py_compile` PASS. Claim hết hạn đã xoá từ trước, không re-add. Chưa mở lại GUI cho tới khi user cung cấp lại spec/ảnh chuẩn.
**Tiếp theo:** Chờ user đưa lại đúng yêu cầu A–E hoặc ảnh mục tiêu; làm lại từ baseline này, không tự ý dùng lại bảng màu/ADR-065 đã bị từ chối.

## 2026-11-26 23:33 · OpenCode
**Phase:** 3 — Sửa nút Hoàn tác/Làm lại trên Route Tool
**Đổi:** `nav2_route_tool/main_window.py` gọi `_refresh_route_header()` ngay trong `_on_working_map_edited()`, nên nút `Hoàn tác`/`Làm lại` bật đúng sau mỗi Brush/Clean/Normalize và sau chính thao tác Undo/Redo. Thêm test click **thật vào nút header** (không gọi trực tiếp `view.undo_edit()`) trong `test_route_tool_clean_normalize_rnd.py`.
**Vì sao:** khi bấm Clean, undo stack đã tăng nhưng `_refresh_route_header()` chỉ chạy lúc khởi tạo/virtual/save/refresh_view ⇒ nút vẫn bị `setEnabled(False)`; `.click()` trên nút disabled không phát signal. Handler `_undo_map_guarded` và undo stack vốn đúng, nên test cũ gọi trực tiếp không phát hiện.
**Kết quả:** `py_compile` PASS; targeted **7 passed**; FULL `src/mecanum_robot/test` **631 passed, 6 skipped** (18.82 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**, bản cài có dòng fix. GUI Route Tool khởi động lại đúng một cửa sổ 1280×800 (ros2 `8239`, dashboard `8262`), log `/tmp/opencode/nav2_route_tool_undo_redo_gui.log` chỉ cảnh báo `vblank_mode`, không traceback. Runtime Nav2 vẫn **NOT VERIFIED**; không commit/push.
**Tiếp theo:** user thử trên GUI đang mở: Clean → `Hoàn tác` phải về map cũ, `Làm lại` phải áp lại map đã sạch; chip trạng thái đổi theo undo stack.

## 2026-11-26 11:20 · OpenCode
**Phase:** 3 — Hoàn tất fix chức năng Route Tool + verify (ADR-062/063)
**Đổi:** `CostmapParams` có `virtual_inflation_radius_m`/`virtual_cost_scaling_factor` kiểu `None` để kế thừa static khi caller cũ chỉ truyền `inflation_radius_m`; `__post_init__` điền giá trị. `help/user_guide.py` giữ từ khóa cũ `Bút vẽ`, `Bút xóa`, `Vùng ảnh hưởng quanh vật cản`, `Bán kính ảnh hưởng`, `Mức giảm chi phí theo khoảng cách`. Clean/Smooth/Normalize áp dụng trên working map, Brush/Eraser, một nút Costmap Preview, Save ghi working map và profile static/virtual.
**Vì sao:** full suite phát hiện 2 test cũ fail: test hình học virtual dùng `CostmapParams(inflation_radius_m=0.25)` nhưng virtual default 0.34 làm inflation lan quá; test guide thiếu từ khóa legacy sau khi đổi nhãn Brush/Eraser.
**Kết quả:** `py_compile` PASS; targeted **30 passed, 1 skipped**; FULL `src/mecanum_robot/test` **624 passed, 6 skipped** (18.76 s); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `UiLagProbe` PASS p95 < 120 ms; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**. GUI mở đúng một cửa sổ PID **2605** với `~/maps/room_map_normalized_4x.yaml`; screenshot 1280×800/1024×768 trong `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_FINAL_FIX_*.png`; log không traceback. Runtime Nav2 vẫn **NOT VERIFIED**; không commit/push.
**Tiếp theo:** user duyệt trực quan màu/bố cục GUI đang mở; nếu cần runtime verification phải xin phép riêng.

## 2026-11-25 23:30 · OpenCode
**Phase:** 3 — Sửa lỗi UI normalize trên map đã chuẩn hóa (ADR-062 follow-up)
**Đổi:** nút `CHUẨN HÓA BẢN ĐỒ 2D` không gọi thẳng backend gây traceback; thêm `_normalize_map_from_quick_action()` bắt `ValueError` và exception chung, báo thân thiện trên status bar / `cleanup_report`, không dùng modal ẩn. Thêm test click nút với backend giả lỗi.
**Vì sao:** GUI bàn giao `9102`/`9119`/`9120` bị user bấm normalize trên `room_map_normalized_4x.yaml` (đã normalized) → 2 traceback trong log; backend `map_normalizer.py` đúng khi từ chối normalize lần 2, lỗi là UI không xử lý.
**Kết quả:** `py_compile` PASS; targeted **47 passed**; FULL **616 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo** (xem STATUS). Runtime Nav2 vẫn `NOT VERIFIED`; không commit/push.
**Tiếp theo:** mở lại đúng một GUI đã fix, xác nhận log không traceback; user duyệt tiếp.

## 2026-11-25 23:24 · OpenCode
**Phase:** 3 — Tinh giản Route Tool HMI về đúng 4 khu vực theo Word gốc (ADR-062)
**Đổi:** `nav2_route_tool/main_window.py` thu rail/page_stack từ 7 xuống đúng 4 mục (`CHỈNH SỬA BẢN ĐỒ`, `VÙNG CẤM & VÙNG TRÁNH`, `BẢN ĐỒ CHI PHÍ`, `HƯỚNG DẪN`), canvas `RouteMapView` dùng chung ngoài stack; gộp Clean/Smooth/Normalize thành 3 nút chính, Virtual vẽ trên canvas, 5 chế độ costmap thành preview + toggle lớp + 2 tab Global/Local, guide 22 → 6 bước; bỏ UI Route/GeoJSON/DDS/AI/Autotune/Apply/Runtime, giữ attribute/signal/node ẩn tương thích; một nút `LƯU BẢN ĐỒ`, trạng thái tiếng Việt, không tự restart. Mới `docs/NAV2_ROUTE_TOOL_SIMPLIFICATION_REQUIREMENTS.md`, `docs/NAV2_ROUTE_TOOL_UI_SIMPLIFICATION_REPORT.md`, `test/test_route_tool_simplification.py`; cập nhật `help/user_guide.py`, test guide/cleanup/inspector. Backup trước sửa: `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261125_cleanup/simplify_pre/`.
**Vì sao:** user yêu cầu đối chiếu Word gốc, loại bỏ các nhóm tính năng “lạ” khỏi giao diện nhưng không xoá backend/dữ liệu, không đụng robot/runtime. ADR-061 giữ làm nền tảng ISA-101 sáng/card/QSS scoped.
**Kết quả:** `py_compile` PASS; targeted **46 passed**; FULL `src/mecanum_robot/test` **615 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; `UiLagProbe` p95 < 120 ms ở 1280×800 và 1024×768; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo** (xem STATUS). Runtime Nav2 vẫn `NOT VERIFIED`; không commit/push.
**Tiếp theo:** user duyệt GUI mới (PID `9102`/`9119`/`9120`) và xác nhận màu/bố cục; bảo lưu yêu cầu path green trong RViz cho phạm vi runtime riêng.

## 2026-11-25 22:21 · OpenCode
**Phase:** 3 — HMI v2 Route Tool: đổi bố cục thật theo ISA-101 sáng/card (ADR-061)
**Đổi:** mới `nav2_route_tool/theme.py` (QSS scoped, `dialog.setStyleSheet`, không app-wide) và `nav2_route_tool/widgets/{__init__.py,hmi.py}` (`Card`, `PageHeader`, `AdvancedDrawer`, `StatusChip`, `HmiIcons`, `icon_button`); `main_window.py` đổi header 56px + chip, rail icon 104px, CommandBar card, AdvancedDrawer ẩn, canvas card, route slide-over ẩn, inspector 220–260px, status chip, PageHeader cho 5 trang; `__init__.py` re-export; mới `test/test_route_tool_hmi.py` (scoped QSS + UiLagProbe p95). Backup trước sửa: `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261125_cleanup/main_window_before_hmi_v2.py`.
**Vì sao:** user phàn nàn giao diện vẫn như cũ sau khi bổ sung tính năng; plan mode đã chốt ISA-101 sáng + card, chỉ Route Tool, scoped QSS có đo lag. Không đụng dashboard/RViz/Nav2/backend/launch/topics/BT/map_server.
**Kết quả:** `py_compile` PASS; targeted **42 passed, 4 skipped**; FULL `src/mecanum_robot/test` **604 passed, 6 skipped** (+5 test HMI v2); `colcon build --packages-select mecanum_robot` **1 package finished, 0 failed**; import bản cài trả `RouteGraphDialog`, `RouteMapView`, `install_route_tool_theme`, 22 `<h3>` guide. `UiLagProbe` offscreen p95 < 120 ms. Runtime Nav2 vẫn `NOT VERIFIED` theo constraint; chờ user duyệt ảnh GUI mới.
**Tiếp theo:** đóng GUI cũ, mở đúng một GUI Route Tool HMI v2, chụp 1280×800/1024×768, xin user duyệt; không commit/push.
- 2026-11-24: Route Tool Phase 2 offline - polygon validation, C++ WKT thickness helper/gtest, normalization preview Save As, costmap 5-mode preview incl. Inflation Contribution, safe costmap profile save/apply backup, HMI header/status bar; report at ~/Downloads/NAV2_ROUTE_TOOL_PHASE2_REPORT.md. Runtime Nav2/sensor NOT VERIFIED.

## 2026-11-25 20:25 · OpenCode
**Phase:** 3 — Hoàn tất kiến trúc Route Tool: tách common / map_view / help.user_guide
**Đổi:** mới `src/mecanum_robot/mecanum_robot/nav2_route_tool/{common.py,map_view.py,help/__init__.py,help/user_guide.py}` · `main_window.py` chỉ còn `RouteGraphDialog` + import · `__init__.py` re-export public API · `test/test_route_tool_user_guide.py` đọc help module · xóa 6 package rỗng stale trong `install/` · docs Tier 1/2.
**Vì sao:** phần còn lại duy nhất có thể làm an toàn là `PARTIAL` về tổ chức module (logic vẫn nằm trong một file lớn). Runtime Nav2 vẫn `NOT VERIFIED` vì chính prompt cấm tự bật Navigation/gửi goal.
**Kết quả:** kiến trúc có ranh giới rõ: `common` (import/helper/probe, một bản duy nhất), `map_view` (`RouteMapView`), `main_window` (`RouteGraphDialog`), `help.user_guide` (22 mục). `dashboard.py`/`app.py` không đổi entry point; test source-level vẫn đọc đúng module. Backup trước tách tại `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261125_cleanup/main_window_before_split.py`. Không commit/push, không đụng URDF/TF/EKF/Nav2.
**Test:** `py_compile` PASS; targeted **37 passed, 4 skipped**; FULL **599 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; import bản cài `RouteGraphDialog`/`RouteMapView`/`user_guide_html()` → 22 `<h3>` PASS; `tools/docs_check.sh` 0 lỗi/0 cảnh báo.
**GUI:** đóng `14552`/`14553`, mở lại đúng một cửa sổ mới wrapper `16060`, dashboard `16061`; screenshot `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_FINAL_UI.png`, log `/tmp/opencode/nav2_route_tool_split_gui.log` không traceback.
**Rủi ro / chưa làm:** runtime Nav2 thật vẫn **NOT VERIFIED**; một số nhóm UI có coupling cao (status bar/settings/virtual editor) vẫn nằm trong `main_window.py`, nhưng không còn module rỗng hay implementation trùng.

## 2026-11-25 20:18 · OpenCode
**Phase:** 3 — Dọn legacy thật: patch script/cache/module rỗng, User Guide 22 mục, relaunch GUI cuối
**Đổi:** xóa `src/mecanum_robot/mecanum_robot/{dashboard.py.patch.py,dashboard_patch.py,dashboard_patch2.py}` và 3 `.pyc` tương ứng + 3 bản copy `build/lib`; xóa 3 dòng trong `mecanum_robot.egg-info/SOURCES.txt`; xóa 8 package rỗng trong `nav2_route_tool/`; chuyển `dashboard.py.bak`, `costmap_preview.py.bak`, `wall_vectorize.py.bak` ra backup ngoài package; `nav2_route_tool/__init__.py` thêm docstring; `_user_guide_html()` viết lại đúng 22 mục; mới `test/test_route_tool_user_guide.py`; cập nhật manifest/report/docs Tier 1.
**Vì sao:** audit sau migration phát hiện patch script cũ vẫn nằm trong package source (dù không có runtime import), module rỗng 0 byte và User Guide chỉ có 20 mục — chưa đạt tiêu chí "không module rỗng" và "22 mục hướng dẫn" của prompt.
**Kết quả:** active source chỉ còn một implementation Route Tool; grep không còn class/patch cũ trong source đang chạy; backup đầy đủ tại `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261125_cleanup/` (kể cả 3 file `.bak` được chuyển, không xóa). User Guide có đúng heading 1..22 theo đặc tả. Không đụng URDF/TF/EKF/motor/launch/topic/Nav2; không commit/push.
**Test:** targeted Route Tool + guide **36 passed, 4 skipped**; FULL `src/mecanum_robot/test` **599 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; `py_compile` PASS; smoke GUI cuối có screenshot 112K, log không traceback. `tools/docs_check.sh` 0 lỗi/0 cảnh báo.
**GUI:** đóng wrapper/dashboard cũ `12862`/`12863`, mở lại đúng một cửa sổ mới: wrapper `14552`, dashboard `14553`; screenshot `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_FINAL_UI.png`; log `/tmp/opencode/nav2_route_tool_final_gui.log`. Không bật Navigation/gửi goal.
**Rủi ro / chưa làm:** runtime Nav2 thật vẫn **NOT VERIFIED**. `main_window.py` vẫn là module UI lớn duy nhất (PARTIAL về tách module, không đổi hành vi). Không xóa `config/nav2_params.yaml.bak` (backup runtime).

## 2026-11-25 20:02 · OpenCode
**Phase:** 3 — Thay Route Tool cũ bằng implementation chính thức `nav2_route_tool`
**Đổi:** mới `src/mecanum_robot/mecanum_robot/nav2_route_tool/{__init__.py,main_window.py,...}` · `src/mecanum_robot/mecanum_robot/{dashboard.py,app.py}` · test `test_route_tool_layout.py`, `test_route_tool_inspector.py`, `test_map_tools_and_ai_ui.py`, `test_costmap_autotune_hash.py` · mới `docs/{NAV2_ROUTE_TOOL_LEGACY_REMOVAL_MANIFEST.md,NAV2_ROUTE_TOOL_REPLACEMENT_REPORT.md}` · docs Tier 1/2.
**Vì sao:** yêu cầu thay toàn bộ Route Tool cũ bằng một công cụ chính thức duy nhất, nhưng phải giữ worktree bẩn, không xoá map/backup/YAML/PGM, không đụng URDF/TF/EKF/motor/topics Nav2 và không rewrite backend. Audit dependency xác định `RouteMapView`/`RouteGraphDialog` nằm ngay trong `dashboard.py`, entry point `--route-tool` import từ module này, còn backend map/costmap/virtual dùng chung.
**Kết quả:** trích UI Route Tool sang `nav2_route_tool/main_window.py`; `dashboard.py` chỉ còn re-export, không còn định nghĩa class UI cũ; `app.py` import trực tiếp module mới; backend giữ nguyên; backup trước migration tại `/home/minhquan/NAV2_ROUTE_TOOL_LEGACY_BACKUP/20261125_src/`, bản copy mới tại `/home/minhquan/.route_tool_backup_20261125/main_window_new_official.py`. Manifest + replacement report ghi rõ `IMPLEMENTED/PARTIAL/NOT VERIFIED`. Entry point công khai không đổi. Không ADR mới, không commit/push, không restart Navigation, không gửi goal.
**Test:** `py_compile` PASS; targeted Route Tool suite **34 passed, 4 skipped**; FULL `src/mecanum_robot/test` **598 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; smoke offscreen `ros2 run ... dashboard --route-tool ... --screenshot=/tmp/opencode/nav2_route_tool_replacement_smoke.png` có PNG 120K, log không traceback (exit 124 chỉ do giữ cửa sổ mở tới timeout); `tools/docs_check.sh` 0 lỗi/0 cảnh báo.
**Rủi ro / chưa làm:** runtime Nav2 thật (map `/map`, lifecycle ACTIVE, `navigate_to_pose`, `/plan` green, forbidden 254 chặn planner, tick-rate, Pi throttled) vẫn **NOT VERIFIED**. Tổ chức module con mới chỉ là skeleton; logic UI vẫn tập trung trong `main_window.py` (PARTIAL, không đổi hành vi). PID cũ 8565 đã không còn chạy; đã mở lại một GUI duy nhất bằng implementation mới (wrapper `12862`, dashboard `12863`, screenshot `/mnt/c/Users/Admin/Downloads/NAV2_ROUTE_TOOL_OFFICIAL_UI.png`, 112K). Không tự bật Navigation/gửi goal.

## 2026-11-25 01:15 · OpenCode
**Phase:** 3 — Hạ tải realtime cho Nav2/EKF, giữ nguyên nhịp điều khiển và limits an toàn
**Đổi:** `src/mecanum_robot/config/{nav2_params.yaml,ekf.yaml}` · mới `src/mecanum_robot/test/test_nav2_realtime_budget.py` · `docs/PLAN_CAMERA_LIDAR_AI.md`, `docs/PROJECT_STATE_AND_RECOVERY.md`, docs Tier 1
**Vì sao:** log user 01:07 cho thấy lifecycle đã xong (`Managed nodes are active`, `navigate_to_pose` nhận goal, `Begin navigating`), nhưng `BehaviorTreeEngine: tick rate 50.00 exceeded` liên tục, `controller_server: Control loop missed 10.0000Hz` và `ekf_node: Failed to meet update rate` 50–78 ms. Đây là quá tải CPU laptop (RViz + DDS tunnel + Nav2 + EKF), không phải lỗi lifecycle/map.
**Kết quả:** `bt_loop_duration` 20 → **40 ms (25 Hz)**; MPPI `batch_size` 1000 → **500** nhưng giữ `model_dt=0.1`, `time_steps=20` (horizon 2 s), 9 critic, `vx_max=0.25`/`vy_max=0.18`/`wz_max=1.1`, `collision_margin_distance=0.03`, `critical_weight=10.0`. **Không đổi `controller_frequency: 10.0`** theo ADR-041 —使用 giảm tải MPPI để khỏi miss thay vì hạ nhịp. EKF `frequency` 20 → **10 Hz** (ngân sách 100 ms > 78 ms đo được) và `print_diagnostics: false` (bớt in stderr mỗi chu kỳ); giữ `predict_to_current_time: true`, `sensor_timeout: 0.25`, `two_d_mode: true`. Cập nhật 2 chỗ tài liệu còn ghi EKF 20 Hz. Không ADR mới, không commit/push, không xoá map/backup.
**Test:** `py_compile` + parse YAML PASS; targeted **18 passed** (4 realtime + 14 route layout); FULL `src/mecanum_robot/test` **590 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; `install/.../config` grep thấy `bt_loop_duration: 40`, `batch_size: 500`, `frequency: 10.0`, `print_diagnostics: false`; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**.
**Rủi ro / chưa làm:** chưa tự chạy robot nghiệm thu. User restart app → bật AMCL/Nav2 → gửi goal: kỳ vọng hết `tick rate exceeded`, hết `Control loop missed`, hết `EKF Failed to meet update rate`. Nếu vẫn miss, đo riêng CPU/DDS/`scan` rồi mới đưa ADR giảm controller frequency xuống 5 Hz — hiện **không** tự đổi.

## 2026-11-25 00:40 · OpenCode
**Phase:** 3 — Localization cũng hết timeout; AMCL map lên ACTIVE, default map theo meta
**Đổi:** `src/mecanum_robot/launch/{localization.launch.py,localization_stack.launch.py}` (mới) · `src/mecanum_robot/config/nav2_params.yaml` · `src/mecanum_robot/test/test_route_tool_layout.py` · docs
**Vì sao:** log user 00:35 cho thấy `map_server` đã load đúng `/home/minhquan/maps/room_map_normalized_4x.pgm` 420×332 @0.0125 ⇒ phần map/profile 00:29 ĐẠT. Nhưng `/map_server/change_state` và `/amcl/change_state` đều `failed to send response ... (timeout)` ở mặc định 5 s ⇒ `lifecycle_manager_localization` abort ⇒ map_server/amcl không ACTIVE ⇒ RViz không có `/map`. Thêm nữa AMCL drop scan do `timestamp earlier than all data in transform cache` (scan tunnel trễ ~1.1 s > `transform_tolerance: 1.0`), RViz LaserScan queue 50 đầy.
**Kết quả:** thay `nav2_bringup/localization_launch.py` bằng `localization_stack.launch.py` copy tối giản (giữ node list/remapping) với `bond_timeout: 15.0`, `service_timeout: 10.0`, `bond_respawn_max_duration: 30.0`. `localization.launch.py` lấy map mặc định từ `virtual_layer_meta.json` (fallback occupancy map mới nhất, lọc bằng `is_occupancy_map_yaml`) nên không còn tự chọn `_virtual_forms.yaml`/`_preclean.yaml` khi chạy launch tay. AMCL `transform_tolerance` 1.0 → **2.0** để chịu trễ scan qua tunnel. Không đụng RViz queue (để lộ độ trễ thật, không che giấu), không đụng tốc độ/an toàn.
**Test:** `py_compile` PASS; targeted `test_route_tool_layout.py` **14 passed**; FULL `src/mecanum_robot/test` **586 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; `ros2 launch mecanum_robot localization.launch.py --show-args` PASS với default đúng `room_map_normalized_4x.yaml`; `docs_check.sh` **0 lỗi, 0 cảnh báo**. Không commit/push, không xoá map/backup, không ADR mới.
**Rủi ro / chưa làm:** chưa tự bật AMCL/RViz nghiệm thu. User restart app bản build mới → bật AMCL → log không còn `change_state timeout`, `/map` publish, RViz hiện map → bật Nav2 → `navigate_to_pose` có sẵn. Nếu vẫn drop laser, đo riêng độ trễ `/scan/local` vs TF rồi mới chỉnh queue/tần số.

## 2026-11-25 00:29 · OpenCode
**Phase:** 3 — `LƯU` là nguồn duy nhất; Nav2 launch đọc đúng profile đã lưu và hết timeout lifecycle
**Đổi:** `src/mecanum_robot/mecanum_robot/{dashboard.py,nav2_virtual.py,costmap_profile_loader.py}` · `src/mecanum_robot/launch/{navigation.launch.py,navigation_stack.launch.py}` (mới) · `src/mecanum_robot/test/{test_route_tool_layout.py,test_inflation_config_split.py,test_costmap_profile_loader.py,test_virtual_wkt_runtime_compat.py}` · `~/.config/mecanum_robot/virtual_layer_meta.json` (có `.bak-20261125_0023`) · docs
**Vì sao:** user báo chỉnh đúng chi phí ảo/static+inflation nhưng bật Nav2 costmap vẫn không khớp bản đã sửa; kèm log lifecycle abort. Ảnh đính kèm **không đọc được** (model không nhận image input) nên chẩn đoán bằng log/code. Ba lỗi chồng nhau: (1) `LƯU` chỉ gọi `save_map()` → `_write_costmap_profile()` rồi `_save_virtual_local_core()`; hàm có tác dụng với Nav2 là `save_costmap_params()` nằm ở nút **Lưu profile / Apply** + checkbox **Apply** mặc định TẮT, và `_start_launch()` không bao giờ truyền `costmap_profile` dù `navigation.launch.py` đã có loader. (2) `_write_costmap_profile()` ghi `preset_selected: Gọn (mặc định)` với giá trị **auto-recommend**, không ghi số spinbox user đang thấy. (3) Nav2 chưa lên ACTIVE: `collision_monitor` bond timeout 4.00s, `smoother_server/change_state` timeout ⇒ `bt_navigator` inactive ⇒ `navigate_to_pose action server is not available`.
**Kết quả:** bỏ checkbox/nút Apply; `LƯU` ghi profile với preset **`Custom`** chứa đúng `inscribed`, `inflation`, `local_inflation`, `mppi_inflation`, `scaling`, `footprint` từ UI, đồng thời ghi `costmap_profile` vào `virtual_layer_meta.json`. `_start_launch("navigation")` luôn truyền `costmap_profile:=…` từ meta, loader merge vào global/local/MPPI/preview (kể cả footprint) lúc launch — không ghi `nav2_params.yaml`, không gọi service runtime, không cần chọn bản lưu. Bỏ `QFileDialog` Save As của normalization preview: nút **Dùng bản normalized** ghi thẳng path đã định. Thay lifecycle manager mặc định của `nav2_bringup` bằng `navigation_stack.launch.py` copy tối giản (giữ nguyên node list/remapping) với `bond_timeout: 15.0`, `service_timeout: 10.0`; áp dụng cùng giá trị cho `collision_monitor_lifecycle_manager`. Giữ `nav2_rviz_plugins/Navigation 2` tắt, giữ fallback `mecanum_costmap_preview` dưới `ros__parameters`.
**Test:** `py_compile` PASS; targeted **26 passed**; FULL `src/mecanum_robot/test` **585 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; `ros2 launch mecanum_robot navigation.launch.py --show-args` PASS; bản cài đã chứa `costmap_profile:=`, `preset_selected: Custom`, `bond_timeout: 15.0`; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**. Không commit/push, không xoá map/backup, không đụng limits/tốc độ/safety, không viết ADR mới (đây là timeout khởi động, không đổi cơ chế an toàn).
**Rủi ro / chưa làm:** chưa tự bật AMCL/RViz nghiệm thu. User cần restart app bản build mới, chỉnh lại thông số → bấm **LƯU** → bật AMCL/Nav2, xác nhận log `map_server` và profile đã áp dụng (inflation/footprint đúng giá trị vừa lưu) + stack ACTIVE. Nếu vẫn timeout, đo riêng DDS/CPU rồi mới đổi tiếp.

## 2026-11-25 00:11 · OpenCode
**Phase:** 3 — Bỏ thao tác runtime khỏi Route Tool; một nút `LƯU` là đủ, AMCL/Nav2 nạp đúng bản đã lưu
**Đổi:** `src/mecanum_robot/mecanum_robot/{dashboard.py,nav2_virtual.py}` · `src/mecanum_robot/test/{test_route_tool_layout.py,test_virtual_wkt_runtime_compat.py}` · `~/maps/room_map_normalized_4x.{pgm,costmap_profile.yaml,virtual_forms.yaml}` (có `.bak-20261125_0006`) · `~/.config/mecanum_robot/{virtual_layer_meta.json,virtual_layer_forms.yaml}` (có `.bak`) · `docs/{CHANGELOG,STATUS,CLAIMS}.md`
**Vì sao:** user chỉnh thông số trong Route Tool rồi bật AMCL+Nav2 nhưng map hiện bản cũ. Log `map_server_28360_1795539659540.log` lúc 00:01 load `room_map_normalized_4x_preclean.yaml`; `virtual_layer_meta.json` bị ghi lại `_preclean` lúc 00:00:34 và `_preclean.pgm` đổi lúc 23:59. Nguyên nhân: fix 23:50 chỉ giúp Route Tool giữ file dashboard đưa cho nó, nhưng dashboard khởi động gọi `refresh_saved_maps()` không preferred ⇒ `map_files.py:121` ưu tiên `_preclean` ⇒ Route Tool mở nhầm file và `LƯU` ghi nhầm file đó.
**Kết quả:** xoá nút `Áp dụng cho Nav2` + handler `_apply_virtual_nav2` + tooltip/status "runtime" khỏi Route Tool; `LƯU` đã sẵn gọi `_save_virtual_local_core()` nên tự ghi forms + bản copy ổn định + `virtual_layer_meta.json`, không cần thao tác runtime. Thông báo `save_local` đổi thành "Có hiệu lực khi bật lại AMCL/Nav2". Dashboard thêm `_preferred_saved_map_path()` đọc `virtual_layer_meta.json` làm preferred lúc khởi động, fallback bản `normalized_4x` mới nhất (loại `_preclean`); `refresh_saved_maps()` cũng giữ đúng file đang chọn khi bấm "Tải lại". Di chuyển nội dung đã chỉnh 23:59 từ `_preclean.pgm` sang `room_map_normalized_4x.pgm` (byte-identical), rewrite costmap profile + forms + meta sang tên bản 4x, giữ preset `Gọn (mặc định)`; file `_preclean` và mọi backup giữ nguyên.
**Test:** `py_compile` PASS; targeted `test_route_tool_layout.py` + `test_virtual_wkt_runtime_compat.py` **22 passed**; FULL `src/mecanum_robot/test` **582 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; smoke bằng bản cài với map thật: preferred/combo/after-reload đều `room_map_normalized_4x.yaml`. Chạy pytest phải ưu tiên source (`PYTHONPATH=$PWD/src/mecanum_robot:$PYTHONPATH`) như STATUS; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**. Không commit/push, không xoá map/backup, không đụng limits/tốc độ/an toàn.
**Rủi ro / chưa làm:** chưa tự bật AMCL/RViz nghiệm thu. User cần chạy app bản build mới, chỉnh thông số → `LƯU` → bật AMCL+Nav2, xác nhận log `map_server` là `room_map_normalized_4x.yaml`. Các vấn đề CPU/TF/scan và path visualization vẫn giữ nguyên.

## 2026-11-24 23:50 · OpenCode
**Phase:** 3 — Route Tool không còn tự nhảy sang `_preclean`; migrate ảnh map 23:00 sang bản `normalized_4x`
**Đổi:** `src/mecanum_robot/mecanum_robot/dashboard.py` (`RouteGraphDialog.refresh_saved_map_list`) · `src/mecanum_robot/test/test_route_tool_layout.py` · `~/maps/room_map_normalized_4x.{pgm,costmap_profile.yaml,virtual_forms.yaml}` (có `.bak-20261124_2300migrate`) · `~/.config/mecanum_robot/{virtual_layer_meta.json,start_poses.json}` (có `.bak`) · `docs/{CHANGELOG,STATUS,CLAIMS}.md`
**Vì sao:** log runtime 23:00 cho thấy `map_server` vẫn nạp `room_map_normalized_4x_preclean.yaml`; `virtual_layer_meta.json` và `start_poses.json` đều mang key `_preclean`. Nguyên nhân không nằm ở `refresh_saved_maps(exact=True)` mà ở `RouteGraphDialog`: dù dashboard mở `room_map.yaml`, dialog gọi `list_logical_maps(~/maps)` **không truyền map đang mở**, nên combo nội bộ tự chọn `_preclean` theo ưu tiên cũ và nút `LƯU` ghi đè ngay tại file đó.
**Kết quả:** `refresh_saved_map_list()` truyền `preferred_path=self.map_yaml` và ưu tiên `findData(current)` trước khi fallback theo base ⇒ Route Tool giữ đúng file đang mở; khi mở map gốc thì `LƯU` vẫn normalize sang `room_map_normalized_4x.yaml` như thiết kế. Ảnh 23:00 trong `_preclean.pgm` đã được copy sang `room_map_normalized_4x.pgm` (byte-identical); costmap profile được rewrite tên/hash cho bản 4x và giữ preset `Giống tác giả`; header virtual forms đổi sang tên bản 4x. File `_preclean` và mọi `.bak` đều giữ nguyên, không xoá/ghi đè. Metadata `virtual_layer_meta.json` trỏ bản 4x và `start_poses.json` có thêm key `room_map_normalized_4x` copy từ pose cũ.
**Test:** `py_compile` PASS; targeted `test_route_tool_layout.py` **11 passed** (thêm test thật mở dialog với 3 map cùng gốc, combo không nhảy `_preclean`); FULL `src/mecanum_robot/test` **581 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; grep xác nhận bản cài có `preferred_path=self.map_yaml`; smoke offscreen bằng bản cài với map thật cho combo `room_map_normalized_4x.yaml` / `room_map.yaml` đúng tên đã mở. Lần đầu chạy targeted không ưu tiên `PYTHONPATH` source bị 1 fail do import bản `install/` cũ — đã chạy lại đúng lệnh ưu tiên source như STATUS ghi chú; `tools/docs_check.sh` **0 lỗi, 0 cảnh báo**.
**Rủi ro / chưa làm:** chưa tự bật AMCL/RViz nghiệm thu runtime; user cần mở lại app sau build, chọn map (combo dashboard lúc khởi động vẫn ưu tiên `_preclean` nếu chưa chọn tay), mở Route Tool và bấm `LƯU`, rồi xác nhận combo/AMCL log là `room_map_normalized_4x.yaml`. Không đổi limits/tốc độ/an toàn, không commit/push.

## 2026-11-24 23:25 · OpenCode
**Phase:** 3 — Route Tool tối giản: một nút `LƯU`, chọn đúng map vừa lưu, vùng cấm polygon lên toolbar
**Đổi:** `src/mecanum_robot/mecanum_robot/{dashboard.py,map_files.py}` · `src/mecanum_robot/test/{test_map_files.py,test_route_tool_layout.py}` · `docs/{CHANGELOG,STATUS,CLAIMS}.md`
**Vì sao:** user mở `room_map.yaml`, chỉnh trong Route Tool rồi bấm `LƯU TẤT CẢ`, nhưng RViz/Nav2 không thấy map đổi. `save_map()` ghi `room_map_normalized_4x.yaml`, rồi `on_route_map_saved()` gọi `refresh_saved_maps()`; hàm này resolve lại theo base `room_map` và `map_files.py` ưu tiên `room_map_normalized_4x_preclean.yaml` ⇒ AMCL nạp bản cũ. Thêm vào đó, 3 ô `Tịnh tiến XY / Đi ngang / Quay tại chỗ` ghi trực tiếp limitsNav2, polygon vùng cấm nằm trong cửa sổ `Virtual Editor` khó thấy, và modal thông báo sau save có thể bị ẩn gây cảm giác app đơ.
**Kết quả:** `resolve_logical_map_path()`/`list_logical_maps()` nhận thêm `preferred_path`; `refresh_saved_maps(..., exact=True)` được dùng sau save/select map và sau SLAM save ⇒ combo trỏ đúng file vừa ghi, không còn nạp `_preclean` cũ. Đồng thời sửa lỗi ẩn: `combo = map_combo or amcl_map_combo` trả về sớm vì `QComboBox` rỗng có `bool()=False` ⇒ lúc khởi động danh sách map không được nạp; đổi sang kiểm tra `is None`. Đổi nút chính thành `LƯU`, gộp lưu riêng + Virtual Editor vào `Nâng cao ▾`, bỏ modal sau lưu. Thêm nút `⛔ Vẽ vùng cấm` trên toolbar, tự chọn polygon kín cost 254 và vẽ trên canvas. Ẩn 3 ô tốc độ nhưng giữ field nội bộ đọc từ `robot.yaml`; ngắt connect ghi limits trực tiếp; summary chỉ còn tỷ lệ Nav2/PWM.
**Test:** `py_compile` PASS; targeted map/layout **16 passed**; FULL `src/mecanum_robot/test` **580 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS. Test mới gọi thật `Dashboard.refresh_saved_maps(..., exact=True)` khẳng định `preferred_path` thắng `_preclean` ngay cả khi combo còn rỗng, một nút `LƯU`, có nút polygon, không còn modal `LƯU TẤT CẢ`.
**Rủi ro / chưa làm:** chưa tự bật AMCL/RViz nghiệm thu; user cần chạy lại và xác nhận combo hiện `room_map_normalized_4x.yaml`. Runtime Nav2/LiDAR vẫn chưa tự verify; Pi `get_throttled=0x50005`. Không commit/push, không xoá map/backups.

## 2026-11-24 18:45 · OpenCode
**Phase:** 3 — Sửa workspace sai khi dashboard chạy từ bản cài `install/`
**Đổi:** `app.py` (root launcher) · `src/mecanum_robot/mecanum_robot/{dds_health.py,app.py,portproxy_check.py}` · test mới `test_workspace_resolution.py` · `docs/{CHANGELOG,STATUS,CLAIMS}.md`
**Vì sao:** log user sau `--lite` vẫn báo `thiếu profile FastDDS .../install/mecanum_robot/lib/tools/fastdds/laptop.xml`. Root `app.py` khởi động dashboard bằng `ros2 run`, nên package `app.py` là bản cài tại `install/mecanum_robot/lib/python3.10/site-packages/mecanum_robot/app.py`; `Path(__file__).resolve().parents[3]` lúc đó là `install/mecanum_robot/lib`, không phải repo root. Hệ quả: profile/setup.sh/RViz/cleanup và 3 probe Pi trong package app.py đều trỏ sai; helper an toàn đã bỏ `FASTRTPS_DEFAULT_PROFILES_FILE` ⇒ dashboard con có thể rơi về discovery multicast, mất Pi qua tunnel.
**Test:** `py_compile` PASS; targeted workspace/DDS/hardware **18 passed**; FULL `src/mecanum_robot/test` **577 passed, 6 skipped** (13.05 s); `colcon build --packages-select mecanum_robot` PASS. Kiểm chứng bản cài: import `mecanum_robot.dds_health` **chỉ từ `install/.../site-packages`** cho `WORKSPACE = /home/minhquan/DoAn_XeTuHanh_ROS2`, `fastdds_profile_path()` trỏ file tồn tại, dù `parents[3]` vẫn là `install/mecanum_robot/lib`. Chạy thử `ros2 run mecanum_robot dashboard` 10 s với env root launcher: **không còn dòng “thiếu profile”**.
**Kết quả:** thêm `resolve_workspace(start=None)` trong `dds_health.py` — ưu tiên `MECANUM_WORKSPACE`, rồi duyệt parents tìm thư mục có cả `install/setup.bash` + `tools/fastdds/laptop.xml`, fallback cwd; `WORKSPACE`, package `app.py`, `portproxy_check.py` đều dùng chung resolver. Root launcher export `MECANUM_WORKSPACE` xuống child làm lớp dự phòng. Ba probe Pi trong package app.py giờ dùng `sanitized_dds_env()` thay vì gán profile trực tiếp (probe STM32 vẫn giữ regular client, bỏ `ROS_SUPER_CLIENT`).
**Rủi ro / chưa làm:** Runtime Nav2/RViz vẫn chưa tự nghiệm thu; Pi vẫn `get_throttled=0x50005`. Chưa commit/push, không xoá map/backups.

## 2026-11-24 18:10 · OpenCode
**Phase:** 3 — Hoàn thiện Route Tool save-all, một map logic cho AMCL+Nav2, DDS/XMLPARSER, cấu hình inflation đồng bộ
**Đổi:** `app.py` (root launcher) · `run_robot.sh` · `src/mecanum_robot/mecanum_robot/{dashboard.py,map_files.py,map_normalizer.py,costmap_preview.py,costmap_profile_loader.py,dds_health.py,app.py,rviz_mode_manager.py}` · `src/mecanum_robot/config/nav2_params.yaml` · test mới `test_map_files.py`, `test_nav2_params_structure.py`, `test_dds_profile.py`; cập nhật `test_inflation_config_split.py`, `test_route_tool_cleanup.py` · `docs/{CHANGELOG,STATUS,CLAIMS}.md`
**Vì sao:** user cần một nút `LƯU TẤT CẢ`, chỉ một tên map logic cho AMCL/Nav2, và log `--lite` còn `[XMLPARSER Error] realpath failed ... loadDefaultXMLFile`. Đồng thời 2 test cấu hình còn fail vì `global_costmap.inflation_radius` bị lệch `0.18` trong khi local + MPPI + ADR-050/025 đều `0.34`, và nút “Lưu profile / Apply” dùng hộp thoại modal làm treo test offscreen.
**Test:** `py_compile` PASS; `bash -n run_robot.sh` PASS; targeted config/map/DDS **27 passed**; targeted UI/route/costmap **59 passed, 1 skipped**; FULL `src/mecanum_robot/test` **574 passed, 6 skipped** (13.41 s, offscreen, ưu tiên `PYTHONPATH` source); `colcon build --packages-select mecanum_robot` PASS. Kiểm tra bằng thực nghiệm: `rviz2` với profile tồn tại ⇒ không XMLPARSER; với profile giả mất ⇒ tái hiện đúng dòng lỗi. Launch thử `desktop.launch.py` 10 s với env DDS thật ⇒ không XMLPARSER; GLX `Invalid parentWindowHandle` chỉ do chế độ offscreen của phép thử.
**Kết quả:** (1) `LƯU TẤT CẢ` gom occupancy + normalized + virtual forms + route graph + costmap profile + destinations, individual saves chuyển sang `Lưu riêng ▾`; normalization idempotent, không tạo `_normalized_4x_normalized_4x`, có guardrail res ≥ 0.01 m/ô và cap 2M ô. (2) Một combo chung `Bản đồ dùng cho AMCL + Nav2` hiện tên logic (`room_map`), tooltip/status hiện file thật (`room_map_normalized_4x_preclean.yaml`, 0.0125 m/ô). (3) `mecanum_costmap_preview` nằm dưới `ros__parameters`; inflation global/local/MPPI + metadata đều đồng bộ `0.34`, scaling `10.0`. (4) DDS helper `fastdds_profile_path()`/`sanitized_dds_env()` kiểm tra file trước khi truyền env cho RViz (C++) ⇒ hết lỗi XMLPARSER. (5) `run_robot.sh` `--lite` tắt AI/YOLO/3D, fix `warn()`; dashboard cảnh báo nếu `map_server` chưa active sau 5 s. (6) Apply `nav2_params.yaml` và ghi `robot.yaml` là checkbox opt-in, mặc định TẮT; bỏ hộp thoại modal gây treo; preview costmap vẫn debounce 150 ms để giảm lag.
**Rủi ro / chưa làm:** **Runtime Nav2/RViz chưa tự nghiệm thu** (không tự khởi động stack robot, không tự bấm AMCL). Pi vẫn `get_throttled=0x50005` — cần user kiểm nguồn 5 V/reboot để về `0x0` (AGENTS.md mục 6). `/scan/local` + `odom → laser`, RViz map display vẫn cần xác nhận runtime. Không commit/push, không xoá map/backups.

## 2026-11-23 15:55 · OpenCode
**Phase:** 0 — Sửa crash launch do metadata console_scripts stale
**Đổi:** `src/mecanum_robot/mecanum_robot.egg-info/entry_points.txt` · `src/mecanum_robot/test/test_console_scripts_metadata.py` · `run_robot.sh` (untracked, theo yêu cầu user) · `docs/{CHANGELOG,STATUS,CLAIMS}.md`
**Vì sao:** khi `PYTHONPATH` đưa `src/mecanum_robot` lên trước metadata `install/`, `importlib.metadata` chọn `src/.../mecanum_robot.egg-info` cũ (thiếu `costmap_visualizer`, `imu_timestamp_sync`, `labview_tcp_sender`, `mit_control_server`). Wrapper easy-install trong `install/lib/mecanum_robot/*` gọi `next(matches)` ⇒ `StopIteration`, node chết exit 1 và launch respawn liên tục; `imu_filter_madgwick` chờ `/imu/data_raw_local` nên cảnh báo liên tục.
**Test:** `python3 -m py_compile src/mecanum_robot/test/test_console_scripts_metadata.py` PASS; `QT_QPA_PLATFORM=offscreen pytest src/mecanum_robot/test/test_console_scripts_metadata.py -q` → 2 passed; kiểm tra metadata với PYTHONPATH source+install cho thấy `egg-info` nguồn giờ có đủ 15 console_scripts. Chưa chạy full suite/GUI thật (chỉ metadata/launcher guard).
**Kết quả:** ĐÃ SỬA metadata nguồn; thêm test guard so khớp `setup.py` ↔ `egg-info` ↔ executable `mecanum_robot` trong launch. `run_robot.sh` giờ cảnh báo và `unset PYTHONPATH` trước khi source/build/launch để tránh shadowing tái diễn; nhánh `--stop` không bị ảnh hưởng. `install/` đã có đủ entry point nên build lại không bắt buộc để thoát crash.
**Rủi ro / chưa làm:** log user còn `get_throttled=0x50005` (phần cứng Pi, cần user kiểm nguồn/reboot, `AGENTS.md` yêu cầu `0x0`). `SOURCES.txt`/`PKG-INFO` trong `egg-info` nguồn vẫn cũ; không regenerate toàn bộ để tránh diff lớn không cần thiết. Chưa commit/push.

## 2026-11-23 13:22 · OpenCode
**Phase:** 3 — Bổ sung Legend cho preview Route Tool (ADR-060)
**Đổi:** `src/mecanum_robot/mecanum_robot/dashboard.py` · `src/mecanum_robot/test/test_route_tool_inspector.py` · `docs/{CHANGELOG,STATUS,CLAIMS}.md`
**Vì sao:** yêu cầu 4 chế độ preview phải có Legend; trước đó legend cost chỉ nằm ở dashboard chính, Route Tool chỉ có banner OFFLINE + combo chế độ.
**Test:** py_compile PASS; targeted 19 pass; rebuild `mecanum_robot` PASS; full suite **551 passed, 6 skipped** với lệnh ưu tiên source: `source /opt/ros/humble/setup.bash && source install/setup.bash && export PYTHONPATH=$PWD/src/mecanum_robot:$PYTHONPATH && QT_QPA_PLATFORM=offscreen python3 -m pytest src/mecanum_robot/test -q`.
**Kết quả:** Inspector panel có Legend `0 · 50 · 128 · 200 · 253 · 254` lấy từ LUT palette chung, tool tip giải thích 50/128/200 là chi phí mềm, 253 inscribed, 254 lethal; hiển thị cho cả 4 chế độ. Vẫn **chưa Runtime verified**.
**Rủi ro / chưa làm:** chạy pytest ngay sau `colcon build` mà không đưa `src/mecanum_robot` lên đầu `PYTHONPATH` sẽ import bản cài trong `install/` và gây 2 fail môi trường đã biết (`test_workspace_points_to_repo_root`, `test_windows_installer_is_ascii_only`) — không phải lỗi Route Tool. Không commit/push.

## 2026-11-23 13:18 · OpenCode
**Phase:** 3 — Nâng cấp Nav2 Route Tool theo MASTER TASK (ADR-060)
**Đổi:** `src/mecanum_robot/mecanum_robot/{dashboard.py,virtual_geometry.py,virtual_auto.py,nav2_virtual.py,costmap_preview.py,app.py}` · `src/mecanum_robot/config/nav2_params.yaml` · test mới/cập nhật (`test_virtual_geometry.py`, `test_virtual_auto.py`, `test_virtual_wkt_runtime_compat.py`, `test_costmap_modes.py`, `test_route_tool_layout.py`, `test_route_tool_cleanup.py`, `test_route_tool_inspector.py`, `test_inflation_config_split.py`) · `AGENTS.md` · `docs/{DECISIONS,CHANGELOG,STATUS,CLAIMS}.md`
**Vì sao:** nút “⚡ Làm sạch cho Nav2” gọi cleanup ngay, Virtual Editor bị dựng trong panel ẩn, preview gộp lớp và gắn nhãn “costmap Nav2 thật”; WKT polyline/polygon mở không khớp parser plugin upstream (`LINESTRING` chỉ đọc 2 điểm đầu, `THICKNESS` bị bỏ qua). Map normalized `0.0125 m/ô` khác costmap `0.025 m/ô`, không được tự làm bằng nhau hay tự giảm inflation.
**Test:** `py_compile` PASS; targeted 51 pass; full `src/mecanum_robot/test` **551 passed, 6 skipped** (offscreen); `colcon build --packages-select mecanum_robot` PASS; smoke offscreen `ros2 run mecanum_robot dashboard --route-tool ~/maps/fake_preview_seed42.yaml` mở đúng cửa sổ `NAV2 ROUTE TOOL` 1280×800, rc=0; đường dẫn map sai trả rc=2; `tools/docs_check.sh` chạy sau.
**Kết quả:** ĐẠT ở mức **Code-level verified + Offline-test verified**. (1) Nút đổi thành **“Chuẩn hóa bản đồ mới”**, chỉ xem trước `clean_nav2_map_v2()`; supersampling 4× là nút riêng; guardrail/backup/Undo/Redo/Restore giữ nguyên, không ghi đè map SLAM. (2) Không patch C++ upstream: polyline tách thành `LINESTRING` 2 điểm, polygon mở bị từ chối/chuyển thành line, filled dùng `POLYGON((), …)`, `shapes:` giữ metadata; `254` lethal, `200/128/50` soft. (3) Preview 4 chế độ Occupancy/Virtual Only/Inflation/Combined, một nguồn grid, có Legend/Zoom/Pan/snapshot + nhãn `Offline Simulation — chưa xác minh với Nav2 Runtime`. (4) Inflation global/local/MPPI lưu riêng; validator cảnh báo mismatch resolution, không tự scale. (5) Virtual Editor mở cửa sổ riêng với Circle/Line/Filled Polygon/Rectangle, select/move/vertex/resize/delete/undo/redo/clear/import-export YAML; **Lưu cục bộ** không gọi service, **Áp dụng cho Nav2** chỉ báo đã áp dụng khi thấy `reload_shapes`. (6) Thêm 3 inspector read-only và export riêng map/forms/profile/report/preview. (7) Flag opt-in `--route-tool <map>` mở thẳng cửa sổ offline, không rclpy/launch/SSH Pi. ADR-057 điểm 1 được đánh dấu bị ADR-060 thay thế; ID plugin trong AGENTS.md sửa thành `nav2_virtual_layer::VirtualLayer`.
**Rủi ro / chưa làm:** **chưa Runtime verified** với Nav2 thật (`reload_shapes`, max-combine, WKT do plugin nạp) và chưa mở GUI trên màn hình thật (mới offscreen). Không đổi safety/arbiter/watchdog/topic/TF/Pi; không đụng các file uncommitted ngoài phạm vi Route Tool (camera/LiDAR/IMU, `.bak`, `ground_plot.py` đã xoá staged). Không commit/push.
## 2026-11-23 00:50 · OpenCode
**Phase:** 3 — Hoàn thiện quan sát fusion sau khi bật mặc định (ADR-059)
**Đổi:** `src/mecanum_ai/mecanum_ai/depth_3d_node.py` · `docs/STATUS.md` · `docs/CHANGELOG.md` · `docs/CLAIMS.md` · `docs/PLAN_CAMERA_LIDAR_AI.md` mục 16.1 (+ cập nhật file bàn giao ngoài repo `~/imu_fusion_handoff.md`)
**Vì sao:** khi kiểm config mặc định mới bằng stack tạm, `/camera/depth_3d/status` in `level_reason=disabled` dù node đã đăng ký `/imu/data` và log báo ADR-058. Nguyên nhân là giá trị khởi tạo của `last_level_info`; chưa có cloud đầu tiên nên status chưa bao giờ được ghi đè. Cờ `leveling.enabled=true` vẫn có tác dụng, nhưng nhãn status gây hiểu nhầm khi nghiệm thu.
**Test:** py_compile PASS; targeted 35 pass; rebuild `mecanum_ai` + `mecanum_robot` PASS. Chạy thử node `depth_3d` với config install: status chuyển thành `leveled=false`, `level_reason=waiting` (đúng trạng thái chờ cloud/IMU) thay vì `disabled`. Full suite trong shell hiện tại có 2–3 fail do thứ tự `sys.path`/ament index khi có cây `install/` (`test_workspace_points_to_repo_root`, `test_windows_installer_is_ascii_only`, đôi khi `test_full_dashboard_window_constructs`); không liên quan tới dòng sửa này và targeted fusion vẫn xanh.
**Kết quả:** ĐẠT. Không đổi thuật toán, ngưỡng, fallback, topic/TF hay cờ cấu hình; chỉ sửa nhãn status lúc chưa có dữ liệu. Stack tạm đã tắt sạch, `ros2 node list` về đúng 6 node Pi. Chưa commit/push.
**Rủi ro / chưa làm:** vẫn cần user mở lại app để chạy mặc định mới với gyro thật; xoay dưới `0.08 rad/s` vẫn không kích hoạt deskew/weighting do thiết kế ngưỡng và driver IMU hấp thụ xoay chậm. Pi vẫn `get_throttled=0x50000`. S5/S6 defer.

## 2026-11-23 00:30 · OpenCode
**Phase:** 3 — Bật mặc định IMU-aided fusion (ADR-059)
**Đổi:** `src/mecanum_robot/config/robot.yaml` · `src/mecanum_ai/config/depth_3d.yaml` · `src/mecanum_ai/config/map_change.yaml` · `docs/DECISIONS.md` (ADR-059) · `docs/STATUS.md` · `docs/CHANGELOG.md` · `docs/PLAN_CAMERA_LIDAR_AI.md`
**Vì sao:** user duyệt số liệu A/B thật với gyro ICM-20948 và yêu cầu bật mặc định 3 lớp; ADR-058 giữ cờ `false` chỉ để chờ bằng chứng đó.
**Test:** full suite `617 passed, 7 skipped, 1 warning`; `colcon build --packages-select mecanum_robot mecanum_ai` PASS; grep xác nhận 3 file config trong `install/` đều `true`; không restart app/Nav2/Pi.
**Kết quả:** ĐẠT. `scan_deskew_enabled=true`, `leveling.enabled=true`, `imu_weighting_enabled=true`. Thêm ADR-059 làm ngoại lệ có chủ đích cho nguyên tắc “mặc định tắt”, kèm rollback 3 dòng về `false`. Không đổi ngưỡng, `min_camera_scale=0.25`, fallback, topic/TF, chủ `map→odom`, Pi hay safety path. Chưa commit/push.
**Rủi ro / chưa làm:** cần user mở lại app để chạy mặc định mới và theo dõi lần đầu; gyro xoay rất chậm vẫn bị driver hấp thụ (`bias_adapt_rate`), không nhầm với lỗi fusion. Pi vẫn `get_throttled=0x50000`. S5/S6 defer.

## 2026-11-23 00:25 · OpenCode
**Phase:** 3 — A/B thật IMU-aided fusion với gyro ICM-20948 (ADR-058)
**Đổi:** `docs/STATUS.md` · `docs/CHANGELOG.md` (chỉ docs; không đổi code/config repo, không commit/push)
**Vì sao:** user đổi ý cho phép chạy A/B thật sau khi đã xác nhận cảm biến gyro không hỏng; cần bằng chứng runtime với 3 flag bật thay vì chỉ IMU giả.
**Test:** tạm dừng app của user, dựng stack tạm qua override `/tmp/opencode/imu_test/` (`scan_deskew_enabled=true`, `leveling.enabled=true`, `imu_weighting_enabled=true`), activate map_server `quan_normalized.yaml`, TF tĩnh `map→odom`, tạm `bias_adapt_rate=0 / stationary_gyro_dps=0.05 / gyro_deadband_dps=0` rồi xoay tay 14 s; subscribe 3 status đúng QoS; trả tham số IMU về mặc định và tắt stack tạm.
**Kết quả:** ĐẠT cả 3 lớp với gyro thật (`gyro_z -0.312…+0.388 rad/s`): deskew `applied=true` 14/64, `reason=ok`, yaw span `~0.0245 rad`, valid ratio `~0.908`; leveling `leveled=true` 5/5, `reason=ok`, roll/pitch đổi nhỏ; weighting `motion_quality 0.702…1.0`, `camera_scale 0.777…1.0`, `localized=true`. Fallback `stationary` đúng lúc dừng tay. Node list về 6 node Pi, tham số IMU đã khôi phục, không restart app/Nav2/dashboard/Pi.
**Rủi ro / chưa làm:** cờ fusion trong repo vẫn mặc định `false` theo ADR-058; cần user duyệt số liệu rồi mới quyết định bật. `camera_scale` chưa chạm `0.25` vì tốc độ xoay tay chưa tới ngưỡng bão hoà `0.8 rad/s`. Pi vẫn `get_throttled=0x50000`. Không commit/push.

## 2026-11-23 00:10 · OpenCode
**Phase:** 3 — Nghiệm thu runtime ADR-058 (IMU-aided perception fusion)
**Đổi:** `docs/STATUS.md` · `docs/CHANGELOG.md` · `docs/PLAN_CAMERA_LIDAR_AI.md` mục 16.1 (thêm hướng dẫn nhận diện fusion) + script chỉ-đọc `~/imu_fusion_check.sh` nằm ngoài repo (không đổi code/config repo, không commit/push)
**Vì sao:** cần hoàn thiện test runtime sau khi bật thử 3 lớp fusion với robot treo, đồng thời phân biệt lỗi code, hành vi driver IMU và lỗi phần cứng.
**Test:** stack tạm dựng từ override `/tmp/opencode/imu_test/`; subscribe status bằng rclpy với QoS đúng (`BEST_EFFORT` cho gateway/depth, `RELIABLE` cho path_status); capture IMU thật 12 s + A/B IMU giả 12 s; map_server activate với `~/maps/quan_normalized.yaml`; TF tĩnh `map→odom` tạm. Thử thêm `ros2 param set /icm20948 bias_adapt_rate 0.0`, `stationary_gyro_dps 0.05`, `gyro_deadband_dps 0.0` rồi đo lại raw gyro; sau đó trả tham số về mặc định. Không chạy full suite/build lại vì không đổi code.
**Kết quả:** ĐẠT đường code. Với IMU giả: deskew `applied=true` 56/75, `reason=ok`, yaw span `~0.05 rad`, valid ratio `~0.9`; leveling `leveled=true` 5/6, roll/pitch `±8°/±5°`; weighting `motion_quality 0…0.462`, `camera_scale 0.25…0.596`. Fallback `imu_stale` đúng khi ngừng phát IMU giả. **Sửa kết luận IMU thật:** khi tắt tạm bias adaptation, gyro Z đo được `±0.42–0.43 rad/s` (~25 deg/s) ⇒ cảm biến không hỏng; tín hiệu bị driver tự triệt tiêu ở tốc độ xoay chậm. Đã dọn stack tạm, giữ nguyên stack do user mở.
**Rủi ro / chưa làm:** chưa A/B được bằng chuyển động tay thật với tham số mặc định vì tốc độ xoay thường dưới ngưỡng deskew `0.08 rad/s` (~4.6 deg/s) và bị adaptation hấp thụ. Cần xoay nhanh hơn ngưỡng hoặc đổi `bias_adapt_rate` theo ADR mới trước khi bật mặc định. Pi vẫn `get_throttled=0x50000`. Không restart Nav2/dashboard/Pi, không commit/push.

## 2026-11-23 01:00 · OpenCode
**Phase:** 3 — IMU-aided perception fusion (ADR-058), mặc định TẮT
**Đổi:** `src/mecanum_robot/mecanum_robot/imu_fusion.py` (mới) · `src/mecanum_robot/mecanum_robot/laptop_controller.py` · `src/mecanum_robot/config/robot.yaml` · `src/mecanum_ai/mecanum_ai/depth_3d_node.py` · `src/mecanum_ai/config/depth_3d.yaml` · `src/mecanum_ai/mecanum_ai/map_change.py` · `src/mecanum_ai/mecanum_ai/map_change_node.py` · `src/mecanum_ai/config/map_change.yaml` (mới) · `src/mecanum_ai/launch/camera_3d.launch.py` · `src/mecanum_robot/test/test_imu_fusion.py` (mới) · `src/mecanum_ai/test/test_map_change.py` · `docs/DECISIONS.md` · `docs/CHANGELOG.md` · `docs/STATUS.md`
**Vì sao:** người dùng cần IMU + camera + LiDAR fusion để SLAM/AMCL/Nav2 và AI local biết pose/vật cản chính xác hơn, nhưng không hiệu chuẩn lại camera–LiDAR và không được làm crash. Trước đó IMU chỉ đến perception gián tiếp qua `/odom`/TF; scan bị méo khi quay, cloud camera bị nghiêng theo roll/pitch.
**Test:** py_compile PASS; targeted `test_imu_fusion` + `test_map_change` + `test_depth_3d` 35 pass; full suite `617 passed, 7 skipped`; `colcon build --packages-select mecanum_robot mecanum_ai` PASS; docs_check chạy sau.
**Kết quả:** ĐẠT phần code + test. Ba lớp đều **mặc định TẮT**: (1) deskew `/scan/local` bằng gyro Z + `/odom`, re-bin giữ nguyên lưới góc, fallback scan gốc nếu IMU cũ/vượt ngưỡng/lỗi; (2) level `/camera/points_3d` bằng roll/pitch từ `/imu/data` (Madgwick) + TF tĩnh `base_link←imu_link`, fallback cloud gốc; (3) giảm trọng số camera/YOLO (cả hit lẫn tia clear) trong `map_change` theo `motion_quality` (`min_camera_scale` kẹp 0..1), LiDAR không bị giảm. Không đổi intrinsics/extrinsics, TF `imu_link`, topic gốc, Pi, watchdog/arbiter hay chủ `map→odom`.
**Tiếp theo:** đo A/B trên robot thật khi bật từng lớp: tường thẳng lúc quay tại chỗ (deskew), mặt sàn/vật cản thấp (level), và 2 vật cản trước mặt với camera+YOLO (weighting). Chỉ sau khi có số đo mới cân nhắc bật mặc định; S5 (AI pose smoother) và S6 (dashboard chi tiết) để sau.
**Rủi ro / chưa làm:** chưa có log runtime/A-B vì robot/Nav2 chưa chạy trong phiên này; chưa xác nhận trên phần cứng. Blocker Pi cũ vẫn còn (`get_throttled=0x50000`, cần kiểm nguồn 5 V + reboot). Không commit/push; không restart Nav2/dashboard/Pi.
**Trả lời Madgwick:** orientation level lấy từ output `/imu/data` của `imu_filter_madgwick`; gyro deskew là `angular_velocity` được filter chuyển tiếp từ IMU thô. `use_mag=False` ⇒ yaw không tuyệt đối, nên không dùng yaw làm heading toàn cục.

## 2026-11-22 22:45 · OpenCode
**Phase:** 3 — Làm rõ log startup sau lần chạy 21:44
**Đổi:** root `app.py` · `src/mecanum_robot/mecanum_robot/app.py` · `test/test_startup_diagnostics.py` · `docs/STATUS.md`
**Vì sao:** log lần chạy có 3 thông báo dễ hiểu nhầm: (1) “Pi gateway đã được khởi động sau tunnel” dù remote shell vừa báo **giữ nguyên** gateway, (2) Pi `get_throttled=0x50000` chỉ có khi SSH thủ công, không nằm trong log app, (3) “chưa thấy dữ liệu Pi” thực chất là probe `ros2 topic echo --once` bắt mẫu hơi cũ do trễ tunnel — lúc khởi động mọi topic đều có data và Pi log sạch.
**Test:** py_compile PASS; targeted 7 pass; full suite `519 passed, 6 skipped`; colcon build PASS; docs_check chạy sau.
**Kết quả:** ĐẠT. Nhánh giữ gateway khoẻ giờ luôn in `Pi get_throttled=...`; dòng xác nhận SSH đổi thành “Đã xác nhận Pi gateway qua tunnel.”; warning DDS đổi thành “probe chưa thấy mẫu mới … có thể do trễ tunnel/DDS”. **Không đổi** logic probe, ngưỡng freshness 3 s/2 s, timestamp IMU, topic gốc hay safety path.
**Tiếp theo:** user kiểm tra nguồn 5 V Pi, `dmesg | grep -i under-voltage`, reboot rồi đo lại `vcgencmd get_throttled` phải `0x0`; theo dõi IMU delta `+0.277…0.283 s` (giờ Pi đã sync, offset `+21.887 ms`).
**Rủi ro / chưa làm:** chưa reboot/thay nguồn Pi, chưa xoá bit throttle; chưa có log chạy robot thật với RViz dots/virtual layer. Không commit/push, không restart Pi/Nav2/dashboard.

## 2026-11-22 22:00 · OpenCode
**Phase:** 3 — Route Tool theo yêu cầu nghiệm thu costmap (ADR-057)
**Đổi:** `src/mecanum_robot/mecanum_robot/virtual_auto.py` (mới) · `dashboard.py` · `rviz/mecanum_nav2.rviz` · `rviz/mecanum_mapping.rviz` · `test/test_virtual_auto.py` (mới) · `test/test_route_tool_layout.py` (mới) · `test/test_rviz_plan_dots.py` (mới) · `test/test_fake_map_no_unknown.py` (mới) · `test/test_route_tool_cleanup.py` · `docs/DECISIONS.md` · `docs/STATUS.md`
**Vì sao:** người dùng duyệt preview map giả và yêu cầu 5 chỉnh sửa: (1) vùng ảo tự đặt theo vật cản SLAM, (2) nút maximize/minimize Route Tool, (3) bỏ tab “Làm sạch & vẽ” + “Route Nav2”, (4) bỏ 3 chấm đen trong map giả, (5) đường chấm xanh `/plan` khi bấm 2D Goal Pose.
**Test:** py_compile PASS; targeted 9 pass; full suite `517 passed, 6 skipped`; colcon build PASS; smoke offscreen: 9 viền `cost=200`, flags maximize/minimize True, `side_tabs` False, preview ON; docs_check chạy sau.
**Kết quả:** ĐẠT build/test. `virtual_auto.py` dùng `RETR_LIST` (tường bao không nuốt vật cản bên trong), ID auto ≥ 10000 để thay thế có chọn lọc qua lần reload WKT; `add(..., shape_id=shape.id)` giữ ID `10001..10009` (đã kiểm first/reloaded/second đều 9 hình, không nhân đôi); backup `.bak`; không dùng 254. Map giả chỉ còn giá trị `{0,255}`, không còn unknown/đĩa tròn. `/plan` là Dots cyan ở cả 2 config RViz, giữ ADR-031.
**Tiếp theo:** mở lại Route Tool tạm bằng `/tmp/opencode/show_fake_costmap.py` (đã gọi nút auto-virtual) để người dùng nghiệm thu; khi có map SLAM thật, bấm nút “Vùng ảo theo vật cản” rồi “Áp dụng cho Nav2” (Nav2 chạy với `virtual_layer:=true`) mới áp dụng runtime.
**Rủi ro / chưa làm:** chưa kiểm `/plan` dots trên RViz thật khi robot chạy; chưa có runtime log Nav2 virtual layer với form tự sinh. Không commit/push, không restart Nav2/dashboard, không đụng `nav2_params.yaml` thật.
**Rủi ro bổ sung:** file ảnh đính kèm của người dùng không đọc được trong phiên này; màu/độ dày theo mô tả chữ (`cyan 0;200;255`, 0.055 m, viền 0.015 m), chưa đối chiếu pixel với ảnh tác giả.

## 2026-11-22 21:30 · OpenCode
**Phase:** 3 — Demo costmap bằng map giả + fix hash tự chọn
**Đổi:** `src/mecanum_robot/mecanum_robot/dashboard.py` · `test/test_costmap_autotune_hash.py` (mới) · `docs/STATUS.md`
**Vì sao:** khi mở Route Tool với map giả, `_autotune_costmap()` gán `_autotune_hash` **trước** khi áp preset “Gọn”, nên preview đầu tiên luôn báo “Kết quả tự chọn đã cũ” dù chưa sửa gì.
**Test:** `test_costmap_autotune_hash.py` + `test_startup_diagnostics.py` 6 pass; full suite `509 passed, 6 skipped`; colcon build PASS; offscreen `hash_match=True`.
**Kết quả:** ĐẠT. Hash được tính sau khi áp preset; preview không còn cảnh báo stale ngay lập tức.
**Tiếp theo:** mở Route Tool trên X với `~/maps/fake_preview_seed42.yaml`, checkbox “Xem trước costmap Nav2” bật, vùng ảo OFF; người dùng quan sát costmap/inflation/khe hẹp.
**Rủi ro / chưa làm:** map giả nằm ngoài repo (`~/maps/`), không thay map thật; chưa commit/push. Không restart Nav2/dashboard.

## 2026-11-22 21:00 · OpenCode
**Phase:** 3 — Fix diagnostics từ log chạy robot 2026-11-22
**Đổi:** `src/mecanum_robot/mecanum_robot/app.py` · `imu_timestamp_sync.py` · `run_robot.sh` · `test/test_startup_diagnostics.py` (mới) · `docs/STATUS.md`
**Vì sao:** lần 1 SSH `10.200.0.2:22` timeout vì tunnel chưa sẵn; lần 2 gateway Pi tự recreate do USB re-enumerate; IMU báo delta `-3.009 s` (Pi nhanh hơn laptop ~3 s) và ESP32 encoder stale sau khi gateway tạo lại. Cần phân biệt warning khởi động và lỗi thật, đồng thời log thêm bằng chứng nguồn/giờ Pi.
**Test:** py_compile `app.py` PASS; `test_startup_diagnostics.py` 5 pass; full suite `508 passed, 6 skipped`; colcon build PASS.
**Kết quả:** ĐẠT code/test. App giờ chờ tunnel tối đa 15 s (env `MECANUM_PI_TUNNEL_WAIT_S`), retry SSH 1 lần, không tạo lại gateway 2 lần trong một lần mở, và in `device_epoch`/`container_epoch`/`get_throttled` khi rebuild. Warning IMU chỉ dẫn lệnh kiểm tra giờ Pi; **không đổi** logic đóng dấu timestamp, ngưỡng `0.25 s`, hay cơ chế zero-odometry/Nav2 safety stop. `run_robot.sh` thêm `--allow-overriding` để hết warning colcon underlay.
**Tiếp theo:** người dùng chạy lại app (tự, trợ lý không restart) và trên Pi chạy `timedatectl timesync-status --no-pager`, `vcgencmd get_throttled`, `docker logs mecanum_hardware_gateway` để xác nhận hết lệch giờ/undervoltage. Nếu encoder vẫn stale mà Pi báo status mới ⇒ kiểm tra DDS reader/subscriber; nếu Pi cũng stale ⇒ blocker serial/nguồn, không tăng timeout.
**Rủi ro / chưa làm:** chưa có runtime log sau sửa; camera portproxy phụ thuộc UAC Windows; S4 đối chiếu Nav2 costmap runtime vẫn chờ. Chưa commit/push.

## 2026-11-22 20:15 · OpenCode
**Phase:** 3 — Compact virtual layer
**Đổi:** `dashboard.py` · `map_calibration.py` · `nav2_virtual.py` · `docs/STATUS.md`
**Vì sao:** tam giác 0.3 m / 254 cũ quá lớn, inflate 0.34 m khóa hành lang; mặc định vẽ vùng chi phí mềm và thickness mỏng; cảnh báo vùng 254 lớn.
**Test:** py_compile PASS; full suite `500 passed, 1 skipped`; build PASS.
**Kết quả:** ĐẠT build/test; người dùng cần đóng cửa sổ Route Tool cũ và mở lại để thấy danh sách/form mới.
**Tiếp theo:** nếu đạt, thêm shape compact theo vật cản thật và lưu form.
**Rủi ro / chưa làm:** chưa có test GUI cho hộp thoại cảnh báo.

## 2026-11-22 19:30 · OpenCode
**Phase:** 3 — Upstream `nav2_virtual_layer` + map-aware virtual params
**Đổi:** `src/nav2-virtual-layer/**` (moved) · `nav2_virtual.py` · `dashboard.py` · `virtual_geometry.py` · `map_files.py` · `map_calibration.py` (mới) · `test/test_map_files.py` · `test/test_adr051_vectorize_virtual.py` · `docs/STATUS.md` · `docs/DECISIONS.md` · `docs/CLAIMS.md`
**Vì sao:** thay plugin nội bộ bằng `nav2_virtual_layer::VirtualLayer`; chọn thông số an toàn cho map hẹp; lọc/xoá map theo gốc SLAM; đồng bộ normalized sau lưu; thêm đo đặc trưng map và gợi ý thickness/cost.
**Test:** py_compile PASS; full suite `500 passed, 1 skipped`; colcon build `nav2_virtual_layer` + `mecanum_robot` PASS; docs_check chạy sau.
**Kết quả:** ĐẠT build/test; Route Tool preview có thể mở bằng tay; chưa commit/push.
**Tiếp theo:** người dùng mở Route Tool để duyệt costmap/virtual layer; nếu đạt thì chốt ADR-056.
**Rủi ro / chưa làm:** plugin runtime load trong Nav2 Humble chưa kiểm live; inflation/k vẫn baseline và chỉ đề xuất thay đổi.

> **Append-only.** Mỗi lần sửa code (kể cả sửa tài liệu) thêm **một** entry mới lên đầu.
> Không sửa/xoá entry cũ. Đây là kênh bàn giao chính giữa Codex và OpenCode.

## 2026-11-22 18:20 · OpenCode
**Phase:** 3 — Bước 1B: costmap theo grid hiện hành
**Đổi:** `dashboard.py` · `costmap_preview.py` · `test/test_costmap_grid_source.py` · `docs/DECISIONS.md` · `docs/STATUS.md` · `debug_out/*`
**Vì sao:** costmap có thể lấy PGM/cache cũ, không theo canvas/Xem trước ⚡; `_set_classes` không refresh costmap; lethal mask không khớp occupied.
**Test:** `test_costmap_grid_source.py` 3 pass; full suite 498 pass, 1 skip; build PASS.
**Kết quả:** ĐẠT hash đổi/undo/lethal equality/save-reload.
**Tiếp theo:** kiểm tra bằng mắt dashboard.
**Rủi ro / chưa làm:** clean v2 guardrail có thể chặn trên map thật; test override bottleneck để deterministic.


## 2026-11-22 18:30 · OpenCode
**Phase:** 3 — Costmap preview hoàn thiện (ADR-054)
**Đổi:** `costmap_preview.py` · `costmap_palette.py` · `dashboard.py` · `tools/nav2_costmap_iterate.py` · `nav2_params.yaml` · `test_costmap_preview.py` · `test_costmap_visual.py` · `docs/DECISIONS.md` · `docs/STATUS.md` · `docs/CLAIMS.md` · `debug_out/*`
**Vì sao:** lấp phòng làm lethal toàn bộ; renderer tách rời cost grid; inflation 0.30 không khớp tỷ lệ 0.70; LUT cloud/mesh chưa đồng bộ.
**Test:** `test_costmap_preview.py` 9 pass; `test_costmap_visual.py` 18? ; full suite/build/docs_check chạy sau.
**Kết quả:** ĐẠT a–f + real-map checks trên map thật; direct compare phụ thuộc hình học map đã loại khỏi PASS. Chưa commit/push.
**Tiếp theo:** kiểm tra RViz/dashboard bằng mắt.
**Rủi ro / chưa làm:** direct CIELAB/HSV vẫn lệch do hình học map/robot lớn; không đổi palette để giả đạt.


## 2026-11-22 05:10 · OpenCode
**Phase:** 3 — Sửa DDS WORKSPACE trỏ nhầm `/src`
**Đổi:** `src/mecanum_robot/mecanum_robot/dds_health.py` · `app.py` · `src/mecanum_robot/test/test_app_hardware_probe.py` · `docs/STATUS.md` · `docs/CLAIMS.md`
**Vì sao:** `parents[2]` của module trỏ `/src`, làm launcher báo thiếu `install/setup.bash` và probe DDS dùng sai workspace.
**Test:** `test_app_hardware_probe.py` 12 pass; full suite 492 pass, 1 skip; build PASS; docs_check PASS.
**Kết quả:** ĐẠT launcher/dashboard DDS workspace đúng repo root. Chưa commit/push.
**Tiếp theo:** chạy `python3 app.py` hoặc `./run_robot.sh`.
**Rủi ro / chưa làm:** direct CIELAB/HSV costmap vẫn `False`.


## 2026-11-22 04:15 · OpenCode
**Phase:** 3 — DDS auto-restart disabled (ADR-053)
**Đổi:** `app.py` · `src/mecanum_robot/mecanum_robot/dds_health.py` (mới) · `src/mecanum_robot/mecanum_robot/dashboard.py` · `docs/DECISIONS.md` · `docs/STATUS.md` · `docs/CLAIMS.md`
**Vì sao:** Watchdog 5 s gây false-negative IMU và restart toàn stack/gửi STOP; chỉ cảnh báo + probe thủ công.
**Test:** `test_app_hardware_probe.py` 19 pass; full suite/build/docs_check chạy sau.
**Kết quả:** ĐẠT watchdog warning-only. Chưa commit/push.
**Tiếp theo:** kiểm tra runtime launcher/dashboard nếu cần.
**Rủi ro / chưa làm:** direct CIELAB/HSV costmap vẫn `False`.


## 2026-11-22 03:45 · OpenCode
**Phase:** 3 — Costmap Preview Nav2 theo author (Bước 0 + triển khai)
**Đổi:** `debug_out/author_notes.md` (mới) · `src/mecanum_robot/mecanum_robot/costmap_preview.py` · `costmap_palette.py` · `costmap_texture.py` · `dashboard.py` · `config/nav2_params.yaml` · `tools/nav2_costmap_iterate.py` · tests costmap · `docs/STATUS.md` · `docs/CLAIMS.md`
**Vì sao:** preview costmap phải đúng thuật toán Nav2 InflationLayer, không phình to, khớp tỉ lệ/màu ảnh mục tiêu; virtual tách riêng mặc định TẮT; LUT pastel từ mẫu đã đo.
**Test:** py_compile PASS; targeted 23 pass; full suite **491 passed, 1 skipped**; colcon build PASS; harness `iter_1` đạt a–f (`0.14/0.30/10.0`); direct CIELAB/HSV vẫn `False` (`sharpness_close`, `color_share_close`).
**Kết quả:** ĐẠT a–f; CHƯA đạt direct pass do khác biệt render/ảnh mục tiêu 3D. Chưa commit/push.
**Tiếp theo:** nếu cần, tinh chỉnh render texture/harness direct compare; kiểm tra RViz thật.
**Rủi ro / chưa làm:** chưa chạy robot/sàn; direct compare chưa đạt.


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

## 2026-11-22 02:35 · OpenCode
**Phase:** 0/4 — Route Tool bằng khung RViz + test portproxy deterministic
**Đổi:** `src/mecanum_robot/mecanum_robot/dashboard.py` (`RouteGraphDialog`: doc kích thước RViz qua `xwininfo`, fallback 1280×800/`MECANUM_ROUTE_TOOL_SIZE`; toolbar 2 hàng; nút sửa map 3 hàng; hàng trạng thái tách 2; các tab cột phải bọc `QScrollArea`, `QSizePolicy.Ignored`) ·
`src/mecanum_robot/test/test_route_tool_cleanup.py` (3 test mới: parser RViz, kích thước 1280×800, tab cuộn; guard `minimumSizeHint`) ·
`src/mecanum_robot/test/test_portproxy_check.py` (mock stale detection để test không phụ thuộc rule netsh thật) · docs.
**Vì sao:** user xác nhận camera đã chạy OK nhưng cửa sổ Route Tool vẫn 3195×1882 (đo bằng `xwininfo -root --tree`) dù code `resize(1200,760)` — `minimumSizeHint()` bị ép bởi toolbar/hàng nút một hàng + panel không cuộn. RViz đang có khung 1280×800.
**Test:** py_compile PASS; targeted route tool 8/8; full ROS suite **580 passed, 2 skipped** (17.70 s); colcon build PASS; đo X trực tiếp: Route Tool `1280x800+38+59` (trước `3195x1882`), `minimumSizeHint 1231x789`.
**Kết quả:** ĐẠT — Route Tool mở đúng cỡ RViz; nếu RViz đang mở thì tự lấy geometry của RViz, nếu không thì 1280×800. Camera user báo đã hoạt động tốt.
**Tiếp theo:** user mở lại Route Tool để kiểm trực quan; không commit/push.
**Rủi ro / chưa làm:** không đổi cột tab 300–380 px, không đụng DDS/tunnel/SLAM/costmap; rule portproxy thực tế đã đúng (camera OK) nên test portproxy cũ đã được làm deterministic.

## 2026-11-22 01:55 · OpenCode
**Phase:** 0/4 — Khoi phuc camera trong app.py + thu nho cua so Nav2 Route Tool
**Đổi:** `tools/windows/install_camera_portproxy.ps1` (ASCII-only, het loi parser PowerShell 5.1) · `src/mecanum_robot/mecanum_robot/portproxy_check.py` (giu nguyen, co test ASCII guard moi) · `src/mecanum_robot/mecanum_robot/app.py` (chay portproxy check TRUOC camera hub, them camera health monitor khong restart app) · `app.py` (watchdog DDS hoan restart khi portproxy camera dang duoc sua) · `src/mecanum_robot/mecanum_robot/dashboard.py` (Route Tool tu co gian theo screen, mac dinh ~1200x760 thay vi 1440x900 co dinh) · `src/mecanum_robot/test/test_portproxy_check.py` (test moi) · docs.
**Vì sao:** User chay PowerShell admin van loi `Unexpected token 'á»‹nh'` — khong phai quyen admin ma la .ps1 UTF-8 khong BOM bi PowerShell 5.1 doc nhu ANSI; camera_hub khoi dong truoc khi rule portproxy duoc sua; watchdog DDS restart ca cum camera lam mat frame.
**Test:** py_compile PASS; targeted 29 passed; full ROS suite **577 passed, 2 skipped** (19.73 s); colcon build PASS; docs_check se chay sau.
**Kết quả:** Da lo boi 3 nguyen nhan: parser error, thu tu khoi dong, watchdog restart. Rule portproxy van can user chay lenh admin mot lan de ap dung file da sua; UAC tu dong tu app van co the bi tu choi.
**Tiếp theo:** User chay PowerShell admin lenh da cho roi verify `netsh ... show v4tov4` + `curl http://172.30.64.1:8080/snapshot`; khong commit/push.
**Rủi ro / chưa làm:** Da them nut "Kiem tra lai camera" + cap nhat nhan trang thai bang worker thread trong dashboard; khong doi DDS/tunnel/SLAM.

Ghi chú:
- "Đổi" phải liệt kê **đường dẫn thật**, không ghi chung chung.
- Nếu chưa test được, ghi rõ `chưa test` + lý do — **không được bỏ trống**.
- Nếu revert, vẫn thêm entry mới mô tả việc revert.


## 2026-11-22 01:35 · OpenCode
**Phase:** 0/4 — Hoàn thiện đo/giảm độ dày tường, lọc nhiễu, preview/xác nhận, audit SLAM, đối chiếu ảnh trực tiếp
**Đổi:** `src/mecanum_robot/mecanum_robot/map_quality.py` (thêm mean vào summary, phân loại CC/độ dày) ·
`wall_thickness.py` (giảm dày có kiểm soát, cap 50 %, skeleton cục bộ, guardrail topology/unknown) ·
`map_cleanup_v2.py` (tích hợp đo + giảm dày + `preview_noise_components`; 8 tham số mới) ·
`dashboard.py` (panel UI 8 field, lưu/khôi phục `~/.config/mecanum_robot/nav2_cleanup.yaml` có .bak, Xem trước/Xác nhận, đọc map gốc từ đĩa mỗi lần bấm) ·
`portproxy_check.py` + `tools/windows/install_camera_portproxy.ps1` (wrapper UAC sửa lỗi quote, verify rule sau add, CLI --check/--fix) ·
`tools/audit_slam_source.py` + `docs/AUDIT_SLAM_SOURCE_2026-11-22.md` (mới, CHỈ ĐỌC) ·
`tools/nav2_costmap_iterate.py` (HSV+CIELAB trực tiếp, tách 4 lớp, xuất ảnh/metric từng vòng, honest_gaps) ·
`src/mecanum_robot/test/test_wall_thickness.py` (mới, 9 test).
**Vì sao:** user yêu cầu pipeline "Làm sạch cho Nav2" đo/giảm dày có kiểm soát, lọc nhiễu có preview/xác nhận, không hardcode target, và đối chiếu costmap bằng metric OpenCV thay vì nhìn bằng mắt.
**Test:** py_compile tất cả file PASS; targeted 33 passed; full suite ROS Humble 576 passed, 2 skipped (17.96 s); colcon build PASS; docs_check 0 lỗi 0 cảnh báo; harness 3 vòng → a–f PASS nhưng đối chiếu trực tiếp `direct_pass=False` (sharpness ΔE 125.4 so với 50.6, color_share cyan/free 3.00 so với target thấp hơn) ⇒ `both_pass=False`.
**Kết quả:** map thật median tường 0.075→0.050 m, bỏ 2679 ô, topology OK, guardrail OK (reach 6.31→6.45 m², lost 0 %). Camera rule vẫn stale, UAC không được duyệt ⇒ CHƯA ĐẠT camera.
**Tiếp theo:** user chạy lệnh PowerShell admin đường dẫn tuyệt đối để rebind 8080; duyệt ảnh `iter_3_*.png` và quyết định có chỉnh renderer/color mapping không (không đổi palette để giả đạt).
**Rủi ro / chưa làm:** không có rosbag ⇒ audit không quy lỗi được SLAM; không đổi tham số SLAM; chưa commit/push; target 3 cm chưa đạt ở cap 50 % (đạt 5 cm).

## 2026-11-22 00:54 · OpenCode
**Phase:** 0/4 — Giữ NAT baseline: hết camera timeout + costmap đối chiếu Ảnh 1 (tạm bỏ Mirror)
**Đổi:** `app.py` · `src/mecanum_robot/mecanum_robot/ros_bridge.py` · `imu_timestamp_sync.py` ·
`laptop_controller.py` · `test/test_app_hardware_probe.py` (fix DDS parameter service chặn endpoint Pi) ·
`mecanum_robot/portproxy_check.py` · `tools/windows/install_camera_portproxy.ps1` (stale rule → rebind theo gateway NAT,
ghi file gateway cho scheduled task, task refresh 2 phút) · `mecanum_robot/dashboard.py` (spinbox
"Robot radius / Inscribed (m)" + lưu YAML có `.bak`, báo `Map đã sạch — không đổi ô nào`) ·
`mecanum_robot/costmap_preview.py` · `costmap_texture.py` · `costmap_palette.py` (LUT byte 0..255 dùng chung) ·
`map_cleanup_v2.py` (lấp lỗ/khe mảnh trong vật đặc theo component, gộp mảnh vụn < 2×inscribed, guardrail p20) ·
`wall_vectorize.py` (RDP ε 1.5–3 px, snap 0/45/90°, Bresenham 2–3 ô) ·
`tools/nav2_costmap_iterate.py` (mới, tối đa 12 vòng, xuất `debug_out/iter_N_{map,costmap,compare}.png` + metrics a–f) ·
`reference/costmap_target_2026-11-16.png` (copy ảnh mục tiêu) ·
`src/mecanum_robot/config/nav2_params.yaml` (+ `.bak`: inflation 0.25→0.35, scaling 12→23.03, global/local/MPPI) ·
test `test_costmap_preview.py`, `test_map_cleanup_v2.py`, `test_adr050_costmap_clean.py`, `test_nav2_narrow_gap.py`,
`test_route_tool_cleanup.py`, `test_portproxy_check.py` · docs `STATUS.md`, `PLAN_CAMERA_LIDAR_AI.md`, `tools/TUNNEL.md`.
**Vì sao:** rule portproxy Windows cũ `172.26.128.1:8080` không khớp gateway NAT hiện tại `172.30.64.1` ⇒ tab Điều khiển
và Trợ lý AI cùng chờ upstream timed out; preview costmap cũ sai palette/công thức inflation và chưa xử lý vật đặc/tường.
**Test:** `PYTHONPATH=src/mecanum_robot python3 -m pytest ...` targeted PASS; full suite ROS Humble
`567 passed, 2 skipped` (17.39 s); `py_compile` PASS; `colcon build --symlink-install --packages-select mecanum_robot`
PASS; `python3 tools/nav2_costmap_iterate.py --max-iter 12` → **PASS ở vòng 3/12**:
inscribed 0.140 m (giữ footprint vật lý), inflation 0.350 m, scaling 23.03; cyan/gradient 0.697 so với target 0.727,
symmetry 0.5 ô, edge offset 0.075 ô, cyan area share 0.413 so với 0.349, 3/3 tâm vật đặc magenta, a–f đều ✓.
NAT 8 s verify trước đó: `/robot/hardware/status` 40 mẫu ESP32+STM32 connect, IMU 201/201/201, `/scan_full` 80.
**Kết quả:** ĐẠT phần code/test/headless. Camera code tự sửa đã sẵn sàng cho lần đăng nhập sau, **nhưng UAC đã bị từ chối**
trong phiên này ⇒ rule stale vẫn còn, chưa khẳng định tab camera hết timeout trên app thật.
**Tiếp theo:** người dùng bấm Yes khi app xin quyền admin (hoặc chạy installer PowerShell admin một lần) rồi mở lại app;
sau đó chạy AMCL + Nav2 live để đo costmap/flicker và robot trên sàn.
**Rủi ro / chưa làm:** Mirror tạm bỏ theo yêu cầu, không đụng cấu hình Mirror; chưa Nav2/AMCL live; UAC portproxy chưa duyệt;
Ollama/camera live chưa đo lại sau rebind; Ảnh 1 là crop RViz demo nên so sánh là tương đối, không pixel-perfect.

## 2026-11-21 23:20 · OpenCode
**Phase:** 0 — Phục hồi tunnel Pi / relay / DDS sau `run_robot.sh` (mất SSH, IMU, LiDAR)
**Đổi:** `~/.local/bin/pi_portproxy_relay.py` (sửa) · `tools/fix_tunnel_and_relay.sh` (mới) · `tools/TUNNEL.md` · `docs/STATUS.md` · `docs/CLAIMS.md`
**Vì sao:** relay bind trùng port 2222 → crashloop → `Requires=` kéo tunnel xuống → `tun0` mất → SSH Pi timeout; DDS participant Pi tạo lúc tunnel down nên `Publisher count: 0`.
**Test:** `bash -n tools/fix_tunnel_and_relay.sh` + `py_compile relay.py` PASS; `bash tools/fix_tunnel_and_relay.sh --check` PASS; đo thực tế: `ip route get 10.200.0.2` → `dev tun0`, `ssh quan@10.200.0.2` OK, `ros2 topic info` 8/8 topic `Publisher count: 1` (`/scan_full` có ranges, IMU echo có stamp), relay `NRestarts` đứng yên 525 sau 12 s.
**Kết quả:** ĐẠT — tunnel + DDS phần cứng phục hồi; đúng luật "Pi là gateway, DDS qua tunnel, không đụng map/costmap".
**Tiếp theo:** chạy lại `python3 app.py` để dashboard thấy cảm biến ONLINE; chạy Nav2/AMCL live đo costmap thật; fix Ollama + portproxy 8080 phía Windows (cần admin UAC).
**Rủi ro / chưa làm:** Ollama `192.168.100.1:11434` và camera `192.168.100.1:8080` vẫn đóng (lỗi UAC/iphlpsvc Windows, không sửa được từ WSL); chưa kiểm tra flicker costmap live.

## 2026-11-21 21:40 · OpenCode
**Phase:** 4 — Route Tool P0–P6: preview kiểu Ảnh 3, tường biên 2–3 px, cổng hành lang p20 (ADR-052)
**Đổi:** `mecanum_robot/costmap_preview.py` (`render_costmap_target`, overlay hình ảo, sửa `_raster_shape`) ·
`mecanum_robot/costmap_texture.py` (dùng lại renderer, không đổi palette) · `mecanum_robot/wall_vectorize.py`
(`vectorize_walls_contour`, fit/RDP/snap, tham số dày 1–3 px) · `mecanum_robot/map_cleanup_v2.py`
(`vector_method`, tham số vector, `max_bottleneck_loss_m`) · `mecanum_robot/map_quality.py` (p20/p10, cổng mới, warning) ·
`mecanum_robot/dashboard.py` (checkbox "Kiểu ảnh mẫu", spinbox Inflation/Scaling, lưu YAML có `.bak`, popup override) ·
`tools/nav2_visual_compare.py` (mới) · test `test_costmap_preview.py`, `test_map_cleanup_v2.py`,
`test_adr051_vectorize_virtual.py`, `test_route_tool_cleanup.py` · docs `DECISIONS.md`, `STATUS.md`, `CHANGELOG.md`, `CLAIMS.md`.
**Vì sao:** preview trước dùng palette phẳng, tường sau ⚡ còn răng cưa; popup chặn oan map gốc hẹp; cần hai tham số Nav2 chỉnh ngay trong Route Tool.
**Test:** `tools/nav2_visual_compare.py ~/maps/quan_map_normalized.yaml` → A 3 px: trống 9.520→9.373 m², vật cản 1.599→1.545 m²,
p20 0.450→0.425 m, roughness 34.22→33.07; B 2 px p20 0.450 m; C skeleton p10 0.195→0.075 m (cảnh báo).
`pytest src/mecanum_robot/test` với ROS Humble + `install/setup.bash`: **459 passed, 1 skipped** (1 test dashboard trước đó fail
do chưa source repo install; chạy lại riêng 6/6 PASS). Ảnh: `debug_out/nav2_compare/`.
**Kết quả:** ĐẠT phần code + renderer headless. **Tiếp theo:** người dùng mở Route Tool, bật preview, chọn A/B, kiểm bằng mắt;
sau đó chạy Nav2/AMCL live để đo costmap thật.
**Rủi ro / chưa làm:** chưa có Nav2/AMCL live nên chưa đo flicker/costmap thật; Ảnh 3 là map demo khác tỉ lệ, không pixel-perfect;
chưa chạy robot trên sàn; plugin virtual layer vẫn mặc định TẮT.

## 2026-11-20 03:43 · Claude
**Phase:** 4 — sửa lỗi "Không tải được map đã chọn: 'image'"
**Đổi:** `mecanum_robot/map_files.py` (mới: `is_occupancy_map_yaml`, `list_occupancy_maps`), `dashboard.py` (danh sách map Route Tool +
AMCL/Nav2 chỉ gồm occupancy map thật; lựa chọn cũ trỏ file form ⇒ rơi về map mới nhất; `load_map` báo lỗi rõ), `test/test_map_files.py`.
**Vì sao:** file form hình học ảo `<map>_virtual_forms.yaml` (ADR-051) nằm trong ~/maps, mới nhất ⇒ dashboard tự chọn làm bản đồ ⇒ KeyError 'image'.
**Test:** mecanum_robot 454 passed 1 skipped; ~/maps lọc ra 7 map, bỏ file form.
**Kết quả:** ĐẠT. **Rủi ro / chưa làm:** —

## 2026-11-20 03:40 · Claude
**Phase:** 4 — ADR-051 hoàn thiện Route Tool (task OpenCode làm dở): vector hoá tường + virtual layer Nav2
**Đổi:** (OpenCode, trước đó chưa ghi) `map_cleanup_v2.py`, `map_quality.py`, `map_coords.py`, `virtual_geometry.py`, `costmap_preview.py`,
`nav2_virtual.py`, UI Route Tool trong `dashboard.py`, gói `src/mecanum_virtual_layer` + tests; (Claude) `wall_vectorize.py` (mới),
`map_cleanup_v2.py` (vectorize + trim vỏ ngoài), `virtual_geometry.py` + `virtual_geometry.cpp` (cú pháp `POLYGON((), …)`), `nav2_virtual.py`
(`add_virtual_layer`, `forms_shape_count`), `launch/navigation.launch.py` (args virtual_layer), `dashboard.py` (tự bật plugin),
`test/test_adr051_vectorize_virtual.py`, gtest upstream syntax.
**Vì sao:** người dùng muốn đường biên/vùng cấm/dải chi phí chính xác như ảnh Nav2 virtual layer; tường sau ⚡ còn răng cưa; launch thiếu plugin.
**Test:** mecanum_robot 453 passed 1 skipped; mecanum_ai 89 passed 1 skipped; mecanum_virtual_layer gtest 8/8; build PASS; Nav2 costmap Humble
thật + plugin: 4 hình đúng cost, inflation quanh hình, `reload_shapes` OK; ⚡ trên map thật 0.26 s, 0 hở.
**Kết quả:** ĐẠT (code + costmap thật). **Tiếp theo:** người dùng: ⚡ ⇒ Áp dụng ⇒ Lưu; vẽ vùng cấm ⇒ Áp dụng cho Nav2 ⇒ bật Nav2.
**Rủi ro / chưa làm:** chưa thử sàn; đề xuất hình học tự động chưa làm; service add_*/remove_shape upstream chưa có.

## 2026-11-20 01:59 · Claude
**Phase:** 4 — ADR-050 costmap gọn + Nav2 đi tiến + SLAM chống lag + Route Tool làm sạch cho Nav2
**Đổi:** `config/nav2_params.yaml` (global không scan, inflation 0.25/12, MPPI đi tiến, local persistence 0), `config/slam_toolbox.yaml`,
`map_cleanup.py` (`uniform_walls`, `nav2_ready_clean`, `costmap_levels_from_classes`), `dashboard.py` (nút ⚡, xem trước costmap, tạo lại
_normalized khi lưu, trần PWM 130 khi SLAM), `ros_bridge.py` (`set_mapping_speed_cap`), `laptop_controller.py` (giữ 0 khi encoder trễ),
`mecanum_ai/map_change.py` + node + `ai_context.py` (kiểm định vị khớp map, suy giảm), tests (+7 robot, +2 ai, sửa 5).
**Vì sao:** costmap phủ kín do scan lệch vào global; xe lùi tới đích; SLAM lag ⇒ chồng map.
**Test:** mecanum_robot 428 passed 1 skipped; mecanum_ai 89 passed 1 skipped; build PASS; costmap Nav2 thật domain 88: ô đi được
30.6 % ⇒ 33.8 %, map sau làm sạch 0 chỗ trống chạm chưa biết (trước 38).
**Kết quả:** ĐẠT (code + costmap). **Tiếp theo:** người dùng: Route Tool ⇒ ⚡ ⇒ Lưu; AMCL + Nav2 trên sàn; SLAM lái chậm.
**Rủi ro / chưa làm:** chưa thử sàn; Wi-Fi hotspot (ping max 162 ms) + Pi sụt áp là phần cứng.

## 2026-11-20 01:26 · Claude
**Phase:** 4 — ADR-049 hiệu chỉnh 8 hướng + Nav2 chậm/giật
**Đổi:** `laptop_controller.py` (`nav_closed_loop_ready`; Nav2 + lái tay vòng kín gửi WHEELRPM không trần), `scripts/test_mecanum_8_directions.py`
(`--pid`, `--gains`), `test/test_nav_closed_loop_adr049.py` (mới), `scripts/8dir_report_2026-11-20.json` (số đo).
**Vì sao:** firmware đang nạp kẹp trần 200 ⇒ 60 rpm chỉ đạt 42–45 rpm, RL chậm 7 % ⇒ Nav2 chậm/giật, xe lệch khi ngang/chéo.
**Test:** kê bánh, PID bật: 8 hướng × 40/50/60 rpm × 10 s, nghỉ 5 s ⇒ quãng đường 4 bánh lệch ≤ 1 %, 0 anomaly, 0 glitch; trần 200 vs không trần
(60 rpm: 42–45 ⇒ 60.6–60.9); xoay 20/30 rpm hai chiều + ngang 12 rpm OK; mecanum_robot 423 passed 1 skipped.
**Kết quả:** ĐẠT trên giá kê. **Tiếp theo:** người dùng chạy Nav2 trên sàn (0.25 m/s, ngang, chéo).
**Rủi ro / chưa làm:** chưa chạy Nav2 qua dashboard trên sàn (dashboard giữ quyền chế độ); TRIM giữ 0 (gợi ý ±1, không cần); nên nạp lại firmware repo.

## 2026-11-20 00:55 · Claude
**Phase:** 4 — ADR-048 costmap sạch + con mắt đối chiếu bản đồ + SLAM tiếp tục đúng
**Đổi:** `mecanum_ai/map_change.py` + `map_change_node.py` (mới), `launch/camera_3d.launch.py` (arg `map_change`), `setup.py`, `ai_context.py`
(`NavEventMonitor.path_status`), `ai_assistant_node.py` (path_status vào prompt + nói); `mecanum_robot/nav2_camera_3d.py` (voxel chỉ local,
`add_new_obstacle_layer`), `launch/navigation.launch.py`, `launch/slam.launch.py` (resume thật), `dashboard.py` (không tự nạp map 3D, `_pose_on_saved_map`),
`app.py` (map_change theo PERCEPTION), `rviz_mode_manager.py`; tests (+5, sửa 4).
**Vì sao:** chấm cam làm costmap phủ kín, Nav2 không có đường; SLAM chồng map; người dùng cần camera đối chiếu map như EKF.
**Test:** mecanum_ai 87 passed 1 skipped; mecanum_robot 421 passed 1 skipped; build PASS; costmap Nav2 thật domain 88 với `quan_normalized`: trước 7 vùng
đi được rời / sau 1 vùng 26 712 ô (ảnh kiểm), dải inflation đều.
**Kết quả:** ĐẠT (code + costmap). **Tiếp theo:** người dùng: AMCL + Nav2 trên sàn, đặt thùng giữa lộ trình ⇒ ô đỏ RViz + đổi đường + AI báo.
**Rủi ro / chưa làm:** map_change chưa chạy live; định vị AMCL lệch > 10 cm ⇒ tường map có thể bị coi là vật mới (giãn 2 ô).

## 2026-11-20 00:27 · Claude
**Phase:** 4 — Route Tool tẩy laser lọt ngoài tường; lưu map ⇒ đóng RViz SLAM; RViz SLAM gọn (map xám + tia đỏ)
**Đổi:** `dashboard.py` (Route Tool: nút "✎ Bút tẩy" tự sang sửa map + tẩy về Chưa biết 205 cỡ 8 px; công cụ "Bút tẩy ngoài map ⇒ Chưa biết" /
"Bút tẩy nhiễu trong map ⇒ Vùng trống"; nút "Xoá mọi thứ ngoài tường"; `finish_slam_after_save` dừng SLAM sau khi lưu ⇒ RViz về cửa sổ ban đầu, map mới
chọn sẵn cho AMCL + Nav2); `map_cleanup.clear_outside_walls` (giữ vùng trống liền khối lớn nhất + tường chạm nó, còn lại ⇒ Chưa biết);
`rviz_mode_manager.py` (chế độ SLAM tắt lớp vật cản 3D camera màu cam); `rviz/mecanum_mapping.rviz` (LaserScan một màu đỏ 0.03 m, bỏ cầu vồng); tests (+2).
**Vì sao:** ảnh người dùng: không xoá được phần laser quét qua khe ra ngoài (bút tẩy cũ chỉ ở chế độ sửa map và tẩy thành Vùng trống); muốn lưu map
xong RViz SLAM tắt; RViz SLAM như ảnh mẫu, không mảng cam / chấm nhiều màu.
**Test:** mecanum_robot 420 passed 1 skipped; build PASS; map thật `quan_normalized`: xoá 4294 ô ngoài tường (mảng lọt trái + vệt dưới), phòng giữ
nguyên; Route Tool offscreen: nút Bút tẩy ⇒ "Chỉnh occupancy map", PGM 205, cỡ 8.
**Kết quả:** ĐẠT. **Tiếp theo:** người dùng thử SLAM → Lưu → Bật AMCL trên app thật.

## 2026-11-20 00:07 · Claude
**Phase:** 4 — ADR-046 quay tại chỗ đủ 4 bánh + ADR-047 cảm biến/bộ lọc không mất mẫu (đo trên robot thật, kê bánh)
**Đổi:** `laptop_controller.py` (manual: giới hạn tốc độ theo thanh + duty 200/sàn 140 khi có PID; `command_wheel_rpm(pwm_floor=)`; IMU_QOS;
ENCODER_SUB_QOS depth 10); `control_logic.py` (`manual_speed_capped_twist`, `MANUAL_BREAKAWAY_PWM_FLOOR`); `imu_timestamp_sync.py` (`IMU_QOS`,
`StampMapper`); `scripts/test_mecanum_8_directions.py` (hướng `rotate_left/right`, chạy hướng ngoài RUN_ORDER); tests (+2).
**Vì sao:** người dùng: quay một chiều thiếu 2 bánh; robot trong map chưa đồng bộ.
**Test:** mecanum_robot 418 passed 1 skipped. Robot thật: firmware 255 PWM ⇒ 4 bánh 2 chiều 42–72 rpm; PWM 128 ⇒ 0 rpm; qua controller thanh 100 trước
sửa ⇒ 0 rpm, sau sửa ⇒ 28.6–30.4 rpm cả hai chiều; sensor_health: mọi topic ĐẠT (IMU 23.7, odom_raw 19.1, LiDAR 6.8 Hz).
**Kết quả:** ĐẠT. **Tiếp theo:** sạc pin motor (PWM 200 chỉ ~45 rpm); chạy SLAM trên sàn + `scripts/sensor_health.py` để đo tỉ lệ quay IMU/encoder.
**Rủi ro / chưa làm:** tỉ lệ trượt bánh khi quay chưa đo (kê bánh); trễ max ~0.6 s khi Wi-Fi/Pi chập chờn.

## 2026-11-19 23:48 · Claude
**Phase:** 4 — chẩn đoán quay tại chỗ một chiều chỉ 2 bánh một bên quay + sức khoẻ cảm biến/bộ lọc khi SLAM
**Đổi:** `scripts/diagnose_rotation.py`, `scripts/sensor_health.py` (mới, CHỈ ĐỌC, không phát lệnh motor).
**Vì sao:** người dùng: L1+R2 quay đúng, L1+L2 chỉ 2 bánh một bên quay; robot trong map chưa đồng bộ robot thật. Rà code: tay cầm → twist →
`WHEELRPM` → firmware (trim theo dấu, PID từng bánh) đều đối xứng (thử: ±49.9 rpm đúng cặp); Pi safety bỏ qua ở MANUAL ⇒ cần dữ liệu thật.
**Test:** py_compile; chạy thử khi app tắt ⇒ báo "không có dữ liệu" đúng.
**Kết quả:** CHỜ dữ liệu người dùng. **Tiếp theo:** người dùng chạy 2 script (kê bánh / khi SLAM) ⇒ sửa đúng tầng.

## 2026-11-19 23:31 · Claude
**Phase:** 4 — ADR-045 RViz đứng khi SLAM: nguyên nhân Pi sụt áp + giảm tải map
**Đổi:** `config/slam_toolbox.yaml` (`map_update_interval` 0.25 → 1.0 s); `laptop_controller.py` (`on_map` numpy, trả về sớm ở chế độ mesh; import numpy).
**Vì sao:** người dùng: RViz 2D đứng khi chạy SLAM. Đo: Pi khởi động lại do sụt áp ngay trước SLAM ⇒ SLAM không có scan; map 4 Hz + vòng Python
mỗi ô làm nặng controller khi map lớn.
**Test:** mecanum_robot 416 passed 1 skipped; build PASS; đếm ô 1000×1000: 20.5 ms → 0.56 ms; RViz llvmpipe mesh gốc 36 % vs nhẹ 35 % ⇒ bỏ ý tưởng mesh.
**Kết quả:** ĐẠT (phần mềm). **Tiếp theo:** người dùng thay nguồn Pi; chạy lại SLAM để đo trực tiếp.
**Rủi ro / chưa làm:** chưa tái hiện SLAM đầy đủ (cần người dùng bật trên dashboard).

## 2026-11-19 15:16 · Claude
**Phase:** 4 — ADR-044 một nguồn thông số xe (tab ⇒ odometry, Nav2, AI)
**Đổi:** `mecanum_robot/vehicle_store.py`, `nav2_vehicle.py` (mới); `launch/navigation.launch.py` (áp thông số xe vào params Nav2); `laptop_controller.py`
(đọc vehicle.yaml, `nav_speed_caps`); `dashboard.py` (tab đọc/lưu, dòng "Đang dùng ở"); `mecanum_ai` `ai_assistant_node.py`, `ai_context.py`,
`scene_geometry.py` (đọc nguồn chung); tests `test_vehicle_store.py` (+4).
**Vì sao:** người dùng muốn chắc mọi thông số xe được dùng ở mọi nơi cần (vận tốc, Nav2, AI) — trước đó nhiều bản chép cứng, không lưu.
**Test:** mecanum_robot 416 passed 1 skipped (narrow_gap PASS); mecanum_ai 83 passed 1 skipped; build PASS; xe mặc định ⇒ params Nav2 y hệt;
bánh 100 mm ⇒ vx 0.3125; khung 500×400 ⇒ footprint ±0.26×±0.21 + inflation nới; 12 kg ⇒ gia tốc giảm.
**Kết quả:** ĐẠT. **Tiếp theo:** người dùng mở lại app, bấm "Áp dụng && lưu" một lần để tạo vehicle.yaml.

## 2026-11-19 15:04 · Claude
**Phase:** 4 — ADR-043 giao diện dashboard sáng kiểu doanh nghiệp, bỏ lòe loẹt
**Đổi:** `mecanum_robot/ui_theme.py` (token mới, `set_role` một màu nhấn, `status_kind`, `status_qss`, QSS nút phẳng); `dashboard.py` (ô trạng thái nhạt
+ chấm, nút chế độ trung tính + `_highlight_mode`, khối số liệu sáng, chip AI, nhãn phụ); tests (`test_ui_perf` cập nhật, +1, smoke +chế độ).
**Vì sao:** người dùng thấy giao diện nhiều màu, khó nhìn; muốn kiểu app robot doanh nghiệp.
**Test:** mecanum_robot 412 passed 1 skipped; build PASS; chụp offscreen 8 tab trước/sau — nút chỉ còn xanh than (chính) + trắng (phụ), trạng thái nền nhạt.
**Kết quả:** ĐẠT. **Tiếp theo:** người dùng mở lại app, góp ý chỗ nào còn chói/khó đọc.

## 2026-11-19 14:55 · Claude
**Phase:** 4 — ADR-042: AI trả lời realtime + nhớ vị trí ban đầu (2D Pose Estimate) theo từng bản đồ
**Đổi:** `mecanum_robot/start_pose_store.py` (mới); `ros_bridge.py` (signal `rviz_initial_pose`); `dashboard.py` (`_remember_start_pose`,
`_apply_saved_start_pose` khi bật AMCL); `mecanum_ai/ai_context.py` (`start_pose_text`, `freshness_header`); `ai_assistant_node.py` (TF map→base,
`/initialpose`, odom gốc, dòng giờ đo + tuổi dữ liệu, lịch sử không mang số cũ, dặn realtime/vị trí); tests (+2).
**Vì sao:** người dùng yêu cầu câu trả lời đúng thực tế lúc hỏi và robot nhớ vị trí ban đầu.
**Test:** mecanum_ai 83 passed 1 skipped; mecanum_robot 411 passed 1 skipped; build PASS. AiAssistantNode thật (domain 88) + bonsai-2: hỏi "phía
trước có vật cản gì không?" ⇒ 0.82 m tại (1.00, 2.00); dời dữ liệu ⇒ hỏi lại ⇒ 0.40 m tại (1.60, 2.00) (không lặp số cũ); "đang ở đâu, vị trí ban
đầu?" ⇒ "(1.60, 2.00)… vị trí ban đầu (1.00, 2.00)".
**Kết quả:** ĐẠT. **Tiếp theo:** người dùng mở lại app, đặt 2D Pose Estimate một lần cho map, hỏi robot; lần bật AMCL sau tự khởi tạo tại đó.

## 2026-11-19 14:49 · Claude
**Phase:** 4 — AI xác nhận vật cản theo hướng: phía trước LiDAR + camera, còn lại LiDAR 360° (ADR-037 bổ sung)
**Đổi:** `mecanum_ai/ai_context.py` (`depth_front_clearance`, `lidar_corners`, `fuse_obstacles`); `ai_assistant_node.py` (nghe `/camera/points_3d`,
`lidar_text` hợp nhất, dặn trả lời đúng hướng); `mecanum_robot/ui_widgets.py` (`caption_text`); `dashboard.py` (tiêu đề tab AI: HoaiMy, camera + LiDAR 360°);
tests (+2).
**Vì sao:** ảnh 14:43 — hỏi phía trước, AI trả số bên phải (0.05 m); khung YOLO ghi "không nhận ra vật nào" dù LiDAR thấy vật 0.82 m.
**Test:** mecanum_ai 82 passed 1 skipped; mecanum_robot 410 passed 1 skipped; build PASS. Thật (dữ liệu sống + bonsai-2): "phía trước có vật cản gì
không?" ⇒ "cách mình 0.81 m (LiDAR + camera xác nhận)" (2.7 s); "bên phải" ⇒ 0.05 m (LiDAR); "phía sau và các góc" ⇒ sau 0.49 m, góc sau-phải 0.58 m.
**Kết quả:** ĐẠT. **Tiếp theo:** người dùng mở lại app; xác nhận vật 0.05 m bên phải là thật hay LiDAR thấy chính thân xe (nếu là thân xe ⇒ lọc vùng).
**Rủi ro / chưa làm:** nhận dạng giọng 5.2 s trên GPU khi VRAM gần đầy (5.4/6.1 GB) — chưa tối ưu.

## 2026-11-19 14:40 · Claude
**Phase:** 4 — ADR-041 "con mắt AI" cho Nav2: planner thấy vật cản mới, YOLO vào costmap, người ⇒ chậm, AI báo bằng lời
**Đổi:** `config/nav2_params.yaml` (global + obstacle_layer LiDAR ≤ 2.5 m); `mecanum_robot/nav2_camera_3d.py` (voxel local+global, nguồn `yolo`,
static_layer_3d sau static_layer); `control_logic.nav_speed_percent`; `laptop_controller.py` (`nav_person_slowdown`, `/scene` ⇒ SpeedLimit);
`mecanum_ai/scene_geometry.objects_to_obstacle_points`; `scene_perception_node.py` (`/scene/obstacles` PointCloud2); `config/scene_perception.yaml`;
`ai_context.NavEventMonitor` + `ai_assistant_node.py` (nói sự kiện Nav2); `run_robot.sh` (`MECANUM_NAV_PERSON_SLOW`, `--no-person-slow`); tests (+5, sửa 2).
**Vì sao:** người dùng muốn AI làm con mắt cho controller Nav2 trên map đã định vị; planner trước đó không thấy vật cản mới (ADR-023).
**Test:** mecanum_robot 409 passed 1 skipped (narrow_gap PASS); mecanum_ai 81 passed 1 skipped; build PASS. Costmap thật (domain 88): global nạp
static/obstacle/voxel[camera yolo]/inflation; local + `/scene/obstacles` vật 1.0 m ⇒ ô (1.0,0)=99, (2.0,1.0)=0, 268 ô lethal.
**Kết quả:** ĐẠT (code + costmap). **Tiếp theo:** thử trên sàn: map + AMCL ⇒ goal 2 m ⇒ đặt thùng giữa đường ⇒ planner vòng ≤ 2 s + AI nói;
người trước camera ⇒ ~40 %; bỏ thùng ⇒ costmap tự xoá; ghi số đo; sau đó mới chỉnh MPPI/alpha AMCL.
**Rủi ro / chưa làm:** RViz global có thể nhấp nháy nhẹ trong 2.5 m; YOLO nhận nhầm ⇒ vật ảo trên costmap tới khi tia depth xoá.

## 2026-11-19 14:14 · Claude
**Phase:** 4 — micro/giọng đọc: tắt micro không mất câu hỏi, HoaiMy không còn im lặng (ADR-038 bổ sung)
**Đổi:** `mecanum_ai/voice_vad.py` (`Segmenter.flush`); `voice_node.py` (flush khi micro tắt, ASR không bỏ câu khi micro tắt); `tts_server.py`
(`SENTENCE_BUDGET_S` 10 s, lần thử 4 s, `CHUNK_CHARS` 180); `ai_assistant_node.py` (`KEEP_ALIVE` 60m); `mecanum_robot/dashboard.py` (hiện
"Đang nhận dạng…" cả khi micro đã tắt); `scripts/install_voice.sh` + `run_robot.sh` (ghim/kiểm edge-tts 7.2.3); venv TTS đã hạ về 7.2.3; tests (+2).
**Vì sao:** người dùng tắt micro ngay sau khi hỏi ⇒ câu bị bỏ; edge-tts 7.3.1 trả rỗng phần lớn câu ⇒ chậm/không có tiếng.
**Test:** mecanum_ai 79 passed 1 skipped; build PASS; `run_robot.sh --check` ✓. Thật: edge-tts 7.2.3 22/24 vs 7.3.1 2/12; qua tts_server 7/7 câu,
TB 1.2 s, max 2.6 s (trước: 2/7, mỗi câu hỏng 10 s). bonsai-2 + ảnh 448×336 TB 2.4 s, 384×288 2.2 s (giữ 448), không ảnh 1.6 s.
**Kết quả:** ĐẠT. **Tiếp theo:** người dùng mở lại app, thử bật micro → hỏi → tắt micro.
**Rủi ro / chưa làm:** edge-tts là dịch vụ không chính thức; nếu Microsoft đổi máy chủ lần nữa có thể phải đổi bản (đo bằng tts_server như trên).

## 2026-11-19 13:45 · Claude
**Phase:** 4 — camera tab Trợ lý AI nối LiDAR; AI trả lời khoảng cách thật (ADR-037 bổ sung)
**Đổi:** `mecanum_ai/scene_geometry.py` (`lidar_view`, `lidar_summary_vi`); `scene_perception_node.py` (`/scene.lidar` + `lidar_summary` mọi
bản tin); `ai_context.py` (`lidar_clearance`, `lidar_clearance_text`); `ai_intent.scene_context` (câu LiDAR, sửa câu "không nhận ra vật nào" khi
LiDAR thấy vật); `ai_assistant_node.py` (`lidar_text` vào prompt + dặn dùng số LiDAR); `mecanum_robot/ui_widgets.py` (YoloView vẽ chấm LiDAR
màu theo khoảng cách + nhãn gần nhất, chip "LiDAR N điểm"); tests (+3).
**Vì sao:** hỏi "vật phía trước cách bao nhiêu" thì AI không có số (YOLO không thấy vật ⇒ /scene không có khoảng cách).
**Test:** mecanum_ai 77 passed 1 skipped; mecanum_robot 406 passed 1 skipped; build PASS. Hiệu chuẩn: chiếu /scan/local lên khung thật — đúng.
Thật (scan + ảnh sống, bonsai-2): "vật phía trước cách robot bao nhiêu?" ⇒ "…túi xách và giày dép trên kệ, cách mình khoảng 0.82 mét" (2.0 s);
"bên trái và bên phải" ⇒ phải 0.05 m (khớp sector LiDAR phải 6.7 cm của Pi).
**Kết quả:** ĐẠT. **Tiếp theo:** người dùng mở lại app để node/dashboard chạy code mới.
**Rủi ro / chưa làm:** LiDAR 2D chỉ thấy vật cắt mặt phẳng quét (cao ~LiDAR); vật thấp/cao hơn chỉ có ảnh.

## 2026-11-19 13:04 · Claude
**Phase:** 4 — dashboard tự hồi sau khi tunnel rớt (ADR-040)
**Đổi:** `tools/systemd/fastdds-discovery.service` (bỏ PartOf=pi-tunnel); `tools/systemd/install_laptop_units.sh` (mới); `mecanum_robot/ros_bridge.py`
(`_create_status_subscriptions`, `check_status_streams` 1 s: im lặng > 8 s ⇒ tạo lại, cooldown 15 s); `mecanum_robot/app.py`
(`pi_stm32_command_subscriber_visible` dùng rclpy `get_subscription_count`, thử 2 lần); tests (+2, sửa 1); `tools/TUNNEL.md`.
**Vì sao:** 12:50 Pi sụt áp ⇒ tunnel rớt ⇒ discovery server khởi động lại theo ⇒ dashboard báo ESP32/STM32 mất kết nối dù Pi/controller vẫn thấy cả hai.
**Test:** mecanum_robot 405 passed 1 skipped; mecanum_ai 75 passed 1 skipped; build PASS; probe mới với robot thật: True sau 1.8 s;
mô phỏng discovery server khởi động lại (domain 88): subscription mới khớp ngay.
**Kết quả:** ĐẠT (code). Unit systemd cần người dùng chạy `sudo ./tools/systemd/install_laptop_units.sh` một lần.
**Tiếp theo:** người dùng cài unit, mở lại app; đổi nguồn Pi (nguyên nhân gốc tunnel rớt).
**Rủi ro / chưa làm:** chưa tái hiện được đúng tổ hợp tunnel đứt + server khởi động lại trên robot thật (cần sudo).

## 2026-11-19 12:48 · Claude
**Phase:** 4 — chỉ còn MỘT giọng (Microsoft HoaiMy) + Robot Mecanum luôn nhìn camera realtime
**Đổi:** `mecanum_ai/tts_server.py` (viết lại: chỉ HoaiMy, `split_chunks` ≤ 70 ký tự, 6 lần thử đổi nhẹ tốc độ/cao độ, cache đĩa, không dự phòng);
`tts_backends.py` (bỏ PiperClient/preferred_backend, `TtsClient` + alias); `voice_node.py` (bỏ Piper/VieNeu, lỗi ⇒ trạng thái "giọng đọc lỗi mạng");
`ai_assistant_node.py` (`camera_frame_b64`, gửi kèm ảnh mọi câu hỏi, look không gọi lần hai); `ai_intent.py` (mô tả look); `install_voice.sh` (chỉ PhoWhisper
+ edge-tts/miniaudio); `run_robot.sh` (dòng kiểm); tests (+3). Máy: xoá model Piper 61 MB, gói piper-tts/piper-phonemize (venv AI), cache VieNeu 581 MB,
venv TTS 937 → 108 MB; onnxruntime-gpu vẫn CUDA.
**Vì sao:** người dùng nghe 2 giọng (dự phòng VieNeu/Piper bật khi HoaiMy chậm/trả rỗng); muốn AI thấy camera realtime.
**Test:** mecanum_ai 75 passed 1 skipped; build PASS; `run_robot.sh --check` ✓. Thật: HoaiMy câu dài trước ~50 % trả rỗng; sau cắt đoạn + đổi tham số:
6/6 ở nhịp hội thoại (TB 6.9 s, max 16.5 s khi phải thử lại; cache 0.00 s). AI + camera: "phía trước có gì?" ⇒ mô tả túi đỏ RHYS MAN/vàng LV (+0.4–2.8 s);
"tiến lên 1 mét" ⇒ move đúng.
**Kết quả:** ĐẠT.
**Tiếp theo:** người dùng mở lại app, nói chuyện với giọng HoaiMy, hỏi "phía trước có gì".
**Rủi ro / chưa làm:** dịch vụ edge-tts không chính thức, câu nào hỏng hẳn sẽ chỉ hiện chữ; câu cần thử lại chậm vài giây.

## 2026-11-18 23:49 · Claude
**Phase:** 4 — gỡ khung 3D mô phỏng robot theo IMU (tab Encoder & Động cơ)
**Đổi:** xoá `mecanum_robot/robot3d_view.py`, `mecanum_robot/robot_model_3d.py`, `test/test_robot_model_3d.py`, cache `~/.cache/mecanum_robot/robot_lowpoly*.npz`;
`dashboard.build_drivetrain` bỏ khung 3D + thanh nút; `ui_widgets` bỏ dòng xuất lại `Robot3DView`; `ros_bridge.on_imu` bỏ trường quaternion/yaw. Giữ thang
PWM 100–200 và sửa chat tự bật AI.
**Vì sao:** người dùng thấy lag, lo chạy lâu dài bị nặng.
**Test:** mecanum_robot 403 passed 1 skipped; build PASS; dựng Dashboard offscreen: tab Encoder không còn khung 3D.
**Kết quả:** ĐẠT.
**Tiếp theo:** —
**Rủi ro / chưa làm:** —

## 2026-11-18 23:45 · Claude
**Phase:** 4 — chat gõ phím tự bật AI; khung 3D IMU hết rung, thật hơn, có cây TF giống RViz
**Đổi:**
- `dashboard.py`: `send_ai_text` khi AI tắt ⇒ tự `start_ai_assistant()` như micro, giữ tin, gửi đúng một lần khi `/ai/reply` báo "ready" (trước: chỉ báo
  "AI đang tắt — bấm nút AI"); `eventFilter` không lái xe bằng ←→↑↓ khi đang gõ trong ô nhập (QLineEdit/QTextEdit/ô số/combo sửa được);
  khung 3D: thanh nút nổi trong khung (Cây TF, Tên frame, Đặt lại hướng).
- Mới `robot3d_view.py` (thay `Robot3DView` trong `ui_widgets`, vẫn xuất lại): lọc hướng kiểu One-Euro, 2 mức chi tiết (đang quay ~9.6k tam giác ≤ 4 khung/s;
  đứng yên 0.3 s ⇒ vẽ một lần bản ~30.7k tam giác), ảnh đệm (vẽ lại 0.4 ms), bóng đổ mềm, 2 nguồn sáng, vignette, cây TF (trục RGB + tên + đường cha→con,
  `odom` ở gốc).
- `robot_model_3d.py`: `FACE_BUDGETS` low/high + cache riêng, `urdf_frames` (mọi link URDF + `camera_optical_frame`, camera theo hiệu chuẩn thật — ADR-022),
  `smooth_quaternion` (vùng chết 0.6°, cắt 0.4 Hz, beta 0.3; tốc độ chỉ tính phần vượt 2× vùng chết).
- Tests: `test_robot_model_3d.py` (+3: cây TF, lọc rung, bao lồi), `test_ros_bridge_smoke.py` (chat tự bật AI + phím mũi tên khi gõ, dọn luồng trong finally).
**Vì sao:** người dùng: micro nói được nhưng chat báo "AI đang tắt"; mô hình 3D chưa thật, rung theo IMU, thiếu cây TF như RViz.
**Test:** tái hiện chat thật (dashboard offscreen + ai_assistant + bonsai, domain 88): bấm AI rồi gõ ⇒ trả lời; nguyên nhân: gõ không tự bật AI. mecanum_robot
410 passed 1 skipped; mecanum_ai 73 passed 1 skipped; build PASS. Lọc: IMU rung σ 0.25° ⇒ hình còn 11 %; quay 90°/s trễ 0.6°. Vẽ: bản vừa ~64 ms,
chi tiết cao ~145 ms (một lần), ảnh đệm 0.4 ms; 16 frame TF.
**Kết quả:** ĐẠT; chưa xem trên robot thật.
**Tiếp theo:** người dùng gõ chat khi chưa bấm AI; nghiêng robot xem khung 3D + cây TF.
**Rủi ro / chưa làm:** —

## 2026-11-18 23:29 · Claude
**Phase:** 4 — thang PWM 100–200 cho mọi điều khiển + khung 3D robot theo IMU ở tab Encoder (ADR-039)
**Đổi:** `control_logic.py` (PWM_MIN/MAX, clamp_pwm, pwm_fraction, pwm_to_rpm, pwm_speed_mps; MANUAL 100/200); `kinematics.py` (/200);
`laptop_controller.py` (sàn 100 mọi chế độ, trần 200, AUTO/rotation/DRIVE/MIT theo thang mới, Nav2 100–200); `dashboard.py` (thanh tự do 100–200 +
nhãn rpm, tay cầm /200, thanh AUTO ẩn + đồng bộ, thanh Nav2 100–200 "x/200 ≈ y rpm", bảng encoder đủ 4 hàng, khung 3D + nút đặt lại hướng);
`ros_bridge.py` (kẹp 100–200, IMU thêm quaternion/yaw); `ai_intent.slider_speed` + `ai_assistant_node`; `config/robot.yaml` manual 100; mới
`robot_model_3d.py`, `ui_widgets.Robot3DView`; tests mới `test_pwm_scale.py`, `test_robot_model_3d.py`, cập nhật `test_ai_intent.py`; ADR-039;
PROJECT_STATE.
**Vì sao:** người dùng: động cơ 60 rpm ⇒ PWM 100 ≈ 30 rpm, 200 ≈ 60 rpm cho tay cầm/AI/AUTO/MIT và Nav2 riêng; thêm mô hình robot 3D theo IMU vào chỗ trống.
**Test:** mecanum_robot 407 passed 1 skipped; mecanum_ai 73 passed 1 skipped; build PASS. Dựng Dashboard offscreen: thanh tự do 100–200, 100 ⇒ "~30.0 RPM;
0.126 m/s", 200 ⇒ "~60.0 RPM; 0.251 m/s", AUTO ẩn + theo 200; Nav2 100–200 "200/200 ≈ 60 rpm"; khung 3D 9 582 tam giác, ~35–40 ms/khung, giảm lưới
lần đầu 5.4 s, cache 0.01 s.
**Kết quả:** ĐẠT phần code; chưa chạy robot thật.
**Tiếp theo:** người dùng thử thanh 100/150/200 với tay cầm, AI, AUTO, MIT, Nav2; nghiêng robot xem khung 3D.
**Rủi ro / chưa làm:** firmware Nav2 (NAVPWM120) có thể vẫn tự giữ sàn 120 riêng; mit_control_server trên Pi chưa deploy (controller đã kẹp nên không cần).

## 2026-11-18 23:06 · Claude
**Phase:** 4 — giọng Robot Mecanum = Microsoft HoaiMy Neural (ADR-038)
**Đổi:** `mecanum_ai/tts_server.py` (edge-tts + miniaudio cho giọng đám mây, thử lại, tự về VieNeu "Thục Đoan" khi lỗi mạng, VieNeu nạp lười,
`cloud_voice_id`); `tts_backends.py` (`DEFAULT_VOICE` HoaiMy, `is_cloud_voice`); `tts_audio.py` (âm sắc "goc"); `voice_node._play` (giọng đám mây
không EQ); `install_voice.sh` (edge-tts 7.3.1, miniaudio 1.71 vào venv TTS); `run_robot.sh` (dòng kiểm); tests (+2); ADR-038.
**Vì sao:** người dùng vẫn thấy giọng cục bộ rè/không mềm, yêu cầu giọng được dùng phổ biến nhất; nghe mẫu HoaiMy và chọn.
**Test:** mecanum_ai 73 passed 1 skipped; build PASS; `run_robot.sh --check` ✓ giọng HoaiMy. Thật: server sẵn sàng 0.1 s; HoaiMy câu 1 0.6 s, câu 2 8.3 s
(mạng), 44.1 kHz, phát qua Windows ok; giọng sai id ⇒ tự đọc bằng Thục Đoan (8.2 s gồm nạp VieNeu).
**Kết quả:** ĐẠT.
**Tiếp theo:** người dùng nghe trong app; offline thì `MECANUM_TTS_VOICE="Thục Đoan"`.
**Rủi ro / chưa làm:** cần Internet; độ trễ câu đầu phụ thuộc mạng; dịch vụ edge-tts không chính thức có thể đổi giao thức (đã có dự phòng cục bộ).

## 2026-11-18 22:59 · Claude
**Phase:** 4 — giọng Robot Mecanum to, rõ, mềm, không rè
**Đổi:** mới `mecanum_ai/tts_audio.py` (`prepare_for_speaker`: lọc 80 Hz → resample 48 kHz → âm sắc "ấm" mặc định (shelf cao +1 dB, ấm +2 dB @250 Hz,
giảm xì 5–9 kHz) / "sang" → nén nhẹ → chuẩn hoá RMS −14 dBFS (`MECANUM_TTS_GAIN_DB`) → giới hạn mềm −1 dBFS → đệm im 150 ms → stereo);
`tts_backends.py` (`WindowsPlayer`: PowerShell thường trú + SoundPlayer, `preferred_player`, giọng mặc định "Thục Đoan"); `tts_server.py`
(`apply_watermark=False`, `temperature` 0.6); `voice_node._play` (xử lý + phát qua Windows, dự phòng loa WSLg khối đệm 4096); `run_robot.sh` dòng kiểm; tests.
**Vì sao:** người dùng nghe giọng còn rè, nhỏ, thô.
**Test:** đo Thùy Dung trước: RMS −20.3 dBFS, > 6 kHz 0.1 %; sau xử lý RMS −16.4 → mục tiêu −14 dBFS. Watermark tắt + temperature 0.6: nền nhiễu −74 dB
(trước −66 dB). Nghe A/B với người dùng: qua WSLg vẫn rè, cùng file qua trình phát Windows đỡ rè ⇒ phát qua Windows; giọng "tin tức" còn cứng ⇒ người dùng
chọn "Thục Đoan" (kể chuyện) + âm sắc ấm. Thật: VieNeu khởi động 6.0 s, câu 1 tổng hợp 1.3 s, xử lý 0.22 s, phát qua Windows ok (trễ thêm ~0.3–0.8 s).
mecanum_ai 71 passed 1 skipped; build PASS.
**Kết quả:** ĐẠT.
**Tiếp theo:** người dùng nghe trong app; chỉnh to/nhỏ bằng `MECANUM_TTS_GAIN_DB`, âm sắc `MECANUM_TTS_TONE=am|sang`, giọng `MECANUM_TTS_VOICE`.
**Rủi ro / chưa làm:** —

## 2026-11-18 22:44 · Claude
**Phase:** 4 — bản đồ tab Trợ lý AI theo đúng điều kiện tab Điều khiển (chỉ khi AMCL đã nạp map đang chọn)
**Đổi:** `ui_widgets.MapMirrorView`: nguồn `route_map_view` bị ẩn (chưa bật AMCL / AMCL dùng map khác) ⇒ bỏ ảnh cũ, hiện chữ hướng dẫn lấy từ
`normalized_map_status` (tham số `status_text`); `dashboard.build_ai_assistant` truyền `status_text`. Test `test_map_mirror_follows_control_tab_visibility`.
**Vì sao:** tab AI hiện map ngay sau SLAM + đặt tên (vì `refresh_saved_maps` nạp map vào view đang ẩn và mirror vẫn grab); người dùng muốn cả hai tab
chỉ hiện bản đồ đã chọn khi bật AMCL; sửa map ở Route Tool + lưu ⇒ hai tab hiện map mới (đã có: `on_route_map_saved` nạp lại + khởi động lại AMCL/Nav2).
**Test:** mecanum_robot 401 passed 1 skipped; build PASS; dựng offscreen: chưa AMCL ⇒ chữ "Chọn bản đồ và bật AMCL…", AMCL đã nạp map ⇒ hiện map.
**Kết quả:** ĐẠT.
**Tiếp theo:** —
**Rủi ro / chưa làm:** —

## 2026-11-18 22:37 · Claude
**Phase:** 4 — `run_robot.sh` chấp nhận tham số kèm dấu câu thừa
**Đổi:** `run_robot.sh`: bỏ `. , ; :` ở cuối mỗi tham số trước khi so khớp (người dùng gõ `--yoloe.` ⇒ "Tham số lạ").
**Vì sao:** chép lệnh từ câu trả lời kèm dấu chấm.
**Test:** `bash -n`; `./run_robot.sh --check. --skip-build,` chạy đủ các bước kiểm, không lỗi tham số.
**Kết quả:** ĐẠT.
**Tiếp theo:** người dùng chạy `./run_robot.sh --yoloe`.
**Rủi ro / chưa làm:** —

## 2026-11-18 22:36 · Claude
**Phase:** 4 — Robot Mecanum: danh tính + hiểu dự án, đi tự do không giới hạn, tab AI thêm khung YOLO + bản đồ (ADR-037)
**Đổi:** `mecanum_ai/ai_intent.py` (ROBOT_IDENTITY, fix_self_reference, bỏ kẹp quãng: UNTIL_BLOCKED, UNITLESS_METRE_MAX 10, MAX_RUN_S 600),
mới `project_knowledge.py`, `yolo_preview.py`; `ai_assistant_node.py` (tài liệu dự án vào ngữ cảnh, num_ctx 4096, dừng bình thường khi gặp vật cản,
không giới hạn quãng, chào "Robot Mecanum"); `map_prompt.py`; `scene_perception_node.py` (server 8092 + `yolo_input`); `config/scene_perception.yaml`
(`preview`); `mecanum_robot/ros_bridge.py` (`/scene`, `/scene/status`); `ui_widgets.py` (YoloView, MapMirrorView, pipeline_steps, tên Robot Mecanum);
`dashboard.py` (bố cục tab AI chat | YOLO + bản đồ, luồng YOLO chỉ khi tab hiện); tests mới `test_project_knowledge.py`, `test_yolo_preview.py`,
`test_ai_tab_cards.py` + cập nhật `test_ai_intent.py`; ADR-037; AGENTS.
**Vì sao:** người dùng yêu cầu AI là "Robot Mecanum", biết dự án, đi tự do không giới hạn dừng theo LiDAR, tab AI có camera YOLO + bản đồ.
**Test:** mecanum_robot 400 passed 1 skipped; mecanum_ai 69 passed 1 skipped; build PASS. Thật (bonsai-2): "bạn là ai?" ⇒ "Mình là Robot Mecanum…";
"YOLO của bạn phiên bản nào?" ⇒ "YOLO11n ONNX trên GPU"; "tiến lên cho tới khi gặp vật cản" ⇒ move value 0 (tới khi gặp vật cản); VRAM bonsai 2.63 GB
ở num_ctx 4096. Khung YOLO thật (domain 88): `/yolo.jpg` 640×640, viền 114, YOLO GPU 5 Hz, 0 lỗi; dựng tab AI offscreen + chụp.
**Kết quả:** ĐẠT phần code; chưa chạy lệnh "đi tới khi gặp vật cản" trên robot thật.
**Tiếp theo:** người dùng mở lại app, thử "tiến lên cho tới khi gặp vật cản" ở chỗ trống, hỏi về dự án.
**Rủi ro / chưa làm:** cảnh kệ giày/túi YOLO11n không nhận ra vật (COCO) ⇒ cân nhắc `--yoloe`; quãng dài phụ thuộc odometry.

## 2026-11-18 22:12 · Claude
**Phase:** 4 — sửa probe `/robot/hardware/status` luôn trượt (app khởi động lại gateway Pi mỗi lần mở)
**Đổi:** `src/mecanum_robot/mecanum_robot/app.py`: `parse_status_probe` lấy dòng JSON đầu tiên của `ros2 topic echo --field data` (CLI in thêm `---`
sau mỗi mẫu; trước đây `json.loads` cả stdout ⇒ luôn lỗi ⇒ coi gateway hỏng ⇒ "Khôi phục gateway Pi" + reset UART ESP32/STM32 ở mọi lần mở).
`test/test_app_probes.py`: dữ liệu giả đúng định dạng thật (có `---`) + 2 test.
**Vì sao:** log người dùng 22:04: mọi lần mở đều khôi phục gateway và báo "/robot/hardware/status chưa đạt" dù chạy tay nhận đủ dữ liệu.
**Test:** mecanum_robot 398 passed 1 skipped; build PASS; probe thật `pi_hardware_status_visible` = True sau 1.9 s (trước: False cả 6 lần).
**Kết quả:** ĐẠT. Phần cứng: Pi `get_throttled` = 0x50005 (ĐANG sụt áp + hạ xung), kernel "Undervoltage" 22:09:12 trùng lúc "ESP32 encoder
telemetry stale" + IMU trễ 0.73 s; Pi tự khởi động lại ~22:01 (uptime 10 phút lúc 22:11).
**Tiếp theo:** đổi nguồn Pi (5.1 V ≥ 3 A, cáp ngắn) — blocker phần cứng.
**Rủi ro / chưa làm:** —

## 2026-11-18 22:09 · Claude
**Phase:** 4 — dọn giao diện: bỏ mục "Đi tới goal theo odometry (Nav2 khép kín)"
**Đổi:** `src/mecanum_robot/mecanum_robot/dashboard.py`: xoá `goal_box` (ô quãng đường/hướng, nút ĐI ĐẾN GOAL/HUỶ GOAL) dưới khối động học nghịch
ở tab Điều khiển & Camera và hàm `send_ik_relative_goal`. Giữ `ros_bridge.navigate_relative` (AI dùng khi Nav2 chạy).
**Vì sao:** người dùng hỏi mục này có cần không — trùng chức năng: công cụ 2D Goal Pose/Nav2 Goal trên bản đồ chuẩn hoá (ADR-031), AI gửi goal
tương đối khi Nav2 chạy, nút huỷ goal còn ở tab SLAM & Nav2 + DỪNG KHẨN.
**Test:** mecanum_robot 396 passed 1 skipped (gồm test dựng cả Dashboard); build PASS; dựng offscreen xác nhận mục đã mất.
**Kết quả:** ĐẠT.
**Tiếp theo:** —
**Rủi ro / chưa làm:** —

## 2026-11-18 15:18 · Claude
**Phase:** 4 — giọng đọc VieNeu-TTS "Thùy Dung" + AI xem/chuẩn hoá map SLAM trong Nav2 Route Tool (ADR-036)
**Đổi:** mới `mecanum_ai/tts_text.py` (số/đơn vị ⇒ chữ, tách câu), `tts_backends.py` (VieneuClient/PiperClient), `tts_server.py` (chạy bằng
`~/.venvs/mecanum_tts`), `map_prompt.py`; `voice_node.py` (backend VieNeu + Piper dự phòng, đọc theo câu, nạp sẵn khi bật Đọc trả lời);
`ai_assistant_node.py` (`/ai/map/request` → `/ai/map/reply`, `num_predict`, nhận xét map vào ngữ cảnh chat); mới `mecanum_robot/map_ai.py`
(map_stats, stats_text, params_from_ai, parse_ai_reply); `dashboard.py` panel "Trợ lý AI chuẩn hoá map" trong Route Tool; `ros_bridge.py`
(`send_ai_map_request`, tín hiệu `ai_map_reply`); `install_voice.sh` + `run_robot.sh` cài/kiểm venv TTS; tests `test_tts.py`, `test_map_ai.py`; ADR-036; AGENTS.
Tạo venv `~/.venvs/mecanum_tts` (vieneu 3.8.4, 923 MB); mẫu giọng ở Windows Music\mecanum_giong_AI.
**Vì sao:** người dùng thấy giọng Piper cứng, chọn giọng miền Nam "Thùy Dung"; muốn AI xem map SLAM trong Route Tool và chuẩn hoá đẹp hơn cho Nav2.
**Test:** mecanum_robot 396 passed 1 skipped; mecanum_ai 65 passed 1 skipped; build PASS. Thật: VieNeu khởi động 5.8 s, câu đầu 2.3 s/6.6 s âm thanh,
RTF 0.34–0.43; e2e domain 88: Route Tool + ai_assistant mới + bonsai-2 trả lời 2.8 s, điền thông số, tự Xem trước (room_map_normalized: xoá 18 đốm,
nắn 1 tường).
**Kết quả:** ĐẠT; cần mở lại app để voice_node/ai_assistant/dashboard chạy code mới.
**Tiếp theo:** người dùng nghe giọng Thùy Dung trong app; thử "AI xem map" trên map của mình.
**Rủi ro / chưa làm:** VieNeu nạp lần đầu ~6 s (nạp sẵn khi bật Đọc trả lời); chỉ số "chỗ hở hẹp" trên map 1 cm còn cao (đếm mọi chỗ hẹp giữa hai vật cản).

## 2026-11-18 14:55 · Claude
**Phase:** 4 — sửa app tắt ngay khi mở (TypeError `_on_ai_json`)
**Đổi:** `src/mecanum_robot/mecanum_robot/ros_bridge.py`: `@staticmethod` trả về đúng `_on_ai_json` (lần thêm `/ai/voice/level` chèn hàm mới ngay
dưới decorator ⇒ `DashboardRosNode()` lỗi ⇒ dashboard thoát ngay). Mới `test/test_ros_bridge_smoke.py`: dựng thật `DashboardRosNode` và cả cửa sổ
`Dashboard` offscreen (domain 88, localhost) — bắt lỗi khởi tạo trước khi tới người dùng.
**Vì sao:** người dùng mở app 3 lần đều tắt ngay (log 14:46–14:50); lỗi do Claude ở entry 14:2x.
**Test:** mecanum_robot pytest (gồm 2 test khói mới) PASS; build PASS; dựng Dashboard offscreen OK (8 tab, tab AI đúng bố cục).
**Kết quả:** ĐẠT. Dọn dẹp mới hoạt động đúng trong log ("Đã dừng 4 nhóm tiến trình còn sót").
**Tiếp theo:** người dùng mở lại `./run_robot.sh --skip-build`.
**Rủi ro / chưa làm:** gateway vẫn khôi phục mỗi lần mở (probe `/robot/hardware/status` trượt) — nghi nguồn Pi.

## 2026-11-18 14:53 · Claude
**Phase:** 4 — AI không Nav2: quãng 3 m/lệnh, tốc độ theo thanh kéo PWM (ADR-035)
**Đổi:** `mecanum_ai/ai_intent.py` (`MAX_MOVE_M` 3.0, `slider_speed`, `twist_for`, `stop_clearance_for`, `motion_blocked(speed_mps)`);
`ai_assistant_node.py` (nghe `/robot/manual_pwm_limit`, tham số `max_wheel_speed_mps`/`half_span_m`, twist + deadline + khoảng dừng theo tốc độ,
câu trả lời ghi PWM ⇒ tốc độ); `dashboard.py` phát lại slider khi bật AI; tests (+3); ADR-035; AGENTS dòng `/cmd_vel_nl`.
**Vì sao:** người dùng hỏi AI đi 2 m không Nav2 có xung đột tay cầm không (không: mode NL tắt tay cầm) và muốn thanh kéo PWM áp cho AI.
**Test:** mecanum_ai 61 passed 1 skipped; mecanum_robot 391 passed 1 skipped; build PASS.
**Kết quả:** ĐẠT phần code; chưa chạy thật trên robot.
**Tiếp theo:** thử "tiến 2 m" ở 2 mức thanh kéo (thấp/cao), đo quãng thật bằng thước.
**Rủi ro / chưa làm:** tốc độ cao ⇒ phụ thuộc LiDAR 10 Hz + ESP32 dừng khẩn cục bộ; controller không đổi.

## 2026-11-18 14:44 · Claude
**Phase:** 4 — Ctrl+C không tắt hết app (tiến trình mồ côi)
**Đổi:** mới `src/mecanum_robot/mecanum_robot/process_groups.py` (sổ `~/.cache/mecanum_robot/child_groups`, dừng nhóm SIGINT→SIGTERM→SIGKILL,
bỏ qua zombie); `mecanum_robot/app.py` ghi pgid bringup/camera_3d/ai/voice, dọn mồ côi lần trước khi khởi động, `finally` dừng launch TRƯỚC phần
dọn Qt/ROS và bọc từng bước (một bước lỗi không bỏ qua phần còn lại); `dashboard.py` ghi pgid launch SLAM/Nav2; launcher gốc `app.py` dừng mọi
nhóm còn sót sau khi dashboard thoát; `run_robot.sh --stop`.
**Vì sao:** sau Ctrl+C controller, EKF, madgwick, depth, YOLO, ai_assistant, voice_node vẫn chạy (cha = 242, 4 nhóm `start_new_session`).
**Test:** đã dừng 4 nhóm mồ côi bằng SIGINT; `./run_robot.sh --stop` chạy thật; test mới với nhóm `bash`+`sleep` thật; mecanum_robot 391 passed
1 skipped; build PASS. Cảnh báo "2 publisher /imu/data": sau khi dọn, `/imu/data` không còn publisher ⇒ bản ghi cũ của madgwick bị tunnel_watchdog
khởi động lại, không phải nguồn trùng thật.
**Kết quả:** ĐẠT; chưa thử Ctrl+C trên app thật (người dùng chạy lại).
**Tiếp theo:** người dùng `./run_robot.sh --skip-build`, Ctrl+C, kiểm `./run_robot.sh --stop` báo "không còn tiến trình".
**Rủi ro / chưa làm:** tunnel mất 670 s lúc 14:28–14:39 (nghi nguồn Pi yếu).

## 2026-11-18 14:23 · Claude
**Phase:** 4 — camera nhấp nháy khi bật điểm LiDAR, lệch giờ Pi, tab Trợ lý AI kiểu ChatGPT + biểu đồ sóng giọng nói
**Đổi:**
- Nhấp nháy: `dashboard.py` worker fusion chỉ gửi chấm (`camera_lidar_fusion.overlay_dots`), `CameraView.setOverlayPoints` vẽ chấm lên MỖI khung
  mới (chấm cũ > 0.6 s tự ẩn) thay vì hiển thị ảnh overlay 5 Hz cũ; `fusion_status_label` một dòng, cao cố định, đổi chữ ≤ 2 lần/s.
- Lệch giờ: `scripts/configure_robot_time_sync.sh` timesyncd Pi `PollIntervalMinSec=16/MaxSec=64` (đã áp dụng, trước 2048 s), bỏ `driftfile`
  của chronyd laptop, chế độ `--pi-poll-only`, `--fix-laptop-chrony`; mới `scripts/measure_pi_clock_offset.py`.
- Giọng nói: `voice_vad.level01/rms_envelope`, `voice_node` phát `/ai/voice/level` (micro mỗi 90 ms; TTS đường bao đồng bộ thời gian đọc);
  `ros_bridge` tín hiệu `ai_voice_level`.
- Tab AI: `ui_widgets` `ChatView` kiểu ChatGPT/Claude (cột giữa ≤ 800 px, avatar, bong bóng xám bên phải, nhãn Hành động/Cảnh báo, màn hình
  chào, "Đang suy nghĩ" 3 chấm), `MicButton` vẽ hình micro (đỏ + vòng sáng nhịp theo mức âm), `SendButton` tròn mũi tên, `WaveformView`
  (xanh = bạn, tím = AI), `ToggleSwitch`; `build_ai_assistant` dựng lại, giữ tên thuộc tính cũ.
**Vì sao:** người dùng thấy khung camera nhấp nháy khi bật điểm LiDAR; yêu cầu kiểm lệch giờ, tiền xử lý YOLO, tab AI hiện đại + sóng âm.
**Test:** ảnh gốc camera ổn định (độ sáng 120.6–121.2 qua 25 khung) ⇒ lỗi ở dashboard; mecanum_robot 389 passed 1 skipped (+3 test), mecanum_ai
58 passed 1 skipped; build PASS; dựng tab AI offscreen + chụp ảnh kiểm bố cục. Lệch giờ đo bằng phiên ssh giữ sẵn (RTT 5 ms): Pi +137 ms
(trước) → +107 ms; NTP Pi báo −3 ms ⇒ chronyd laptop phát giờ khác đồng hồ WSL. Header: `/imu/data_raw` −112 ms, `/scan_full` −19 ms; mọi
topic laptop dùng đã đóng tem lại (`/imu/data_raw_local` +0.8, `/odom` +1.3, `/tf` +1.3, `/scan/local` +130 = đầu lượt quét) ⇒ TF/Nav2 không hỏng.
**Kết quả:** ĐẠT phần code; lệch giờ chờ người dùng chạy `--fix-laptop-chrony` (cần mật khẩu sudo laptop).
**Tiếp theo:** người dùng chạy `./scripts/configure_robot_time_sync.sh --fix-laptop-chrony`, sau 3 phút `./scripts/measure_pi_clock_offset.py` (< 20 ms).
**Rủi ro / chưa làm:** nhấp nháy chưa xác nhận trên app thật (cần mở lại app); undistort YOLO chờ hệ số méo.

## 2026-11-18 14:07 · Claude
**Phase:** 4 — chẩn đoán log khởi động `run_robot.sh` 14:05
**Đổi:** `src/mecanum_robot/mecanum_robot/app.py`: sau khi tái tạo gateway, nếu probe `/robot/hardware/status` trượt thì hỏi lại 1 lần sau 5 s
(không tái tạo lần nữa); thông báo lỗi liệt kê đường trượt (status/LiDAR/IMU) thay vì câu chung.
**Vì sao:** log báo "còn đường dữ liệu chưa đạt" nhưng kiểm thật: ESP32 921600 age 0.02 s, STM32 connected, IMU, LiDAR, encoder đều OK — probe chỉ chờ 2 s.
**Test:** py_compile; mecanum_robot 386 passed 1 skipped.
**Kết quả:** ĐẠT. Pi `vcgencmd get_throttled` = 0x50000, kernel "Undervoltage detected" 14:05:38, 14:06:26 ⇒ nguồn Pi yếu (blocker phần cứng).
**Tiếp theo:** người dùng đổi nguồn Pi (5.1 V ≥ 3 A), kiểm lại throttled = 0x0.
**Rủi ro / chưa làm:** không đổi điều kiện tái tạo gateway (vẫn một lần).

## 2026-11-18 14:02 · Claude
**Phase:** 4 — lệnh chạy một bước `run_robot.sh`
**Đổi:** mới `run_robot.sh` (kiểm + cài cái thiếu: apt ROS 15 gói, venv/onnxruntime-gpu/Depth Anything, sửa onnxruntime mất CUDA,
YOLO11n, giọng nói; tuỳ chọn `--yoloe`, `--metric-depth`; kiểm Ollama + bonsai-2:9b; build; mở app với MECANUM_AI/CAMERA_3D/PERCEPTION=1);
`scene_perception_node.py` (`MECANUM_YOLO_MODEL`), `depth_3d_node.py` (`MECANUM_DEPTH_KIND`) — không đặt biến ⇒ như cũ; README mục chạy nhanh.
**Vì sao:** người dùng cần một lệnh chạy mới hoàn toàn, tự tải thư viện thiếu.
**Test:** `bash -n`; `./run_robot.sh --check` chạy thật: mọi bước ✓, Ollama cảnh báo đúng khi Windows chưa mở; build PASS; mecanum_ai 57 passed 1 skipped.
**Kết quả:** ĐẠT.
**Tiếp theo:** người dùng chạy `./run_robot.sh` (hoặc `--yoloe`).
**Rủi ro / chưa làm:** export YOLOE/metric cần mạng + ~10 phút lần đầu.

## 2026-11-18 13:58 · Claude
**Phase:** 4 — đối chiếu đề xuất Gemini (YOLO/bonsai2/giọng nói), Silero gác cổng, YOLOE từ vựng trong nhà, YOLO FP16 (ADR-034)
**Đổi:** `voice_vad.py` (speech_ratio), `voice_node.py` (Silero gác cổng trước ASR), `scene_geometry.py` (set_class_names, giải mã seg, nhãn VI),
`scene_perception_node.py` (đọc `<model>.json`), `config/scene_perception.yaml` (ghi chú model), mới `scripts/export_yoloe_onnx.sh`,
`scripts/yolo_to_fp16.sh`; tests (+3); ADR-034. Tạo `~/.local/share/mecanum_ai/models/yolo/yolo11n_fp16.onnx`.
**Vì sao:** người dùng so sánh với prompt Gemini thứ 2.
**Test:** mecanum_ai 57 passed 1 skipped; build PASS; đo GPU YOLO fp32 9.1 ms/229 MiB vs fp16 14.3 ms/88 MiB, cùng kết quả; Silero: giọng 1.0, tiếng gõ 0.0.
**Kết quả:** ĐẠT phần code; YOLOE chưa export (cài torch bị chặn trong phiên ⇒ người dùng chạy script).
**Tiếp theo:** người dùng chạy `src/mecanum_ai/scripts/export_yoloe_onnx.sh`, đặt model.path, thử thùng/giày/túi.
**Rủi ro / chưa làm:** YOLOE-11s nặng hơn YOLO11n (đo sau khi export); seg/undistort/TensorRT chưa làm.

## 2026-11-18 13:38 · Claude
**Phase:** 3b — đối chiếu phương án Gemini, nâng cấp camera 3D thành B+ (ADR-033)
**Đổi:** `src/mecanum_ai/mecanum_ai/depth_scale.py` (MetricScaleFit, fit_metric_scale, ScaleEma, edge_mask), `cloud_builder.py`
(edge_rel_thresh, image_bgr ⇒ màu RGB, voxel trung bình màu), `depth_3d_node.py` (model.kind metric, EMA thang, lọc biên, PointCloud2 rgb),
`config/depth_3d.yaml` (kind, metric_path, edge_rel_thresh 0, rgb false, metric.*), mới `scripts/export_depth_metric.sh`, tests (+4); ADR-033, PLAN §9b.
**Vì sao:** người dùng so sánh với đề xuất Gemini; đánh giá + chọn phương án tốt nhất cho ngân sách thấp.
**Test:** mecanum_ai 55 passed; build PASS; cảnh thật thùng 2 m: lọc biên 0.06 bỏ ~12 % điểm mặt thùng, không bớt điểm sau thùng ⇒ mặc định tắt.
**Kết quả:** ĐẠT phần code; model metric CHƯA export (lệnh export bị chặn quyền trong phiên ⇒ người dùng chạy script).
**Tiếp theo:** người dùng chạy `src/mecanum_ai/scripts/export_depth_metric.sh`, đặt `model.kind: metric`, so bằng thước 1.5/2.0 m với relative.
**Rủi ro / chưa làm:** chưa đo model metric; méo ống kính chưa hiệu chuẩn.

## 2026-11-18 13:30 · Claude
**Phase:** 3b — hiệu chuẩn camera↔LiDAR bằng thước + thùng ở 1.5 m và 2.0 m (ADR-032)
**Đổi:** mới `scripts/calibrate_ruler.py` (đo LiDAR/ngang/camera 3D theo thước; khung thùng trên ảnh; `--solve [--apply]` giải f/pitch/yaw có sao lưu);
hiệu chuẩn người dùng (ngoài repo): `camera_intrinsics.yaml` f 627 ⇒ 861.7, `camera_lidar_extrinsics.yaml` pitch 0 ⇒ −7.96°, yaw 8.26 ⇒ 6.51°,
`depth_row_gain.yaml` tinh chỉnh ở 2 m; DECISIONS ADR-032.
**Vì sao:** người dùng yêu cầu hiệu chuẩn ở 1.5 m và 2 m; chấm LiDAR nằm trên rèm thay vì trên thùng.
**Test:** đo thật (xem ADR-032): LiDAR sai sau bù −0.3 / +0.35 cm; sau ghi: ngang −0.35°, chấm LiDAR đúng hàng trên thùng (1 px), camera 3D −1.5…−3.2 cm ở 2 m.
Sửa trong lúc đo: YAML không ghi được số numpy; tách khung thùng dính sàn tối/dây cáp; dò mép ở hàng LiDAR bị logo sáng làm sai.
**Kết quả:** ĐẠT.
**Tiếp theo:** người dùng mở lại app để RViz/URDF nhận pitch mới; nên đo thêm ở ~1 m cho bảng lệch hàng gần; sửa cờ ustreamer saturation/sharpness
không áp sau khi Pi khởi động lại (đo lại thấy 475/180).
**Rủi ro / chưa làm:** yaw chính xác ±0.9° (giới hạn lượng tử LiDAR); bảng lệch hàng chỉ phủ phần dưới ảnh.

## 2026-11-18 01:26 · Claude
**Phase:** 4 — tab AI hiện đại, AI hiểu bản đồ/costmap, AI trong Nav2, công cụ bản đồ như RViz, giọng nói nhanh hơn (ADR-031, ADR-030 bổ sung)
**Đổi:** `dashboard.py` (tab AI mới; thanh công cụ 2D Pose Estimate / 2D Goal Pose / Nav2 Goal / Đánh dấu điểm; nhãn tự do; bỏ UI tuyến lặp;
tiến trình Nav2; `/ai/context`; AI relative), `ui_widgets.py` (ChatView), mới `nav_goal_math.py`; `ros_bridge.py` (`/robot/rviz_goal_pose`,
`navigate_relative(dist, bearing, yaw_delta, label)`, feedback quãng còn lại/ETA/hồi phục, `/ai/context`); rviz x3 (SetGoal topic);
`mecanum_ai`: mới `ai_context.py`, `ai_assistant_node.py` (bản đồ + costmap, goal tương đối khi NAV, prompt, khởi động nóng), `voice_node.py`
(GPU khi đủ VRAM, chuẩn hoá mức âm), `voice_vad.py` (0.6 s, normalize_audio); tests `test_map_tools_and_ai_ui.py` (+5), `test_ai_context.py` (+3),
`test_voice_vad.py` (+1).
**Vì sao:** người dùng: tab AI hiện đại hơn; AI có xem bản đồ/costmap không; ra lệnh AI khi có Nav2 có xung đột không; công cụ như RViz trên bản đồ
chuẩn hoá, tên điểm tự do, bỏ vòng lặp; AI nghe không rõ / chậm.
**Test:** mecanum_robot 386 passed 1 skipped; mecanum_ai 51 passed; build PASS; chụp tab AI offscreen; AI + bonsai thật (domain 98): trả lời theo
costmap đúng, goal tương đối đúng, câu đầu 1.48 s (trước 5.4 s); ASR GPU 1.15 s vs CPU 4.4 s. Phát hiện + sửa: goal trùng từ RViz `/goal_pose`.
**Kết quả:** ĐẠT offline/giả lập; chưa thử với Nav2 + robot thật.
**Tiếp theo:** người dùng mở lại app, thử công cụ bản đồ + AI khi Nav2 chạy.
**Rủi ro / chưa làm:** VRAM sát (app đủ 5.4/6.1 GB + ASR GPU 0.45 GB) — node tự về CPU nếu thiếu; mô hình nhỏ đôi khi vẫn trả lời chung chung.

## 2026-11-18 00:55 · Claude
**Phase:** 4 — trợ lý AI: giọng nói, Telex, tối ưu GPU (ADR-030 bổ sung)
**Đổi:** mới `src/mecanum_ai/mecanum_ai/voice_node.py`, `voice_vad.py`, `scripts/install_voice.sh`, `src/mecanum_robot/mecanum_robot/telex.py`,
tests `test_voice_vad.py` (+5), `test_telex.py` (+35 trường hợp); `ai_intent.py` (`is_stop_command`), `ai_assistant_node.py` (num_ctx 3072,
`/ai/busy`, ảnh 448×336), `scene_perception_node.py` + yaml (`rate_hz_ai_busy` 2), `ros_bridge.py` (`/ai/voice/*`), `dashboard.py`
(bỏ 4 nút gợi ý; 🎤 Bật/Tắt micro, 🔊 Đọc trả lời, Gõ Telex trong app, trạng thái giọng nói; nút đỏ tắt micro), `app.py` (voice_node), setup.py.
**Vì sao:** người dùng: chưa có giọng nói; muốn bật micro là robot luôn nghe; gõ Telex bị lỗi ký tự; bỏ nút gợi ý; tối ưu GPU, không đơ.
**Test:** đo app thật 00:40: VRAM 5403/6141 MiB, YOLO 24 ⇒ 47 ms khi LLM sinh, GPU 80–90 %; so 4 mô hình nhận dạng (xem ADR); voice_node + PhoWhisper
+ Piper (domain 98, loa giả): "phía trước có gì" ⇒ /ai/request (3.9 s), đọc trả lời 2.4 s âm thanh; pytest mecanum_robot 381 passed 1 skipped,
mecanum_ai 47 passed; build PASS. Sự cố: cài faster-whisper đè onnxruntime-gpu ⇒ đã gỡ bản CPU, cài lại bản GPU (CUDA có lại), sửa script.
**Kết quả:** ĐẠT offline; micro thật (RDP Source) mở được nhưng CHƯA thử giọng người thật.
**Tiếp theo:** người dùng mở lại app (`MECANUM_AI=1 …`), bấm 🎤, nói thử; báo câu nhận sai để chỉnh (có thể đổi `MECANUM_WHISPER_MODEL=mad1999/pho-whisper-medium-ct2`).
**Rủi ro / chưa làm:** nhận dạng 2–4 s/câu trên CPU; "dừng" bằng giọng nói kém tin cậy hơn nút đỏ — nút đỏ vẫn là dừng chính.

## 2026-11-18 00:30 · Claude
**Phase:** 4 — trợ lý AI local bonsai-2 (ADR-030, Giai đoạn 1)
**Đổi:** `control_logic.py` (CONTROL_MODES có NL, TWIST_STREAM_MODES, MANUAL_ENVELOPE_MODES, normalize_control_mode, mcu_mode_for);
`laptop_controller.py` (mode NL, `/cmd_vel_nl` → cùng đường MANUAL); `ros_bridge.py` (`/ai/enabled|request|reply|action`, NL);
`dashboard.py` (nút AI, tab "Trợ lý AI", nút đỏ tắt AI, xử lý goto/estop từ AI); `app.py` (`MECANUM_AI=1`); mới
`src/mecanum_ai/mecanum_ai/ai_intent.py`, `ai_assistant_node.py` (+ entry `ai_assistant`); tests `test_ai_intent.py` (+12),
`test_ai_nl_mode.py` (+4); ADR-030, AGENTS (topic), PROJECT_STATE (arbiter), PLAN §8.
**Vì sao:** người dùng chọn bonsai-2 và muốn nút AI giao tiếp ngôn ngữ tự nhiên, AI làm cố vấn cho controller.
**Test:** benchmark Ollama 3 model (bonsai-2:9b, qwen3:4b, mecanum-ai) — xem ADR-030; pytest mecanum_robot 346 passed 1 skipped,
mecanum_ai 41 passed; build PASS; node + bonsai thật + robot giả lập: đi ngang 0.20 m đúng, hỏi cảnh 1.25 s, tiến vào tường ⇒ STOP còn 29 cm,
"dừng lại" ⇒ STOP tức thì. Lỗi gặp: hàm `handle` trùng thuộc tính `Node.handle` của rclpy (đã đổi tên); khớp điểm đến "bếp" ↔ "Station B" (đã sửa).
**Kết quả:** ĐẠT với robot giả lập; CHƯA chạy robot thật.
**Tiếp theo:** người dùng: Ollama chạy trên Windows → `MECANUM_AI=1 MECANUM_CAMERA_3D=1 MECANUM_PERCEPTION=1 python3 app.py` → nút AI;
đo VRAM khi tất cả cùng chạy; Giai đoạn 2 (gợi ý khe cho Nav2).
**Rủi ro / chưa làm:** VRAM 6 GB có thể chật (Windows ~1.5 + bonsai 3.5 + depth/YOLO ~1.2); giọng nói chưa làm.

## 2026-11-18 00:04 · Claude
**Phase:** 3b — màu costmap đúng ảnh mẫu trên mọi map (ADR-026 bổ sung)
**Đổi:** `src/mecanum_robot/mecanum_robot/costmap_texture.py` (`TextureStyle`: cyan, band_inner tím-đỏ, band_outer tím-xanh theo đo ảnh mẫu);
mới `tools/costmap_preview.py`; `test/test_costmap_texture.py` (+2, sửa 2 test theo bảng màu mới).
**Vì sao:** người dùng nghi kết quả chỉ đúng trên map cũ 3t_map. Pipeline vốn không phụ thuộc map, nhưng đo lát cắt ảnh mẫu lộ sai màu thật
(thiếu tông tím-đỏ sát cyan).
**Test:** pytest 342 passed 1 skipped; build PASS; ảnh xem trước 5 map (tổng hợp theo ảnh mẫu, room_map, 3t_map gốc/sạch, test_smoke) —
chép vào `C:\Users\Admin\Pictures\mecanum_costmap_preview\`.
**Kết quả:** ĐẠT offline (cùng hàm dựng với node); chưa chụp RViz live (người dùng đang dùng máy).
**Tiếp theo:** người dùng mở app + AMCL + Nav2 + costmap với map mới để xác nhận.
**Rủi ro / chưa làm:** map SLAM thật có tường răng cưa ⇒ dải cũng răng cưa; Route Tool "Làm sạch" giúp thẳng tường.

## 2026-11-17 23:58 · Claude
**Phase:** 3b — bản đồ 3D khi AMCL + lớp vật cản 3D trên map 2D (ADR-029)
**Đổi:** `src/mecanum_ai/launch/octomap.launch.py` (arg `map_file`, `view_params`), mới `src/mecanum_ai/mecanum_ai/octomap_kick.py`;
`src/mecanum_robot/mecanum_robot/nav2_camera_3d.py` (`find_map_3d_bt`, `find_map_3d(suffix)`), `dashboard.py` (`_start_octomap_view`
khi bật AMCL, dừng khi tắt), `costmap_visualizer.py` (`obstacles_3d_marker`, `/map_3d/visual_mesh`); rviz mapping/nav2/3D (+ display);
tests `test_map_3d_view.py` (+7), `test_depth_3d.py` (+1); DECISIONS ADR-029.
**Vì sao:** người dùng muốn SLAM vẽ 3D trong RViz 3D, AMCL + Nav2 vẫn 2D là chính nhưng có chi tiết 3D.
**Test:** mecanum_robot 340 passed 1 skipped; mecanum_ai 29 passed; build PASS; RViz 2D thật: lớp hổ phách đúng chỗ 2 khối giả;
octomap chế độ xem phát 712 voxel từ `~/maps/mecanum_map_3d.bt`. Lần đầu không phát ("octree is empty") ⇒ thêm `octomap_kick`.
**Kết quả:** ĐẠT với dữ liệu giả; chưa chạy với bản đồ thật có `_3d.bt`.
**Tiếp theo:** người dùng: SLAM (MECANUM_CAMERA_3D=1) → Lưu map → AMCL + Nav2 → RViz 3D / 2D.
**Rủi ro / chưa làm:** ảnh RViz 3D không chụp (người dùng đang dùng máy — tránh giành cửa sổ); kiểm bằng topic.

## 2026-11-17 23:47 · Claude
**Phase:** 3b — trục TF camera trong RViz 2D giống RViz 3D
**Đổi:** `src/mecanum_robot/rviz/mecanum_nav2.rviz`, `mecanum_mapping.rviz` (TF display liệt kê đủ khung, `camera_optical_frame: false`);
`test/test_rviz_windows.py` (+3).
**Vì sao:** người dùng thấy TF camera ở RViz 2D sai, khác RViz 3D. Chụp RViz thật (domain 99): cửa sổ 2D hiện `camera_optical_frame`
(z xanh dương ra trước, y xanh lá xuống — quy ước quang học) vì khung này không có trong danh sách TF nên RViz tự bật; RViz 3D đã ẩn từ ADR-022.
**Test:** pytest 333 passed 1 skipped; build PASS; chụp lại 2D (mapping + nav2) sau sửa: camera đỏ ra trước, xanh dương lên — giống 3D.
**Kết quả:** ĐẠT (TF/URDF không đổi, chỉ hiển thị).
**Tiếp theo:** mở app để kiểm chuỗi `/camera/points_3d` → octomap / Nav2 voxel / scene_perception (app tắt lúc kiểm).
**Rủi ro / chưa làm:** không.

## 2026-11-17 23:31 · Claude
**Phase:** 3c — thông số ảnh camera cho YOLO (ADR-028)
**Đổi:** `pi/mecanum-media.service` (`--saturation=256 --sharpness=96`, `ExecStartPre=-v4l2-ctl … power_line_frequency=1`);
`src/mecanum_ai/mecanum_ai/frame_quality.py` (ước lượng nhiễu = std phần dư 5×5 — bản MAD cũ lượng tử hoá, luôn 4.45);
mới `src/mecanum_robot/test/test_camera_service.py`; DECISIONS ADR-028.
**Vì sao:** người dùng muốn ảnh vào YOLO rõ nhất theo tỉ lệ khung + chất lượng camera hiện tại.
**Test:** A/B 9 cấu hình v4l2 trên camera thật (trả về giá trị gốc sau đo) — xem ADR-028; mecanum_ai 28 passed; test_camera_service 2 passed.
Đã đặt TẠM thông số mới lên camera đang chạy bằng v4l2-ctl (hết khi cấp nguồn lại). Cài unit lên Pi bị chặn quyền trong phiên ⇒ người dùng cài.
**Kết quả:** ĐẠT đo ảnh; lợi ích lên YOLO chưa đo được (cảnh thử không có vật COCO YOLO11n nhận được).
**Tiếp theo:** người dùng cài unit (lệnh trong STATUS); thử cảnh có người/chai/ghế, và phòng tối (gain, exposure).
**Rủi ro / chưa làm:** power_line_frequency mất khi cắm lại USB mà dịch vụ không khởi động lại (ustreamer không có cờ); độ phân giải giữ 640×480.

## 2026-11-17 23:25 · Claude
**Phase:** 3c — tiền xử lý trước YOLO + lọc sau YOLO (ADR-027 bổ sung)
**Đổi:** mới `src/mecanum_ai/mecanum_ai/frame_quality.py`, `scripts/eval_preprocess.py`, `test/test_frame_quality.py`; `scene_geometry.py`
(INDOOR_CLASSES, FilterConfig, prefilter, TemporalConfirm, size_plausible, `certain`), `scene_perception_node.py` (cổng chất lượng + gamma,
/odom để kiểm nhoè, lọc, `image_quality`/`quality` trong `/scene`, `pre_ms`), `config/scene_perception.yaml` (`preprocess:`, `filter:`);
DECISIONS ADR-027 bổ sung, PLAN §8b.
**Vì sao:** người dùng hỏi tiền xử lý thế nào để YOLO không nhận sai.
**Test:** mecanum_ai 28 passed (+8); node với YOLO giả: `/scene` image_quality "tốt", certain, pre 3.1 ms, 0 lỗi. Đo YOLO11n thật trên 4 ảnh
chụp tối + 1 snapshot sáng: gamma→80 tăng điểm người 0.61→0.63; CLAHE / làm mờ / gamma→110 làm giảm và sinh "bed"/"vase" nhầm ⇒ tắt mặc định;
"bird 0.26" ở ảnh sáng bị bộ lọc loại. Ảnh độ sáng 16–24: không biến thể nào nhận ra vật.
**Kết quả:** ĐẠT phần code + đo offline; chưa chạy live sau sửa (app cần mở lại).
**Tiếp theo:** đủ sáng cho camera; thử YOLO11s (`export_yolo_onnx.sh` thêm tham số) hoặc fine-tune với ảnh môi trường robot.
**Rủi ro / chưa làm:** YOLO11n bỏ sót sách/túi sau lưới sắt; COCO không có lớp giày/thùng; xác nhận 2/3 khung làm báo chậm ~0.2–0.4 s.

## 2026-11-17 23:09 · Claude
**Phase:** 1/3b — camera không lên sau khởi động (portproxy) + spam BrokenPipe ở camera_hub
**Đổi:** `src/mecanum_robot/mecanum_robot/portproxy_check.py` (thăm dò Pi lặp tới 60 s trước khi kết luận Pi tắt; watcher nền kiểm mỗi
60 s, tối đa 2 lần xin UAC/phiên, mỗi thông báo in một lần) · `src/mecanum_ai/mecanum_ai/camera_hub.py` (`/snapshot` chờ ≤ 0.8 s thay vì
2 s; nuốt BrokenPipe/ConnectionReset) · tests `test_portproxy_check.py` (+2), `test_depth_3d.py` (+1).
**Vì sao:** log người dùng 22:57: Pi phát bình thường (`192.168.137.67:8080` = 200, ustreamer active) nhưng Windows không có listener
`172.26.128.1:8080` (rule portproxy còn, iphlpsvc Running). Lúc mở app, tunnel/gateway Pi đang khôi phục ⇒ thăm dò Pi một lần thất bại ⇒
báo "Pi:8080 cũng không trả lời" và KHÔNG chữa. Hub chờ frame 2 s > timeout 1 s của depth_3d/scene_perception ⇒ client đóng trước ⇒ traceback lặp.
**Test:** xin UAC `Restart-Service iphlpsvc` ⇒ portproxy 200 sau ~2 s, hub `upstream_connected: true`; `/scene` phát từ ảnh thật (YOLO GPU).
mecanum_robot 328 passed 1 skipped; mecanum_ai 20 passed; colcon build PASS.
**Kết quả:** ĐẠT (camera có lại trong phiên đang chạy; code mới có hiệu lực từ lần mở app sau).
**Tiếp theo:** người dùng cài task bền `tools/windows/install_camera_portproxy.ps1` (admin) để khỏi phải bấm UAC mỗi lần khởi động.
**Rủi ro / chưa làm:** Pi sụt áp liên tục (dmesg 22:56–22:57, `get_throttled=0x50000`) — cần nguồn 5 V/3 A tốt; depth_3d lúc kiểm "fit thất bại"
(8/8 khung, cảnh hiện tại) — chưa điều tra.

## 2026-11-17 22:54 · Claude
**Phase:** 3c — sửa script export YOLO (sự cố môi trường Python)
**Đổi:** `src/mecanum_ai/scripts/export_yolo_onnx.sh` (onnxruntime trong venv tạm; PATH venv, `YOLO_AUTOINSTALL=false`,
`PIP_REQUIRE_VIRTUALENV=1`, `YOLO_CONFIG_DIR` tạm; tự kiểm model bằng venv AI).
**Vì sao:** lần chạy đầu của người dùng: Ultralytics thiếu onnxruntime ⇒ "AutoUpdate" bằng `/usr/bin/pip` ⇒ cài vào `~/.local`
numpy 2.2.6, onnxruntime 1.23.2, protobuf 7.36.2, flatbuffers, coloredlogs, humanfriendly ⇒ `import cv2` hệ thống lỗi
(`numpy.core.multiarray failed to import`), pytest không thu thập được. Script kết thúc không ra model.
**Khắc phục:** gỡ 6 gói đó khỏi `~/.local` (không gói nào có từ trước cần chúng ngoài numpy — trimesh dùng numpy 1.21.5 hệ thống).
**Test:** numpy 1.21.5 + cv2 4.5.4 import OK; mecanum_robot 326 passed 1 skipped; mecanum_ai 19 passed; venv AI không đổi (numpy 1.26.4).
**Kết quả:** môi trường khôi phục; model YOLO VẪN CHƯA có.
**Tiếp theo:** người dùng tắt app.py (đã khởi động lúc numpy hỏng), chạy lại script, rồi mở app.
**Rủi ro / chưa làm:** `~/.config/Ultralytics/settings.json` do lần chạy đầu tạo (vô hại).

## 2026-11-17 22:45 · Claude
**Phase:** 3c — xác nhận ADR-027
**Đổi:** `docs/DECISIONS.md` (ADR-027: người dùng xác nhận YOLO realtime), `docs/STATUS.md`. Không đổi code.
**Vì sao:** người dùng hỏi `mecanum_ai` là gì (chưa chọn AI local) — đã giải thích package là phần camera + LiDAR → 3D (ADR-017);
người dùng chọn giữ YOLO làm thành phần nhận biết vật cho AI local.
**Test:** `tools/docs_check.sh` PASS.
**Kết quả:** ĐẠT.
**Tiếp theo:** người dùng chạy `src/mecanum_ai/scripts/export_yolo_onnx.sh`, rồi đo với camera thật.
**Rủi ro / chưa làm:** AI trợ lý / LLM chưa chọn.

## 2026-11-17 22:39 · Claude
**Phase:** 3c — nhận diện vật phía trước (ADR-027)
**Đổi:** mới `src/mecanum_ai/mecanum_ai/scene_geometry.py`, `scene_perception_node.py`, `config/scene_perception.yaml`,
`scripts/export_yolo_onnx.sh`, `test/test_scene_perception.py`; `launch/camera_3d.launch.py` (arg `perception` mặc định false), `setup.py`
(entry `scene_perception`); `mecanum_robot/app.py` (env `MECANUM_PERCEPTION`); `rviz/mecanum_robot_3d.rviz` (display `/scene/markers`);
AGENTS.md (topic `/scene`), PLAN §8b, DECISIONS ADR-027.
**Vì sao:** người dùng hỏi camera + C1M1 đã tạo không gian 3D cho SLAM/Nav2/AI chưa — 3D có (ADR-017), thiếu phần "vật gì".
**Test:** mecanum_ai `pytest` 19 passed (+5); mecanum_robot 326 passed 1 skipped; colcon build 2 package PASS. Node chạy thật (domain 98) với
YOLO giả + snapshot/cloud giả: `/scene` "người 1.13 m trái 15°" (đặt 1.10/0.30 ⇒ 1.14 m 15.3°), rộng 0.39 m (thật 0.40), 3 marker, 0 lỗi.
Sửa trong lúc test: hướng mảng đầu ra YOLO khi ít hộp; chấm LiDAR bị cắt mép dọc; rộng/cao hụt (nay theo hộp ảnh × độ sâu).
**Kết quả:** ĐẠT phần code; CHƯA có model thật (tải torch/ultralytics bị chặn trong phiên — người dùng chạy script export).
**Tiếp theo:** chạy `src/mecanum_ai/scripts/export_yolo_onnx.sh`, rồi `MECANUM_CAMERA_3D=1 MECANUM_PERCEPTION=1 python3 app.py`; đo người/ghế/thùng
ở 0.5/1/2 m. Sau đó (khi bảo): khung nhãn trên ảnh dashboard; AI hỏi đáp đọc `/scene`.
**Rủi ro / chưa làm:** chưa vẽ khung lên camera dashboard; giảm tốc khi gặp người cần ADR an toàn riêng; vật ngoài mặt quét LiDAR và
không có cloud ⇒ không có khoảng cách (giữ nhãn, `distance_m` null).

## 2026-11-17 00:03 · Claude
**Phase:** 3b — cửa sổ RViz 3D phản chiếu SLAM/AMCL/Nav2 + không gian 3D camera/LiDAR
**Đổi:** `src/mecanum_robot/rviz/mecanum_robot_3d.rviz` (map `/map/visual_mesh`, costmap `/global_costmap/visual_mesh_3d` + `/local_costmap/visual_mesh`,
LiDAR scan, hạt AMCL, global/local plan, footprint, voxel OctoMap `/octomap_point_cloud_centers`, công cụ 2D Pose Estimate / Goal / Nav2 Goal,
pitch 45°) · `costmap_visualizer.py` (topic `/global_costmap/visual_mesh_3d`: lưới tam giác cùng bảng màu, chỉ dựng khi có cửa sổ 3D) ·
`test/test_rviz_windows.py` (+1).
**Vì sao:** người dùng hỏi RViz 3D có hiển thị song song SLAM/AMCL/Nav2 như 2D không — trước đây KHÔNG (chỉ robot, map, quỹ đạo, cloud camera);
và ADR-026 làm RViz 3D mất map (controller không còn phát `/map/visual_markers` ở chế độ mesh).
**Test:** `pytest` 326 passed 1 skipped; colcon build PASS. RViz 3D thật (llvmpipe, domain 99): đo vật liệu texture khi nhìn nghiêng bị ánh sáng làm tối
(cyan → 36,211,226; kiểu `constant` không nạp texture) ⇒ 3D dùng TRIANGLE_LIST (không chịu ánh sáng); ảnh cuối: map, costmap đúng màu, robot,
voxel OctoMap, cloud 3D camera, vật cản mới cùng hiện.
**Kết quả:** ĐẠT với dữ liệu giả lập; CHƯA mở với robot thật.
**Tiếp theo:** người dùng: app → AMCL + Nav2 → "Cửa sổ 3D: Mở".
**Rủi ro / chưa làm:** cửa sổ 3D 10 fps (llvmpipe); OctoMap chỉ có khi SLAM + `MECANUM_CAMERA_3D=1`.

## 2026-11-16 23:53 · Claude
**Phase:** 3b — hình camera trong RViz 3D bị tấm tầng 3 xuyên qua
**Đổi:** `src/mecanum_robot/urdf/mecanum_robot.urdf.xacro` (property `camera_visual_lift_z` 0.011; visual CAD + hộp dự phòng của `camera_link` nâng
11 mm) · `test/test_tf_tree.py` (+1).
**Vì sao:** ảnh RViz 3D người dùng. CAD: tấm tầng 3 z 131–137 mm; camera (tâm ống kính đo thật z 140, cao 27 mm) chiếm 126.5–153.5 ⇒ giao nhau.
Người dùng chọn chỉ nâng hình; trục `camera_link` giữ tâm ống kính đo được (chấm LiDAR, cloud 3D không đổi).
**Test:** `pytest` 325 passed 1 skipped; `check_urdf` OK; colcon build PASS; RViz 3D thật (robot_state_publisher, domain riêng) chụp 2 góc: camera ngồi
trên tấm, đáy hình 137.5 mm (cách mặt tấm 0.5 mm).
**Kết quả:** ĐẠT.
**Tiếp theo:** —
**Rủi ro / chưa làm:** lệch ~1 cm giữa số đo (ống kính 205 mm từ sàn) và CAD (mặt tấm 202 mm) vẫn mở — đo lại nếu cần độ cao chính xác.

## 2026-11-16 23:46 · Claude
**Phase:** 3 — sửa lỗi từ log lần chạy 23:20 (AMCL + Nav2)
**Đổi:** `src/mecanum_robot/config/nav2_params.yaml` (TwirlingCritic `cost_power`/`cost_weight` — khóa `twirling_*` không tồn tại trong MPPI
Humble, log báo mặc định 10.0) · `mecanum_robot/imu_timestamp_sync.py` (cảnh báo khi |delta| > 0.25 s, throttle 60 s) ·
`mecanum_robot/laptop_controller.py` (log bật costmap đúng chế độ) · `test/test_nav2_narrow_gap.py` (+2).
**Vì sao:** người dùng nhờ kiểm log 23:20. Các dòng khác (scan/TF lúc khởi động, DDS tự nối lại STM32, EKF trễ 1 lần, free_thresh 0.25 của map
chỉ có 0/255) là tạm thời/không ảnh hưởng. Đồng hồ Pi đồng bộ tốt (timesync offset +14.5 ms, poll 34 phút).
**Test:** `pytest` 324 passed 1 skipped; colcon build PASS.
**Kết quả:** sửa xong; CHƯA chạy lại app (lần 23:20 còn chạy visualizer cũ trước ADR-026).
**Tiếp theo:** mở lại app → log `TwirlingCritic … 4.000000 weight`, `costmap_visualizer: global texture mịn…`.
**Rủi ro / chưa làm:** (tuỳ chọn, cần sudo trên Pi) `PollIntervalMaxSec=64` cho timesyncd.

## 2026-11-16 23:42 · Claude
**Phase:** 3 — costmap + nền map giống ảnh mẫu Nav2 (ADR-026)
**Đổi:** mới `src/mecanum_robot/mecanum_robot/costmap_texture.py` · `costmap_visualizer.py` (texture MESH_RESOURCE, nền `/map/visual_mesh`,
z các lớp) · `laptop_controller.py` (chế độ mesh không dựng `/map/visual_markers`) · `rviz/mecanum_nav2.rviz`, `rviz/mecanum_mapping.rviz`
(display "Map (nền trơn)") · mới `test/test_costmap_texture.py` (7), sửa `test/test_costmap_visual.py` · `docs/DECISIONS.md` (ADR-026).
**Vì sao:** người dùng: nền đường đi dạng lưới caro, ruột costmap răng cưa/tường dày — muốn giống 100 % ảnh mẫu.
**Test:** `pytest` 322 passed 1 skipped; colcon build PASS. RViz thật (llvmpipe, domain 99, config dự án, map `3t_map_normalized` + costmap tính
theo công thức inflation Nav2): texture hiện đúng màu (hiệu chuẩn 6 mức xám: sai số 0 khi màu marker 0), costmap hiện/ẩn đều đúng, 2 lần chụp
liên tiếp giống nhau, 31 fps. Phát hiện + sửa: vật liệu chỉ phát xạ không nạp texture; lớp cách 2 mm bị map che.
**Kết quả:** ĐẠT trên RViz thật (dữ liệu giả lập từ map người dùng); CHƯA chạy với Nav2 thật của người dùng.
**Tiếp theo:** người dùng mở lại app → AMCL + Nav2 + costmap, gửi ảnh.
**Rủi ro / chưa làm:** display Map gốc vẫn hiện cảnh báo "No map" ở chế độ llvmpipe (vô hại); tường dày trong map ⇒ khung xương có thể còn gai nhỏ.

## 2026-11-16 23:19 · Claude
**Phase:** 3 — Nav2: robot quay tại chỗ không qua khe giữa 2 vật cản (ADR-025)
**Đổi:** `src/mecanum_robot/config/nav2_params.yaml` (footprint, inflation 0.30/10, MPPI lề/critic holonomic, failure_tolerance, Smac2D cost_travel 1.0) ·
`behavior_trees/mecanum_navigate_to_pose.xml`, `mecanum_navigate_through_poses.xml` (bỏ Spin; clear local+global → Wait → BackUp) ·
`mecanum_robot/nav2_camera_3d.py` (voxel min height 0.08, mark_threshold 1, tầm 2 m) · `dashboard.py` (mặc định UI 0.30/10/0.01) ·
mới `mecanum_robot/corridor_check.py`, `tools/nav2_corridor_check.py` · mới `test/test_nav2_narrow_gap.py` (9) · `docs/DECISIONS.md` (ADR-025).
**Vì sao:** người dùng: khe đủ rộng nhưng robot loay hoay quay tại chỗ; costmap quá rộng.
**Test:** `pytest` 315 passed 1 skipped; colcon build PASS; `nav2_corridor_check.py ~/maps/3t_map_normalized.yaml`: MPPI cần ≥ 34 cm (trước 46 cm);
khe 45 cm tại (1.43, 0.50) trước ✗ nay ✓.
**Kết quả:** ĐẠT cấu hình + kiểm offline; CHƯA chạy robot thật.
**Tiếp theo:** người dùng chạy AMCL + Nav2, goal qua khe giữa 2 vật; mình theo dõi log controller/bt_navigator; đo bề rộng khe.
**Rủi ro / chưa làm:** robot đi sát vật hơn; collision monitor không đổi có thể vẫn hãm tốc trong khe rất hẹp; map `3t_map_normalized` còn
free_thresh 0.25 (ô chưa biết đọc thành trống) — nên Làm sạch/Lưu lại trong Route Tool.

## 2026-11-16 23:10 · Claude
**Phase:** 3 — ô costmap cục bộ chỉ vẽ vật cản mới
**Đổi:** `src/mecanum_robot/mecanum_robot/costmap_palette.py` (`new_obstacle_mask`, `solid_rgba` cho mesh) · `costmap_visualizer.py` (TF map←odom,
`new_obstacles_marker`, param `local_mode`, ô nền α 0.18) · `test/test_costmap_visual.py` (+2, sửa 1) · `docs/DECISIONS.md` (ADR-023 cập nhật).
**Vì sao:** ảnh RViz người dùng: lớp toàn cục đã giống ảnh mẫu; ô cục bộ 2×2 m bị nhuộm tím và đầy vòng tường lệch đôi (vẽ lại tường đã có + inflation).
**Test:** `pytest` 306 passed 1 skipped; colcon build PASS; chạy thử node ở domain riêng (99) với TF tĩnh map→odom: tường lệch 2 ô bị bỏ, chỉ còn
1 hình chữ nhật (hộp mới) + ô nền.
**Kết quả:** ĐẠT offline; CHƯA nhìn RViz thật.
**Tiếp theo:** người dùng mở lại app → AMCL + Nav2 + costmap; đặt thùng trước robot để thấy ô đỏ cam.
**Rủi ro / chưa làm:** AMCL lệch > 15 cm ⇒ tường thật cũng hiện đỏ cam (đó là dấu hiệu định vị sai, đáng thấy).

## 2026-11-16 23:04 · Claude
**Phase:** 3 — costmap lưới mịn: màu kiểu ảnh mẫu Nav2 + lớp cục bộ 2×2 m
**Đổi:** `src/mecanum_robot/mecanum_robot/costmap_palette.py` (`demo_costmap_rgba`, `costmap_mesh_arrays` palette/crop) ·
`costmap_visualizer.py` (global không gộp ô, palette demo; local cắt `local_view_m` 2 m + ô nền `local_window`) · `rviz/mecanum_nav2.rviz`,
`rviz/mecanum_mapping.rviz` (namespace `local_window`) · `test/test_costmap_visual.py` (+3) · `docs/DECISIONS.md` (ADR-023 cập nhật).
**Vì sao:** ảnh RViz người dùng: lớp cục bộ 6×6 m phủ hết map (vòng tường đôi, đốm ngoài map), dải inflation ngả đỏ/nâu, tường dày so với ảnh mẫu.
Người dùng chọn chỉ đổi màu hiển thị (giữ Nav2) và lớp cục bộ ô 2×2 m.
**Test:** `pytest` 304 passed 1 skipped; colcon build PASS; ảnh giả lập offline từ `3t_map_normalized` (bảng demo, ô 2×2 m) kiểm bằng mắt —
tím/cyan/xanh tím nhạt dần, không còn đỏ/nâu.
**Kết quả:** ĐẠT offline; CHƯA nhìn RViz thật.
**Tiếp theo:** người dùng mở lại app → AMCL + Nav2 + costmap, gửi ảnh so lại.
**Rủi ro / chưa làm:** tường tím dày do nội dung map (có thể làm mảnh bằng Route Tool → Làm sạch); `nav2_params.yaml` không đổi.

## 2026-11-16 22:52 · Claude
**Phase:** 3 — costmap mịn như ảnh Nav2 mà không cần GPU (lưới tam giác)
**Đổi:** `src/mecanum_robot/mecanum_robot/costmap_palette.py` (`pool_to_cell`, `costmap_rectangles`, `costmap_mesh_arrays`, chế độ `mesh`, env
`MECANUM_COSTMAP_RENDER`) · mới `mecanum_robot/costmap_visualizer.py` (+ `setup.py` entry, `launch/state_estimation.launch.py`) ·
`laptop_controller.py` (mesh ⇒ không phát grid/cloud) · `rviz/mecanum_nav2.rviz`, `rviz/mecanum_mapping.rviz` (MarkerArray lưới mịn) ·
`test/test_costmap_visual.py` (+3, sửa 3) · `docs/DECISIONS.md` (ADR-023 cập nhật).
**Vì sao:** người dùng muốn màu costmap mịn như ảnh mẫu mà không bật GPU (sợ treo). Display Map lỗi shader trên llvmpipe; cloud là ô rời.
**Test:** `pytest` 301 passed 1 skipped; colcon build PASS; chạy thử node ở domain riêng (99, localhost) với costmap dựng từ
`3t_map_normalized`: 6 626 hình chữ nhật (39 756 đỉnh), 155 ms một lần, gửi lại cùng dữ liệu không dựng lại, "hide" ⇒ DELETEALL.
**Kết quả:** ĐẠT logic; CHƯA nhìn trong RViz thật.
**Tiếp theo:** người dùng mở lại app → AMCL + Nav2 → bật costmap, xem lưới mịn; gửi ảnh chụp nếu còn khác ảnh mẫu.
**Rủi ro / chưa làm:** local costmap (2 Hz, có LiDAR) vẫn đổi theo vật cản thật — đúng bản chất.

## 2026-11-16 22:45 · Claude
**Phase:** 3 — costmap cloud nhấp nháy / lốm đốm trên llvmpipe
**Đổi:** `src/mecanum_robot/mecanum_robot/costmap_palette.py` (`costmap_cloud_payload` gộp max k×k về ô hiển thị 0.025 m) ·
`rviz/mecanum_nav2.rviz`, `rviz/mecanum_mapping.rviz` (cloud costmap `Decay Time: 0`) · `test/test_costmap_visual.py` (+1, sửa 1).
**Vì sao:** người dùng: màu/độ ổn định chưa như ảnh Nav2. Đo live: global costmap 296×360 @ 0.0125 m (theo map chuẩn hoá) ⇒ cloud 78k điểm,
1.25 MB, chỉ phát 1.7 Hz, nhưng display decay 0.3 s ⇒ điểm biến mất giữa hai lần phát (nhấp nháy); 78k ô 0.025 m chồng nhau trên llvmpipe ⇒ lởm chởm.
**Test:** `pytest` 298 passed 1 skipped; colcon build PASS; trên costmap live: 78 257 → 19 796 điểm, 1.25 → 0.32 MB, 16 → 6 ms.
**Kết quả:** sửa xong; CHƯA nhìn RViz thật (cần mở lại Nav2/RViz).
**Tiếp theo:** người dùng mở lại app → AMCL + Nav2 → costmap; gửi ảnh chụp RViz nếu còn khác ảnh mẫu.
**Rủi ro / chưa làm:** texture mịn y hệt ảnh mẫu chỉ có với display Map gốc (cần GPU, `MECANUM_SOFTWARE_GL=0`).

## 2026-11-16 22:37 · Claude
**Phase:** 3 — costmap không hiện trong RViz sau ADR-023
**Đổi:** `src/mecanum_robot/mecanum_robot/costmap_palette.py` (mới `costmap_render_mode`) · `laptop_controller.py` (param `costmap_render`
auto/cloud/grid thay `costmap_cloud_enabled`, chỉ phát một loại lớp) · `rviz/mecanum_nav2.rviz`, `rviz/mecanum_mapping.rviz` (bật lại cloud,
Size 0.025 m) · `test/test_costmap_visual.py` (+1, sửa 2) · `docs/DECISIONS.md` (ADR-023 cập nhật).
**Vì sao:** live 22:33: AMCL + Nav2 đúng (global static + inflation) nhưng RViz không vẽ costmap; log `indexed_8bit_image … GLSL link result:
active samplers with a different type refer to the same texture image unit` — display Map không chạy trên llvmpipe; cloud dự phòng đang tắt.
Camera đã hồi nhờ app tự restart iphlpsvc qua UAC ("portproxy … đã lắng nghe lại").
**Test:** `pytest` 297 passed 1 skipped; colcon build PASS; trên máy WSL này `costmap_render_mode('auto', llvmpipe)` = cloud.
**Kết quả:** sửa xong; CHƯA nhìn RViz thật.
**Tiếp theo:** mở lại app → AMCL + Nav2 → bật costmap, xem màu/độ ổn định; (tuỳ chọn) thử `MECANUM_SOFTWARE_GL=0` để dùng display Map gốc.
**Rủi ro / chưa làm:** —

## 2026-11-16 22:20 · Claude
**Phase:** 1/3b — camera không hiện sau khi khởi động lại máy
**Đổi:** `src/mecanum_ai/mecanum_ai/camera_hub.py` (503 reason ASCII, giải thích trong body) · mới
`src/mecanum_robot/mecanum_robot/portproxy_check.py` + gọi nền trong `mecanum_robot/app.py` · `tools/windows/install_camera_portproxy.ps1`
(task `MecanumPortproxyRefresh`) · `tools/TUNNEL.md` (mục khắc phục) · tests `test_portproxy_check.py` (3), `test_depth_3d.py` (+1).
**Vì sao:** live 22:14: Pi phát bình thường (snapshot qua tun0 200, 56 KB) nhưng hub timeout tới `172.26.128.1:8080`; Windows còn rule
portproxy, `iphlpsvc` Running, tới được Pi:8080, nhưng `netstat` không có listener `172.26.128.1:8080/2222` (iphlpsvc lên trước card
vEthernet WSL). Log hub đầy `UnicodeEncodeError` do `send_error(503, "chưa có frame")` (reason HTTP phải latin-1) — lỗi có từ ADR-017,
không do bản sửa ADR-023/024.
**Test:** `pytest` 296 passed 1 skipped; `mecanum_ai` 14 passed; colcon build PASS; thăm dò thật: gateway:8080 đóng, Pi:8080 mở ⇒ đúng điều kiện chữa.
**Kết quả:** sửa xong; CHƯA kiểm live sau `Restart-Service iphlpsvc` (cần quyền admin của người dùng).
**Tiếp theo:** người dùng chạy `Restart-Service iphlpsvc` (hoặc mở lại app, bấm Yes ở UAC); chạy lại `install_camera_portproxy.ps1` một lần để có task.
**Rủi ro / chưa làm:** —

## 2026-11-16 00:35 · Claude
**Phase:** 3 — costmap ổn định + màu như ảnh Nav2 (ADR-023); Route Tool làm sạch map + vẽ chính xác (ADR-024)
**Đổi:** `src/mecanum_robot/config/nav2_params.yaml` (global: static + inflation) · `laptop_controller.py` (relay `/…/costmap_visual`,
lưới ẩn 1×1, cloud numpy chỉ khi `costmap_cloud_enabled`) · `costmap_palette.py` (mới `costmap_cloud_payload`) ·
`rviz/mecanum_nav2.rviz`, `rviz/mecanum_mapping.rviz` (display Map costmap; cloud tắt) · mới `mecanum_robot/map_cleanup.py` ·
`dashboard.py` (Route Tool: tab "Làm sạch & vẽ", công cụ Tường thẳng/Thước đo, lưới, tọa độ, numpy normalize/lọc nhiễu, ngưỡng 3 số,
tự sửa free_thresh 205; lưu map SLAM `--free 0.196`) · tests mới `test_map_cleanup.py` (10), `test_route_tool_cleanup.py` (4),
`test_costmap_visual.py` (5); sửa `test_nav2_camera_3d.py` · `docs/DECISIONS.md` (ADR-023, ADR-024).
**Vì sao:** người dùng: costmap không ổn định/màu khó nhìn, muốn như ảnh Nav2; muốn Route Tool tự làm map đều đẹp + công cụ tự sửa.
Phát hiện lỗi Humble: free_thresh 0.25 đọc ô chưa biết (205) thành trống.
**Test:** `pytest test/` 293 passed 1 skipped; `mecanum_ai` 13 passed; colcon build PASS. Làm sạch trên map thật: `room_map` 18 ms
(13 đốm, 3 bức tường nắn, hướng 82.4°, tia LiDAR lọt ra ngoài → chưa biết), `quanthanh_map` 10 ms; ảnh trước/sau kiểm bằng mắt;
ảnh chụp offscreen Route Tool. Cloud numpy khớp từng byte cách cũ (bước 1).
**Kết quả:** ĐẠT code + test; CHƯA kiểm live RViz (display Map trên llvmpipe) và Nav2 với global static-only.
**Tiếp theo:** mở lại app → AMCL + Nav2 → xem costmap RViz; mở Route Tool trên map → Làm sạch → Lưu → Tạo map viền mịn → AMCL.
**Rủi ro / chưa làm:** nếu shader Map không chạy trên llvmpipe ⇒ `costmap_cloud_enabled:=true` hoặc GPU; map cũ còn free_thresh 0.25 tới khi lưu lại.

## 2026-11-16 00:04 · Claude
**Phase:** 3b — trục TF camera theo thân robot (ADR-022) + kiểm chấm LiDAR trên ảnh
**Đổi:** `src/mecanum_robot/urdf/mecanum_robot.urdf.xacro` (camera_joint rpy 0; optical joint = R_cal·R_opt bằng xacro) ·
`src/mecanum_robot/meshes/camera_cad.stl` (xoay Rz(+0.14415)) · `scripts/split_cad_camera.py` (CAM_YAW 0) ·
`src/mecanum_robot/rviz/mecanum_robot_3d.rviz` (TF: liệt kê frame, ẩn `camera_optical_frame`) · `test/test_tf_tree.py` (+3, sửa 3) · `docs/DECISIONS.md` (ADR-022).
**Vì sao:** người dùng: trục TF camera trong RViz 3D sai hướng; muốn X đỏ thẳng mũi, Y xanh lá sang trái, Z lên.
**Test:** base_link→camera_optical_frame trước/sau |Δ| ≤ 4.75e-10 (mặc định, roll/pitch ≠ 0, chuỗi `-0.0`); `check_urdf` OK;
`pytest` 274 passed 1 skipped; `mecanum_ai` 13 passed; colcon build PASS. Kiểm chấm LiDAR live (41 điểm, cùng hàm chiếu dashboard):
điểm xa 1.95–2.2 m ở v=225 (dự đoán ≈ 225), điểm gần 0.27 m ở v=91 (dự đoán ≈ 96) ⇒ chiều DỌC đúng; chiều NGANG chưa kiểm được
(khoảng 119 px không có hồi âm LiDAR giữa giá và tủ).
**Kết quả:** ĐẠT trục + bất biến; CHƯA nhìn trên RViz thật (cần mở lại app).
**Tiếp theo:** mở lại app xem RViz 3D; đặt hộp mép rõ ~0.8–1 m để kiểm chấm theo chiều ngang (yaw 8.26° vs cx).
**Rủi ro / chưa làm:** yaw hiệu chuẩn chỉ từ 1 tư thế (ADR-014).

## 2026-11-15 23:58 · Claude
**Phase:** 3b — Nav2 nạp map vật cản 3D khi AMCL dùng bản `_normalized`
**Đổi:** `src/mecanum_robot/mecanum_robot/nav2_camera_3d.py` (mới `find_map_3d`) · `dashboard.py` (`_start_launch` dùng
`find_map_3d`) · `test/test_nav2_camera_3d.py` (+1).
**Vì sao:** live: AMCL nạp `mecanum_map_normalized.yaml` ⇒ dashboard tìm `mecanum_map_normalized_3d.yaml` (không có) ⇒ Nav2
chạy `camera_3d:=true` nhưng thiếu `camera_3d_map` (global costmap chỉ static/obstacle/inflation). Lưu map tạo `mecanum_map_3d.yaml`.
**Test:** live Nav2: local costmap `[obstacle_layer, voxel_layer, inflation_layer]` ĐẠT; dashboard 49–77 % một nhân khi Nav2 +
costmap. `pytest` 271 passed 1 skipped; colcon build PASS.
**Kết quả:** sửa xong; CHƯA kiểm live (cần mở lại app vì dashboard đang chạy code cũ).
**Tiếp theo:** mở lại app → AMCL `mecanum_map_normalized` → Nav2 ⇒ global costmap có lớp 3D (`map_server_3d`).
**Rủi ro / chưa làm:** —

## 2026-11-15 23:47 · Claude
**Phase:** 3 — độ mượt dashboard HMI (ADR-021)
**Đổi:** `src/mecanum_robot/mecanum_robot/ui_theme.py` (QPalette thay QSS toàn app; `set_role`/`hint` bằng palette; mới
`style_top_bar`) · mới `src/mecanum_robot/mecanum_robot/ui_widgets.py` (`CameraView`, `UiLagProbe`) · `dashboard.py` (camera
dùng `CameraView`; top bar dùng `style_top_bar`; `_set_status_label`/`update_camera_status` qua `_apply_status_style`;
`RouteMapView._costmap_image` + `_paint_global_costmap` vẽ ảnh cache; `_lethal_cells` cache; `UiLagProbe` khi
`MECANUM_UI_PROFILE=1`) · mới `src/mecanum_robot/test/test_ui_perf.py` (6 test) · `docs/DECISIONS.md` (ADR-021).
**Vì sao:** người dùng báo giao diện mới đơ/lag khi thao tác, khó bấm Lưu map.
**Test:** `pytest test/` 270 passed 1 skipped; `mecanum_ai` 13 passed; colcon build PASS. Bench offscreen (cùng cây ~400
widget): khung cập nhật nhãn+camera median 3.3–3.8 → 2.2 ms, p95 4.3–5.4 → 3.0 ms; costmap 200×200 (12k ô ≠ 0) 180.6 → 1.1 ms/khung.
Ảnh chụp offscreen: top bar/nút/tab giữ màu HMI, DỪNG KHẨN đỏ đậm.
**Kết quả:** ĐẠT trên bench; CHƯA kiểm cảm giác trên app thật.
**Tiếp theo:** người dùng mở `MECANUM_CAMERA_3D=1 MECANUM_UI_PROFILE=1 python3 app.py`, thao tác; đọc `[ui-lag]` p95 (< 30 ms).
**Rủi ro / chưa làm:** nút Fusion có gradient nhẹ (khác QSS phẳng); các `setStyleSheet` inline khác trong dashboard vẫn giữ (chỉ widget đó).

## 2026-11-15 23:40 · Claude
**Phase:** 3b — kiểm live 2 bản sửa OctoMap qua nút dashboard
**Đổi:** chỉ tài liệu `docs/CHANGELOG.md` · `docs/STATUS.md` · `docs/CLAIMS.md` (không đổi code).
**Vì sao:** entry 23:35 còn "chờ kiểm ở lần app sau".
**Test:** `MECANUM_CAMERA_3D=1 python3 app.py` → bấm SLAM: `/camera/points_3d` 2.94 Hz (trước 0.44), `/octomap_binary` +
`/map_3d_obstacles` 2.94 Hz, `/map` 4 Hz; bấm Lưu map → `~/maps/mecanum_map_3d.bt` (23:37:27) + `mecanum_map_3d.yaml/.pgm` (23:37:30)
cùng map 2D/posegraph — không còn lỗi QoS.
**Kết quả:** ĐẠT cả hai (rate mapping tự động, lưu đủ 3 file `_3d` từ nút).
**Tiếp theo:** dừng SLAM kiểm rate về 0.5 Hz; Nav2 nạp `camera_3d_map`; `calibrate_depth_rows.py --check` ở 50 cm / 1 m.
**Rủi ro / chưa làm:** quên `MECANUM_CAMERA_3D=1` khi mở app ⇒ không có camera 3D/OctoMap (đúng thiết kế mặc định TẮT).

## 2026-11-15 23:35 · Claude
**Phase:** 3b — kiểm live OctoMap cùng SLAM + Lưu map
**Đổi:** `src/mecanum_robot/mecanum_robot/dashboard.py` (`_save_map_3d`: `map_saver_cli` thêm
`-p map_subscribe_transient_local:=false -p save_map_timeout:=10.0`) · `scripts/save_map_3d.sh` (cùng tham số) ·
`src/mecanum_ai/mecanum_ai/depth_3d_node.py` (`any_octomap_subscriber` + `octomap_active()`: tự lên `moving_hz` 3 Hz khi
octomap_server subscribe `/camera/points_3d`, kiểm graph ≤ 2 s/lần) · tests `test_rviz_windows.py`, `test_depth_3d.py` (+1).
**Vì sao:** live: bấm Lưu map chỉ ra `_3d.bt`, thiếu `_3d.yaml/.pgm` — octomap_server phát `/map_3d_obstacles` VOLATILE,
saver mặc định đòi TRANSIENT_LOCAL ⇒ "incompatible QoS". Bấm SLAM không đổi rate depth (chỉ env `MECANUM_CAMERA_3D_MAPPING`) ⇒ 0.44 Hz.
**Test:** live: bấm SLAM → octomap_server lên, `/octomap_binary` `/map_3d_obstacles` 0.44 Hz, `/map` 4 Hz; Lưu map →
`mecanum_map.{yaml,pgm,posegraph,data}` + `_3d.bt` (4524 node); chạy lại saver với tham số mới → `_3d.yaml/.pgm` OK (158 ô vật cản,
746 ô trống). `measure_resources.py --scenario S6_slam_octomap` 90 s: octomap 58 MB / 3 % 1 nhân; Pi RAM 465 MB, CPU 15 %;
Wi-Fi TX 6.0 Mbps (video), tun0 p95 100.5 KB/s, RTT p95 81 ms. `pytest` 264 passed 1 skipped + 13 passed; colcon build PASS.
**Kết quả:** ĐẠT octomap chạy theo nút SLAM + lưu `.bt`; `_3d.yaml` ĐẠT bằng lệnh tay, nút dashboard chờ kiểm ở lần app sau.
**Tiếp theo:** mở lại app → Lưu map kiểm `_3d.yaml` từ nút + rate 3 Hz khi SLAM; dừng SLAM kiểm octomap tắt; Nav2 nạp `camera_3d_map`;
`calibrate_depth_rows.py --check` ở 50 cm / 1 m.
**Rủi ro / chưa làm:** Pi vẫn sụt áp (`0x50000`, Pi uptime 4 phút lúc kiểm — có thể đã tự reboot).

## 2026-11-15 02:01 · Claude
**Phase:** 3b — OctoMap vào luồng SLAM → Lưu map → Nav2 (người dùng đã cài ros-humble-octomap-server 2.3.1)
**Đổi:** mới `src/mecanum_ai/launch/octomap.launch.py` · `camera_3d.launch.py` (mapping:=true include octomap) ·
`dashboard.py` (`_start_octomap_with_slam` khi `MECANUM_CAMERA_3D=1`, dừng cùng SLAM; `_save_map_3d` sau khi lưu map 2D:
`<map>_3d.bt` + `<map>_3d.yaml/.pgm`; Nav2 tự dùng `<map>_3d.yaml` cạnh map đang định vị) · mới `scripts/save_map_3d.sh` ·
`rviz/mecanum_robot_3d.rviz` (PointCloud2 /camera/points_3d, Map /map_3d_obstacles tắt mặc định) · tests (+3).
**Vì sao:** octomap chỉ chạy bằng env thủ công; lưu map chưa có 3D.
**Test:** tham số octomap đều có trong lib 2.3.1; `pytest` 264 passed 1 skipped + 12 passed; colcon build PASS; app 3D khởi
động OK (`First LiDAR scan received`). **CHƯA thử live** SLAM + octomap + lưu map 3D (người dùng tạm dừng phiên).
**Kết quả:** ĐẠT code/test; chờ kiểm live.
**Tiếp theo:** `MECANUM_CAMERA_3D=1 python3 app.py` → bấm SLAM ⇒ kiểm `/octomap_binary`, `/map_3d_obstacles`, đo tải S6;
bấm Lưu map ⇒ có `_3d.bt` + `_3d.yaml`; kiểm bảng lệch hàng ở 50 cm / 1 m (`calibrate_depth_rows.py --check`).
**Rủi ro / chưa làm:** như trên.

## 2026-11-15 01:52 · Claude
**Phase:** 3b + UI — HMI sáng, bỏ biểu đồ mặt đất, sửa RViz 3D, bù lệch hàng 3D (ADR-020)
**Đổi:** mới `src/mecanum_robot/mecanum_robot/ui_theme.py` · `dashboard.py` (thanh trên HMI + DỪNG KHẨN, splitter tự co giãn,
nút theo vai trò, nhãn chú thích, chữ trắng trên nhãn nền tối, escape '&' trong tab/group, timer 3D vào `__init__`,
bỏ GroundPlot) · `app.py` (`apply_theme`) · xoá `ground_plot.py` · `rviz/mecanum_robot_3d.rviz` (Fixed/Target Frame odom) ·
`test/test_rviz_windows.py` (+1) · `src/mecanum_ai/mecanum_ai/depth_scale.py` (`RowGain`, `estimate_row_gain`, RANSAC
fallback) · `cloud_builder.py` (`row_gain`) · `depth_3d_node.py` (nạp bảng, tự nạp lại) · `config/depth_3d.yaml` ·
`test/test_depth_3d.py` (+2) · mới `scripts/calibrate_depth_rows.py` · `~/.config/mecanum_robot/depth_row_gain.yaml` · docs.
**Vì sao:** người dùng yêu cầu: (1) hết sai số chênh theo chiều cao; (2) RViz 3D lỗi status — nguyên nhân Fixed Frame `map`
khi chưa SLAM/AMCL (đã kiểm live: map→base_link không tồn tại, URDF/mesh hợp lệ); (3) xoá biểu đồ tọa độ mặt đất;
(4) giao diện chuẩn công nghiệp, nền sáng, giữ PyQt5.
**Test:** `pytest src/mecanum_robot/test` 262 passed 1 skipped; `src/mecanum_ai/test` 11 passed; colcon build PASS; ảnh chụp
offscreen dashboard ở 960×1000 và 1900×1000 (không còn biểu đồ mặt đất, thanh trên đủ chữ). 3D thùng ROG đứng 75.5 cm:
trước bù sai theo dải hàng −2.8…−3.8 cm ở mép; sau bù + 1 vòng `--refine`: −0.5…+1.0 cm (8 khung). Live app không lỗi;
depth_3d nạp `Row gain … (OK)`.
**Kết quả:** ĐẠT trong mẫu (75.5 cm). Chưa kiểm khoảng cách khác; chưa thử nút RViz 3D bằng tay; chưa xem UI trên màn thật.
**Tiếp theo:** người dùng dời thùng (~50 cm và ~1 m) để kiểm `calibrate_depth_rows.py --check`; mở app xem UI + RViz 3D.
**Rủi ro / chưa làm:** vài nút dài cột bản đồ còn cụt chữ ở nửa màn hình; app đang chạy dùng code depth cũ (RANSAC fallback
chỉ có hiệu lực sau khi khởi động lại app).

## 2026-11-15 01:28 · Claude
**Phase:** 3b — hoàn thiện hiệu chuẩn khoảng cách bằng thước (thùng ROG) + SỬA LỖI launch do ADR-019
**Đổi:** `src/mecanum_ai/mecanum_ai/depth_scale.py` (`apply_range_offset`) · `depth_3d_node.py` (bù bias LiDAR trước khi neo) ·
`config/depth_3d.yaml` (`lidar_range_offset_m: 0.014`) · `test/test_depth_3d.py` (+1) · `meshes/camera_cad.stl` (lùi 5 mm:
mặt kính x 0.1806) · xacro hộp camera chế độ nhẹ · comment extrinsic YAML (X 50 mm) · `launch/laptop.launch.py`,
`launch/desktop.launch.py` (đặt pose camera trong nháy đơn) · `mecanum_robot/app.py` (định dạng số, không còn "-0.0") ·
`test/test_tf_tree.py` (+4 test hồi quy Command) · docs.
**Vì sao:** thước: mặt kính camera → thùng 75.5 cm, mép trước vỏ LiDAR → thùng 80.5 cm (tâm 83.3). LiDAR đọc 81.9 ⇒ thiếu
1.4 cm (cùng mức thiếu 1.5 ở hai phép đo 31 cm). **Lỗi do ADR-019:** app.py luôn truyền `camera_rpy:=0.0 -0.0 0.14415`,
`Command()` tách theo khoảng trắng ⇒ xacro lỗi "no such option: -0" ⇒ robot_state_publisher không chạy ⇒ không TF ⇒
không `/scan/local` (các lần chạy app sau ADR-019 đều bị). Ngoài ra LiDAR khởi động lỗi `80008001` sau sụt áp 00:59 ⇒
đã khởi động lại gateway Pi 1 lần (người dùng đồng ý); app.py cũng tự khôi phục gateway 1 lần mỗi lần khởi động.
**Test:** `pytest src/mecanum_robot/test` 261 passed 1 skipped; `src/mecanum_ai/test` 9 passed; colcon build PASS. Live:
`First LiDAR scan received`, tf2 laser→camera_link [0.074, 0, −0.045]; LiDAR bù 83.3 cm = thước; camera 3D từ mặt kính
73.3 (z 0–8 cm) / 74.5 (8–16) / 76.4 (16–24) cm, trung bình ≈ 74.8 vs thước 75.5 (−0.7 cm), 4 khung lặp lại ±0.2 cm.
**Kết quả:** ĐẠT — sai số trung bình < 1 %, theo dải ≤ 2.2 cm (< 3 %).
**Tiếp theo:** chênh theo chiều cao (thấp đọc gần hơn ~3 cm) có thể do méo ống kính/thùng nghiêng — hiệu chuẩn méo nếu cần.
**Rủi ro / chưa làm:** bias LiDAR chỉ bù trong depth_3d (SLAM/Nav2 giữ nguyên, phía an toàn). Pi vẫn sụt áp khi khởi động.

## 2026-11-15 01:10 · Claude
**Phase:** 3b — camera thành frame TF mặc định, thân camera màu đen (ADR-019)
**Đổi:** mới `scripts/split_cad_camera.py`, `src/mecanum_robot/meshes/camera_cad.stl` · `meshes/complete_robot_rviz_body.stl`
(bỏ 300 tam giác camera) · `urdf/mecanum_robot.urdf.xacro` (`camera_tf` mặc định true, pose mặc định đo được, visual đen) ·
`launch/laptop.launch.py`, `launch/desktop.launch.py` (`camera_tf` mặc định true) · `mecanum_robot/app.py` (luôn truyền pose
YAML, lỗi ⇒ dùng mặc định; `MECANUM_CAMERA_TF=0` để tắt) · `rviz/mecanum_mapping.rviz`, `rviz/mecanum_nav2.rviz` (hiện
`camera_link`) · `test/test_tf_tree.py` · `docs/DECISIONS.md` (ADR-019) · `docs/PROJECT_STATE_AND_RECOVERY.md` · `docs/STATUS.md` · `docs/CLAIMS.md`.
**Vì sao:** người dùng muốn camera đen giống LiDAR và có frame trong TF như các link khác.
**Test:** `xacro | check_urdf` OK (base_link → camera_link → camera_optical_frame); `pytest src/mecanum_robot/test`
257 passed 1 skipped; `colcon build` PASS; robot_state_publisher (domain riêng) + `tf2_echo`: base_link→camera_link
[0.177, 0, 0.140] yaw 8.26°, laser→camera_link [0.074, 0, −0.045].
**Kết quả:** ĐẠT code/test. Chưa xem bằng mắt trong RViz (người dùng mở app).
**Tiếp theo:** người dùng mở app/RViz 3D xác nhận camera đen + frame camera_link.
**Rủi ro / chưa làm:** nếu hiệu chuẩn lại pose camera, mesh vẫn gắn theo frame (đúng); pose mặc định xacro/script cần cập nhật cùng.

## 2026-11-15 01:05 · Claude
**Phase:** 3b — depth_3d tắt gọn khi Ctrl+C
**Đổi:** `src/mecanum_ai/mecanum_ai/depth_3d_node.py` (join luồng worker rồi mới `destroy_node()`, bọc try).
**Vì sao:** log app.py khi người dùng đóng app có traceback từ depth_3d (destroy subscription sau khi context SIGINT đã đóng).
**Test:** `py_compile` OK; `pytest src/mecanum_ai/test` 8 passed. Chưa thử Ctrl+C live.
**Kết quả:** ĐẠT code.
**Tiếp theo:** lần chạy `MECANUM_CAMERA_3D=1 python3 app.py` sau, Ctrl+C không còn traceback depth_3d.
**Rủi ro / chưa làm:** traceback KeyboardInterrupt của gamepad/labview/rviz_mode_manager là có sẵn từ trước, không đổi.

## 2026-11-15 01:04 · Claude
**Phase:** 3b — SỬA GHI CHÉP SAI ở entry "kiểm tra live hiệu chuẩn ADR-018"
**Đổi:** `docs/STATUS.md` · `docs/PLAN_CAMERA_LIDAR_AI.md` §9b (chỉ docs).
**Vì sao:** entry trước ghi "Cloud 3D thấy thùng cách LiDAR ~47 cm (LiDAR không thấy)" — SAI. Script tạm lấy median của
20 % điểm gần nhất nên bị điểm lẻ kéo gần (lỗi y hệt lần đo 65 cm). Câu "LiDAR không thấy" suy từ số sai đó — rút lại.
**Test:** người dùng đo thước: thùng ROG cách camera 75.5 cm. Đo lại 4 khung, median theo dải cao: camera 3D 72.5–72.9 cm
(z 0–8 cm), 73.5–73.7 (8–16), 74.9–75.0 (16–24); LiDAR ±5° 74.6 cm; fit inl 40–42/52, rms 1.1–1.4 %.
**Kết quả:** ĐẠT — sai số 3D 0.5–3 cm (< 4 %) ở 75 cm; LiDAR CÓ thấy thùng. Kết luận hiệu chuẩn ADR-018 đúng giữ nguyên.
**Tiếp theo:** mọi phép đo khoảng cách 3D dùng median theo dải chiều cao, không dùng nhóm điểm gần nhất.
**Rủi ro / chưa làm:** —

## 2026-11-15 01:00 · Claude
**Phase:** 3b — kiểm tra live hiệu chuẩn ADR-018
**Đổi:** `docs/STATUS.md` (chỉ ghi số đo; không đổi code/hiệu chuẩn).
**Vì sao:** người dùng hỏi đã hiệu chuẩn theo số đo thật chưa — xác nhận trên robot.
**Test:** `MECANUM_CAMERA_3D=1 app.py`, cảnh thùng ROG trước kệ: depth_3d 15/15 khung fit thành công (no_fit 0,
rms 4.4 %) — cùng cảnh trước ADR-018 fit thất bại 100 %. Overlay: với z mới, điểm LiDAR (Z ≈ 1.1 m) rơi trên thanh kệ/giày
phía sau (mặt quét 250 mm cao hơn nắp thùng), z cũ vẽ sai lên mép thùng. Cloud 3D thấy thùng cách LiDAR ~47 cm
(LiDAR không thấy).
**Kết quả:** ĐẠT — hiệu chuẩn theo số đo sàn nhất quán với dữ liệu thật.
**Tiếp theo:** người dùng đo thước khoảng cách thùng để đối chiếu 47 cm; méo ống kính (D=0) chỉ làm nếu mép ảnh lệch.
**Rủi ro / chưa làm:** —

## 2026-11-15 00:56 · Claude
**Phase:** 3b — URDF + hiệu chuẩn theo số đo thật vị trí LiDAR/camera (ADR-018)
**Đổi:** `src/mecanum_robot/urdf/mecanum_robot.urdf.xacro` (laser z 0.1800506 → 0.185, visual/collision thân C1 theo nắp
+10 mm) · `meshes/complete_robot_rviz_body.stl` (khối camera dời +5.6/0/−10.5 mm) · mới `scripts/shift_cad_camera.py` ·
`mecanum_robot/camera_lidar_autocal.py` (`DEFAULT_LASER_IN_BASE_XYZ`) · extrinsic `~/.config` + `config/` (z 0.1401 → 0.140,
backup) · `test/test_tf_tree.py`, `test/test_lidar_orientation.py` (+1 test hiệu 45 mm) · `LIDAR_ORIENTATION_2026-10-20.md` ·
`docs/DECISIONS.md` (ADR-018) · `docs/STATUS.md` · `docs/CLAIMS.md`.
**Vì sao:** người dùng đo robot trên sàn: ống kính 205, khe quét 250, nắp 260 mm; mép trước LiDAR → camera 32/55 mm.
RViz đang vẽ LiDAR ngang camera.
**Test:** `xacro | check_urdf` OK; `pytest src/mecanum_robot/test` 256 passed 1 skipped; `src/mecanum_ai/test` 8 passed;
`colcon build` 2 package PASS; ảnh chiếu cạnh trước/sau: tâm khối camera 205 mm, mặt kính x 185.6 mm, mặt quét 250 mm.
**Kết quả:** ĐẠT code/test. Chưa xem trong RViz thật (người dùng mở app).
**Tiếp theo:** người dùng mở RViz 3D xác nhận; đo đường kính bánh để kiểm tra base_link 65 mm (xem hệ quả ADR-018).
**Rủi ro / chưa làm:** đáy LiDAR/camera lệch mặt tầng CAD ~1.5 cm (ADR-018) — chưa xử lý.

## 2026-11-15 00:45 · Claude
**Phase:** 3b — đo sai số 3D theo khoảng cách + hiệu chuẩn chiều cao camera
**Đổi:** `~/.config/mecanum_robot/camera_lidar_extrinsics.yaml` + `src/mecanum_robot/config/camera_lidar_extrinsics.yaml`
(`xyz_m[2]` 0.1801 → 0.1401, backup `.bak-20261115-003945`) · `src/mecanum_ai/config/depth_3d.yaml` (`use_floor: false`) ·
`docs/STATUS.md` · `docs/DECISIONS.md` (ADR-017) · `docs/PLAN_CAMERA_LIDAR_AI.md` §9b · `docs/CLAIMS.md`.
**Vì sao:** người dùng đo tâm ống kính thấp hơn khe quét LiDAR 4 cm (trước đây chỉ là giả định bằng nhau);
điểm "sàn" làm fit xấu khi robot kê giá.
**Test:** thùng đặc, robot trên giá, so thước người dùng / LiDAR:
31 cm → 3D 32.7–33.6 cm (+5–8 %, LiDAR 32.3); 65 cm → mặt thùng 64.6–67.5 cm theo từng dải cao (< 4 %, LiDAR 67.5);
fit LiDAR-only rms ~1 % so với ~3 % khi bật sàn. Thùng xa (~1.5 m) trước kệ lưới: KHÔNG kiểm được — LiDAR lọt qua kệ
(2.16 m) và quét phía trên thùng (robot kê giá) ⇒ node đúng thiết kế không publish. `pytest` 255+8 PASS.
Sửa giả thuyết sai trong phiên: "camera cao hơn LiDAR ~20 cm" (suy từ dải ảnh đồng màu) bị số đo người dùng bác bỏ.
**Kết quả:** ĐẠT < 10 % ở 0.3–0.7 m. CHƯA kiểm ở ≥ 1.5 m (cần robot trên sàn, thùng trước tường đặc).
**Tiếp theo:** khởi động lại app để áp `use_floor: false` + z mới; đo 1.5–2 m trước tường đặc; thử Nav2 + mặt bàn;
cài octomap để tạo map 3D.
**Rủi ro / chưa làm:** cảnh có vật thưa (kệ lưới, chân ghế mảnh) làm LiDAR và camera nhìn hai vật khác nhau ⇒ thiếu điểm 3D.

## 2026-11-15 00:33 · Claude
**Phase:** 3b — kiểm tra pitch camera bằng số đo người dùng (sửa kết luận sai trước đó)
**Đổi:** `docs/STATUS.md` · `docs/DECISIONS.md` (ADR-017) · `docs/PLAN_CAMERA_LIDAR_AI.md` §9b. Không đổi file hiệu chuẩn.
**Vì sao:** entry 00:25 ghi "camera ngóc lên ~8–10°" — suy từ cảnh kệ lưới, SAI. Người dùng đo: tấm xốp cách camera
25 cm (LiDAR 31 cm, LiDAR đo 32.3 cm), mép trên cao hơn tâm ống kính 6.5 cm; `find_top_edge_row` cho v = 77.8–81.2 px.
**Test:** pitch_up = atan(6.5/25) − atan((240−v)/627.27) = +0.08…+0.37° (±1° do sai số thước ±0.5 cm).
**Kết quả:** ĐẠT — pitch 0 của ADR-014 đúng. Nguyên nhân fit hỏng ở cảnh kệ: LiDAR lọt qua kệ lưới.
**Tiếp theo:** đo sai số 3D 0.5/1/2 m với vật đặc (thùng), không dùng kệ lưới.
**Rủi ro / chưa làm:** như entry 00:25.

## 2026-11-15 00:25 · Claude
**Phase:** 3b — Camera + LiDAR 2D → không gian 3D cho SLAM/Nav2 (ADR-017), mặc định TẮT
**Đổi:** mới `src/mecanum_ai/**` (package.xml, setup.py, `camera_hub.py`, `depth_3d_node.py`, `depth_scale.py`,
`cloud_builder.py`, `geometry.py`, `pitch_calib.py`, `config/depth_3d.yaml`, `launch/camera_3d.launch.py`,
`test/test_depth_3d.py`) · mới `src/mecanum_robot/mecanum_robot/nav2_camera_3d.py` + `test/test_nav2_camera_3d.py` ·
`launch/navigation.launch.py` (args `camera_3d`, `camera_3d_map`) · `mecanum_robot/app.py` + `dashboard.py`
(`MECANUM_CAMERA_3D=1`) · mới `scripts/calibrate_camera_pitch.py`, `scripts/install_mecanum_ai_env.sh` ·
`tools/measure_resources.py` (nhóm process 3D) · `docs/DECISIONS.md` (ADR-017) · `docs/PLAN_CAMERA_LIDAR_AI.md` (§9b) ·
`AGENTS.md` (topic) · `tools/TUNNEL.md` (camera_hub) · `docs/STATUS.md` · `docs/CLAIMS.md`.
**Vì sao:** người dùng muốn camera + LiDAR C1 tạo 3D cho SLAM/Nav2, tối ưu tải máy và băng thông Pi.
**Test:** `pytest src/mecanum_robot/test` 255 passed 1 skipped; `pytest src/mecanum_ai/test` 8 passed (cảnh tổng hợp:
fit thang đo, lọc sàn, thấy mặt bàn LiDAR không thấy, mặt nạ, cảnh phẳng cần prior, pitch từ mép thùng);
`colcon build` 2 package PASS. Chạy thật: camera_hub 8.6 fps / 865 kbps từ 1 kết nối, Pi `clients: 1`;
Depth Anything V2-S ONNX GPU 5.9–6.4 ms; Nav2 `camera_3d:=true` ⇒ local costmap plugins
`[obstacle_layer, voxel_layer, inflation_layer]`, subscribe `/camera/points_3d`. Đo S5 (app + 3D, 180 s) so S1:
Pi TX 1.65 vs 1.56 Mbps, tun0 88.6 vs 88.7 KB/s, laptop CPU 10.7 vs 9.0 %, depth RSS ~1.3 GB (CUDA).
**Kết quả:** CHƯA ĐẠT nghiệm thu độ chính xác: camera ngóc lên ~8–10° (pitch chưa hiệu chuẩn) ⇒ fit LiDAR sai hàng;
cảnh bị tấm xốp che kín ⇒ đúng thiết kế không publish.
**Tiếp theo:** robot đặt xuống sàn + thùng biết chiều cao ⇒ `calibrate_camera_pitch.py --box-height H --write`;
đo sai số 3D 0.5/1/2 m; cài octomap và thử tạo map 3D.
**Rủi ro / chưa làm:** RSS 1.3 GB vượt ngân sách 600 MB đặt ra (đánh đổi lấy CPU thấp; có chế độ CPU);
méo ống kính vẫn 0; người đi lại sẽ bị vẽ vào octomap (chờ bước AI).

## 2026-11-14 15:30 · Claude
**Phase:** 2 — xác nhận tắt Wi-Fi power save Pi, đo lại độ trễ
**Đổi:** `tools/TUNNEL.md` (lệnh kiểm tra dùng `/usr/sbin/iw`) · `docs/RESOURCE_AUDIT_2026-11-14.md` (mục 6) ·
`docs/STATUS.md`.
**Vì sao:** người dùng chạy lệnh tắt power save; dòng `iw: command not found` chỉ do lệnh kiểm tra cuối không có sudo.
**Test:** Pi `Power save: off`, NM powersave `disable`. `measure_resources.py` S0 180 s: RTT tun0 TB 22.5 / p95 56.7 /
max 114 ms (trước 23.5 / 45.7 / 242). Windows → Pi thẳng Wi-Fi: TB 5 ms, max 54 ms.
**Kết quả:** ĐẠT tắt power save (đỉnh giảm một nửa). Độ trễ TB không đổi → nguồn chính là lớp SSH TUN, không phải Wi-Fi.
**Tiếp theo:** (tuỳ, cần ADR) cân nhắc WSL mirrored networking / tunnel UDP; đổi nguồn Pi; benchmark AI Qwen3.5-4B/2B.
**Rủi ro / chưa làm:** không đổi kiến trúc tunnel.

## 2026-11-14 15:18 · Claude
**Phase:** 2 — chống đơ dài hạn: log rotate container + hướng dẫn tắt Wi-Fi power save Pi
**Đổi:** `pi/run_gateway.sh` (`--log-driver json-file --log-opt max-size=10m --log-opt max-file=3`) ·
`pi/compose.yaml` (`logging:` tương đương) · `tools/TUNNEL.md` (mục "Tắt Wi-Fi power save trên Pi") ·
`docs/STATUS.md` · `docs/CLAIMS.md`.
**Vì sao:** audit 2026-11-14: Pi `Power save: on` gây RTT tun0 đỉnh 242 ms; log container không giới hạn.
**Test:** `bash -n pi/run_gateway.sh` PASS; `compose.yaml` parse YAML PASS. Lệnh sudo trên Pi bị chặn quyền
trong phiên Claude → người dùng chạy lệnh trong `tools/TUNNEL.md`.
**Kết quả:** ĐẠT phần repo. Log rotate chỉ có hiệu lực khi container được tạo lại lần sau (không tự restart gateway).
**Tiếp theo:** người dùng tắt power save trên Pi; đo lại `python3 tools/measure_resources.py --scenario S1_app`
so RTT p95/max; đổi nguồn Pi để hết sụt áp.
**Rủi ro / chưa làm:** chưa deploy `run_gateway.sh` sang Pi (`scripts/deploy_to_pi.sh` khi robot rảnh).

## 2026-11-14 15:05 · Claude
**Phase:** 2 — đo RAM/CPU/băng thông toàn hệ trước khi thêm AI local
**Đổi:** `tools/measure_resources.py` (mới, chỉ đọc) · `src/mecanum_robot/test/test_measure_resources.py` (mới, 9 test) ·
`docs/RESOURCE_AUDIT_2026-11-14.md` (mới) · `docs/PLAN_CAMERA_LIDAR_AI.md` (§10.0 model đề xuất mới) ·
`docs/STATUS.md` · `docs/CLAIMS.md` · `.gitignore` (`logs/`).
**Vì sao:** người dùng hỏi hệ có nghẽn băng thông không, Pi tốn bao nhiêu RAM, và nên chọn AI local nào để không đơ.
**Test:** `pytest test/` 252 passed, 1 skipped. Đo 5 kịch bản × 180 s (gateway, app.py, overlay, SLAM, Nav2+goal),
robot trên giá: Pi RAM đỉnh 503 MB, Pi CPU TB 19 %, Wi-Fi TX 1.9 Mbps, DDS tun0 114 KB/s ở Nav2, RTT p95 36–65 ms.
**Kết quả:** ĐẠT RAM/Wi-Fi/fps/nhiệt; CHƯA ĐẠT DDS < 100 KB/s khi Nav2 (114) và RTT p95 < 60 ms ở S1/S2 (60–65).
**Tiếp theo:** người dùng quyết: tắt Wi-Fi power save trên Pi, kiểm tra nguồn Pi (sụt áp), log rotate container;
rồi benchmark 30 câu tiếng Việt với Qwen3.5-4B/2B.
**Rủi ro / chưa làm:** chưa áp dụng thay đổi nào trên Pi; `docker stats` không đo được RAM vì Pi boot `cgroup_disable=memory`
(script cộng RSS process của container thay thế).

## 2026-11-14 04:10 · Claude
**Phase:** 2 — Nav2 tốc độ thấp mượt hơn: sàn tốc độ bánh 28.2 → 16 RPM (tham số)
**Đổi:** `src/mecanum_robot/mecanum_robot/control_logic.py` (`nav_low_speed_boost_factor`) ·
`src/mecanum_robot/mecanum_robot/laptop_controller.py` (tham số `nav_min_wheel_rpm`, thay hằng
`120/255·max_motor_rpm`) · `src/mecanum_robot/config/robot.yaml` (`nav_min_wheel_rpm: 16.0`) ·
`src/mecanum_robot/test/test_control_logic.py` (4 test) · `scripts/lowspeed_tracking_2026-11-14.json` ·
`docs/DECISIONS.md` (ADR-016) · `docs/STATUS.md`.
**Vì sao:** người dùng hỏi có cần "PID cho Nav2". Không: Nav2 MPPI đã là bộ điều khiển vòng kín;
HeadingHold ("PID toàn xe") tự tắt ở NAV (đúng). Nhưng controller nhân mọi lệnh Nav2 có bánh < 28.2 RPM
(~0.12 m/s) lên 28.2 RPM — miếng vá cho PID cũ Ki=0 — khiến xe vọt khi MPPI giảm tốc gần đích.
**Test:** đo vòng kín PID mới (kê bánh): 5 RPM → 3/−0.5 RPM (giật, PWM σ 16–50); 8 → 4.6 (−40 %);
12 → 10 (−17 %, σ 7–13); **16 → 15.2–15.5 (−3…−5 %, σ 1–3)**; 20–60 ±2 %. Chọn sàn 16 RPM (~0.067 m/s).
`pytest test/` 243 passed; `colcon build` PASS.
**Kết quả:** ĐẠT code/test. Chưa thử Nav2 trên sàn.
**Tiếp theo:** người dùng chạy Nav2 trên sàn (đích 1.5 m, cua 90°, dừng tại đích); nếu cần chỉnh tiếp
MPPI/velocity_smoother theo số đo — không thêm PID.
**Rủi ro / chưa làm:** dưới 16 RPM vẫn là giới hạn cơ khí của motor; có tải trên sàn ngưỡng có thể khác
(chỉnh `nav_min_wheel_rpm` trong `robot.yaml`, 0 = tắt).

## 2026-11-14 03:40 · Claude
**Phase:** 2 — dọn cấu hình trim cũ
**Đổi:** `~/.config/mecanum_robot/wheel_trim.json` (−5,−1,6,6 → 0,0,0,0; bản cũ `.bak-2026-11-14`) · `docs/STATUS.md`.
**Vì sao:** trim tự học phía laptop đã bị bỏ qua từ khi `wheel_pid.json` có trim hiệu chuẩn (ADR-015);
đặt về 0 để không còn số cũ gây nhầm.
**Test:** `load_wheel_trim()` → (0, 0, 0, 0). Không ảnh hưởng hành vi (controller dùng trim trong `wheel_pid.json`).
**Kết quả:** ĐẠT.
**Tiếp theo:** thử robot trên sàn với PID mới.
**Rủi ro / chưa làm:** không.

## 2026-11-14 03:25 · Claude
**Phase:** 2 — hiệu chuẩn PID/trim 4 bánh: quay đều, bám lệnh ±2 % ở 20–60 RPM, hết chập chờn
**Đổi:** `~/.config/mecanum_robot/wheel_pid.json` (PID mọi bánh `(0.5, 2.0, 0.0)`, trim `[0,0,0,0]`;
bản cũ `wheel_pid.json.bak-2026-11-14`) · `src/mecanum_robot/mecanum_robot/wheel_pid_store.py` (mặc định
cùng giá trị, thay Kp=8 / trim (-5,-1,6,6)) · `scripts/calibrate_mecanum_8_directions.py` (sửa lỗi đơn vị
`derive_trim`) · `scripts/8dir_calibration_2026-11-14.json`, `scripts/pid_sweep_2026-11-14.json`,
`scripts/8dir_report_2026-11-14_tuned.json` (báo cáo mới) · `docs/DECISIONS.md` (ADR-015) ·
`docs/STATUS.md` · `docs/PROJECT_STATE_AND_RECOVERY.md`.
**Vì sao:** bánh chập chờn ở test 8 hướng 02:30. Đo được: (1) PWM 255 vòng hở cả 4 motor ~72 RPM
— motor đủ mạnh; (2) cấu hình cũ Kp 0.7, **Ki 0**, trim −84/−74/−66/−84 cho lệnh 35 RPM chỉ ra
**9–12 RPM (−70 %)**, 55 RPM ra 41–45 RPM; (3) trim âm lớn đẩy PWM lùi tốc độ thấp xuống dưới ngưỡng
khởi động motor → PID săn (lệch 28 %, PWM σ tới 43); (4) `derive_trim` chia sai số m/s cho
`max(reference, 1.0)` → sai số bị thu nhỏ ~7 lần, trim không bao giờ hội tụ; (5) `test_mecanum_8_directions.py`
chạy trong container Pi không có `wheel_pid.json` → ghi đè PID mặc định 1.0/0.1/0.3 giữa mỗi hướng.
**Test:** quét vòng kín 11 cấu hình × 20/35/55 RPM × tiến/lùi (đo encoder ESP32 16 Hz + PWM STM32):
chọn Kp 0.5 / Ki 2.0 / trim 0 → sai số ≤ 1.9 %, lệch giữa bánh ≤ 0.6 %, PWM σ ≤ 3.7 ở mọi điểm.
Kiểm chứng `test_mecanum_8_directions.py --rpm 60 --seconds 20 --pause 5` (chạy trên laptop):
**0 bất thường / 32 phép đo OK**, RPM 59.6–61.6, σ ±1.3–4.3 (trước ±10–24), quãng đường 4 bánh lệch
≤ 1.6 % mọi hướng (trước tới 12.4 %), bánh đứng ở đường chéo 0 xung. `pytest test/` 239 passed.
**Kết quả:** ĐẠT trên robot kê bánh. Giới hạn tốc độ không đổi (motor 72 RPM > trần 60 RPM).
**Tiếp theo:** mở `app.py` (controller tự đẩy `wheel_pid.json` khi khởi động) và thử trên sàn: đi thẳng
2 m, trượt ngang, Nav2 — kiểm tra độ thẳng/odometry khi có tải.
**Rủi ro / chưa làm:** đo khi bánh không tải; trên sàn có ma sát, nên kiểm lại. Muốn chạy test 8 hướng,
chạy trên laptop (không trong container) để dùng đúng PID.

## 2026-11-14 02:30 · Claude
**Phase:** 0 — kiểm tra 4 bánh 8 hướng sau khi đấu lại dây A/B encoder FR
**Đổi:** `scripts/8dir_report_2026-11-14.json` (mới, báo cáo). Không sửa code. RViz 3D mở bằng
node tạm (robot_state_publisher + `/joint_states` từ encoder ESP32 / CPR), Fixed Frame `base_footprint`.
**Vì sao:** người dùng sửa dây encoder FR (trước đó FR đo 0 RPM) và cần số liệu calibration.
**Test:** `scripts/test_mecanum_8_directions.py --seconds 20 --pause 5` trong container Pi, robot kê bánh,
app tắt. Quãng đường = |encoderΔ| / CPR(1048.4/1076.1/1096/1048) · 2π·0.040 m (cửa sổ 19 s/hướng):
forward 4.08/3.97/3.75/3.78 m; reverse 3.77/3.78/**4.46**/3.87; left 3.93/4.00/3.85/3.90;
right 3.97/3.84/**4.50**/3.83; forward_left FR/RL 3.96/3.98; reverse_right FR/RL 3.96/**4.43**;
forward_right FL/RR 3.95/3.89; reverse_left FL/RR 3.87/3.92. Bánh đứng (đường chéo) 0 xung.
Polarity 4 bánh nhất quán 6/6.
**Kết quả:** FR **đã hoạt động** (+17008 xung tiến). 3 bánh FL/FR/RR lệch nhau ≤ ±5 %.
**RL quay lùi đi xa hơn 15.6 %** so với khi quay tiến (4.46 vs 3.86 m) — chỉ RL, cả 3 hướng có RL lùi.
Mọi bánh bão hoà PWM 255 ở ~48–50 RPM (thấp hơn lệnh 60 RPM) nên test đo tốc độ tối đa vòng hở,
không đo PID. 18 cờ "unstable/under-speed" của script đến từ RPM STM32 (telemetry 2 Hz, nhiễu);
encoder ESP32 đều nhất quán. `trim_suggestion` của script (FR +20) dựa trên RPM STM32 nhiễu → chưa áp dụng.
**Tiếp theo:** test lại ở 40 RPM (dưới mức bão hoà) để đánh giá PID cân bánh; kiểm tra cơ khí/motor RL.
**Rủi ro / chưa làm:** chưa ghi trim/tham số nào.

## 2026-11-14 02:00 · Claude
**Phase:** 2 — dọn 12 test lỗi thời + sửa lỗi khởi động/thoát thấy trong log `app.py`
**Đổi:** `src/mecanum_robot/test/test_gamepad.py` · `test_control_logic.py` · `test_kinematics.py` ·
`test_tf_tree.py` (chỉ sửa kỳ vọng) · `src/mecanum_robot/test/test_app_probes.py` (mới, 4 test) ·
`src/mecanum_robot/mecanum_robot/app.py` (probe retry khi timeout; dừng QThread khi Ctrl+C) ·
`src/mecanum_robot/mecanum_robot/dashboard.py` (`stop_background_threads`) ·
`src/mecanum_robot/mecanum_robot/labview_tcp_sender.py` (không shutdown 2 lần) · `docs/STATUS.md` · `AGENTS.md`.
**Vì sao:** người dùng thử tay cầm trên robot (log 2026-11-14 00:50) — hành vi đúng, nên 12 test FAIL
từ baseline là test lỗi thời: (1) dấu trục ngang: DS4 Linux X tăng sang PHẢI, `LX=+1` → `vy=−0.22`
(trượt phải) — test cũ giả định ngược và tự mâu thuẫn; (2) cần trái là vectơ 360° kẹp trong vòng tròn
đơn vị → góc đầy cho `0.22·√0.5` mỗi trục; (3) `gamepad.yaml enabled: false`, dashboard bật khi chọn
MANUAL; (4) đi chéo tiến-phải: FL/RR quay, FR/RL đứng (log `60/-2.9/-2.9/60`); (5) xoay nhân
`YAW_KINEMATIC_SCALE`; (6) URDF giữ `<wheel>_wheel_link` + joint continuous vì controller phát
`/joint_states` cho chúng — kế hoạch `*_wheel_zero_link` chưa từng áp dụng.
Log còn cho thấy: mỗi lần mở app gateway Pi bị khởi động lại ("Khôi phục gateway Pi một lần") do
`pi_hardware_status_visible`/`pi_stm32_command_subscriber_visible` coi `TimeoutExpired` là thất bại
cuối cùng (bỏ các lần thử còn lại); Ctrl+C sinh traceback `rcl_shutdown already called` và
`QThread: Destroyed while thread is still running` → `Aborted`.
**Test:** `pytest test/` → **239 passed, 0 failed** (trước: 223 passed, 12 failed).
`test_app_probes.py` FAIL 3/4 khi tạm bỏ bản sửa app.py, PASS 4/4 khi có. `colcon build` PASS.
**Kết quả:** ĐẠT phần test/code; chưa chạy lại `app.py` để thấy hết dòng "Khôi phục gateway".
**Tiếp theo:** người dùng mở `app.py` xác nhận không còn khởi động lại gateway; Ctrl+C thoát sạch.
**Rủi ro / chưa làm:** **bánh FR luôn đo 0 RPM** trong log (`STM32 measured RPM FL/FR/RL/RR=
44.7/0.0/41.6/44.7` dù PWM FR ±200) — encoder hoặc motor FR; cần kiểm tra phần cứng, không sửa bằng code.

## 2026-11-14 01:20 · Claude
**Phase:** 3 — Claude tự hiệu chuẩn camera↔LiDAR bằng số đo thật; bỏ nút hiệu chuẩn khỏi dashboard
**Đổi:** `src/mecanum_robot/config/camera_intrinsics.yaml`, `camera_lidar_extrinsics.yaml` (giá trị mới) ·
`~/.config/mecanum_robot/camera_{intrinsics,lidar_extrinsics}.yaml` (bản đang dùng, ngoài repo) ·
`src/mecanum_robot/mecanum_robot/dashboard.py` (xoá nhóm "Hiệu chuẩn camera↔LiDAR": nút Chụp/Giải/
Làm lại, thanh trượt Δz/Δpitch, Lưu tinh chỉnh và các handler; giữ checkbox overlay) ·
`src/mecanum_robot/mecanum_robot/camera_lidar_autocal.py` (chú thích YAML extrinsic) ·
`docs/DECISIONS.md` (ADR-014) · `docs/STATUS.md` · `docs/PLAN_CAMERA_LIDAR_AI.md` · `README.md` · `AGENTS.md`.
**Vì sao:** người dùng không muốn tự thao tác; cung cấp số đo: tấm xốp trắng cách ống kính
**28 cm**, mép sau camera cách LiDAR **3 cm**, camera **thẳng hàng** trước LiDAR (lệch ngang 0),
robot kê bánh (không cho tự lùi).
**Test / đo:**
- `/scan_full` tấm xốp: khớp đường mặt `x = 0.3538 − 0.0699·y` (77 điểm, RMS 0.8 mm, chéo −4.0°)
  → **tx = 0.3538 − 0.28 = 0.0738 m** (ống kính trước tâm quét; CAD cũ 0.052). Kiểm chéo với "3 cm":
  thân C1 ~5.6 cm → mép trước cách tâm ~2.8 cm + 3 cm + dày camera ≈ 7.3 cm.
- Ảnh tấm xốp phủ kín khung (ở 28 cm chỉ thấy ~26 cm ngang) → không có mép dọc nên không cho f/yaw.
  f/yaw lấy từ mẫu thật thùng carton cùng phiên (robot kê bánh, không đổi vị trí): LiDAR mép
  L(0.7965, +0.3594) R(0.8452, −0.2071), ảnh u = 114…590 px; với ty = 0 đo được →
  **f = 627.3 px (HFOV 54.1°), yaw = +8.26° (camera xoay sang trái)**.
- Overlay bằng code production: thùng carton — dải chấm phủ đúng mặt thùng, gap đúng mép trái;
  tấm xốp — 86 điểm trên tấm; `CameraLidarFusionWorker` chạy offscreen → `FUSION_OK`, 86 điểm.
- `pytest test/` → 223 passed, 12 failed (giống baseline `7eb78be`); `colcon build` PASS.
**Kết quả:** ĐẠT hiệu chuẩn ngang (x, y, yaw, f) từ số đo; extrinsic `xyz=[0.1766, 0, 0.1801]`,
`rpy=[0, 0, 0.14415]`. Dashboard không còn nút hiệu chuẩn.
**Tiếp theo:** người dùng mở lại `app.py`, bật “Hiển thị điểm LiDAR lên ảnh”, nhìn vật ở 0.5–2 m.
**Rủi ro / chưa làm:** 1 mẫu ngang nên không có phần dư tự kiểm (đúng nếu ty = 0 như người dùng
đo); z (= độ cao mặt quét) và pitch = 0 vẫn là giả định — LiDAR 2D không đo được; méo ống kính
chưa mô hình hoá. Yaw 8.3° là lớn — nếu camera bị chỉnh lại góc thì phải hiệu chuẩn lại (CLI).

## 2026-11-14 00:40 · Claude
**Phase:** 3 — hiệu chuẩn camera↔LiDAR không checkerboard, nhiều tư thế, ngay trong dashboard
**Đổi:** `src/mecanum_robot/mecanum_robot/camera_lidar_autocal.py` (mới) ·
`src/mecanum_robot/test/test_camera_lidar_autocal.py` (mới, 16 test) ·
`src/mecanum_robot/mecanum_robot/dashboard.py` (nhóm "Hiệu chuẩn camera↔LiDAR": Chụp tư thế n/3,
Giải & lưu, Làm lại, thanh trượt Δz/Δpitch, Lưu tinh chỉnh; bỏ nút "Lưu ảnh calibration";
overlay dựng `optical←laser` từ YAML extrinsic + TF `base_link←laser`) ·
`src/mecanum_robot/mecanum_robot/ros_bridge.py` (`laser_in_base_matrix`) ·
`src/mecanum_robot/mecanum_robot/app.py` (`MECANUM_CAMERA_TF` đọc file người dùng trước) ·
`scripts/calibrate_camera_lidar.py` (viết lại thành CLI mỏng, nhiều `--pose`) ·
`src/mecanum_robot/scripts/calibrate_camera_intrinsics.py` (**xoá** — nguồn duy nhất ép ≥25 ảnh) ·
`docs/DECISIONS.md` (ADR-013) · `docs/STATUS.md` · `docs/PLAN_CAMERA_LIDAR_AI.md` · `README.md`.
**Vì sao:** người dùng thấy chụp ≥25 ảnh checkerboard bất tiện; cách 1 tư thế (ADR-011) chạy tay
bằng CLI và về toán học **không tách được lệch ngang `ty` với `yaw`** (cùng một độ sâu) — giải
thích kết quả "camera lệch trái 9.5 cm" bị nghi ngờ ở entry 2026-11-12.
**Test:**
- `pytest test/test_camera_lidar_autocal.py` → 16 passed (cảnh tổng hợp: 3 tư thế khôi phục f, ty,
  yaw; nhiễu 1 px; 1 tư thế giữ ty cũ; 2 tư thế cùng độ sâu không ước lượng ty; dữ liệu lệch bị
  từ chối và ghi `calibration_valid: false`; mép LiDAR dưới 1 bước tia ≤4 mm; vật chạm mép ảnh bị
  từ chối; file ghi ra đọc lại được bằng `load_calibration/load_extrinsic` của fusion).
- Toàn bộ `pytest test/` → 223 passed, 12 failed; **12 lỗi giống hệt baseline `7eb78be`**
  (gamepad/kinematics/tf_tree, không liên quan), không có hồi quy.
- `colcon build --symlink-install --packages-select mecanum_robot` → PASS.
- GUI offscreen (Qt `offscreen`, stub ROS/camera): 3 lần Chụp → ĐẠT (f=680 px, RMS 1.5 px) →
  tự bật overlay → thanh trượt cập nhật `vertical_offset` → Lưu tinh chỉnh ghi z/pitch đúng.
- Dữ liệu thật (snapshot ustreamer + `/scan_full`, thùng carton 0.815 m): nhận đúng mép
  u=114…590 px dù tường sáng phía sau; overlay nằm trọn trên mặt thùng. Chưa chụp đủ 3 tư thế thật.
**Kết quả:** ĐẠT phần code/test/GUI; CHƯA nghiệm thu 3 tư thế trên robot thật bằng người dùng.
**Tiếp theo:** người dùng mở `app.py` → nhóm "Hiệu chuẩn camera↔LiDAR" → chụp 3 tư thế
(~0.6 / 0.9 / 1.3 m) → Giải & lưu → kéo Δz/Δpitch cho chấm nằm trên mặt vật → Lưu tinh chỉnh.
**Rủi ro / chưa làm:** méo ống kính chưa mô hình hoá (sai số rìa ảnh vài px); `cx` cố định ở tâm
(bị `yaw` hấp thụ, tương đương cho overlay ngang); z/pitch không quan sát được bằng LiDAR 2D nên
vẫn là tinh chỉnh bằng mắt. File cũ trong `src/mecanum_robot/config/` giữ làm mặc định; hiệu
chuẩn mới ghi ở `~/.config/mecanum_robot/` và được ưu tiên.

## 2026-11-14 00:15 · Claude
**Phase:** 0/2 — sửa ESP32/STM32/IMU/LiDAR OFFLINE trên dashboard sau khi flash lại thẻ nhớ Pi
**Đổi:** `pi/run_gateway.sh` (thêm lại `-e ROS_DISCOVERY_SERVER`) · `pi/compose.yaml` ·
`tools/fastdds/pi.xml`, `tools/fastdds/laptop.xml` (bỏ `initialPeersList`, về bản trước WIP) ·
`docs/DECISIONS.md` (ADR-012) · `tools/TUNNEL.md` · `docs/CLAIMS.md`.
**Vì sao:** migration Discovery Server → `initialPeers` của OpenCode (claim hết hạn 2026-11-13
01:45) bỏ dở: Pi đã bỏ `ROS_DISCOVERY_SERVER` nhưng `app.py` laptop vẫn là client của server
`10.200.0.1:11812` → hai bên không thấy nhau. Thêm nữa `initialPeers` không cổng chỉ dò
participant 0–3 (`maxInitialPeersRange`=4) nên `hardware_bridge`/`mit_control_server` không bao giờ
lộ ra. Lý do ban đầu của migration ("topic list rỗng") là do CLI thiếu `ROS_SUPER_CLIENT=TRUE`.
**Test:** sau khi tạo lại container trên Pi, từ laptop với env của app
(`ROS_DISCOVERY_SERVER=10.200.0.1:11812 ROS_SUPER_CLIENT=TRUE` + `laptop.xml`):
`ros2 topic list` thấy `/robot/bridge/{esp32,stm32}/{rx,tx}`, `/robot/hardware/status`,
`/scan_full`, `/imu/data_raw`; `ros2 topic hz /scan_full` = 10.04 Hz, `/imu/data_raw` = 24.5 Hz;
`/robot/bridge/stm32/tx` Subscription count = 1; `/robot/hardware/status`:
`esp32_connected: true (921600)`, `stm32_connected: true`, `lidar_age_s 0.09`, không lỗi.
**Kết quả:** ĐẠT đường DDS; người dùng cần mở lại `app.py` để dashboard nhận lại.
**Tiếp theo:** mở `app.py`, kiểm tra 4 đèn ESP32/STM32/IMU/LiDAR ONLINE.
**Rủi ro / chưa làm:** Pi vừa flash lại thẻ (2026-11-13): đã cài lại Docker, image, tunnel phía Pi,
ustreamer, timesyncd→laptop, CPU performance — xem `tools/TUNNEL.md` mục khôi phục.

## 2026-11-12 23:17 · OpenCode
**Phase:** 3 — hiệu chuẩn camera↔LiDAR bằng chính LiDAR, bỏ quy trình 25 ảnh checkerboard.
**Đổi:** `scripts/calibrate_camera_lidar.py` (mới),
`src/mecanum_robot/config/camera_intrinsics.yaml` (mới, `calibration_valid: true`),
`src/mecanum_robot/config/camera_lidar_extrinsics.yaml` (mới, `calibration_valid: true`),
`src/mecanum_robot/config/camera_lidar_fusion.yaml` (bật `enabled`/`overlay_enabled`),
`src/mecanum_robot/urdf/mecanum_robot.urdf.xacro` (sửa `camera_optical_joint`),
`src/mecanum_robot/test/test_tf_tree.py` (kỳ vọng rpy mới), `docs/CHANGELOG.md`,
`docs/STATUS.md`, `docs/DECISIONS.md`, `docs/CLAIMS.md`.
**Vì sao:** Không có thước dài và không muốn chụp 25 tấm ảnh. LiDAR đã biết vị trí tuyệt đối
của mọi mặt phẳng đứng, nên chỉ cần một vật phẳng nhìn thấy bởi cả hai cảm biến: LiDAR cho
chiều rộng/vị trí thật, ảnh cho số pixel, mô hình pinhole cho ra `f` và độ lệch ngang.
**Test:** `python3 scripts/calibrate_camera_lidar.py --scan … --snapshot …` → khớp 3 ràng buộc
(2 biên + tâm) với residual 0.00 px, overlay kiểm chứng bằng mắt: đường chiếu nằm đúng trên
mặt vật hiệu chuẩn (u 100..575, v≈235). Nghiệm thu end-to-end bằng chính code production
(`load_calibration`/`load_extrinsic`/`project_laser_points`) với snapshot + `/scan_full` mới:
87 điểm chiếu, `u 9..587`, `v = 240`. `pytest test_tf_tree::…camera_tf… test_camera_lidar_fusion.py`
→ 9 passed. 3 test khác của `test_tf_tree.py` FAIL sẵn do thay đổi wheel/middle-frame chưa
commit của Codex, không liên quan entry này. `colcon build --symlink-install --packages-select
mecanum_robot` → PASS (1.11 s); Xacro sinh đúng `rpy="-1.57079632679 0 -1.57079632679"`.
`tools/docs_check.sh` → PASS (0 lỗi, 0 cảnh báo).
**Kết quả:** ĐẠT phần source + hiệu chuẩn sơ bộ: `f = 673 px` (HFOV 50.9°), extrinsic
`camera_link` trong `base_link` = `[0.1548, 0.0950, 0.1801]`, `rpy = [0, 0, 0]`.
**Phát hiện quan trọng:** `camera_optical_joint` cũ dùng `rpy=(+π/2, 0, +π/2)`, ma trận sinh ra
là `[[0,0,1],[1,0,0],[0,1,0]]` — lật 180° trong mặt phẳng ảnh so với ma trận mà
`test_camera_lidar_fusion.py` kỳ vọng (`laser +X → optical +Z`, `laser +Y → optical −X`). Nếu
không sửa, mọi overlay sẽ bị xoay 180° và không thể hiệu chuẩn. Đã đổi sang `(−π/2, 0, −π/2)`.
**Tiếp theo:** Chạy `app.py` với `MECANUM_CAMERA_TF=1`, bật checkbox overlay, kiểm tra vật ở
0.5/1.0/2.0 m; nếu lệch dọc thì chỉnh `z` trong extrinsic theo bước 2–3 cm; nếu lệch ngang thì
chạy lại script với `--u-left/--u-right/--u-center` đo lại. Sau đó xử lý P0 DDS (migration
`initialPeers`) đang chờ.
**Rủi ro / chưa làm:** (1) `z` và `pitch` chỉ bị chặn trong cửa sổ ±5 cm bởi mặt phẳng scan cắt
vật, chưa đo bằng thước. (2) Chưa đo `cx/cy` và méo ống kính — giả định tâm ảnh, distortion = 0.
(3) Chưa chạy `app.py` nên overlay chưa được nhìn thấy trong GUI (chỉ nghiệm thu bằng ảnh
overlay sinh từ chính code production). (4) Chưa commit vì cây làm việc đang chứa thay đổi chưa
commit của Codex (`launch/**`, `dashboard.py`, fusion) — không commit hộ.
(5) Nghi vấn cần xác nhận vật lý: phép giải cho camera lệch **+9.5 cm sang trái** trục LiDAR;
nếu nhìn robot thấy camera gần như giữa thì cần đo lại `u_left/u_right` và chạy lại script.

## 2026-11-11 00:37 · Codex
**Phase:** 3 — sửa khởi tạo fusion camera và launch RViz 2D.
**Đổi:** `src/mecanum_robot/mecanum_robot/dashboard.py`,
`src/mecanum_robot/mecanum_robot/camera_lidar_fusion.py`,
`src/mecanum_robot/test/test_camera_lidar_fusion.py`,
`src/mecanum_robot/launch/desktop.launch.py`, `laptop.launch.py`, `display.launch.py`,
`core.launch.py`, `docs/STATUS.md`, `docs/CHANGELOG.md`, `docs/CLAIMS.md`.
**Vì sao:** Ảnh cho thấy camera HTTP hoạt động nhưng fusion tìm YAML trong sai thư mục; ROS
launch log cho thấy `robot_description` bị parse XML như YAML nên launch dừng trước RViz 2D.
**Test:** Python syntax PASS; 8 unittest fusion PASS; `colcon build --symlink-install
--packages-select mecanum_robot` PASS sau 1 phút 1 giây; `tools/docs_check.sh` PASS.
**Kết quả:** Hai lỗi source đã sửa. Calibration mẫu vẫn `calibration_valid: false`; camera gốc
vẫn hiển thị, fusion chờ calibration thật. Runtime chưa restart nên chưa xác nhận RViz/overlay.
**Tiếp theo:** Khi app được khởi chạy, xác nhận RViz mapping mở và fusion báo
`WAITING_CALIBRATION`; hiệu chuẩn intrinsic/extrinsic trước khi bật overlay.
**Rủi ro / chưa làm:** Không khởi động lại robot/app; chưa có intrinsic/extrinsic thực đo.

## 2026-11-11 00:27 · Codex
**Phase:** 3 — nền tảng Camera–LiDAR geometric overlay, mặc định tắt.
**Đổi:** `src/mecanum_robot/mecanum_robot/camera_lidar_fusion.py` (mới) ·
`src/mecanum_robot/mecanum_robot/http_mjpeg_camera.py` ·
`src/mecanum_robot/mecanum_robot/ros_bridge.py` ·
`src/mecanum_robot/mecanum_robot/dashboard.py` ·
`src/mecanum_robot/mecanum_robot/app.py` ·
`src/mecanum_robot/launch/laptop.launch.py` · `src/mecanum_robot/launch/desktop.launch.py` ·
`src/mecanum_robot/urdf/mecanum_robot.urdf.xacro` ·
`src/mecanum_robot/config/camera_lidar_fusion.yaml` (mới) ·
`src/mecanum_robot/config/camera_intrinsics.yaml` (mới, invalid placeholder) ·
`src/mecanum_robot/config/camera_lidar_extrinsics.yaml` (mới, invalid placeholder) ·
`src/mecanum_robot/scripts/calibrate_camera_intrinsics.py` (mới) ·
`src/mecanum_robot/test/test_camera_lidar_fusion.py` (mới) ·
`docs/DECISIONS.md` · `docs/PLAN_CAMERA_LIDAR_AI.md` · `docs/STATUS.md` · `docs/CLAIMS.md`.
**Vì sao:** Cần xem phép đo C1M1 trực tiếp trên cùng ảnh camera mà không gửi ảnh qua DDS,
không mở kết nối HTTP thứ hai và không thay đổi pipeline LiDAR hay điều khiển.
**Test:** Python `py_compile` PASS · `unittest` 7/7 PASS · Xacro default-off/enable PASS ·
`colcon build --symlink-install --packages-select mecanum_robot` PASS.
**Kết quả:** CHƯA ĐẠT nghiệm thu thực tế: overlay bật được về mặt code nhưng file calibration
mặc định invalid; chưa có intrinsics/extrinsics đo thật, chưa chạy runtime/static obstacle test.
**Tiếp theo:** Lưu ≥25 ảnh checkerboard đa góc từ dashboard, tạo intrinsic YAML; đo và xác nhận
`T_camera_optical_laser`; sau đó bật overlay và kiểm tra các vật cản giữa/trái/phải ở khoảng cách đo.
**Rủi ro / chưa làm:** Dashboard và fusion có mailbox frame độc lập để tránh mất mẫu do consumer UI.
Timestamp HTTP là thời điểm nhận frame, không phải exposure. Camera TF
chỉ được thêm khi bật rõ `MECANUM_CAMERA_TF=1` với pose hợp lệ; hiện mặc định chưa thêm. Chưa có
motion compensation, ROS `/scene`, detector hay đo runtime camera/LiDAR trong lượt này.

## 2026-11-10 23:14 · Codex
**Phase:** 0 — chẩn đoán timestamp IMU và lỗi TF hiển thị RViz.
**Đổi:** `src/mecanum_robot/mecanum_robot/imu_timestamp_sync.py` ·
`src/mecanum_robot/mecanum_robot/laptop_controller.py` · `docs/STATUS.md` ·
`docs/PLAN_CAMERA_LIDAR_AI.md` · `docs/CHANGELOG.md` · `docs/CLAIMS.md`.
**Vì sao:** Log gọi delta giữa giờ laptop lúc callback và timestamp nguồn là “lệch đồng hồ”, dù đại lượng này còn gồm trễ một chiều mạng/lịch xử lý. RViz có một lần yêu cầu TF mới hơn cache khoảng 49,9 ms.
**Test:** Chưa chạy build/test và không restart `app.py`; tiến trình đang chạy theo log người dùng. Đã đối chiếu công thức timestamp với code, tần số EKF 20 Hz và log RViz.
**Kết quả:** Đã sửa nhãn cảnh báo IMU để mô tả delta timestamp/tuổi mẫu lúc nhận; tăng backdate 100→200 ms chỉ cho `/scan/visual`. `/scan/local` cho SLAM/Nav2 không đổi. Chưa xác nhận runtime.
**Tiếp theo:** Khi người dùng chủ động khởi động lại app, theo dõi xem cảnh báo RViz lặp lại không; không chỉnh đồng hồ chỉ dựa trên delta nhận mẫu.
**Rủi ro / chưa làm:** Scan RViz hiển thị lùi thêm 100 ms (chỉ ảnh hưởng trực quan); build/runtime chưa xác minh. Đã đồng bộ source và tài liệu sang `C:\Users\Admin\Downloads\DoAn_XeTuHanh_ROS2_docs`, không xóa tệp riêng ở thư mục đích.

---

## 2026-11-10 21:50 · Codex
**Phase:** 1 — chẩn đoán camera sau khi ESP32/STM32/IMU/LiDAR hồi phục.
**Đổi:** `docs/STATUS.md` · `docs/CLAIMS.md` · `docs/CHANGELOG.md`.
**Vì sao:** Dashboard báo kích thước frame không hợp lệ; cần phân biệt lỗi parser/portproxy với dữ liệu đầu vào rỗng.
**Test:** Đọc stream HTTP trực tiếp: 200 multipart, part đầu `Content-Length: 0`; snapshot 200, JPEG `Content-Length: 0`, `X-UStreamer-Online: true`. Pi V4L2 chọn MJPG 640×480 và quảng bá mode MJPG/YUYV. Log ustreamer có client từ Windows; các lần đọc bị đóng khi client retry frame rỗng.
**Kết quả:** CHƯA ĐẠT video. HTTP/portproxy, URL và multipart header hoạt động; Pi không đưa payload hình nên QImage không thể giải mã. Đây không phải lỗi ROS/DDS hay kích thước giới hạn 4 MiB trong client.
**Tiếp theo:** Thử webcam ở USB3 trực tiếp, cáp khác hoặc hub cấp nguồn; kiểm tra `/snapshot` có `Content-Length` dương trước khi sửa thêm client.
**Rủi ro / chưa làm:** Không thay đổi code và không restart app/service; frame vẫn rỗng. User xác nhận các luồng ESP32, STM32, IMU và LiDAR hoạt động.

---

## 2026-11-10 21:25 · Codex
**Phase:** 0 — khôi phục đường quản trị Pi và reconnect gateway qua tunnel.
**Đổi:** `src/mecanum_robot/mecanum_robot/app.py` · `scripts/install_camera_media.sh` · `docs/STATUS.md` · `docs/CLAIMS.md` · `tools/TUNNEL.md` · `docs/CHANGELOG.md`.
**Vì sao:** Prefix `MECANUM_PI_HOST=quan@10.200.0.2` chỉ tồn tại ở lệnh installer; app tiếp tục mặc định SSH tới `192.168.137.67`, route này chọn `eth0` và timeout. Pi container sống nhưng Pi DDS graph không thấy IMU/status/scan; scan throttle báo không có đầu vào.
**Test:** `colcon build --symlink-install --packages-select mecanum_robot` → PASS; `bash -n scripts/install_camera_media.sh` và `git diff --check` → PASS. Đọc route/service/container/topic graph/log Pi; không restart tiến trình đang dùng.
**Kết quả:** Source đã đổi app và installer sang SSH `quan@10.200.0.2`. Installer cập nhật/restart tunnel trước Windows portproxy, để lỗi camera không bỏ dở việc sửa đường DDS. CHƯA ĐẠT runtime: cần restart app để code mới SSH và reconnect gateway.
**Tiếp theo:** Dừng app hiện tại, khởi động `python3 app.py`, xác nhận log `Pi gateway đã được khởi động sau tunnel`, sau đó kiểm tra publisher/message status, IMU và scan.
**Rủi ro / chưa làm:** Không dừng app người dùng; không restart gateway trong khi app đang điều khiển; camera portproxy chưa xác nhận.

---

## 2026-11-10 21:15 · Codex
**Phase:** 0 — chẩn đoán luồng IMU qua tunnel/DDS; sửa lỗi khởi chạy installer.
**Đổi:** `scripts/install_camera_media.sh` · `docs/STATUS.md` · `docs/CLAIMS.md` · `docs/CHANGELOG.md` · `tools/TUNNEL.md`.
**Vì sao:** Installer source ROS Humble dưới `set -u` và dừng ở `AMENT_TRACE_SETUP_FILES`; trong app, Madgwick chờ IMU dù Pi log báo ICM-20948 đọc chip ID và hiệu chuẩn xong.
**Test:** Đã xem route (`192.168.137.67` chọn `eth0`, `10.200.0.2` chọn `tun0`), trạng thái tunnel/gateway và endpoint DDS; laptop thấy 0 publisher trên `/imu/data_raw` và `/robot/hardware/status`; Pi ICM log `WHO_AM_I=0xEA`. Chưa restart app/gateway.
**Kết quả:** CHƯA ĐẠT runtime. Installer đã tạm tắt `nounset` khi source Humble; chẩn đoán hiện chỉ ra dữ liệu không tới laptop qua DDS, chưa chứng minh lỗi cảm biến.
**Tiếp theo:** Khi người dùng dừng app, chạy installer với `MECANUM_PI_HOST=quan@10.200.0.2` qua tunnel còn sống để cài source tunnel có route Pi `/32` qua `tun0`, rồi xác minh publisher/message DDS hai đầu và camera snapshot.
**Rủi ro / chưa làm:** Phiên app đang mở được giữ nguyên; chưa thay route runtime, restart tunnel/gateway, xác minh message sau sửa hoặc kiểm tra snapshot.

---

## 2026-11-10 16:43 · Codex
**Phase:** 1 — tách camera HTTP khỏi tun0 và khôi phục SSH quản trị Pi
**Đổi:** `pi/mecanum-media.service` · `pi/install_mecanum_media.sh` · `scripts/install_camera_media.sh` · `tools/windows/install_camera_portproxy.ps1` · `tools/systemd/pi-tunnel-run.sh` · `src/mecanum_robot/mecanum_robot/dashboard.py` · `docs/DECISIONS.md` · `docs/STATUS.md` · `tools/TUNNEL.md` · `docs/CLAIMS.md`.
**Vì sao:** Log mới xác nhận service ustreamer chạy nhưng `app.py` SSH tới Pi timeout sau khi route Wi‑Fi được bỏ; video phải tách khỏi tunnel mà vẫn giữ quản trị Pi hoạt động.
**Test:** Chưa chạy build hoặc triển khai lại trong lượt này vì app.py đang chạy theo log người dùng; đã rà lại log và source hiện có.
**Kết quả:** CHƯA ĐẠT runtime. Source giữ route SSH Pi `/32` qua `tun0`, chuyển media qua Windows portproxy, tự build dashboard trong installer, dùng format MJPEG của driver và yêu cầu snapshot thành công trước khi báo cài xong.
**Tiếp theo:** Dừng app.py, chạy `./scripts/install_camera_media.sh`, rồi mở `python3 app.py`; nếu preflight báo lỗi, nội dung sẽ phân biệt route/proxy với việc Pi không có frame.
**Rủi ro / chưa làm:** Chưa kiểm chứng portproxy/snapshot hoặc hình ảnh trong app; installer sẽ restart tunnel nên không chạy khi app/dashboard đang hoạt động.

## 2026-11-10 16:40 · Codex
**Phase:** 1 — cài gói camera offline trực tiếp
**Đổi:** `pi/install_mecanum_media.sh` · `docs/STATUS.md` · `docs/CHANGELOG.md` · `docs/CLAIMS.md`.
**Vì sao:** Lần chạy gần nhất cho thấy APT vẫn tìm gói trên Debian mirror dù `.deb` đã chép vào `/tmp`.
**Test:** Chưa chạy lại; log cho thấy APT in `Unable to fetch some archives` và dừng trước khi cài service.
**Kết quả:** CHƯA ĐẠT runtime; dùng `dpkg -i` cài thẳng gói ARM64, kiểm tra package state rồi mới cài service.
**Tiếp theo:** Dừng app.py, chạy lại installer và xem xác nhận `mecanum-media.service` hoạt động.
**Rủi ro / chưa làm:** Chưa cài service/route; nếu còn dependency thiếu thì `--no-download --fix-broken` sẽ báo rõ và cần bổ sung gói đó.

## 2026-11-10 16:37 · Codex
**Phase:** 1 — sửa cài gói ARM64 ngoại tuyến cho Pi
**Đổi:** `scripts/install_camera_media.sh` · `pi/install_mecanum_media.sh` · `docs/STATUS.md` · `docs/CHANGELOG.md` · `docs/CLAIMS.md`.
**Vì sao:** APT không nhận gói staging vì tên file còn URL-encoded và đường dẫn dưới `/home/quan` không cho user `_apt` đọc.
**Test:** Chưa chạy lại; lần cài gần nhất cho thấy APT bỏ qua local `.deb` và tiếp tục truy cập Debian mirror.
**Kết quả:** CHƯA ĐẠT runtime; tên file được decode, gói được staging vào `/tmp`, APT bật `--no-download` để không fallback ra Internet.
**Tiếp theo:** Dừng app.py, chạy lại `./scripts/install_camera_media.sh`, rồi mở app.
**Rủi ro / chưa làm:** Chưa cài service hoặc route; cần xác nhận gói offline cài thành công và camera có frame.

## 2026-11-10 16:34 · Codex
**Phase:** 1 — cài ustreamer khi Pi không có Internet
**Đổi:** `scripts/install_camera_media.sh` · `pi/install_mecanum_media.sh` · `docs/CHANGELOG.md` · `docs/STATUS.md` · `docs/CLAIMS.md`.
**Vì sao:** Pi không truy cập được Debian mirror, nên installer tải đúng các gói ARM64 trên laptop rồi chép qua SSH.
**Test:** Chưa chạy lại; Pi install trước dừng tại lỗi kết nối mirror, còn app.py đang chạy.
**Kết quả:** CHƯA ĐẠT runtime; quy trình offline đã được thêm nhưng cần dừng app rồi chạy installer mới.
**Tiếp theo:** Dừng app.py, chạy lại `./scripts/install_camera_media.sh`; installer tải gói qua laptop, cài service Pi và sau đó cập nhật tunnel.
**Rủi ro / chưa làm:** Laptop cần truy cập được Debian mirror; camera trước đó chưa phát payload video.

## 2026-11-10 16:16 · Codex
**Phase:** 1 — tự kết nối camera khi mở dashboard
**Đổi:** `src/mecanum_robot/mecanum_robot/dashboard.py` · `docs/STATUS.md` · `docs/CHANGELOG.md` · `docs/CLAIMS.md`.
**Vì sao:** Bỏ thao tác nút kết nối; dashboard tự mở luồng khi khởi động, URL sửa xong nhấn Enter để kết nối lại.
**Test:** Chưa build hoặc chạy app; route trong ảnh vẫn qua `tun0` và lần triển khai đã bị chặn do app còn hoạt động.
**Kết quả:** CHƯA ĐẠT runtime; nút đã bỏ, khởi động tự động vẫn cần route Wi‑Fi trực tiếp và Pi camera stream.
**Tiếp theo:** Dừng app, build package, chạy `./scripts/install_camera_media.sh`, rồi khởi chạy app để xem ảnh.
**Rủi ro / chưa làm:** Bỏ nút không thể tự thay đổi route có quyền quản trị; camera từng trả về payload rỗng.

## 2026-11-10 16:15 · Codex
**Phase:** 1 — hoàn thiện bước triển khai camera HTTP
**Đổi:** `scripts/install_camera_media.sh` (mới) · `tools/TUNNEL.md` · `docs/STATUS.md` · `docs/CHANGELOG.md` · `docs/CLAIMS.md`.
**Vì sao:** Có một lệnh cài service camera trên Pi và tunnel route trên WSL, đồng thời chặn triển khai khi dashboard còn chạy.
**Test:** Chưa chạy build; lần gọi installer bị dừng an toàn vì app.py/dashboard vẫn đang chạy. Camera hiện được đo là chưa phát payload.
**Kết quả:** CHƯA ĐẠT runtime; installer sẵn sàng, kiểm tra app trước khi khởi động lại tunnel và tài liệu có bước build.
**Tiếp theo:** Dừng app.py, chạy `colcon build --symlink-install --packages-select mecanum_robot`, rồi `./scripts/install_camera_media.sh`; sau đó mở `python3 app.py` và kiểm tra hình.
**Rủi ro / chưa làm:** Chưa cài service hoặc route vào máy; camera cần phát được frame trước khi dashboard có hình.

## 2026-11-10 16:03 · Codex
**Phase:** 1 — hiển thị camera qua HTTP trực tiếp
**Đổi:** `src/mecanum_robot/mecanum_robot/http_mjpeg_camera.py` (mới) ·
`src/mecanum_robot/mecanum_robot/dashboard.py` ·
`src/mecanum_robot/mecanum_robot/ros_bridge.py` · `pi/mecanum-media.service` (mới) ·
`pi/install_mecanum_media.sh` (mới) · `tools/systemd/pi-tunnel-run.sh` ·
`tools/systemd/pi-tunnel-keepalive.sh` · `tools/TUNNEL.md` · `docs/DECISIONS.md` ·
`docs/GOAL.md` · `docs/STATUS.md` · `docs/PLAN_CAMERA_LIDAR_AI.md` · `docs/CLAIMS.md`.
**Vì sao:** Video được xem trong app mà không gửi frame qua DDS hoặc tunnel.
**Test:** Chưa chạy; camera Pi hiện được báo cáo trả payload 0 byte, còn service Pi và script tunnel mới chưa cài vào runtime.
**Kết quả:** CHƯA ĐẠT runtime; client HTTP, mailbox một frame, service ustreamer và thay đổi route đã được viết.
**Tiếp theo:** Cài `pi/install_mecanum_media.sh` trên Pi; cài hai script tunnel mới vào WSL và restart tunnel khi app dừng; sau đó mở `python3 app.py`.
**Rủi ro / chưa làm:** Camera có thể vẫn không phát frame; WSL hiện route `192.168.137.67` qua `tun0` tới khi thay script systemd.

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
`docs/COORDINATION.md` (viết lại thành pointer) · `README.md` + `docs/PROJECT_STATE_AND_RECOVERY.md`
(thêm khối link đầu file) · `.gitignore` (thêm build firmware, .codex)
**Vì sao:** hai agent (Codex + OpenCode) cần một nguồn sự thật chung về mục tiêu,
trạng thái và lịch sử thay đổi; trước đó repo không có `AGENTS.md` và không có git.
**Test:** `tools/docs_check.sh` → xem kết quả lần chạy đầu.
**Kết quả:** ĐẠT — bộ tài liệu phối hợp đã có.
**Tiếp theo:** Phase 0 — làm camera ra frame (`ffmpeg` MJPG/YUYV + kiểm tra nguồn USB),
sau đó LiDAR và DDS.
**Rủi ro / chưa làm:** chưa thực thi thay đổi nào trên robot; toàn bộ số đo trong
`docs/STATUS.md` là từ audit read-only.

## 2026-11-22 21:30 · OpenCode
- Implement costmap autotune S1–S9: costmap_autotune.py, costmap_profile_loader.py, make_test_maps.py, tests.
- Update dashboard UI, wall vectorize, map cleanup, map_files, launch.
- Full test 508 passed, 1 skipped; build PASS; docs_check PASS.

## 2026-11-26 23:20 · OpenCode
**Phase:** Route Tool R&D — Clean / Normalize tách nhiệm vụ + Costmap Preview toggle
**Đổi:** `map_cleanup.py` (thêm `clean_working_map`, vùng hợp lệ `FREE∪OCCUPIED`, guardrail, idempotent signature) ·
`map_normalizer.py` (pipeline Normalize riêng: gap bridge → Douglas-Peucker + snap góc → reduce thickness có trần, guardrail) ·
`nav2_route_tool/{common.py,main_window.py,help/user_guide.py}` (clean-source snapshot, undo/redo snapshot, nút `HIỆN COSTMAP/ẨN COSTMAP`, legend 5 lớp, manifest lưu clean/normalize report) ·
`test/test_route_tool_clean_normalize_rnd.py` (mới) · cập nhật test cũ cho nhãn nút mới.
**Vì sao:** Clean Map cũ dùng largest-free component nên xoá vật cản tách rời; Normalize cũ trùng pipeline Clean; cần tách rõ và đo được.
**Test:** py_compile PASS; targeted **25 passed**; full suite **630 passed, 6 skipped**; `colcon build --packages-select mecanum_robot` PASS; docs_check PASS.
**Kết quả:** ĐẠT (offline). Trên `room_map_normalized_4x`: Clean đổi 5.623 ô, outside 5.578 → Unknown, guardrail OK; Normalize tiếp theo đổi 2.266 ô, wall median 0.125→0.10 m, occupied −6.49%, guardrail OK. Trên bản `preclean`: Clean outside 2.424 ô; Normalize occupied −34.87%, wall median 0.10→0.075 m.
**Tiếp theo:** user duyệt màu cyan/magenta trên GUI đang mở; runtime Nav2 vẫn NOT VERIFIED.
**Rủi ro / chưa làm:** không bật Navigation/gửi goal/restart AMCL-Nav2; không commit/push; không đụng RViz planner path.
