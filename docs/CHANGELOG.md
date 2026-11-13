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
