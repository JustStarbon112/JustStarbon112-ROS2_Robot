# Tunnel WSL ↔ Raspberry Pi — luôn tồn tại

Tài liệu này mô tả cách tunnel được dựng và **tự phục hồi**, để bạn không
phải bật tay mỗi lần WSL reboot hay Pi mất mạng.

## Sơ đồ

```text
Windows 192.168.137.1 ──Wi-Fi── Raspberry Pi 192.168.137.67
        │  (Windows Mobile Hotspot)            │
        │                                      │ ESP32 + STM32 + IMU + camera + LiDAR
        │                                      ▼
        ├── netsh portproxy 172.26.128.1:2222 ─┐  SSH bootstrap
        └── netsh portproxy 172.26.128.1:8080 ─┼─ camera HTTP only
                                                │
WSL2 ── tun0 10.200.0.1 ⇄ 10.200.0.2 ──────────┘
        (SSH TUN, đi qua relay 127.0.0.1:2222 → Windows ssh.exe → Pi)
```

Toàn bộ traffic ROS 2 / DDS giữa laptop và Pi đi qua `tun0`. Không có tunnel
thì ESP32/STM32 sẽ OFFLINE trên dashboard.

## Thành phần (đều `enable` = tự lên khi boot)

### Trên WSL2

| Đơn vị | Vai trò |
|---|---|
| `pi-tunnel.service` | Giữ phiên SSH TUN tới Pi. `Restart=always`, phụ thuộc `pi-portproxy-relay.service`. |
| `pi-portproxy-relay.service` | Relay TCP `127.0.0.1:2222` → Pi:22 qua `ssh.exe` của Windows. Không phụ thuộc firewall Windows. **Khi port 2222 đã có người phục vụ** (WSL `localhostForwarding` hoặc `netsh portproxy`), script phải **giữ tiến trình sleep, KHÔNG exit** — vì `pi-tunnel.service` có `Requires=` trên relay, relay exit ⇒ systemd kéo tunnel xuống ⇒ `tun0` bị xóa ⇒ mất SSH/DDS tới Pi. Guard `port_in_use()` trong `~/.local/bin/pi_portproxy_relay.py` xử lý việc này (sửa 2026-11-21). |
| `pi-tunnel-keepalive.timer` | Sau boot và mỗi **30 giây** kiểm tra TUN, route, TCP tới SSH của Pi **và Fast DDS UDP/11812**; xác nhận 3 lần trước khi restart tunnel để bỏ qua lỗi TCP đơn lẻ. |
| `fastdds-discovery.service` (systemd hệ thống) | FastDDS Discovery Server bind/advertise `10.200.0.1:11812`; tự chạy khi boot, khởi động lại sau crash; **không** khởi động lại theo tunnel nữa (ADR-040). |

### Trên Raspberry Pi

| Đơn vị | Vai trò |
|---|---|
| `pi-mecanum-gateway.service` | Khởi động container ở chế độ detached để systemd không giữ lệnh `docker run` attach tới khi bị kết thúc 137. |
| `pi-mecanum-gateway-check.timer` | Sau boot và mỗi **30 giây** kiểm tra container; nếu dừng thì dựng lại. Các node ROS có respawn riêng. |
| `wsl-tun0.service` | Tạo interface `tun0` persistent phía Pi (`10.200.0.2/30`) cho phiên SSH gắn vào. |

File nguồn nằm trong `tools/systemd/` của repo này.

### Địa chỉ Wi‑Fi của Pi và luồng video

Tunnel dùng `10.200.0.2` để kiểm tra tunnel và DDS. WSL2 NAT không thể truy cập
ổn định trực tiếp mạng hotspot của Windows; vì vậy route SSH quản trị tới
`192.168.137.67/32` được đặt qua `tun0`, còn HTTP camera được chuyển riêng qua
Windows portproxy `<WSL Windows gateway>:8080` → Pi `192.168.137.67:8080` trên Wi‑Fi.
Video không đi qua `tun0`. `pi-tunnel-run.sh` khôi phục route SSH sau mỗi lần
tạo lại tunnel; keepalive kiểm tra đầu tunnel `10.200.0.2:22`.

Video được phục vụ bởi `pi/mecanum-media.service` tại `Pi:8080/stream` (640×480,
tối đa 6 fps; ADR-118 giảm từ 10 fps để giảm decode/CPU laptop). Dashboard tự kết nối qua
`http://<WSL Windows gateway>:8080/stream`;
worker giữ đúng frame mới nhất và ảnh không được publish qua ROS/DDS. Installer
cũng yêu cầu một snapshot thành công qua portproxy trước khi báo cài đặt xong.
Nếu đổi địa chỉ Pi, đặt `MECANUM_PI_HOST`/`MECANUM_CAMERA_URL` tương ứng rồi cài lại.

Để cài/cập nhật, dừng `app.py` rồi chạy trong WSL:

```bash
cd ~/DoAn_XeTuHanh_ROS2
./scripts/install_camera_media.sh
```

Script tự build dashboard, chép và bật service trên Pi (sudo sẽ hỏi trên Pi), cài script
tunnel mới vào WSL, khởi động lại tunnel và kiểm tra route SSH/DDS; sau đó mới cấu hình
Windows portproxy/firewall qua UAC và kiểm tra camera snapshot. Lỗi cấu hình camera không
ngăn tunnel route được cập nhật trước đó.
Sau bước cài một lần này, khởi động như thường lệ bằng `python3 app.py`.

### Camera không hiện sau khi khởi động lại máy (2026-11-16)

Triệu chứng: Pi vẫn phát (`curl http://10.200.0.2:8080/snapshot` → 200) nhưng `curl http://<gateway>:8080/snapshot`
timeout; `netstat -ano` trên Windows KHÔNG có `<gateway>:8080 LISTENING` dù `netsh interface portproxy show v4tov4`
vẫn liệt kê rule. Nguyên nhân: `iphlpsvc` khởi động trước khi card vEthernet WSL có địa chỉ gateway ⇒ không bind.
Chữa: PowerShell (Run as Administrator) `Restart-Service iphlpsvc`.
Tự động: `app.py` thăm dò lúc mở (chỉ mở kết nối TCP tới Pi:8080 qua tunnel, không lấy ảnh qua tunnel) và nếu cần
bật hộp UAC để restart iphlpsvc (`mecanum_robot/portproxy_check.py`, tắt bằng `MECANUM_FIX_PORTPROXY=0`);
`install_camera_portproxy.ps1` cài thêm task `MecanumPortproxyRefresh` (SYSTEM, mỗi 2 phút sau đăng nhập, chỉ
restart khi địa chỉ WSL đã có mà listener thiếu) — chạy lại script cài một lần để có task.

### Chế độ 3D: camera_hub giữ một luồng video (ADR-017)

Khi chạy `MECANUM_CAMERA_3D=1 python3 app.py`, `camera_hub` (laptop) mở **một** kết nối MJPEG tới
Pi qua portproxy (không qua `tun0`, hub từ chối nếu route đi tunnel) và phát lại ở
`http://127.0.0.1:8090/{stream,snapshot,state}`. Dashboard tự đổi sang hub; Pi vẫn chỉ có 1 client
(kiểm tra: `curl -s http://127.0.0.1:8080/state` trên Pi → `"clients": 1`). Không ai dùng 10 s ⇒ hub ngắt.

### ADR-118: lọc scan trên Pi trước tunnel

`scan_throttle` nhận `/scan_full` (raw, Pi-local), giới hạn 7 Hz, decimate 2 và có thể
lọc range/speckle trước khi phát `/scan` cho laptop. `hardware_bridge` **không** dùng
`/scan` đã lọc; safety interlock đọc `/scan_full` thô 360 tia để không phụ thuộc filter.
`filter_enabled` mặc định `false` — chỉ bật sau khi so sánh `/scan_full` với `/scan` và
test vật cản gần/người đi qua trên Pi thật. Không đổi `nav2_params.yaml` hay TF/EKF.

### Tắt Wi‑Fi power save trên Pi (đo 2026-11-14)

Raspberry Pi OS bật power save cho `wlan0` mặc định. Khi bật, RTT `tun0` dao động mạnh
(TB ~25 ms, đỉnh 242 ms ngay cả khi tải thấp — `docs/RESOURCE_AUDIT_2026-11-14.md`).
Tắt bền qua reboot (profile NetworkManager tên `preconfigured`; không làm rớt kết nối):

```bash
ssh quan@10.200.0.2 'sudo nmcli con mod preconfigured 802-11-wireless.powersave 2 && \
  sudo iw dev wlan0 set power_save off && /usr/sbin/iw dev wlan0 get power_save'
```

Kiểm tra: `/usr/sbin/iw dev wlan0 get power_save` (SSH không sudo thiếu `/usr/sbin` trong PATH) phải là `Power save: off`. Sau khi flash lại thẻ nhớ,
chạy lại lệnh này.

## DDS qua tunnel — FastDDS Discovery Server

Tunnel SSH **không mang multicast**. Discovery mặc định của ROS 2 dựa vào
multicast + dò cổng unicast, nên qua tunnel nó chỉ thông một chiều: Pi thấy
subscription của laptop, nhưng laptop không thấy publisher của Pi. Khi đó
ESP32/STM32/IMU hiện **OFFLINE** dù dữ liệu vẫn có trên Pi.

Vì vậy toàn bộ DDS dùng **một Discovery Server** cố định:

| Thành phần | Địa chỉ |
|---|---|
| Server (`fastdds-discovery.service`, systemd hệ thống trên WSL) | `10.200.0.1:11812`, domain 17 |
| Node trên laptop (controller, dashboard, RViz) | `ROS_DISCOVERY_SERVER=10.200.0.1:11812` |
| Node trên Pi (container gateway) | `ROS_DISCOVERY_SERVER=10.200.0.1:11812` |

Laptop và Pi cùng kết nối tới server qua `tun0`; Fast DDS được giới hạn vào
địa chỉ tunnel để không quảng bá locator của interface WSL NAT hoặc Wi-Fi.

`app.py` xác nhận tunnel Pi, systemd service và UDP socket trước khi mở
dashboard. `pi-tunnel-keepalive.timer` cũng giám sát cả SSH tunnel lẫn Discovery
Server; TCP SSH còn sống một mình không được coi là ROS đã khỏe. Route quản trị
Pi `192.168.137.67/32` được tạo bởi `pi-tunnel-run.sh` sau khi `tun0` lên. Nếu
`ip route get 192.168.137.67` chọn `eth0` thay vì `tun0`, source mới chưa được cài
hoặc tunnel chưa được dựng lại. App và installer mặc định SSH tới `quan@10.200.0.2`;
camera proxy vẫn dùng địa chỉ Wi‑Fi của Pi. `MECANUM_PI_HOST=...` chỉ có hiệu lực cho
một lệnh shell nếu không export, nên phải đặt riêng cho installer và app khi override.
Cấu hình cũ
FastDDS trên `0.0.0.0:11811` đã được thay bằng endpoint cố định ở trên. Từ 2026-11-19 (ADR-040) `fastdds-discovery.service` **không** còn `PartOf=pi-tunnel.service`: khi tunnel rớt rồi nối lại (`tun0` tạo lại cùng IP), server giữ nguyên bảng discovery; khởi động lại theo tunnel từng làm dashboard mất khớp, ESP32/STM32 báo OFFLINE mãi. Cài/cập nhật unit phía laptop: `sudo ./tools/systemd/install_laptop_units.sh`. Watchdog IMU bỏ qua các đợt ping lỗi ngắn và chỉ xác nhận tunnel down sau 4 lần lỗi liên tiếp (tối thiểu 20 giây). Nếu bạn chạy node bằng tay:

```bash
source /opt/ros/humble/setup.bash
source ~/DoAn_XeTuHanh_ROS2/install/setup.bash
export ROS_DOMAIN_ID=17 ROS_LOCALHOST_ONLY=0
export ROS_DISCOVERY_SERVER=10.200.0.1:11812
export ROS_SUPER_CLIENT=TRUE        # bắt buộc cho ros2 CLI, xem mục "Lưu ý khi dùng ros2 CLI"
export FASTRTPS_DEFAULT_PROFILES_FILE=~/DoAn_XeTuHanh_ROS2/tools/fastdds/laptop.xml
```

> **ADR-117 (2026-12-04):** `laptop.xml` chỉ là template. IP `eth0` của WSL đổi
> theo phiên (ví dụ `172.30.66.16/20`) và **phải** nằm trong `interfaceWhiteList`,
> nếu không topic vẫn chạy qua SHM nhưng service lifecycle Nav2
> (`change_state`/`get_state`/bond) timeout, khiến controller/planner kẹt
> `inactive` và RViz không có costmap. App và launch con dùng
> `mecanum_robot.dds_health.ensure_fastdds_profile()` để sinh profile tại
> `$XDG_RUNTIME_DIR/mecanum_robot/fastdds/laptop.xml`. Khi chạy node bằng tay,
> ưu tiên khởi động qua `./run_robot.sh`; nếu không, xuất profile đã sinh:
>
> ```bash
> export FASTRTPS_DEFAULT_PROFILES_FILE="$(python3 -c \
>   'from pathlib import Path; from mecanum_robot.dds_health import ensure_fastdds_profile; print(ensure_fastdds_profile(Path.home()/"DoAn_XeTuHanh_ROS2"))')"
> ```
>
> Đổi IP WSL giữa phiên ⇒ phải restart participant (app) để nhận profile mới.

Kiểm tra server:

```bash
sudo systemctl status fastdds-discovery.service
ss -lun | grep 11812
journalctl -u fastdds-discovery.service -n 20 --no-pager
```

> **Lưu ý:** đừng bật lại profile FastDDS `initialPeersList`
> (`~/.config/fastdds/mecanum_laptop.xml`). Cách đó đã thử và không ổn định;
> Discovery Server mới là đường chính thức.

## Vì sao cần lớp keepalive

`Restart=always` của systemd phục hồi Discovery Server khi crash. Timer hệ thống
kiểm tra tunnel TCP và cổng UDP/11812 độc lập; nếu một thành phần không khỏe,
nó được khởi động lại mà không chủ động đụng đến phần cứng đang chạy trên Pi.

Container trên Pi dùng policy `unless-stopped`; systemd chạy Docker detached,
còn timer khởi động lại container nếu nó dừng. Health check không tự restart
phần cứng chỉ vì tunnel bị ngắt; `hardware_bridge` và ICM-20948 node có cơ chế
respawn riêng trong ROS launch.

## Lệnh dùng hằng ngày

```bash
pi-tunnel status          # xem trạng thái
pi-tunnel up              # bật (đã tự bật sau reboot thì không cần)
pi-tunnel down            # tắt thủ công (keepalive sẽ bật lại sau ~30s!)
```

Xem log:

```bash
journalctl -u pi-tunnel.service -f              # phía WSL
journalctl -u pi-portproxy-relay.service -f     # relay
journalctl -u pi-tunnel-keepalive.service -f    # kiểm tra TUN + TCP tới Pi
journalctl -u fastdds-discovery.service -f
journalctl -u pi-tunnel-keepalive.service -f
```

Trên Pi:

```bash
ssh quan@192.168.137.67 'sudo journalctl -u pi-mecanum-gateway-check.service -f'
ssh quan@192.168.137.67 'docker ps'             # container gateway
```

## Ba lớp kiểm tra trong `pi-tunnel-run.sh`

1. **L1 — dọn Pi**: `pi-tun-guard.sh` giết phiên `sshd-session` sót lại đang
   giữ `/dev/net/tun` (Pi chỉ có **một** interface `tun0`, nên phiên cũ chặn
   phiên mới) và bảo đảm `tun0` có đúng địa chỉ.
2. **L2 — mở phiên**: dò địa chỉ bootstrap nào nghien, mở SSH với `-w 0:0`,
   rồi **xác nhận bằng TCP thật** (không tin "có interface là sống").
3. **L3 — giám sát**: mỗi 10 giây kiểm tra TCP tới Pi; mất 8 lần liên tiếp thì
   báo lỗi để systemd restart.

## Tắt hẳn tunnel (khi thật sự không dùng robot)

```bash
sudo systemctl stop pi-tunnel-keepalive.timer   # tắt lớp bảo vệ trước
pi-tunnel down
```

Muốn dùng lại thì `pi-tunnel up` và
`sudo systemctl start pi-tunnel-keepalive.timer`.

> Lưu ý: tắt timer keepalive sẽ khiến WSL không bao giờ tự tắt được nếu
> tunnel còn bật. Nếu bạn muốn WSL giải phóng RAM, tắt cả hai.

## Khi tunnel vẫn không lên

1. Kiểm tra Pi còn sống không (từ Windows):
   `ping 192.168.137.67` — nếu mất thì vấn đề ở Wi-Fi/hotspot, không phải tunnel.
2. Kiểm tra container trên Pi còn chạy không:
   `ssh quan@192.168.137.67 'docker ps'`
3. Xem log trên Pi để biết ESP32/STM32/MPU có khởi tạo không:
   `ssh quan@192.168.137.67 'docker logs --tail 20 mecanum_hardware_gateway'`

## Quy trình cài lại từ đầu (nếu WSL bị reset)

```bash
# 1) Cài Discovery Server và giám sát tunnel/DDS trên WSL
cd ~/DoAn_XeTuHanh_ROS2/tools/systemd
sudo install -m 0755 fastdds-discovery.sh /usr/local/sbin/fastdds-discovery.sh
sudo install -m 0755 pi-tunnel-run.sh /usr/local/sbin/pi-tunnel-run.sh
sudo install -m 0755 pi-tunnel-keepalive.sh /usr/local/sbin/pi-tunnel-keepalive.sh
sudo install -m 0644 fastdds-discovery.service pi-tunnel.service pi-tunnel-keepalive.service pi-tunnel-keepalive.timer /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now fastdds-discovery.service pi-tunnel-keepalive.timer

# 2) Gateway trên Pi cần được cài bằng sudo riêng trên Pi.
```

Nếu muốn kiểm tra nhanh DDS mà không mở app: xem tuổi telemetry bằng một node
rclpy (đặt `ROS_DISCOVERY_SERVER=10.200.0.1:11812`) và đọc
`/robot/hardware/status` — `esp32_age_s` / `stm32_age_s` phải dưới 1 giây.

### Lưu ý khi dùng `ros2` CLI

Client thường của Discovery Server chỉ nhận endpoint khớp với chính nó, nên `ros2 topic list`
**rỗng** nếu thiếu `ROS_SUPER_CLIENT=TRUE` (đây là nguyên nhân thật của "topic list rỗng"
ngày 2026-11-10, không phải DDS hỏng — ADR-012). Đặt biến đó thì `ros2 topic list/hz/echo`
thấy đủ topic Pi (đo 2026-11-14: `/scan_full` 10.04 Hz, `/imu/data_raw` 24.5 Hz). Không đổi Pi
sang `initialPeers` riêng lẻ: Pi và laptop phải cùng một cơ chế discovery.

- `ros2 node list` vẫn thấy đủ node của Pi.
- Muốn đọc dữ liệu, chỉ định rõ type:
  ```bash
  ros2 topic echo /robot/hardware/status std_msgs/msg/String \
    --once --qos-reliability reliable --qos-durability volatile --field data
  ```
- App (`python3 app.py`) không bị ảnh hưởng — nó dùng rclpy trực tiếp.

`/robot/bridge/esp32/rx` dùng QoS `RELIABLE`, `KEEP_LAST(1)`. Pi image mới phát
`/robot/bridge/stm32/rx` và `/robot/hardware/status` với QoS reliable; laptop
dùng subscriber BEST_EFFORT để tương thích cả image Pi cũ (BEST_EFFORT). Controller tiếp
tục dừng cập nhật odometry nếu encoder quá hạn; khi Pi status còn mới mà raw
telemetry laptop bị đứng, controller tạo lại subscriber DDS (giới hạn 5 giây
mỗi lần) thay vì reset board hoặc gateway.

Ngoài ra cần rule sudoers cho phép `pi-tunnel` điều khiển service mà không hỏi
mật khẩu: `/etc/sudoers.d/pi-tunnel` trên WSL và
`/etc/sudoers.d/pi-mecanum-gateway` trên Pi.

## Sự cố 2026-11-21: mất SSH Pi / IMU / LiDAR / DDS sau `run_robot.sh`

Triệu chứng: `ssh: connect to host 10.200.0.2 port 22: Connection timed out`,
`Không khởi động lại được gateway Pi`, `ros2 topic list` thấy tên topic nhưng
`Publisher count: 0`, IMU/LiDAR không có mẫu.

Nguyên nhân (đã xác nhận bằng `journalctl`/`systemctl`, không phải do code map/costmap):

1. `pi-portproxy-relay.service` crashloop: `OSError: [Errno 98] Address already in use`
   trên `127.0.0.1:2222` (WSL `localhostForwarding` đã chuyển portproxy Windows vào
   loopback WSL). `Restart=always` → restart mỗi ~3 s (restart counter tăng đều).
2. `pi-tunnel.service` có `Requires=pi-portproxy-relay.service` → mỗi lần relay restart,
   systemd **stop tunnel** → `tun0` bị xóa → route `10.200.0.2` rơi về `eth1`
   (mạng NAT) → SSH timeout. Tunnel service cũng restart liên tục theo relay.
3. DDS participant của gateway Pi được tạo lúc tunnel DOWN → không đăng ký với
   discovery server `10.200.0.1:11812` → dù topic có tên, `Publisher count: 0`.

Cách sửa (script tự làm: `bash tools/fix_tunnel_and_relay.sh`, hoặc `--check` để chỉ xem):

```bash
# 1. Relay: port 2222 bận thì giữ service active (sleep), KHÔNG exit.
#    (~/.local/bin/pi_portproxy_relay.py — guard port_in_use() + time.sleep(3600))
#    systemd tự restart lấy script mới trong ~3 s; relay lên active (running).
# 2. Tunnel: sudo -n systemctl restart pi-tunnel.service   (sudoers NOPASSWD sẵn)
#    → tun0 10.200.0.1/30 lên, `ip route get 10.200.0.2` phải thấy `dev tun0`.
# 3. DDS: ssh quan@10.200.0.2 "sudo -n docker restart mecanum_hardware_gateway"
#    → participant mới đăng ký discovery server; đợi ~12 s.
# 4. Verify (ROS_SUPER_CLIENT=TRUE + FASTRTPS profile laptop.xml):
ros2 topic info /scan_full        # Publisher count: 1
ros2 topic info /imu/data_raw     # Publisher count: 1
ros2 topic echo /robot/hardware/status --once
```

Số đo sau sửa 2026-11-21 23:18: `tun0 10.200.0.1/30`, route `dev tun0`,
SSH `quan@10.200.0.2` OK, 8/8 topic phần cứng `Publisher count: 1`
(`/scan_full /scan /imu/data_raw /robot/hardware/status` + 4 bridge topic),
relay `NRestarts` đứng yên (không tăng nữa). Chưa làm: Ollama `192.168.100.1:11434`
và camera portproxy `192.168.100.1:8080` — cần bật app/Quy tắc portproxy trên
**Windows** (từ WSL không sửa được `iphlpsvc`/UAC).

## Khôi phục Pi sau khi flash lại thẻ nhớ (đã làm 2026-11-13/14)

Thẻ nhớ mới (Raspberry Pi OS Bookworm 64-bit, user `quan`) mất toàn bộ phần phía Pi. Mã nguồn
luôn nằm trên laptop; Pi chỉ là bản deploy. Thứ tự đã dùng:

1. **SSH key + host key mới** (chạy trong terminal Ubuntu, nhập mật khẩu Pi một lần):
   `ssh-keygen -R 192.168.137.67; ssh-keygen -R 10.200.0.2; sudo ssh-keygen -R "[127.0.0.1]:2222" -f /root/.ssh/known_hosts`
   rồi chép `~/.ssh/id_ed25519.pub` + `~/.ssh/wsl_pi_tunnel.pub` vào `~quan/.ssh/authorized_keys`
   (qua `/mnt/c/Windows/System32/OpenSSH/ssh.exe`, vì WSL không tới thẳng mạng hotspot).
2. **IP cố định .67 hiển thị đúng trên Mobile hotspot:** Windows ICS không có DHCP reservation,
   nhưng cấp lại địa chỉ client xin. Profile NetworkManager `preconfigured` để `ipv4.method auto`
   và lease `/var/lib/NetworkManager/internal-*-wlan0.lease` chứa `ADDRESS=192.168.137.67`
   → Pi xin lại .67 mỗi lần kết nối (đã kiểm tra qua reboot). DHCP hotspot không gửi DNS nên
   profile có `ipv4.dns "8.8.8.8 1.1.1.1"`. Nếu Pi không ra Internet: tắt/bật Mobile hotspot.
3. **Phía Pi của tunnel:** `/etc/ssh/sshd_config.d/10-tunnel.conf` (`PermitTunnel point-to-point`),
   `/etc/systemd/system/wsl-tun0.service` (tạo `tun0` 10.200.0.2/30 cho user `quan`),
   `/usr/local/bin/pi-tun-guard.sh` (dọn `tun0` cũ, được `pi-tunnel-run.sh` gọi bằng `sudo -n`).
   Phía WSL không phải làm gì — `pi-tunnel.service` tự nối lại.
4. **Phần cứng:** `bash pi/setup_pi_host.sh` (udev, UART, I2C) + `echo i2c-dev | sudo tee
   /etc/modules-load.d/i2c-dev.conf`; reboot; kiểm tra `/dev/robot_esp32 /dev/robot_lidar /dev/serial0 /dev/i2c-1`.
5. **Docker + ROS 2 Humble:** `curl -fsSL https://get.docker.com | sudo sh; sudo usermod -aG docker quan`;
   trên laptop `./scripts/deploy_to_pi.sh` (rsync + build image `mecanum-robot-humble:local`,
   ~10 phút). Pi **không** cài ROS native — Humble chỉ chạy trong container.
6. **Service tự khởi động:** chép `tools/systemd/pi-mecanum-gateway{.service,-check.service,-check.timer}`
   vào `/etc/systemd/system/`, `pi-mecanum-gateway-{start,check}.sh` vào `/usr/local/sbin/`, rồi
   `sudo systemctl enable --now pi-mecanum-gateway.service pi-mecanum-gateway-check.timer`.
7. **Camera:** `bash pi/install_mecanum_media.sh` (ustreamer + `mecanum-media.service`, :8080).
8. **Giờ theo laptop:** `/etc/systemd/timesyncd.conf.d/99-mecanum.conf` = `NTP=10.200.0.1`
   (chrony laptop đã phục vụ, xem `scripts/configure_robot_time_sync.sh`).
9. **CPU performance:** `cpu-performance.service` (oneshot đặt governor `performance` mỗi lần boot;
   Bookworm không còn `cpufrequtils` cho `tools/tune_pi_realtime.sh`).
10. Gói chẩn đoán: `sudo apt install i2c-tools python3-serial python3-smbus`.
11. Tay cầm Bluetooth phải ghép lại bằng nút “Kết nối Bluetooth” trên dashboard.

## Portproxy camera theo gateway NAT động (2026-11-22)

Gateway WSL đổi (`172.26.128.1` → `172.30.64.1`) làm rule Windows cũ `172.26.128.1:8080`
vẫn tồn tại nhưng không còn ai lắng nghe ⇒ snapshot `http://<gateway>:8080` timeout; tab Điều khiển
và Trợ lý AI cùng chờ upstream `127.0.0.1:8090`. Không đụng tunnel/DDS: chỉ sửa rule HTTP dựa trên
địa chỉ gateway NAT hiện tại.

- `src/mecanum_robot/mecanum_robot/portproxy_check.py`: `stale_camera_portproxy()`, `wsl_subnet()`,
  `remember_wsl_gateway()`, `request_portproxy_rebind()`, `ensure_camera_portproxy()` — tự chạy lúc app
  khởi động, ghi gateway vào `C:\Users\Admin\AppData\Local\Temp\mecanum_wsl_gateway.txt`, xin UAC một lần.
- `tools/windows/install_camera_portproxy.ps1`: tham số optional, tự đọc gateway từ file trên hoặc
  `wsl.exe -e ip -4 route show default`; xoá mọi rule 8080 stale, add rule theo gateway, cập nhật firewall,
  copy vào `C:\ProgramData\Mecanum\install_camera_portproxy.ps1`, đăng ký scheduled task
  `MecanumPortproxyRefresh` chạy mỗi 2 phút.
- Nếu UAC bị từ chối, chạy tay trong PowerShell **Run as Administrator** (thay gateway bằng gateway hiện tại):
  `powershell -ExecutionPolicy Bypass -File tools/windows/install_camera_portproxy.ps1 -ListenAddress 172.30.64.1 -WslSubnet 172.30.64.0/24 -PiAddress 192.168.137.67`.
- Trạng thái 2026-11-22 00:54: code/test sẵn sàng, UAC chưa được duyệt trong phiên này ⇒ rule stale vẫn còn.
  Sau khi duyệt, kiểm `netsh interface portproxy show v4tov4` phải thấy `172.30.64.1 8080 → 192.168.137.67 8080`
  và `curl http://172.30.64.1:8080/snapshot` phải trả ảnh.



## ADR-151 — Discovery Server được làm mới mỗi lần mở app

Fast DDS 2.6 Discovery Server tích participant cũ qua mỗi lần tắt/bật app hoặc Nav2 (journal:
`DISCOVERY_DATABASE Error: Matching unexisting participant`, CPU server tăng dần) làm lifecycle/bond Nav2 trễ.
`app.py` và `./run_robot.sh --stop` restart `fastdds-discovery.service` nếu nó đã chạy ≥ 10 phút (cần
`/etc/sudoers.d/mecanum-discovery` do `sudo ./tools/systemd/install_laptop_units.sh` cài). Không restart khi tunnel rớt lúc
đang chạy. Tắt bằng `MECANUM_REFRESH_DISCOVERY=0`.

## ADR-152 — Discovery Server cục bộ cho Nav2/AMCL/SLAM
App chạy thêm `fast-discovery-server -i 1 -l 127.0.0.1 -p 11813` (user, log `$XDG_RUNTIME_DIR/mecanum_robot/local_discovery.log`).
Node laptop dùng `10.200.0.1:11812;127.0.0.1:11813`; Nav2/AMCL/SLAM dùng `;127.0.0.1:11813`. Lệnh `ros2` thủ công muốn thấy node
Nav2 phải dùng giá trị kép này (+ `--no-daemon`). Tắt: `MECANUM_LOCAL_DISCOVERY=0`.
