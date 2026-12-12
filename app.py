#!/usr/bin/env python3
"""One-click launcher for the control app and both hardware RViz windows."""

import json
import os
import fcntl
from pathlib import Path
import shlex
import signal
import socket
import subprocess
import sys
import time


WORKSPACE = Path(__file__).resolve().parent
sys.path.insert(0, str(WORKSPACE / "src" / "mecanum_robot"))
from mecanum_robot.dds_health import (
    dds_probe_env,
    ensure_fastdds_profile,
    parse_status_probe,
    wait_for_hardware_dds,
    tun_peer_alive,
)


def dds_topic_sample(*args, **kwargs):
    from mecanum_robot import dds_health
    return dds_health.dds_topic_sample(*args, **kwargs)


def _fresh_age(value, limit_s: float) -> bool:
    return isinstance(value, (int, float)) and 0.0 <= float(value) < limit_s


def _parse_slam_voxel_arg(argv):
    """ADR-079: tách cờ bật node fusion SLAM; không đổi env, chỉ forward xuống dashboard."""
    enabled = False
    for index in range(len(argv) - 1, -1, -1):
        if argv[index] == "--slam-voxel":
            enabled = True
            del argv[index]
    return enabled


def _parse_voxel_global_arg(argv):
    """ADR-080: tách cờ bật global Voxel Layer; dashboard đọc env do package app đặt."""
    enabled = False
    for index in range(len(argv) - 1, -1, -1):
        if argv[index] == "--voxel-global":
            enabled = True
            del argv[index]
    return enabled


def pi_hardware_status_visible(discovery_endpoint, workspace, timeout_s=5.0):
    raw = dds_topic_sample(discovery_endpoint, "/robot/hardware/status", workspace, timeout_s, field="data")
    if not raw:
        return False
    status = parse_status_probe(raw)
    if status is None or status.get("src") != "pi_hardware_bridge":
        return False
    return (
        status.get("esp32_connected") is True
        and _fresh_age(status.get("esp32_age_s"), 3.0)
        and status.get("stm32_connected") is True
        and _fresh_age(status.get("stm32_age_s"), 2.0)
    )


def hardware_dds_report(discovery_endpoint, workspace, include_imu=True, imu_timeout_s=15.0):
    report = {
        "ESP32/STM32 (/robot/hardware/status)": pi_hardware_status_visible(discovery_endpoint, workspace),
        "LiDAR (/scan_full)": dds_topic_sample(discovery_endpoint, "/scan_full", workspace) is not None,
    }
    if include_imu:
        report["IMU (/imu/data_raw)"] = dds_topic_sample(
            discovery_endpoint, "/imu/data_raw", workspace, timeout_s=imu_timeout_s
        ) is not None
    return report


def stop_process_group(process: subprocess.Popen) -> None:
    if process.poll() is not None:
        return
    for sig, timeout_s in (
        (signal.SIGINT, 5.0),
        (signal.SIGTERM, 2.0),
        (signal.SIGKILL, 1.0),
    ):
        if process.poll() is not None:
            return
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=timeout_s)
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def pi_reachable() -> bool:
    """True khi Raspberry Pi trả lời được qua đường tunnel (10.200.0.2).

    Thử MỌI peer trong MECANUM_STATIC_PEERS, không chỉ peer đầu tiên: peer đầu
    có thể là IP của máy 2 (máy điều khiển) thay vì Pi, lúc đó app sẽ tưởng
    tunnel đã sống rồi không bật, và ESP32/STM32 vẫn OFFLINE.
    """
    raw = os.environ.get("MECANUM_STATIC_PEERS") or "10.200.0.2"
    peers = [item.strip() for item in raw.split(",") if item.strip()]
    for peer in peers:
        for port in (11434, 22):
            try:
                with socket.create_connection((peer, port), timeout=2.0):
                    return True
            except OSError:
                continue
    return False


def discovery_server_ready() -> bool:
    """Require the persistent system Fast DDS service used by both machines."""
    endpoint = os.environ.get("MECANUM_DISCOVERY_SERVER", "10.200.0.1:11812")
    try:
        host, port = endpoint.rsplit(":", 1)
        service = subprocess.run(
            ["systemctl", "is-active", "--quiet", "fastdds-discovery.service"],
            timeout=3.0,
        )
        sockets = subprocess.run(
            ["ss", "-H", "-lun", f"sport = :{port}"],
            capture_output=True,
            text=True,
            timeout=3.0,
        )
        # systemd owns the configured service and the socket must actually be
        # bound. Avoid `ss -p`: an unprivileged app cannot see a root process's
        # PID, which made this check incorrectly report OFFLINE.
        return service.returncode == 0 and sockets.returncode == 0 and bool(sockets.stdout.strip())
    except (OSError, subprocess.SubprocessError, ValueError):
        return False


DISCOVERY_SERVICE = "fastdds-discovery.service"
DISCOVERY_STALE_AFTER_S = 600.0
DISCOVERY_SUDOERS_HINT = "sudo ./tools/systemd/install_laptop_units.sh"


def discovery_server_age_s(show_output: str, uptime_s: float) -> "float | None":
    """ADR-151: tuổi server từ `systemctl show -p ActiveState -p ActiveEnterTimestampMonotonic`."""
    values = dict(
        line.split("=", 1) for line in show_output.splitlines() if "=" in line
    )
    if values.get("ActiveState") != "active":
        return None
    try:
        entered_us = int(values.get("ActiveEnterTimestampMonotonic", "0"))
    except ValueError:
        return None
    if entered_us <= 0:
        return None
    return max(0.0, float(uptime_s) - entered_us / 1e6)


def should_refresh_discovery(age_s: "float | None", env=None) -> bool:
    env = os.environ if env is None else env
    if str(env.get("MECANUM_REFRESH_DISCOVERY", "1")).strip().lower() in ("0", "false", "no", "off"):
        return False
    return age_s is not None and age_s >= DISCOVERY_STALE_AFTER_S


def refresh_discovery_server_if_stale(runner=subprocess.run) -> bool:
    """ADR-151: Fast DDS 2.6 Discovery Server tích participant cũ qua mỗi lần bật/tắt app/Nav2.

    Lượt 19:55: server 120% CPU, 11 654 lỗi `Matching unexisting participant` từ 15:11; lifecycle Nav2
    (service/bond) phản hồi 7-40 s. Lượt tốt duy nhất (15:16) chạy ngay sau khi server mới khởi động.
    Chỉ gọi khi app vừa giữ khoá một-instance (chưa có node laptop) — KHÔNG restart lúc robot đang chạy.
    """
    try:
        show = runner(
            ["systemctl", "show", "-p", "ActiveState", "-p", "ActiveEnterTimestampMonotonic", DISCOVERY_SERVICE],
            capture_output=True, text=True, timeout=3.0,
        )
        uptime_s = float(Path("/proc/uptime").read_text().split()[0])
    except (OSError, subprocess.SubprocessError, ValueError, IndexError):
        return False
    age_s = discovery_server_age_s(getattr(show, "stdout", "") or "", uptime_s)
    if not should_refresh_discovery(age_s):
        return False
    minutes = int(age_s // 60)
    print(
        f"[app.py] Discovery Server đã chạy {minutes // 60}h{minutes % 60:02d}m; làm mới để xoá participant cũ "
        "(tránh Nav2 lifecycle/bond chậm) [ADR-151].",
        flush=True,
    )
    try:
        result = runner(
            ["sudo", "-n", "/usr/bin/systemctl", "restart", DISCOVERY_SERVICE],
            capture_output=True, text=True, timeout=15.0,
        )
    except (OSError, subprocess.SubprocessError):
        result = None
    if result is None or result.returncode != 0:
        print(
            "[app.py] Không làm mới được Discovery Server (thiếu quyền sudo NOPASSWD). Cài một lần: "
            f"{DISCOVERY_SUDOERS_HINT}  (tuỳ chọn, giúp phía Pi). Nav2/AMCL/SLAM đã dùng discovery cục bộ [ADR-152] nên vẫn chạy bình thường.",
            file=sys.stderr, flush=True,
        )
        return False
    print("[app.py] Đã làm mới Discovery Server; chờ Pi tham gia lại.", flush=True)
    return True


def wait_for_discovery_server(timeout_s: float = 12.0) -> bool:
    """Wait briefly for systemd to restore the UDP discovery endpoint."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if discovery_server_ready():
            return True
        time.sleep(0.5)
    return discovery_server_ready()



def tunnel_command(action: str) -> list[str]:
    helper = Path.home() / "bin" / "pi-tunnel"
    if helper.exists():
        return [str(helper), action]
    return ["/bin/bash", str(WORKSPACE / "tools" / "setup_2may_tunnel.sh")]


def tunnel_service_running() -> bool:
    """True nếu service tunnel của WSL đang chạy (user đang tự quản lý)."""
    try:
        result = subprocess.run(
            ["systemctl", "is-active", "--quiet", "pi-tunnel.service"],
            timeout=3.0,
        )
        return result.returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def ensure_pi_tunnel() -> bool:
    """Bật tunnel tới Pi nếu chưa có (hỏi mật khẩu sudo ngay trong terminal).

    Tunnel/forward là thành phần nền giữ WSL sống, nên chỉ bật khi thật sự
    làm việc với robot.  Khi thoát app, tunnel được tắt lại để WSL có thể
    tự tắt và trả RAM cho Windows.

    Nhưng nếu tunnel ĐANG chạy sẵn (do người dùng bật tay bằng
    ``pi-tunnel up``), app không được tắt nó lúc thoát — làm vậy sẽ cắt
    đứt kết nối của chính người dùng.  Vì vậy hàm trả về True (được phép
    tắt khi thoát) CHỈ khi app thực sự là người bật tunnel lên.
    """
    if pi_reachable():
        # Tunnel đã sống: nếu service do user bật tay thì đừng đụng tới.
        return not tunnel_service_running()
    # Tunnel chưa thấy được.  Nếu service vẫn đang chạy thì nó đang trong
    # lúc khởi động lại (hoặc Pi vừa hồi) - chờ nó, đừng tự bật thêm rồi
    # tắt nhầm lúc thoát.
    if tunnel_service_running():
        print("[app.py] Tunnel đang khởi động lại - chờ nó sẵn sàng...")
        for _ in range(20):
            if pi_reachable():
                print("[app.py] Tunnel tới Pi đã sẵn sàng.")
                return False
            time.sleep(1.0)
    print("[app.py] Chưa thấy Raspberry Pi qua tunnel - đang bật tunnel (có thể hỏi mật khẩu sudo)...")
    try:
        subprocess.run(tunnel_command("up"), check=False)
    except OSError as exc:
        print(f"[app.py] Không bật được tunnel: {exc}", file=sys.stderr)
    for _ in range(12):
        if pi_reachable():
            print("[app.py] Tunnel tới Pi đã sẵn sàng.")
            return True
        time.sleep(1.0)
    print("[app.py] Cảnh báo: vẫn chưa thấy Pi. ESP32/STM32 sẽ OFFLINE.", file=sys.stderr)
    return False


def stop_pi_tunnel() -> None:
    """Tắt tunnel khi app kết thúc.

    Mặc định KHÔNG tắt.  Tunnel được quản lý bởi systemd
    (``pi-tunnel.service``, đã ``enable``) nên nó tự lên lại sau khi WSL
    reboot hoặc khi Pi mất mạng.  Trước đây app tắt tunnel lúc thoát và
    điều đó làm ESP32/STM32 mất kết nối hoàn toàn (đường tunnel là đường
    duy nhất để DDS đi từ WSL tới Pi).

    Đặt ``MECANUM_STOP_TUNNEL_ON_EXIT=1`` nếu thật sự muốn tắt khi đóng app
    (để WSL giải phóng RAM).
    """
    if not os.environ.get("MECANUM_STOP_TUNNEL_ON_EXIT"):
        return
    if tunnel_service_running():
        # Service đang chạy do systemd quản lý -> không đụng.
        return
    try:
        subprocess.run(tunnel_command("down"), check=False,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except OSError:
        pass


def main() -> int:
    lock_path = Path("/tmp") / f"mecanum_robot_app_{os.getuid()}.lock"
    lock_file = lock_path.open("w", encoding="utf-8")
    try:
        fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print("App Mecanum đang chạy; không mở thêm một bộ controller/RViz trùng lặp.", file=sys.stderr)
        return 3
    lock_file.write(str(os.getpid()))
    lock_file.flush()

    setup_file = WORKSPACE / "install" / "setup.bash"
    if not setup_file.exists():
        print("Chưa tìm thấy install/setup.bash. Hãy build dự án trước:", file=sys.stderr)
        print("  source /opt/ros/humble/setup.bash", file=sys.stderr)
        print("  colcon build --symlink-install --packages-select mecanum_robot", file=sys.stderr)
        return 2

    args = sys.argv[1:]
    slam_voxel = _parse_slam_voxel_arg(args)
    voxel_global = _parse_voxel_global_arg(args)

    discovery_endpoint = os.environ.get(
        "MECANUM_DISCOVERY_SERVER", "10.200.0.1:11812"
    ).strip()
    # ADR-117: profile phải chứa IP WSL hiện tại, nếu không service lifecycle
    # Nav2 (change_state/get_state) timeout dù topic vẫn chạy qua SHM.
    fastdds_profile = ensure_fastdds_profile(WORKSPACE)
    command = (
        "source /opt/ros/humble/setup.bash && "
        f"source {shlex.quote(str(setup_file))} && "
        "export ROS_DOMAIN_ID=17 ROS_LOCALHOST_ONLY=0 ROS_SUPER_CLIENT=TRUE "
        # ADR-012: dashboard cũng phải là super-client như mọi lệnh ros2 CLI.
        # Thiếu biến này (bản app.py cũ) thì discovery server trả endpoint Pi
        # không khớp participant dashboard ⇒ mọi topic ESP32/STM32/IMU/LiDAR
        # vô hình dù `ros2 topic info` chạy tay với SUPER_CLIENT thấy đủ publisher.
        # Discovery qua FastDDS Discovery Server (xem tools/TUNNEL.md).
        #
        # Tunnel SSH khong mang multicast, nen discovery mac dinh (multicast +
        # doan cong unicast) khong dang tin: laptop thay mot phan node cua Pi
        # nhung Pi tra loi vao dia chi mang WSL (172.26.x) di ra wlan0 va bi
        # mat -> ESP32/STM32/IMU hien OFFLINE.
        #
        # Discovery Server bien discovery thanh mot diem unicast co dinh:
        # server chay tren WSL (fastdds-discovery.service), Pi ket noi toi
        # 10.200.0.1:11812 qua tun0; server bind dung IP nay de tranh locator
        # cua interface WSL NAT khac.
        f"ROS_DISCOVERY_SERVER={shlex.quote(discovery_endpoint)} "
        f"FASTRTPS_DEFAULT_PROFILES_FILE={shlex.quote(str(fastdds_profile))} && "
        "exec ros2 run mecanum_robot dashboard"
        + (" --slam-voxel" if slam_voxel else "")
        + (" --voxel-global" if voxel_global else "")
    )
    print(
        f"[app.py] DDS laptop: domain=17, Discovery Server={discovery_endpoint}, "
        f"profile={fastdds_profile}, ROS_SUPER_CLIENT=TRUE",
        flush=True,
    )
    tunnel_started = ensure_pi_tunnel()
    # Khong khoi dong dashboard khi chua thuc su thay Pi: neu tunnel dang chet,
    # app se mo len trong trang thai OFFLINE va nguoi dung tuong phan cung hong.
    # Kiem tra lai lan cuoi (tunnel co the vua flap trong luc cho).
    if not pi_reachable():
        print(
            "[app.py] Khong thay Raspberry Pi qua tunnel sau khi cho.",
            file=sys.stderr,
        )
        print("  Kiem tra: ~/bin/pi-tunnel status", file=sys.stderr)
        print("           ping -c 3 192.168.137.67", file=sys.stderr)
        print("  Khi ping OK, chay lai: python3 app.py", file=sys.stderr)
        return 4
    if refresh_discovery_server_if_stale():
        # Pi clients re-announce to the fresh server; give them a moment before the hardware probe.
        time.sleep(3.0)
    if not wait_for_discovery_server():
        endpoint = os.environ.get("MECANUM_DISCOVERY_SERVER", "10.200.0.1:11812")
        print(
            f"[app.py] Tunnel tới Pi còn mở nhưng Discovery Server không sẵn sàng tại {endpoint}.",
            file=sys.stderr,
        )
        print(
            "  Kiểm tra: systemctl status fastdds-discovery.service && ss -lunp | grep 11812",
            file=sys.stderr,
        )
        return 5
    # TCP ping đã OK chưa chứng minh Pi participant đã tham gia lại.
    # Trước khi mở dashboard, đòi ít nhất một mẫu thật trên cả 3 đường dữ liệu;
    # nếu chưa có thì chờ ngắn (Pi khởi động lại DDS sau tunnel ~vài giây).
    report = wait_for_hardware_dds(discovery_endpoint, WORKSPACE)
    for name, ok in report.items():
        print(f"[app.py] {name}: {'CÓ dữ liệu' if ok else 'CHƯA thấy dữ liệu'}", flush=True)
    if not all(report.values()):
        print(
            "[app.py] Cảnh báo: tunnel/Discovery Server lên nhưng một số cảm biến Pi chưa có mẫu. "
            "Dashboard vẫn mở để chẩn đoán; kiểm tra `docker logs mecanum_hardware_gateway` trên Pi.",
            file=sys.stderr,
            flush=True,
        )

    def start_dashboard() -> subprocess.Popen:
        # Truyền env cả ở đây lẫn trong `command` (bash -lc) để không phụ thuộc
        # vào env của terminal đã gọi app.py.
        env = dds_probe_env(discovery_endpoint)
        # Dashboard chạy bằng `ros2 run` ⇒ import bản cài trong install/, nơi
        # `parents[3]` không còn là repo root. Truyền root thật xuống để mọi
        # helper (profile/setup.sh/RViz/cleanup) không đoán sai.
        env["MECANUM_WORKSPACE"] = str(WORKSPACE)
        return subprocess.Popen(
            ["/bin/bash", "-lc", command],
            cwd=str(WORKSPACE),
            start_new_session=True,
            env=env,
        )

    child = start_dashboard()

    stopping = False

    def request_stop(_signum=None, _frame=None):
        nonlocal stopping
        if stopping:
            return
        stopping = True
        if child.poll() is None:
            try:
                os.killpg(child.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    # Dashboard được mở trước khi tunnel hồi sẽ giữ participant DDS cũ và
    # không bao giờ thấy Pi dù `ros2 topic info` mới thấy đủ publisher. Tự
    # khởi động lại dashboard MỘT lần khi phát hiện stale, có rate-limit và
    # chỉ khi tun0 thật sự up — không đụng gateway/Pi, không đụng an toàn.
    next_dds_check = time.monotonic() + 20.0
    last_dds_warning = 0.0
    try:
        while child.poll() is None:
            time.sleep(0.10)
            now = time.monotonic()
            if stopping or now < next_dds_check:
                continue
            next_dds_check = now + 20.0
            report = hardware_dds_report(discovery_endpoint, WORKSPACE, imu_timeout_s=5.0)
            if all(report.values()):
                continue
            if now - last_dds_warning < 60.0:
                continue
            last_dds_warning = now
            failed = ", ".join(name for name, ok in report.items() if not ok)
            print(
                f"[app.py] Cảnh báo DDS: probe chưa thấy mẫu mới ({failed}); có thể do trễ tunnel/DDS. "
                "Không tự restart dashboard; bấm 'Kiểm tra lại DDS' trong dashboard hoặc kiểm tra tunnel/DDS.",
                flush=True,
            )
        return int(child.returncode or 0)
    finally:
        stop_process_group(child)
        # Lưới an toàn thứ hai: dashboard thoát/bị giết mà launch con (start_new_session) vẫn sống ⇒ dừng theo sổ.
        try:
            sys.path.insert(0, str(WORKSPACE / "src" / "mecanum_robot"))
            from mecanum_robot.process_groups import stop_registered
            leftover = stop_registered()
            if leftover:
                print(f"[app.py] Đã dừng {len(leftover)} nhóm tiến trình còn sót: {leftover}", flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f"[app.py] Không dọn được tiến trình còn sót: {exc}", file=sys.stderr, flush=True)
        if tunnel_started:
            stop_pi_tunnel()
        fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)
        lock_file.close()


if __name__ == "__main__":
    raise SystemExit(main())
