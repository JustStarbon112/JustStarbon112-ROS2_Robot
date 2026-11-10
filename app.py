#!/usr/bin/env python3
"""One-click launcher for the control app and both hardware RViz windows."""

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

    discovery_endpoint = os.environ.get(
        "MECANUM_DISCOVERY_SERVER", "10.200.0.1:11812"
    ).strip()
    fastdds_profile = WORKSPACE / "tools" / "fastdds" / "laptop.xml"
    command = (
        "source /opt/ros/humble/setup.bash && "
        f"source {shlex.quote(str(setup_file))} && "
        "export ROS_DOMAIN_ID=17 ROS_LOCALHOST_ONLY=0 "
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
    )
    print(
        f"[app.py] DDS laptop: domain=17, Discovery Server={discovery_endpoint}, "
        f"profile={fastdds_profile}",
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
    child = subprocess.Popen(
        ["/bin/bash", "-lc", command],
        cwd=str(WORKSPACE),
        start_new_session=True,
    )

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
    try:
        while child.poll() is None:
            time.sleep(0.10)
        return int(child.returncode or 0)
    finally:
        stop_process_group(child)
        if tunnel_started:
            stop_pi_tunnel()
        fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)
        lock_file.close()


if __name__ == "__main__":
    raise SystemExit(main())
