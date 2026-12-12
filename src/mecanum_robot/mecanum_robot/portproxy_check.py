"""Kiểm tra + tự chữa netsh portproxy camera của Windows sau khi khởi động lại máy (WSL).

Camera đi Wi‑Fi trực tiếp: WSL → ``<gateway Windows>:8080`` (netsh portproxy) → Pi ``192.168.137.67:8080``.
Lúc boot, dịch vụ ``iphlpsvc`` thường khởi động TRƯỚC khi card vEthernet của WSL (địa chỉ gateway) tồn tại ⇒ rule
portproxy còn nhưng KHÔNG có listener ⇒ camera timeout dù Pi vẫn phát. Cách chữa: ``Restart-Service iphlpsvc``
(quyền admin) sau khi WSL đã chạy.

Thăm dò Pi chỉ là MỞ KẾT NỐI TCP tới ``10.200.0.2:8080`` qua tunnel rồi đóng ngay — không có ảnh nào đi qua tunnel
(luật 2 của AGENTS.md). Tắt cả cơ chế bằng ``MECANUM_FIX_PORTPROXY=0``.
"""
from __future__ import annotations

import ipaddress
import os
import shutil
import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import Callable

from .dds_health import resolve_workspace

PI_TUNNEL_HOST = "10.200.0.2"
PI_CAMERA_HOST = "192.168.137.67"
CAMERA_PORT = 8080
INSTALLER = resolve_workspace() / "tools" / "windows" / "install_camera_portproxy.ps1"
# PowerShell.exe không hiểu đường dẫn /mnt/c ⇒ copy script vào Temp Windows rồi gọi bằng đường dẫn Windows.
INSTALLER_COPY = Path("/mnt/c/Users/Admin/AppData/Local/Temp/mecanum_install_camera_portproxy.ps1")
INSTALLER_WINDOWS = r"C:\Users\Admin\AppData\Local\Temp\mecanum_install_camera_portproxy.ps1"
REBIND_WRAPPER_WINDOWS = r"C:\Users\Admin\AppData\Local\Temp\mecanum_rebind_camera.ps1"
REBIND_WRAPPER = Path("/mnt/c/Users/Admin/AppData/Local/Temp/mecanum_rebind_camera.ps1")
GATEWAY_FILE = Path("/mnt/c/Users/Admin/AppData/Local/Temp/mecanum_wsl_gateway.txt")


def windows_gateway() -> str | None:
    """Địa chỉ gateway mặc định của WSL (chính là Windows host)."""
    try:
        out = subprocess.run(["ip", "-4", "route", "show", "default"], capture_output=True, text=True,
                             timeout=1.0, check=False).stdout.split()
        return out[out.index("via") + 1] if "via" in out else None
    except (OSError, subprocess.SubprocessError, IndexError, ValueError):
        return None


def tcp_open(host: str, port: int, timeout: float = 1.5) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def portproxy_needs_restart(gateway_ok: bool, pi_ok: bool) -> bool:
    """Chỉ chữa khi Pi còn phát (TCP tới Pi qua tunnel được) mà portproxy trên gateway không nghe."""
    return pi_ok and not gateway_ok


def running_in_wsl() -> bool:
    try:
        with open("/proc/version", encoding="utf-8", errors="ignore") as f:
            return "microsoft" in f.read().lower()
    except OSError:
        return False


def request_iphlpsvc_restart() -> bool:
    """Mở PowerShell quyền admin (Windows hiện hộp UAC) để ``Restart-Service iphlpsvc``. True nếu đã gửi yêu cầu."""
    command = ("Start-Process powershell -Verb RunAs -WindowStyle Hidden "
               "-ArgumentList '-NoProfile -Command Restart-Service iphlpsvc -Force'")
    try:
        result = subprocess.run(["powershell.exe", "-NoProfile", "-Command", command],
                                capture_output=True, timeout=20, check=False)
        return result.returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def portproxy_listeners() -> list[tuple[str, int, str, int]]:
    """Đọc rules netsh portproxy hiện tại: (listen_addr, listen_port, connect_addr, connect_port)."""
    try:
        result = subprocess.run(
            ["powershell.exe", "-NoProfile", "-Command", "netsh interface portproxy show v4tov4"],
            capture_output=True, text=True, timeout=5, check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return []
    rules: list[tuple[str, int, str, int]] = []
    for line in result.stdout.splitlines():
        parts = line.split()
        if len(parts) < 4 or not parts[1].isdigit() or not parts[3].isdigit():
            continue
        try:
            rules.append((parts[0], int(parts[1]), parts[2], int(parts[3])))
        except ValueError:
            continue
    return rules


def stale_camera_portproxy(gateway: str) -> tuple[bool, list[tuple[str, int, str, int]]]:
    """Rule 8080 đang listen ở gateway CŨ (mirror/NAT trước đó) ⇒ phải rebind sang gateway NAT hiện tại."""
    rules = [r for r in portproxy_listeners() if r[1] == CAMERA_PORT and r[3] == CAMERA_PORT]
    correct = [r for r in rules if r[0] == gateway and r[2] == PI_CAMERA_HOST]
    stale = [r for r in rules if r not in correct]
    return (bool(stale) and not correct), stale


def wsl_subnet(gateway: str) -> str:
    """Subnet WSL NAT chứa gateway (thường /20), dùng làm RemoteAddress cho firewall rule."""
    try:
        return str(ipaddress.ip_network(f"{gateway}/20", strict=False))
    except ValueError:
        return f"{gateway.rsplit('.', 1)[0]}.0/24"


def remember_wsl_gateway(gateway: str) -> None:
    """Lưu gateway hiện tại để scheduled task Windows đọc lại sau reboot (không phụ thuộc WSL đang chạy)."""
    try:
        GATEWAY_FILE.parent.mkdir(parents=True, exist_ok=True)
        GATEWAY_FILE.write_text(gateway.strip(), encoding="ascii")
    except OSError:
        pass


def request_portproxy_rebind(gateway: str) -> bool:
    """Chạy installer Windows với gateway MỚI (UAC). Không đụng tunnel/DDS.

    Dùng file wrapper .ps1 thay vì nhúng quote trong ``Start-Process -ArgumentList``
    — cách cũ bị PowerShell hiểu nhầm thành positional parameter.
    """
    subnet = wsl_subnet(gateway)
    try:
        INSTALLER_COPY.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(INSTALLER, INSTALLER_COPY)
        wrapper = (
            "$ErrorActionPreference = 'Stop'\n"
            f'$argLine = \'-NoProfile -ExecutionPolicy Bypass -File "{INSTALLER_WINDOWS}" '
            f'-ListenAddress {gateway} -WslSubnet {subnet} -PiAddress {PI_CAMERA_HOST}\'\n'
            "Start-Process -FilePath 'powershell.exe' -Verb RunAs -WindowStyle Hidden "
            "-Wait -ArgumentList $argLine\n"
        )
        REBIND_WRAPPER.write_text(wrapper, encoding="ascii")
        result = subprocess.run(
            ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", REBIND_WRAPPER_WINDOWS],
            capture_output=True, text=True, timeout=40, check=False,
        )
        if result.returncode != 0:
            return False
        stale, _rules = stale_camera_portproxy(gateway)
        return not stale
    except (OSError, subprocess.SubprocessError, shutil.Error):
        return False


def wait_for(probe: Callable[[], bool], wait_s: float, step_s: float = 2.0) -> bool:
    """Gọi ``probe`` tới khi True hoặc hết ``wait_s``."""
    deadline = time.monotonic() + wait_s
    while True:
        if probe():
            return True
        if time.monotonic() >= deadline:
            return False
        time.sleep(step_s)


def ensure_camera_portproxy(log: Callable[[str], None] = print, wait_s: float = 45.0,
                            gateway: str | None = None, pi_wait_s: float = 60.0) -> str:
    """Kiểm và (nếu cần) chữa portproxy. Trả trạng thái: ok | disabled | pi_down | fixed | failed | no_gateway.

    ``pi_wait_s``: lúc app khởi động, tunnel/gateway Pi có thể còn đang lên ⇒ thăm dò Pi lặp lại trong khoảng này
    (2026-11-17: thăm dò một lần ⇒ kết luận nhầm "Pi không trả lời" ⇒ không chữa ⇒ camera tối).
    """
    if os.environ.get("MECANUM_FIX_PORTPROXY", "1") == "0" or not running_in_wsl():
        return "disabled"
    gateway = gateway or windows_gateway()
    if not gateway:
        return "no_gateway"
    remember_wsl_gateway(gateway)                 # scheduled task Windows cần địa chỉ này sau reboot
    gateway_ok = tcp_open(gateway, CAMERA_PORT)
    if gateway_ok:
        return "ok"
    pi_ok = wait_for(lambda: tcp_open(PI_TUNNEL_HOST, CAMERA_PORT), pi_wait_s)
    if tcp_open(gateway, CAMERA_PORT):            # tự lên trong lúc chờ
        return "ok"
    if not portproxy_needs_restart(gateway_ok, pi_ok):
        log(f"[app.py] Camera: {gateway}:{CAMERA_PORT} không mở và Pi:{CAMERA_PORT} cũng không trả lời — "
            "kiểm tra mecanum-media trên Pi.")
        return "pi_down"
    stale, rules = stale_camera_portproxy(gateway)
    if stale:
        old = ", ".join(f"{r[0]}:{r[1]}→{r[2]}:{r[3]}" for r in rules) or "không rõ"
        log(f"[app.py] Camera: rule portproxy cũ ({old}) không khớp gateway NAT hiện tại {gateway}. "
            "Đang xin quyền admin để gắn lại rule —— bấm Yes trên hộp UAC.")
        if not request_portproxy_rebind(gateway):
            log("[app.py] Không mở được PowerShell admin. Chạy tay trong PowerShell "
                "(Run as Administrator, ĐƯỜNG DẪN TUYỆT ĐỐI): "
                f"powershell -ExecutionPolicy Bypass -File \"{INSTALLER_WINDOWS}\" "
                f"-ListenAddress {gateway} -WslSubnet {wsl_subnet(gateway)} -PiAddress {PI_CAMERA_HOST}")
            return "failed"
    else:
        log(f"[app.py] Camera: Pi vẫn phát nhưng portproxy Windows {gateway}:{CAMERA_PORT} chưa lắng nghe "
            "(iphlpsvc khởi động trước WSL). Đang xin quyền admin để Restart-Service iphlpsvc — bấm Yes trên hộp UAC.")
        if not request_iphlpsvc_restart():
            log("[app.py] Không mở được PowerShell admin. Tự chạy trong PowerShell (Run as Administrator): "
                "Restart-Service iphlpsvc")
            return "failed"
    deadline = time.monotonic() + wait_s
    while time.monotonic() < deadline:
        if tcp_open(gateway, CAMERA_PORT, timeout=1.0):
            log(f"[app.py] Camera: portproxy {gateway}:{CAMERA_PORT} đã lắng nghe lại; camera sẽ tự kết nối.")
            return "fixed"
        time.sleep(1.0)
    log("[app.py] Portproxy vẫn chưa lắng nghe (UAC bị từ chối?). Chạy tay trong PowerShell admin: "
        f"powershell -ExecutionPolicy Bypass -File \"{INSTALLER_WINDOWS}\" "
        f"-ListenAddress {gateway} -WslSubnet {wsl_subnet(gateway)} -PiAddress {PI_CAMERA_HOST}")
    return "failed"


def watch_camera_portproxy(log: Callable[[str], None] = print, interval_s: float = 60.0, max_fixes: int = 2,
                           stop: threading.Event | None = None, **kwargs) -> None:
    """Kiểm lúc khởi động rồi định kỳ: portproxy mất listener giữa phiên (Windows đổi mạng, ngủ dậy) ⇒ chữa lại,
    tối đa ``max_fixes`` lần xin UAC mỗi phiên để không làm phiền."""
    stop = stop or threading.Event()
    fixes = 0
    said: set = set()

    def log_once(line: str) -> None:            # mỗi thông báo chỉ in một lần mỗi phiên
        if line not in said:
            said.add(line)
            log(line)

    while not stop.is_set():
        status = ensure_camera_portproxy(log_once, **kwargs) if fixes < max_fixes else "ok"
        if status in ("disabled", "no_gateway"):
            return
        if status in ("fixed", "failed"):
            fixes += 1
        stop.wait(interval_s)


def ensure_camera_portproxy_async(log: Callable[[str], None] = print) -> threading.Thread:
    """Chạy nền để không chặn lúc mở dashboard trong khi chờ người dùng bấm UAC."""
    thread = threading.Thread(target=watch_camera_portproxy, kwargs={"log": log}, daemon=True,
                              name="portproxy-check")
    thread.start()
    return thread


def main() -> int:
    """CLI: ``python3 -m mecanum_robot.portproxy_check --check|--fix``."""
    import argparse
    parser = argparse.ArgumentParser(description="Kiểm tra/sửa rule portproxy camera (NAT baseline)")
    parser.add_argument("--check", action="store_true", help="chỉ kiểm tra, không xin UAC")
    parser.add_argument("--fix", action="store_true", help="chủ động xin UAC rebind rule")
    parser.add_argument("--gateway", default=None, help="gateway NAT (mặc định: tự lấy từ ip route)")
    args = parser.parse_args()
    gateway = args.gateway or windows_gateway()
    if not gateway:
        print("Không xác định được gateway WSL.")
        return 2
    stale, rules = stale_camera_portproxy(gateway)
    print(f"Gateway: {gateway} · 8080 listen: {tcp_open(gateway, CAMERA_PORT)} · stale: {stale}")
    for rule in portproxy_listeners():
        print("  netsh:", rule)
    if args.check or not args.fix:
        if stale:
            # Temp copy là đường dẫn Windows tuyệt đối đã được app/apply copy sang;
            # wslpath trả UNC \\wsl.localhost\... ⇒ PowerShell -File có thể từ chối.
            absolute = INSTALLER_WINDOWS
            print("HƯỚNG DẪN (PowerShell Run as Administrator, ĐƯỜNG DẪN TUYỆT ĐỐI):")
            print(f"  powershell -ExecutionPolicy Bypass -File \"{absolute}\" "
                  f"-ListenAddress {gateway} -WslSubnet {wsl_subnet(gateway)} -PiAddress {PI_CAMERA_HOST}")
        return 1 if stale else 0
    status = ensure_camera_portproxy(print, wait_s=60.0, pi_wait_s=5.0, gateway=gateway)
    print("Trạng thái:", status)
    return 0 if status in ("ok", "fixed") else 1


if __name__ == "__main__":
    raise SystemExit(main())
