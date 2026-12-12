"""ADR-152: Discovery Server cục bộ (127.0.0.1) cho Nav2/AMCL/map_server/SLAM.

Server chung ``fastdds-discovery.service`` (10.200.0.1:11812, root, sống từ lúc boot) phục vụ cả Pi qua tunnel
và mọi node laptop. Fast DDS 2.6 tích participant cũ ⇒ mỗi lần bật/tắt Nav2 server chậm thêm, tới mức
``failed to send response to /controller_server/change_state (timeout)`` và lifecycle bringup bị huỷ (2026-12-06).

Nav2/AMCL/map_server/SLAM chỉ dùng topic sinh trên laptop (/scan/local, /odom, /tf, /map, /cmd_vel...), nên chúng
discover qua một server riêng của user, khởi động mới mỗi lần mở app:

* node laptop cần Pi (dashboard, controller, EKF, RViz, camera): ``"<server chung>;127.0.0.1:11813"`` (cả hai);
* node Nav2/AMCL/SLAM: ``";127.0.0.1:11813"`` (chỉ server id 1 cục bộ).

Không cần sudo. Khởi động lỗi ⇒ trả ``None`` và mọi thứ giữ hành vi cũ.
Chỉ dùng thư viện chuẩn (import được trước khi source ROS).
"""
from __future__ import annotations

import os
import shutil
import signal
import subprocess
import time
from pathlib import Path

from . import process_groups

LOCAL_HOST = "127.0.0.1"
LOCAL_PORT = int(os.environ.get("MECANUM_LOCAL_DISCOVERY_PORT", "11813"))
LOCAL_SERVER_ID = 1  # vị trí 1 trong ROS_DISCOVERY_SERVER (vị trí 0 = server chung)
REGISTRY_NAME = "local_discovery"
ROLES_LOCAL_ONLY = ("navigation", "localization", "slam")
_ENV_FLAG = "MECANUM_LOCAL_DISCOVERY"  # =0 tắt hẳn ADR-152
ACTIVE_ENV = "MECANUM_LOCAL_DISCOVERY_ACTIVE"  # app đặt "1" khi server cục bộ đã sẵn sàng


def local_endpoint(port: int = LOCAL_PORT) -> str:
    return f"{LOCAL_HOST}:{int(port)}"


def laptop_discovery_value(remote: str, port: int = LOCAL_PORT) -> str:
    """Giá trị ROS_DISCOVERY_SERVER cho node laptop: server chung (id 0) + cục bộ (id 1)."""
    remote = str(remote or "").strip().split(";")[0].strip()
    return f"{remote};{local_endpoint(port)}"


def local_only_discovery_value(port: int = LOCAL_PORT) -> str:
    """Chỉ server cục bộ id 1 (ô id 0 để trống) — cho Nav2/AMCL/map_server/SLAM."""
    return f";{local_endpoint(port)}"


def enabled(env=None) -> bool:
    env = os.environ if env is None else env
    return str(env.get(_ENV_FLAG, "1")).strip().lower() not in ("0", "false", "no", "off")


def active(env=None) -> bool:
    env = os.environ if env is None else env
    return str(env.get(ACTIVE_ENV, "")) == "1"


def role_env(role: str, base_env=None, port: int = LOCAL_PORT):
    """Env cho launch con của dashboard; ``None`` = giữ env hiện tại (không đổi hành vi)."""
    base = dict(os.environ if base_env is None else base_env)
    if role not in ROLES_LOCAL_ONLY or not active(base):
        return None
    base["ROS_DISCOVERY_SERVER"] = local_only_discovery_value(port)
    base["ROS_SUPER_CLIENT"] = "TRUE"
    return base


def server_binary() -> str | None:
    for candidate in ("/opt/ros/humble/bin/fast-discovery-server", shutil.which("fast-discovery-server")):
        if candidate and Path(candidate).is_file():
            return candidate
    return None


def port_listening(port: int = LOCAL_PORT, runner=subprocess.run) -> bool:
    try:
        out = runner(["ss", "-H", "-lun", f"sport = :{int(port)}"],
                     capture_output=True, text=True, timeout=2.0, check=False)
    except (OSError, subprocess.TimeoutExpired):
        return False
    return bool((out.stdout or "").strip())


def stop_local_discovery_server() -> None:
    process_groups.stop_named(REGISTRY_NAME)


def start_local_discovery_server(port: int = LOCAL_PORT, wait_s: float = 5.0,
                                 popen=subprocess.Popen, listening=port_listening):
    """Chạy server cục bộ mới. Trả endpoint ``127.0.0.1:port`` hoặc ``None`` nếu không được."""
    if not enabled():
        return None
    binary = server_binary()
    if not binary:
        print("[app.py] ADR-152: không thấy fast-discovery-server; Nav2 dùng chung Discovery Server như cũ.", flush=True)
        return None
    stop_local_discovery_server()  # bản mồ côi của lần chạy trước (participant cũ)
    if listening(port):
        print(f"[app.py] ADR-152: cổng UDP {port} đang bận bởi tiến trình khác; Nav2 dùng chung Discovery Server như cũ.",
              flush=True)
        return None
    log_dir = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp")) / "mecanum_robot"
    try:
        log_dir.mkdir(parents=True, exist_ok=True)
        log = open(log_dir / "local_discovery.log", "ab")  # noqa: SIM115 - giữ mở cho tiến trình con
    except OSError:
        log = subprocess.DEVNULL
    try:
        proc = popen([binary, "-i", str(LOCAL_SERVER_ID), "-l", LOCAL_HOST, "-p", str(int(port))],
                     stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
    except OSError as exc:
        print(f"[app.py] ADR-152: không chạy được Discovery Server cục bộ ({exc}); dùng server chung.", flush=True)
        return None
    process_groups.register(proc.pid, REGISTRY_NAME)
    deadline = time.monotonic() + float(wait_s)
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            break
        if listening(port):
            return local_endpoint(port)
        time.sleep(0.1)
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except (OSError, ProcessLookupError):
        pass
    print("[app.py] ADR-152: Discovery Server cục bộ không mở được cổng; Nav2 dùng chung Discovery Server như cũ.",
          flush=True)
    return None
