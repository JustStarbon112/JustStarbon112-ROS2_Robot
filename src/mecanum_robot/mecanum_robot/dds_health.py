"""Probe DDS phần cứng Pi cho launcher và dashboard (ADR-053).

Module thuần Python, không Qt/ROS runtime, để test được và dùng chung cho
``app.py`` lẫn nút "Kiểm tra lại DDS" trong tool chỉnh bản đồ.
"""

from __future__ import annotations

import json
import os
import re
import shlex
import subprocess
import tempfile
import time
from pathlib import Path
from typing import Any

def resolve_workspace(start: Path | None = None) -> Path:
    """Tìm repo root dù module chạy từ ``src/`` hay bản cài trong ``install/``.

    ``Path(__file__).resolve().parents[3]`` chỉ đúng với layout nguồn:
    ``src/mecanum_robot/mecanum_robot/app.py``. Khi chạy qua
    ``ros2 run mecanum_robot dashboard``, file thật nằm ở
    ``install/mecanum_robot/lib/python3.10/site-packages/mecanum_robot/app.py``
    nên ``parents[3]`` là ``install/mecanum_robot/lib`` — làm sai toàn bộ đường
    dẫn profile/setup.sh/RViz. Duyệt parents và chọn thư mục có cả
    ``install/setup.bash`` lẫn ``tools/fastdds/laptop.xml`` thì đúng trong cả
    hai trường hợp. ``MECANUM_WORKSPACE`` (nếu đặt) được ưu tiên.
    """
    override = os.environ.get("MECANUM_WORKSPACE", "").strip()
    if override:
        candidate = Path(override).expanduser().resolve()
        if candidate.is_dir():
            return candidate
    origin = (start or Path(__file__)).resolve()
    candidates = list(origin.parents) + [Path.cwd().resolve()]
    for candidate in candidates:
        if ((candidate / "install" / "setup.bash").is_file()
                and (candidate / "tools" / "fastdds" / "laptop.xml").is_file()):
            return candidate
    for candidate in candidates:
        if (candidate / "src" / "mecanum_robot" / "mecanum_robot" / "app.py").is_file():
            return candidate
    return origin.parents[3] if len(origin.parents) > 3 else origin.parent


WORKSPACE = resolve_workspace()


def fastdds_profile_path(workspace: Path | None = None) -> Path:
    """Đường dẫn profile FastDDS gốc của laptop (luôn là absolute path)."""
    return (workspace or WORKSPACE) / "tools" / "fastdds" / "laptop.xml"


def _local_ipv4_addresses() -> list[str]:
    """IPv4 đang gán cho interface thật (bỏ ``lo``), dùng cho whitelist DDS.

    WSL đổi IP mỗi lần khởi động (ví dụ 172.30.66.16/20). Profile tĩnh chỉ
    whitelist 10.200.0.1 + 127.0.0.1 làm Fast DDS không mở được endpoint dịch
    vụ trên IP WSL: topic vẫn chạy qua SHM nhưng ``change_state``/``get_state``
    của Nav2 timeout, lifecycle không thể ACTIVE. Đọc IP thật tại runtime thay
    vì hard-code để tunnel vẫn hoạt động sau reboot.
    """
    try:
        result = subprocess.run(
            ["ip", "-4", "-o", "addr", "show"],
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return []
    if result.returncode != 0:
        return []
    addresses: list[str] = []
    for line in result.stdout.splitlines():
        match = re.match(r"\s*\d+:\s+([^ ]+)\s+inet\s+(\d+\.\d+\.\d+\.\d+)/", line)
        if not match:
            continue
        interface, address = match.groups()
        if interface == "lo":
            continue
        if address not in addresses:
            addresses.append(address)
    return addresses


def _profile_runtime_path(workspace: Path | None = None) -> Path:
    runtime_root = Path(os.environ.get("XDG_RUNTIME_DIR") or tempfile.gettempdir())
    return runtime_root / "mecanum_robot" / "fastdds" / fastdds_profile_path(workspace).name


def ensure_fastdds_profile(workspace: Path | None = None) -> Path:
    """Sinh profile FastDDS có whitelist IP WSL hiện tại; fallback profile gốc.

    Chỉ sinh file mới khi profile gốc có ``interfaceWhiteList``. Nhờ vậy test
    hoặc workspace tối giản dùng ``<dds/>`` vẫn nhận đúng đường dẫn gốc, còn
    profile thật luôn có thêm IP ``eth0`` (WSL) bên cạnh tunnel/loopback.
    """
    base = fastdds_profile_path(workspace)
    if not base.is_file():
        return base
    try:
        source = base.read_text(encoding="utf-8")
    except OSError:
        return base
    match = re.search(
        r"<interfaceWhiteList>(.*?)</interfaceWhiteList>",
        source,
        flags=re.DOTALL,
    )
    if match is None:
        return base

    addresses: list[str] = []
    for address in re.findall(r"<address>\s*([^<]+?)\s*</address>", match.group(1)):
        address = address.strip()
        if address and address not in addresses:
            addresses.append(address)
    for address in ["127.0.0.1", *_local_ipv4_addresses()]:
        if address and address not in addresses:
            addresses.append(address)

    whitelist = "".join(f"<address>{address}</address>" for address in addresses)
    generated = source[:match.start()] + f"<interfaceWhiteList>{whitelist}</interfaceWhiteList>" + source[match.end():]
    target = _profile_runtime_path(workspace)
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        if target.is_file() and target.read_text(encoding="utf-8") == generated:
            return target
        with tempfile.NamedTemporaryFile(
            "w",
            encoding="utf-8",
            dir=target.parent,
            prefix=f".{target.name}.",
            delete=False,
        ) as handle:
            handle.write(generated)
            temporary = Path(handle.name)
        os.replace(temporary, target)
        return target
    except OSError:
        # Runtime dir không ghi được: vẫn trả profile gốc thay vì làm app chết.
        return base


def sanitized_dds_env(
    discovery_endpoint: str,
    base_env: dict[str, str] | None = None,
    workspace: Path | None = None,
) -> dict[str, str]:
    """Env participant laptop; không trỏ profile XML không tồn tại.

    eProsima Fast DDS (RViz, C++) gọi ``realpath()`` rồi in
    ``[XMLPARSER Error] realpath failed ... -> Function loadDefaultXMLFile``
    nếu ``FASTRTPS_DEFAULT_PROFILES_FILE`` trỏ file cũ đã mất. rclpy thường
    im lặng nên chỉ RViz lộ ra. Kiểm tra file trước khi truyền xuống con:
    nếu thiếu thì BỎ biến để Fast DDS dùng profile mặc định và để probe DDS
    báo lỗi rõ ràng thay vì lỗi XML khó hiểu.
    """
    env = dict(base_env if base_env is not None else os.environ)
    env.update({
        "ROS_DOMAIN_ID": "17",
        "ROS_LOCALHOST_ONLY": "0",
        "ROS_DISCOVERY_SERVER": discovery_endpoint,
        "ROS_SUPER_CLIENT": "TRUE",
    })
    profile = ensure_fastdds_profile(workspace)
    if profile.is_file():
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)
        env.pop("MECANUM_DDS_PROFILE_MISSING", None)
    else:
        env.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)
        env["MECANUM_DDS_PROFILE_MISSING"] = str(profile)
    return env


def dds_probe_env(discovery_endpoint: str) -> dict[str, str]:
    return sanitized_dds_env(discovery_endpoint, os.environ, WORKSPACE)


def parse_status_probe(stdout: str) -> dict | None:
    for line in str(stdout or "").splitlines():
        line = line.strip()
        if line.startswith("{"):
            try:
                data = json.loads(line)
            except json.JSONDecodeError:
                continue
            if isinstance(data, dict):
                return data
    return None


def dds_topic_sample(
    discovery_endpoint: str,
    topic: str,
    workspace: Path,
    timeout_s: float = 5.0,
    field: str | None = None,
) -> str | None:
    setup_file = workspace / "install" / "setup.bash"
    if not setup_file.exists():
        return None
    field_arg = f" --field {shlex.quote(field)}" if field else ""
    command = (
        "source /opt/ros/humble/setup.bash && "
        f"source {shlex.quote(str(setup_file))} && "
        f"exec ros2 topic echo {shlex.quote(topic)} --once --no-daemon "
        f"--spin-time 1.0 --qos-reliability best_effort{field_arg}"
    )
    try:
        result = subprocess.run(
            ["/bin/bash", "-lc", command],
            cwd=str(workspace),
            env=dds_probe_env(discovery_endpoint),
            capture_output=True,
            text=True,
            timeout=max(2.0, timeout_s),
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if result.returncode != 0:
        return None
    return result.stdout.strip() or None


def _fresh_age(value: Any, limit_s: float) -> bool:
    return isinstance(value, (int, float)) and 0.0 <= float(value) < limit_s


def pi_hardware_status_visible(
    discovery_endpoint: str, workspace: Path, timeout_s: float = 5.0
) -> bool:
    raw = dds_topic_sample(
        discovery_endpoint, "/robot/hardware/status", workspace, timeout_s, field="data"
    )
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


def hardware_dds_report(
    discovery_endpoint: str,
    workspace: Path,
    include_imu: bool = True,
    imu_timeout_s: float = 15.0,
) -> dict[str, bool]:
    report = {
        "ESP32/STM32 (/robot/hardware/status)": pi_hardware_status_visible(
            discovery_endpoint, workspace
        ),
        "LiDAR (/scan_full)": dds_topic_sample(
            discovery_endpoint, "/scan_full", workspace
        ) is not None,
    }
    if include_imu:
        report["IMU (/imu/data_raw)"] = dds_topic_sample(
            discovery_endpoint, "/imu/data_raw", workspace, timeout_s=imu_timeout_s
        ) is not None
    return report


def wait_for_hardware_dds(
    discovery_endpoint: str, workspace: Path, timeout_s: float = 25.0
) -> dict[str, bool]:
    deadline = time.monotonic() + timeout_s
    report: dict[str, bool] = {}
    while True:
        imu_ready = bool(report.get("IMU (/imu/data_raw)")) if report else False
        report = hardware_dds_report(discovery_endpoint, workspace, include_imu=False)
        report["IMU (/imu/data_raw)"] = imu_ready or dds_topic_sample(
            discovery_endpoint, "/imu/data_raw", workspace, timeout_s=8.0
        ) is not None
        if all(report.values()) or time.monotonic() >= deadline:
            return report
        time.sleep(1.0)


def tun_peer_alive() -> bool:
    try:
        result = subprocess.run(
            ["ping", "-n", "-c", "1", "-W", "1", "10.200.0.2"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=3.0,
        )
    except (OSError, subprocess.SubprocessError):
        return False
    return result.returncode == 0
