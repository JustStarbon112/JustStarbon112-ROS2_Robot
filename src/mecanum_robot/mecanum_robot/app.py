import signal
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import shlex
import sys
import tempfile
import threading
import time

import yaml


def _apply_stable_graphics_env() -> None:
    """Dùng llvmpipe (phần mềm) cho Qt/RViz khi chạy trong WSLg.

    WSLg đẩy OpenGL qua driver Mesa ``d3d12`` (``/usr/lib/wsl/lib/libd3d12core.so``
    + ``/dev/dxg``); driver này hay làm TREO cả phiên WSLg sau một lúc chạy. Hai
    cửa sổ RViz cộng Qt dashboard sẽ đứng đơ. Renderer phần mềm ``llvmpipe`` chậm
    hơn nhưng ổn định lâu dài; số luồng được giới hạn để chừa CPU cho ROS. Trên
    Linux native vẫn giữ nguyên GPU.

    Điều khiển thủ công: ``MECANUM_SOFTWARE_GL=0`` (tắt) / ``=1`` (bật cưỡng bức).
    Hàm phải chạy TRƯỚC khi import PyQt5.
    """
    mode = os.environ.get("MECANUM_SOFTWARE_GL")
    if mode == "0":
        return
    if mode is None:
        try:
            running_in_wsl = "microsoft" in Path("/proc/version").read_text(
                encoding="utf-8", errors="ignore"
            ).lower()
        except OSError:
            running_in_wsl = False
        if not running_in_wsl:
            return
    os.environ.setdefault("GALLIUM_DRIVER", "llvmpipe")
    os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
    os.environ.setdefault("vblank_mode", "0")
    os.environ.setdefault("__GL_SYNC_TO_VBLANK", "0")
    os.environ.setdefault("LP_NUM_THREADS", str(min(4, max(2, (os.cpu_count() or 4) // 4))))


_apply_stable_graphics_env()

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

import rclpy
from rclpy.executors import ExternalShutdownException
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication

from .dashboard import Dashboard
from .ros_bridge import DashboardRosNode
from .dds_health import sanitized_dds_env, ensure_fastdds_profile, resolve_workspace


def spin_ros_node(node: DashboardRosNode) -> None:
    """Spin in the Qt worker thread and exit quietly during normal shutdown."""
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass


def _cmdline(pid: int) -> str:
    try:
        return (Path("/proc") / str(pid) / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
    except (FileNotFoundError, PermissionError, ProcessLookupError):
        return ""


def _process_group_exists(group: int) -> bool:
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            if os.getpgid(int(entry.name)) == group:
                return True
        except (ProcessLookupError, PermissionError):
            continue
    return False


def _project_launch_files() -> set[str]:
    """Launch files that belong to this project (used to spot stale launch trees).

    The list is read from the installed package instead of being hard coded:
    a launch file that was added later (for example ``core.launch.py``) must
    still be recognised, otherwise its whole tree survives the cleanup and
    keeps a second robot_controller / EKF / TF publisher alive next to the
    new session.  Two controllers fight over the same robot - it spins on its
    own and the dashboard link indicator flaps between ON and OFF.
    """
    names: set[str] = set()
    candidates = []
    try:
        share = get_package_share_directory("mecanum_robot")
        candidates.append(Path(share) / "launch")
    except (PackageNotFoundError, KeyError):
        pass
    for entry in Path("/proc/self/cwd").resolve().glob("install/*/share/mecanum_robot/launch"):
        candidates.append(entry)
    for directory in candidates:
        if not directory.is_dir():
            continue
        for path in directory.glob("*.launch.py"):
            names.add(path.name)
    return names


def cleanup_stale_project_launches() -> None:
    """Stop complete launch trees left by an interrupted earlier app run."""
    launch_markers = _project_launch_files()
    process_groups = set()
    own_group = os.getpgrp()
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        command = _cmdline(int(entry.name))
        if "ros2 launch mecanum_robot" not in command:
            continue
        if launch_markers and not any(marker in command for marker in launch_markers):
            continue
        try:
            group = os.getpgid(int(entry.name))
        except (ProcessLookupError, PermissionError):
            continue
        if group > 1 and group != own_group:
            process_groups.add(group)
    if not process_groups:
        return
    for sig, pause in ((signal.SIGINT, 0.8), (signal.SIGTERM, 0.5), (signal.SIGKILL, 0.0)):
        for group in tuple(process_groups):
            try:
                os.killpg(group, sig)
            except ProcessLookupError:
                process_groups.discard(group)
        if pause:
            time.sleep(pause)
        process_groups = {group for group in process_groups if _process_group_exists(group)}
        if not process_groups:
            break
    print("[app.py] Đã dọn launch tree cũ để tránh trùng /odom và TF.", flush=True)


def cleanup_orphaned_project_nodes(workspace: Path) -> None:
    """Reap node processes orphaned by a launch tree that died badly.

    cleanup_stale_project_launches() only reaps processes that still belong to
    a live ``ros2 launch`` group. A node whose launch already exited is
    reparented to init and keeps running - and keeps publishing. Two
    ``imu_filter_madgwick`` nodes feed the EKF two conflicting headings, so
    ``/odom`` yaw jumps by up to 180 deg during rotation even though every
    individual yaw source looks perfectly smooth. Kill those orphans by
    executable before a new bringup starts.
    """
    install_lib = str(workspace / "install" / "mecanum_robot" / "lib")
    markers = (
        install_lib,  # controller, hardware_bridge, camera, joy_bridge, ... nodes
        "imu_filter_madgwick_node",
        "ekf_node",
        "robot_state_publisher",
        "async_slam_toolbox_node",
        "sync_slam_toolbox_node",
    )
    own_pid = os.getpid()
    own_group = os.getpgrp()
    victims = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == own_pid:
            continue
        command = _cmdline(pid)
        if not command or not any(marker in command for marker in markers):
            continue
        try:
            group = os.getpgid(pid)
        except (ProcessLookupError, PermissionError):
            continue
        if group == own_group:
            continue
        try:
            parent = int((entry / "stat").read_text().split()[3])
        except (FileNotFoundError, PermissionError, ValueError, IndexError):
            parent = 0
        # A node whose parent is still one of our live launch processes is not
        # an orphan; leave it alone.
        if "ros2 launch mecanum_robot" in _cmdline(parent):
            continue
        victims.append(pid)
    if not victims:
        return
    for pid in victims:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    time.sleep(0.5)
    for pid in victims:
        if Path(f"/proc/{pid}").exists():
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    print(f"[app.py] Đã dọn {len(victims)} node mồ côi (tránh trùng /imu/data, /odom, TF): {victims}",
          flush=True)


def cleanup_orphaned_project_rviz(workspace: Path, *, force: bool = False) -> None:
    """Remove only this project's orphan RViz processes.

    Ogre/WSLg can occasionally leave RViz alive after ros2 launch has exited.
    Those invisible/frozen windows accumulate GPU contexts and eventually make
    every new RViz window unresponsive. A live RViz still owned by this
    project's ros2 launch process is deliberately left untouched.
    """
    # RViz configs are copied into /tmp/mecanum-rviz-layout-* for window tiling,
    # so matching only the installed absolute path misses those orphan windows.
    config_markers = (
        "mecanum_mapping.rviz",
        "mecanum_robot_3d.rviz",
        "mecanum_nav2.rviz",
    )
    stale = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        command = _cmdline(pid)
        if "/rviz2/rviz2" not in command or not any(marker in command for marker in config_markers):
            continue
        try:
            parent_pid = int((entry / "stat").read_text().split()[3])
        except (FileNotFoundError, PermissionError, ValueError, IndexError):
            parent_pid = 0
        parent_command = _cmdline(parent_pid)
        if force or "ros2 launch mecanum_robot" not in parent_command:
            stale.append(pid)
    if not stale:
        return
    for pid in stale:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    time.sleep(0.5)
    for pid in stale:
        if Path(f"/proc/{pid}").exists():
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    print(f"[app.py] Đã dọn {len(stale)} cửa sổ RViz mồ côi: {stale}", flush=True)


def stop_process_group(process: subprocess.Popen) -> None:
    """Stop a launch tree and guarantee that hung Ogre children cannot remain."""
    group = process.pid
    for sig, timeout in ((signal.SIGINT, 4.0), (signal.SIGTERM, 1.5), (signal.SIGKILL, 1.0)):
        if not _process_group_exists(group):
            return
        try:
            os.killpg(group, sig)
        except ProcessLookupError:
            return
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and _process_group_exists(group):
            time.sleep(0.10)


def prepare_screen_layout(app: QApplication, workspace: Path) -> tuple[dict, tuple[int, int, int, int], str]:
    """Create per-run RViz configs tiled beside the dashboard on this display."""
    screen = app.primaryScreen()
    bounds = screen.availableGeometry() if screen is not None else None
    if bounds is None or bounds.width() < 900 or bounds.height() < 600:
        x, y, width, height = 0, 0, 1920, 1080
    else:
        x, y, width, height = bounds.x(), bounds.y(), bounds.width(), bounds.height()

    # Keep the dashboard wide enough for its controls; stack the two RViz views
    # in the remaining half so none of the three top-level windows overlap.
    dashboard_width = width // 2
    rviz_x = x + dashboard_width
    rviz_width = width - dashboard_width
    map_height = height // 2
    three_d_height = height - map_height
    geometry = (x, y, dashboard_width, height)

    source_dir = workspace / "src" / "mecanum_robot" / "rviz"
    if not source_dir.exists():
        try:
            source_dir = Path(get_package_share_directory("mecanum_robot")) / "rviz"
        except PackageNotFoundError:
            return {}, geometry, ""

    temp_dir = Path(tempfile.mkdtemp(prefix="mecanum-rviz-layout-"))
    config_paths = {}
    layouts = {
        "MECANUM_RVIZ_MAPPING_CONFIG": ("mecanum_mapping.rviz", rviz_x, y, rviz_width, map_height),
        "MECANUM_RVIZ_MAPPING_ODOM_CONFIG": ("mecanum_mapping.rviz", rviz_x, y, rviz_width, map_height),
        "MECANUM_RVIZ_MAPPING_MAP_CONFIG": ("mecanum_mapping.rviz", rviz_x, y, rviz_width, map_height),
        "MECANUM_RVIZ_3D_CONFIG": ("mecanum_robot_3d.rviz", rviz_x, y + map_height, rviz_width, three_d_height),
    }
    for env_name, (filename, win_x, win_y, win_width, win_height) in layouts.items():
        source = source_dir / filename
        if not source.exists():
            continue
        content = source.read_text(encoding="utf-8")
        if env_name in (
            "MECANUM_RVIZ_MAPPING_CONFIG",
            "MECANUM_RVIZ_MAPPING_ODOM_CONFIG",
        ):
            content = re.sub(r"(?m)^(\s*Fixed Frame:)\s*map\s*$", r"\1 odom", content)
        elif env_name == "MECANUM_RVIZ_MAPPING_MAP_CONFIG":
            content = re.sub(r"(?m)^(\s*Fixed Frame:)\s*odom\s*$", r"\1 map", content)
        geometry_block = (
            "Window Geometry:\n"
            f"  X: {win_x}\n"
            f"  Y: {win_y}\n"
            f"  Width: {win_width}\n"
            f"  Height: {win_height}\n"
        )
        if re.search(r"(?m)^Window Geometry:", content):
            content = re.sub(r"(?ms)^Window Geometry:\n(?:^[ \t].*(?:\n|$))*", geometry_block, content)
        else:
            content = content.rstrip() + "\n" + geometry_block
        target = temp_dir / f"{env_name.lower()}.rviz"
        target.write_text(content, encoding="utf-8")
        config_paths[env_name] = str(target)
    return config_paths, geometry, str(temp_dir)


def parse_status_probe(stdout: str) -> dict | None:
    """JSON trạng thái từ ``ros2 topic echo --field data``: dòng JSON đầu tiên (bỏ dấu ``---`` ROS in sau mỗi mẫu).

    Trước 2026-11-18 code gọi ``json.loads`` trên cả stdout ``<JSON>\\n---`` ⇒ luôn lỗi ⇒ app coi gateway hỏng và khởi động
    lại Pi gateway (reset UART ESP32/STM32) ở MỌI lần mở.
    """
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


def pi_hardware_status_visible(workspace: Path, discovery_endpoint: str) -> bool:
    """Check that the laptop receives live status from the Pi ROS bridge.

    A running container and a reachable Fast DDS server do not prove that the
    Pi's DDS participants rejoined after a tunnel/discovery restart. Subscribe
    directly (without the ROS CLI daemon) to the bridge's 5 Hz status topic.
    This is read-only and distinguishes stale DDS discovery from silent
    physical devices, since the bridge publishes status even when a sensor is
    disconnected.
    """
    setup_file = workspace / "install" / "setup.bash"
    if not setup_file.exists():
        return False
    # Fast DDS Discovery Server regular clients only receive matched endpoint
    # discovery. The ROS CLI topic probe must be a super-client so it can
    # resolve remote topic names/types before creating its subscription.
    env = sanitized_dds_env(discovery_endpoint, os.environ, workspace)
    command = (
        "source /opt/ros/humble/setup.bash && "
        f"source {shlex.quote(str(setup_file))} && "
        "exec ros2 topic echo /robot/hardware/status --once --no-daemon "
        "--spin-time 1.0 --qos-reliability best_effort --qos-durability volatile --field data"
    )
    for attempt in range(6):
        try:
            result = subprocess.run(
                ["/bin/bash", "-lc", command],
                cwd=str(workspace),
                env=env,
                capture_output=True,
                text=True,
                timeout=5.0,
                check=False,
            )
        except subprocess.TimeoutExpired:
            # Right after the tunnel/discovery server comes up the Pi's
            # participants may not have re-registered yet, so `topic echo
            # --once` blocks. That is one failed attempt, not a final
            # verdict: returning False here skipped the remaining retries and
            # made app.py restart the healthy gateway on every launch.
            continue
        except (OSError, subprocess.SubprocessError):
            return False
        if result.returncode == 0:
            try:
                status = parse_status_probe(result.stdout)
                if status is None:
                    raise ValueError("không có JSON trạng thái")
                esp_age = status.get("esp32_age_s")
                stm_age = status.get("stm32_age_s")
                esp_live = (
                    status.get("src") == "pi_hardware_bridge"
                    and status.get("esp32_connected") is True
                    and isinstance(esp_age, (int, float))
                    and 0.0 <= float(esp_age) < 3.0
                )
                stm_live = (
                    status.get("stm32_connected") is True
                    and isinstance(stm_age, (int, float))
                    and 0.0 <= float(stm_age) < 2.0
                )
                if esp_live and stm_live:
                    return True
            except (json.JSONDecodeError, TypeError, ValueError):
                pass
        if attempt < 5:
            time.sleep(0.5)
    return False


COMMAND_MATCH_PROBE = r"""
import sys, time, rclpy
from std_msgs.msg import String
from mecanum_robot.laptop_controller import COMMAND_QOS
rclpy.init()
node = rclpy.create_node("app_command_path_probe")
pub = node.create_publisher(String, "/robot/bridge/stm32/tx", COMMAND_QOS)   # chỉ tạo, KHÔNG publish
deadline = time.monotonic() + float(sys.argv[1])
while time.monotonic() < deadline and pub.get_subscription_count() == 0:
    rclpy.spin_once(node, timeout_sec=0.2)
print(pub.get_subscription_count())
"""


def pi_stm32_command_subscriber_visible(workspace: Path, discovery_endpoint: str, wait_s: float = 8.0) -> bool:
    """Require the Pi UART bridge to be discoverable before enabling controls.

    A live hardware-status publisher only proves the Pi -> laptop direction.
    The STM32 command topic must also have a subscriber on the Pi, otherwise
    joystick/Nav2 commands can appear accepted locally while never reaching
    the UART.  Fail closed rather than showing a usable dashboard in that
    one-way DDS state.

    2026-11-19: đo bằng một participant client THƯỜNG tạo publisher (không publish) rồi đọc số subscriber đã KHỚP thật.
    ``ros2 topic info`` (super-client) từng báo nhầm "0 subscriber" trong khi đường lệnh vẫn thông.
    """
    setup_file = workspace / "install" / "setup.bash"
    if not setup_file.exists():
        return False
    env = sanitized_dds_env(discovery_endpoint, os.environ, workspace)
    # Đây là participant client THƯỜNG (xem docstring); không được là super-client.
    env.pop("ROS_SUPER_CLIENT", None)
    command = (
        "source /opt/ros/humble/setup.bash && "
        f"source {shlex.quote(str(setup_file))} && "
        f"exec python3 -c {shlex.quote(COMMAND_MATCH_PROBE)} {wait_s:g}"
    )
    for _attempt in range(2):
        try:
            result = subprocess.run(
                ["/bin/bash", "-lc", command], cwd=str(workspace), env=env,
                capture_output=True, text=True, timeout=wait_s + 10.0, check=False,
            )
        except subprocess.TimeoutExpired:
            continue                                  # rclpy khởi động chậm: thử thêm một lần
        except (OSError, subprocess.SubprocessError):
            return False
        lines = [line.strip() for line in result.stdout.splitlines() if line.strip()]
        if result.returncode == 0 and lines and lines[-1].isdigit() and int(lines[-1]) > 0:
            return True
    return False


def pi_sensor_topic_live(
    workspace: Path,
    discovery_endpoint: str,
    topic: str,
    timeout_s: float = 5.0,
) -> bool:
    """Require one fresh Pi sensor sample before declaring its path healthy."""
    setup_file = workspace / "install" / "setup.bash"
    if not setup_file.exists():
        return False
    env = sanitized_dds_env(discovery_endpoint, os.environ, workspace)
    command = (
        "source /opt/ros/humble/setup.bash && "
        f"source {shlex.quote(str(setup_file))} && "
        f"exec ros2 topic echo {shlex.quote(topic)} --once --no-daemon "
        "--qos-reliability best_effort"
    )
    try:
        result = subprocess.run(
            ["/bin/bash", "-lc", command], cwd=str(workspace), env=env,
            capture_output=True, text=True, timeout=max(2.0, timeout_s), check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return False
    return result.returncode == 0 and bool(result.stdout.strip())


def recreate_pi_gateway(pi_host: str, pi_workspace: str) -> bool:
    """Recreate only the project's Pi container after a failed live health probe."""
    remote = f"cd {shlex.quote(pi_workspace)} && ./start_gateway.sh --detach"
    try:
        result = subprocess.run(
            ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "-T",
             pi_host, f"/bin/bash -lc {shlex.quote(remote)}"],
            timeout=45.0, check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return False
    return result.returncode == 0


PI_BOOT_CLOCK_REMOTE = (
    # ADR-147: read-only. Pi rebooted by undervoltage starts with a stale clock and only syncs to the
    # laptop NTP once the tunnel is up; starting Nav2 before that breaks TF (AMCL extrapolation, old scans).
    "up=$(cut -d. -f1 /proc/uptime); "
    "echo \"PI_UPTIME=$up\"; "
    "echo \"PI_THROTTLED=$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)\"; "
    "for i in $(seq 1 60); do "
    "[ \"$(timedatectl show -p NTPSynchronized --value 2>/dev/null)\" = yes ] && break; "
    "[ $i = 1 ] && echo PI_WAIT_SYNC; sleep 1; done; "
    "echo \"PI_SYNC=$(timedatectl show -p NTPSynchronized --value 2>/dev/null)\"; "
    "echo \"PI_EPOCH=$(date +%s.%N)\""
)


def parse_pi_boot_clock(stdout: str, laptop_epoch: float) -> dict:
    """Parse ``PI_BOOT_CLOCK_REMOTE`` output (ADR-147)."""
    info: dict = {}
    for line in (stdout or "").splitlines():
        key, _, value = line.strip().partition("=")
        if key == "PI_UPTIME" and value.isdigit():
            info["uptime_s"] = int(value)
        elif key == "PI_THROTTLED":
            info["throttled"] = value
        elif key == "PI_SYNC":
            info["synced"] = value == "yes"
        elif key == "PI_EPOCH":
            try:
                info["offset_s"] = float(value) - float(laptop_epoch)
            except ValueError:
                pass
        elif key == "PI_WAIT_SYNC":
            info["waited"] = True
    return info


def check_pi_boot_and_clock(pi_host: str) -> dict:
    """ADR-147: warn when the Pi just rebooted and wait (≤ 60 s) for its clock to sync. Never changes the Pi."""
    print("[app.py] Kiểm tra Pi: thời gian chạy + đồng bộ đồng hồ với laptop...", flush=True)
    try:
        result = subprocess.run(
            ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "-T",
             pi_host, f"/bin/bash -lc {shlex.quote(PI_BOOT_CLOCK_REMOTE)}"],
            timeout=75.0, check=False, capture_output=True, text=True,
        )
    except (OSError, subprocess.SubprocessError):
        print("[app.py] Không đọc được uptime/đồng hồ Pi qua SSH.", file=sys.stderr, flush=True)
        return {}
    # Offset is measured on receipt, so it includes the SSH latency (tens of ms).
    info = parse_pi_boot_clock(result.stdout, time.time())
    uptime = info.get("uptime_s")
    if uptime is not None:
        if uptime < 600:
            print(
                f"[app.py] CẢNH BÁO: Pi vừa khởi động lại {uptime // 60} phút {uptime % 60} giây trước "
                f"(throttled={info.get('throttled', '?')}). Pi tự khởi động lại thường do nguồn yếu — thay nguồn 5 V/3 A.",
                file=sys.stderr, flush=True,
            )
        else:
            print(f"[app.py] Pi đã chạy {uptime // 60} phút.", flush=True)
    offset = info.get("offset_s")
    if info.get("synced") is False:
        print("[app.py] CẢNH BÁO: đồng hồ Pi CHƯA đồng bộ sau 60 s; AMCL/Nav2 có thể lỗi TF.",
              file=sys.stderr, flush=True)
    if offset is not None:
        if abs(offset) > 2.0:
            print(f"[app.py] CẢNH BÁO: đồng hồ Pi lệch laptop {offset:+.1f} s; AMCL/Nav2 sẽ lỗi TF tới khi đồng bộ.",
                  file=sys.stderr, flush=True)
        else:
            print(f"[app.py] Đồng hồ Pi lệch laptop {offset:+.2f} s (OK).", flush=True)
    return info


def main(args=None):
    workspace = resolve_workspace()
    slam_voxel = False
    voxel_global = False
    argv = list(sys.argv[1:] if args is None else args)
    for index in range(len(argv) - 1, -1, -1):
        token = argv[index]
        if token == "--slam-voxel":
            # ADR-079: chỉ bật node fusion; checkbox trong dashboard mới quyết định bake lúc Save.
            slam_voxel = True
            del argv[index]
        elif token == "--voxel-global":
            # ADR-080: global VoxelLayer đọc cloud ADR-079; dashboard gửi voxel_global:=true lúc launch Nav2.
            voxel_global = True
            del argv[index]
    if slam_voxel:
        os.environ["MECANUM_SLAM_VOXEL"] = "1"
        if os.environ.get("MECANUM_CAMERA_3D", "0") != "1":
            print("[app.py] --slam-voxel cần MECANUM_CAMERA_3D=1; node fusion sẽ không chạy.",
                  file=sys.stderr, flush=True)
    if voxel_global:
        os.environ["MECANUM_NAV_GLOBAL_VOXEL"] = "1"
        if os.environ.get("MECANUM_SLAM_VOXEL", "0") != "1":
            print("[app.py] --voxel-global cần --slam-voxel (cloud /slam/voxel_projected_cloud); "
                  "sẽ không có VoxelLayer global.", file=sys.stderr, flush=True)
    # Keep the ROS environment correct even when this module is invoked without
    # the root app.py wrapper. The wrapper also exports these values before
    # starting this process; duplicating the invariant here prevents direct
    # `ros2 run mecanum_robot dashboard` starts from silently using multicast.
    discovery_endpoint = os.environ.get(
        "MECANUM_DISCOVERY_SERVER", "10.200.0.1:11812"
    ).strip()
    profile_file = ensure_fastdds_profile(workspace)
    # Dùng cùng helper với launcher/probe để không bao giờ truyền cho RViz (C++)
    # một FASTRTPS_DEFAULT_PROFILES_FILE trỏ file không tồn tại: lỗi đó in ra
    # `[XMLPARSER Error] realpath failed ... loadDefaultXMLFile` và gây nhiễu log.
    for _key in (
        "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "ROS_DISCOVERY_SERVER",
        "ROS_SUPER_CLIENT", "FASTRTPS_DEFAULT_PROFILES_FILE",
        "MECANUM_DDS_PROFILE_MISSING",
    ):
        os.environ.pop(_key, None)
    os.environ.update(sanitized_dds_env(discovery_endpoint, {}, workspace))
    if not profile_file.is_file():
        print(
            f"[app.py] CẢNH BÁO: thiếu profile FastDDS {profile_file}; "
            "đã bỏ FASTRTPS_DEFAULT_PROFILES_FILE để tránh lỗi XML khi RViz khởi động. "
            "Discovery qua tunnel sẽ không hoạt động cho tới khi khôi phục file này.",
            file=sys.stderr, flush=True,
        )
    setup_file = workspace / "install" / "setup.bash"
    bringup = None
    camera_3d_proc = None
    ai_proc = None
    ai_voice_proc = None
    # Lần chạy trước bị giết giữa chừng ⇒ dọn nhóm con mồ côi còn ghi trong sổ (khoá một-instance đảm bảo không phải của
    # phiên đang chạy khác).
    from . import process_groups
    leftover = process_groups.stop_registered()
    if leftover:
        print(f"[app.py] Đã dọn {len(leftover)} nhóm tiến trình mồ côi của lần chạy trước: {leftover}", flush=True)
    # ADR-152: Nav2/AMCL/SLAM discover qua server cục bộ mới (không tích participant cũ, không qua tunnel);
    # node laptop cần Pi dùng cả hai server. Phải đặt TRƯỚC bringup/rclpy.init để mọi tiến trình con kế thừa.
    from . import local_discovery
    os.environ.pop(local_discovery.ACTIVE_ENV, None)
    local_endpoint = local_discovery.start_local_discovery_server()
    if local_endpoint:
        os.environ["ROS_DISCOVERY_SERVER"] = local_discovery.laptop_discovery_value(discovery_endpoint)
        os.environ[local_discovery.ACTIVE_ENV] = "1"
        print(f"[app.py] Discovery cục bộ {local_endpoint} sẵn sàng: Nav2/AMCL/SLAM không còn phụ thuộc "
              f"Discovery Server chung {discovery_endpoint} [ADR-152].", flush=True)
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    from .ui_theme import apply_theme
    apply_theme(app)  # ADR-020: HMI sáng chuẩn công nghiệp
    rviz_config_env, dashboard_geometry, rviz_temp_dir = prepare_screen_layout(app, workspace)
    # When a separate process owns the robot bringup (app2.py / the display
    # station set MECANUM_SKIP_BRINGUP=1) we must not tear down launch trees or
    # RViz here: on a single-machine run that would kill the core that app2.py
    # just started, and on the control machine there is nothing local to clean.
    skip_bringup = os.environ.get("MECANUM_SKIP_BRINGUP", "0") == "1"
    if not skip_bringup:
        cleanup_stale_project_launches()
        cleanup_orphaned_project_nodes(workspace)
        # Second sweep: children of a killed launch tree can outlive it for a
        # moment (they get reparented to init).  A leftover robot_controller
        # would fight the new one for the same robot, so make sure none of
        # them survived before the new session starts.
        time.sleep(0.5)
        cleanup_orphaned_project_nodes(workspace)
        cleanup_orphaned_project_rviz(workspace)
    if setup_file.exists() and not skip_bringup:
        hardware_mode = os.environ.get("MECANUM_HARDWARE_MODE", "remote").lower()
        try:
            get_package_share_directory("slam_toolbox")
            slam_available = True
        except PackageNotFoundError:
            slam_available = False
            print("[app.py] CẢNH BÁO: chưa cài slam_toolbox; RViz vẫn mở nhưng chưa vẽ map.")
        if os.environ.get("MECANUM_FREE_DRIVE", "0") == "1":
            # Lightweight manual free-drive: no AMCL/Nav2/SLAM/RViz/costmap.
            launch_file = "free_drive.launch.py"
        elif hardware_mode == "local":
            launch_file = "system.launch.py" if slam_available else "local.launch.py"
        else:
            launch_file = "desktop.launch.py" if slam_available else "laptop.launch.py"
        camera_tf_args = ""
        if os.environ.get("MECANUM_CAMERA_TF", "1") == "0":
            # ADR-019: camera_link is a default component frame; opt out explicitly.
            camera_tf_args = " camera_tf:=false"
        else:
            # Operator calibration (~/.config/mecanum_robot) wins over the packaged
            # default; an invalid file falls back to the URDF's measured default.
            from .camera_lidar_autocal import preferred_calibration_path
            pose_file = Path(preferred_calibration_path(str(
                Path(get_package_share_directory("mecanum_robot")) / "config" / "camera_lidar_extrinsics.yaml")))
            try:
                pose_data = yaml.safe_load(pose_file.read_text(encoding="utf-8")) or {}
                pose = pose_data["camera_pose_base_link"]
                if pose_data.get("calibration_valid") is not True:
                    raise ValueError("calibration_valid is false")
                if pose.get("parent_frame") != "base_link" or pose.get("child_frame") != "camera_link":
                    raise ValueError("expected base_link → camera_link pose")
                xyz = [float(v) for v in pose["xyz_m"]]
                rpy = [float(v) for v in pose["rpy_rad"]]
                if len(xyz) != 3 or len(rpy) != 3:
                    raise ValueError("xyz_m/rpy_rad must each have three values")
                if not all(__import__("math").isfinite(v) for v in xyz + rpy):
                    raise ValueError("pose contains non-finite values")
                def _fmt(values):
                    # "-0.0" must never reach xacro's command line (ADR-019 fix).
                    return " ".join(f"{(v + 0.0):.6g}" if abs(v) > 1e-12 else "0" for v in values)
                camera_tf_args = (
                    " camera_tf:=true"
                    f" camera_xyz:={shlex.quote(_fmt(xyz))}"
                    f" camera_rpy:={shlex.quote(_fmt(rpy))}"
                )
            except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
                print(f"[app.py] CẢNH BÁO: pose camera trong {pose_file} không hợp lệ ({exc}); "
                      "dùng pose đo mặc định của URDF (ADR-019).", flush=True)
                camera_tf_args = " camera_tf:=true"
        # Remote hardware is the normal operating mode.  Keep the Pi gateway
        # available automatically.  A running container is not sufficient:
        # when the Pi boots before the laptop tunnel, Fast DDS participants can
        # remain undiscoverable even after the tunnel returns. Restart the
        # gateway after app.py has brought the tunnel up, before starting local
        # ROS nodes, so all participants join the same discovery server.
        auto_start_pi = os.environ.get("MECANUM_AUTO_START_PI", "1") == "1"
        gateway_recreated_this_run = False
        if hardware_mode == "remote" and auto_start_pi:
            # SSH administration and gateway recovery must use the stable
            # layer-3 tunnel. The Pi Wi-Fi address is reachable only through
            # Windows/portproxy from WSL and is reserved for the camera plane.
            pi_host = os.environ.get("MECANUM_PI_HOST", "quan@10.200.0.2")
            os.environ.setdefault("MECANUM_PI_IP", pi_host.rsplit("@", 1)[-1])
            pi_workspace = os.environ.get("MECANUM_PI_WORKSPACE", "/home/quan/DoAn_XeTuHanh_ROS2")
            discovery_endpoint = os.environ.get(
                "MECANUM_DISCOVERY_SERVER", "10.200.0.1:11812"
            )
            tunnel_wait_s = float(os.environ.get("MECANUM_PI_TUNNEL_WAIT_S", "15"))
            tunnel_deadline = time.monotonic() + max(0.0, tunnel_wait_s)
            while time.monotonic() < tunnel_deadline:
                if subprocess.run(
                    ["ping", "-n", "-c", "1", "-W", "2", "10.200.0.2"],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                ).returncode == 0:
                    break
                time.sleep(1.0)
            tunnel_ok = subprocess.run(
                ["ping", "-n", "-c", "1", "-W", "2", "10.200.0.2"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            ).returncode == 0
            if not tunnel_ok:
                print(
                    f"[app.py] Tunnel tới Pi (10.200.0.2) chưa sẵn sàng sau {tunnel_wait_s:.0f} s; "
                    "bỏ qua SSH gateway và giữ dashboard để chẩn đoán.",
                    file=sys.stderr,
                    flush=True,
                )

            if tunnel_ok:
                check_pi_boot_and_clock(pi_host)

            remote_command = (
                f"cd {shlex.quote(pi_workspace)} && "
                f"export MECANUM_DISCOVERY_SERVER={shlex.quote(discovery_endpoint)} && "
                "if docker inspect mecanum_hardware_gateway >/dev/null 2>&1; then "
                "if docker inspect --format '{{range .Config.Env}}{{println .}}{{end}}' "
                "mecanum_hardware_gateway | grep -Fxq "
                + shlex.quote(f"ROS_DISCOVERY_SERVER={discovery_endpoint}")
                + " && docker inspect --format '{{range .Config.Env}}{{println .}}{{end}}' "
                "mecanum_hardware_gateway | grep -Fxq "
                + shlex.quote("FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds/pi.xml")
                + " && docker exec mecanum_hardware_gateway test -r /fastdds/pi.xml; then "
                # A built image update otherwise stays invisible because the
                # long-lived container still references its old image ID.
                # Recreate only when the deployed image actually changed.
                "running_image=$(docker inspect --format '{{.Image}}' mecanum_hardware_gateway); "
                "current_image=$(docker image inspect --format '{{.Id}}' mecanum-robot-humble:local 2>/dev/null || true); "
                "if [[ -n \"$current_image\" && \"$running_image\" != \"$current_image\" ]]; then "
                "echo '[app.py] Gateway image mới đã build; tạo lại container để nạp bản MIT mới'; "
                "./start_gateway.sh --detach; echo \"[app.py] Pi get_throttled=$(vcgencmd get_throttled 2>/dev/null || echo unknown)\"; "
                "else "
                # USB devices can disappear and re-enumerate while Docker keeps
                # the old --device bind. Compare both MCU and LiDAR nodes with
                # the container creation time so a replugged sensor is rebound
                # before RViz starts waiting on an empty /scan_full topic.
                "esp32_epoch=$(stat -Lc '%Z' /dev/robot_esp32 2>/dev/null || echo 0); "
                "lidar_epoch=$(stat -Lc '%Z' /dev/robot_lidar 2>/dev/null || echo 0); "
                "device_epoch=$(( esp32_epoch > lidar_epoch ? esp32_epoch : lidar_epoch )); "
                "container_epoch=$(date -d \"$(docker inspect --format '{{.Created}}' mecanum_hardware_gateway)\" +%s 2>/dev/null || echo 0); "
                "if [[ ! \"$device_epoch\" =~ ^[0-9]+$ || ! \"$container_epoch\" =~ ^[0-9]+$ || $device_epoch -gt $container_epoch ]]; then "
                "echo \"[app.py] ESP32/LiDAR USB node is newer than gateway bind (device_epoch=${device_epoch}, container_epoch=${container_epoch}); recreating Pi gateway\"; "
                "./start_gateway.sh --detach; echo \"[app.py] Pi get_throttled=$(vcgencmd get_throttled 2>/dev/null || echo unknown)\"; "
                "else "
                # Do not restart a healthy Pi gateway on every dashboard
                # launch. It owns physical I2C devices as well as DDS, so
                # restarting it needlessly interrupts the IMU driver.
                # Keep a correctly configured gateway alive; recreate only
                # when discovery config or a USB device bind is stale.
                "echo '[app.py] Pi gateway đã đúng cấu hình và đang chạy; giữ nguyên để tránh ngắt driver I2C'; "
                # Luôn in trạng thái nguồn Pi ngay cả khi giữ nguyên gateway, để log lần sau
                # không cần SSH thủ công mới thấy bit under-voltage/throttle (0x50000).
                "echo \"[app.py] Pi get_throttled=$(vcgencmd get_throttled 2>/dev/null || echo unknown)\"; "
                "fi; fi; "
                "else "
                "echo '[app.py] Recreating Pi gateway to apply the current DDS discovery config'; "
                "./start_gateway.sh --detach; echo \"[app.py] Pi get_throttled=$(vcgencmd get_throttled 2>/dev/null || echo unknown)\"; "
                "fi; "
                "else "
                "echo '[app.py] Starting Pi gateway'; "
                "./start_gateway.sh --detach; echo \"[app.py] Pi get_throttled=$(vcgencmd get_throttled 2>/dev/null || echo unknown)\"; "
                "fi; "
                "for i in $(seq 1 25); do "
                "docker inspect --format '{{.State.Running}}' mecanum_hardware_gateway 2>/dev/null | grep -qx true && break; "
                "sleep 1; "
                "done; "
                "docker inspect --format '{{.State.Running}}' mecanum_hardware_gateway 2>/dev/null | grep -qx true; "
                "gateway_status=$?; "
                "exit \"$gateway_status\""
            )
            gateway_ssh_ok = False
            if not tunnel_ok:
                pass
            else:
                for _ssh_attempt in range(2):
                    try:
                        result = subprocess.run(
                            [
                                "ssh",
                                "-o", "BatchMode=yes",
                                "-o", "ConnectTimeout=8",
                                "-o", "ServerAliveInterval=5",
                                "-o", "ServerAliveCountMax=2",
                                "-T",
                                pi_host,
                                f"/bin/bash -lc {shlex.quote(remote_command)}",
                            ],
                            cwd=str(workspace),
                            timeout=35,
                            check=False,
                            capture_output=True,
                            text=True,
                        )
                        if result.stdout:
                            for _line in result.stdout.splitlines():
                                if _line.strip():
                                    print(_line, flush=True)
                        gateway_ssh_ok = result.returncode == 0
                        if gateway_ssh_ok:
                            print("[app.py] Đã xác nhận Pi gateway qua tunnel.", flush=True)
                            gateway_recreated_this_run = gateway_recreated_this_run or any(
                                marker in (result.stdout or "")
                                for marker in (
                                    "tạo lại container",
                                    "recreating Pi gateway",
                                    "Recreating Pi gateway",
                                    "Gateway image mới",
                                )
                            )
                            break
                        print(
                            f"[app.py] Không khởi động lại được gateway Pi (SSH exit {result.returncode}); "
                            "kiểm tra tunnel, Docker và gateway.log.",
                            file=sys.stderr,
                            flush=True,
                        )
                        if result.stderr:
                            print(result.stderr.strip(), file=sys.stderr, flush=True)
                    except (OSError, subprocess.TimeoutExpired) as exc:
                        print(f"[app.py] Không xác nhận được Pi gateway: {exc}", file=sys.stderr, flush=True)
                        gateway_ssh_ok = False
                        break
                    if not gateway_ssh_ok and _ssh_attempt == 0:
                        time.sleep(5.0)


            status_visible = (
                gateway_ssh_ok
                and pi_hardware_status_visible(workspace, discovery_endpoint)
            )
            if status_visible:
                print("[app.py] Đã nhận /robot/hardware/status từ Pi qua Fast DDS.", flush=True)
            else:
                print(
                    "[app.py] Chưa xác nhận được /robot/hardware/status qua DDS; "
                    "giữ nguyên gateway/MCU và vẫn mở dashboard để chẩn đoán.",
                    file=sys.stderr,
                    flush=True,
                )
            stm32_path_visible = pi_stm32_command_subscriber_visible(
                workspace, discovery_endpoint
            )
            if not stm32_path_visible:
                print(
                    "[app.py] Chưa xác nhận được subscriber STM32 qua DDS; "
                    "không restart hardware_bridge. Dashboard vẫn mở; đường lệnh "
                    "phần cứng cần được xác nhận trước khi chạy robot.",
                    file=sys.stderr,
                    flush=True,
                )
            else:
                print("[app.py] Đã thấy subscriber lệnh STM32 trên Pi.", flush=True)

            # The previous startup gate only checked that Docker was running.
            # A stale Fast DDS participant or a live-but-silent LiDAR process
            # therefore survived every app.py launch. Require an actual scan
            # sample too; if any essential Pi path is missing, rebuild only
            # this gateway once, after the laptop tunnel is already available.
            # start_gateway.sh applies STOP/PIDEN defaults during reconnect, so
            # this recovery is deliberately gated by failed live probes.
            lidar_visible = (
                gateway_ssh_ok
                and pi_sensor_topic_live(
                    workspace, discovery_endpoint, "/scan_full", timeout_s=5.0
                )
            )
            if not lidar_visible:
                print(
                    "[app.py] Chưa nhận được mẫu /scan_full; kiểm tra gateway đang chạy nhưng LiDAR/DDS có thể đã treo.",
                    file=sys.stderr,
                    flush=True,
                )

            # ICM-20948 publishes only after its stationary gyro calibration
            # (about 12 s at the configured 25 Hz). Allow that startup window
            # before deciding that the Pi data path is unhealthy.
            imu_visible = (
                gateway_ssh_ok
                and pi_sensor_topic_live(
                    workspace, discovery_endpoint, "/imu/data_raw", timeout_s=15.0
                )
            )
            if not imu_visible:
                print(
                    "[app.py] Chưa nhận được mẫu /imu/data_raw sau thời gian hiệu chuẩn; kiểm tra I2C hoặc DDS.",
                    file=sys.stderr,
                    flush=True,
                )

            # Do not tear down a gateway whose four physical data paths are
            # already publishing just because Fast DDS CLI graph introspection
            # temporarily misses the remote command subscriber. Recreating the
            # container resets both USB serial ports and the I2C IMU. The
            # command path is reported independently so it can be diagnosed
            # without interrupting healthy sensor streams on every login.
            if (
                gateway_ssh_ok
                and not gateway_recreated_this_run
                and not (status_visible and lidar_visible and imu_visible)
            ):
                print(
                    "[app.py] Khôi phục gateway Pi một lần vì kiểm tra dữ liệu phần cứng/DDS không đạt.",
                    flush=True,
                )
                recovered = recreate_pi_gateway(pi_host, pi_workspace)
                if recovered:
                    gateway_recreated_this_run = True
                    time.sleep(2.0)
                    status_visible = pi_hardware_status_visible(
                        workspace, discovery_endpoint
                    )
                    stm32_path_visible = pi_stm32_command_subscriber_visible(
                        workspace, discovery_endpoint
                    )
                    lidar_visible = pi_sensor_topic_live(
                        workspace, discovery_endpoint, "/scan_full", timeout_s=10.0
                    )
                    imu_visible = pi_sensor_topic_live(
                        workspace, discovery_endpoint, "/imu/data_raw", timeout_s=16.0
                    )
                    if not status_visible:
                        # ESP32 dò baud + STM32 handshake sau khi container mới lên có thể > 2 s:
                        # hỏi lại một lần (không tái tạo gateway lần nữa).
                        time.sleep(5.0)
                        status_visible = pi_hardware_status_visible(
                            workspace, discovery_endpoint
                        )
                    failed_paths = [
                        name for name, ok in (
                            ("/robot/hardware/status (ESP32/STM32)", status_visible),
                            ("/scan_full (LiDAR)", lidar_visible),
                            ("/imu/data_raw (IMU)", imu_visible),
                        ) if not ok
                    ]
                    if status_visible and lidar_visible and imu_visible:
                        print(
                            "[app.py] Gateway Pi đã phục hồi: ESP32/STM32 telemetry, IMU và LiDAR đều có dữ liệu.",
                            flush=True,
                        )
                    else:
                        print(
                            "[app.py] Gateway đã khởi động lại nhưng còn đường dữ liệu chưa đạt: "
                            + ", ".join(failed_paths)
                            + "; xem `docker logs mecanum_hardware_gateway` trên Pi và kiểm tra nguồn Pi "
                            "(vcgencmd get_throttled), cáp, firmware.",
                            file=sys.stderr,
                            flush=True,
                        )
                else:
                    print(
                        "[app.py] Không thể khôi phục gateway Pi qua SSH; dashboard vẫn mở để chẩn đoán.",
                        file=sys.stderr,
                        flush=True,
                    )

            if status_visible and not stm32_path_visible:
                print(
                    "[app.py] Telemetry STM32 vẫn mới nhưng Fast DDS chưa xác nhận subscriber lệnh; "
                    "không reset gateway đang có đủ dữ liệu cảm biến. Kiểm tra đường lệnh riêng trước khi chạy robot.",
                    file=sys.stderr,
                    flush=True,
                )

            if gateway_ssh_ok:
                if imu_visible:
                    print("[app.py] Đã nhận mẫu IMU /imu/data_raw qua Fast DDS.", flush=True)

        command = (
            "source /opt/ros/humble/setup.bash && "
            f"source '{setup_file}' && "
            f"ros2 launch mecanum_robot {launch_file}{camera_tf_args}"
        )
        # Repair the Windows portproxy BEFORE launching the camera hub.
        from .portproxy_check import ensure_camera_portproxy_async
        ensure_camera_portproxy_async(lambda line: print(line, flush=True))
        bringup = subprocess.Popen(
            ["/bin/bash", "-lc", command],
            cwd=str(workspace),
            start_new_session=True,
            env={**os.environ, **rviz_config_env},
        )
        process_groups.register(bringup.pid, f"bringup:{launch_file}")
        time.sleep(0.8)
        if os.environ.get("MECANUM_CAMERA_3D", "0") == "1":
            # ADR-017: camera_hub giữ 1 luồng duy nhất tới Pi; dashboard xem lại qua hub cục bộ.
            hub_port = os.environ.get("MECANUM_CAMERA_HUB_PORT", "8090")
            os.environ.setdefault("MECANUM_CAMERA_URL", f"http://127.0.0.1:{hub_port}/stream")
            mapping = "true" if os.environ.get("MECANUM_CAMERA_3D_MAPPING", "0") == "1" else "false"
            # ADR-027: nhận diện vật thể (YOLO11n) — mặc định tắt.
            perception = "true" if os.environ.get("MECANUM_PERCEPTION", "0") == "1" else "false"
            # ADR-119: map_change là node AI/numpy nặng; không bật kèm YOLO.
            # Chỉ bật khi người dùng đặt MECANUM_MAP_CHANGE=1.
            map_change = "true" if os.environ.get("MECANUM_MAP_CHANGE", "0") == "1" else "false"
            slam_voxel = "true" if os.environ.get("MECANUM_SLAM_VOXEL", "0") == "1" else "false"
            camera_3d_proc = subprocess.Popen(
                ["/bin/bash", "-lc",
                 "source /opt/ros/humble/setup.bash && "
                 f"source '{setup_file}' && "
                 f"ros2 launch mecanum_ai camera_3d.launch.py mapping:={mapping} perception:={perception} "
                 f"map_change:={map_change} slam_voxel:={slam_voxel} hub_port:={shlex.quote(hub_port)}"],
                cwd=str(workspace), start_new_session=True, env=dict(os.environ),
            )
            process_groups.register(camera_3d_proc.pid, "camera_3d")
            print(f"[app.py] Camera 3D bật (mapping={mapping}, perception={perception}, "
                  f"map_change={map_change}, slam_voxel={slam_voxel}); "
                  f"dashboard xem camera qua {os.environ['MECANUM_CAMERA_URL']}", flush=True)
    if os.environ.get("MECANUM_AI", "0") == "1":
        # ADR-030: trợ lý AI (bonsai-2 qua Ollama trên Windows). Chỉ chạy node; model chỉ nạp khi bấm nút AI.
        ai_proc = subprocess.Popen(
            ["/bin/bash", "-lc",
             "source /opt/ros/humble/setup.bash && "
             f"source '{setup_file}' && "
             "ros2 run mecanum_ai ai_assistant"],
            cwd=str(workspace), start_new_session=True, env=dict(os.environ),
        )
        process_groups.register(ai_proc.pid, "ai_assistant")
        venv_python = Path(os.environ.get("MECANUM_AI_VENV_PYTHON", "~/.venvs/mecanum_ai/bin/python")).expanduser()
        if venv_python.is_file():
            # Giọng nói (micro WSLg + PhoWhisper + Piper) chạy CPU, ưu tiên thấp, ghim lõi 12–19 như depth_3d.
            ai_voice_proc = subprocess.Popen(
                ["/bin/bash", "-lc",
                 "source /opt/ros/humble/setup.bash && "
                 f"source '{setup_file}' && "
                 f"exec nice -n 10 taskset -c 12-19 {shlex.quote(str(venv_python))} -m mecanum_ai.voice_node"],
                cwd=str(workspace), start_new_session=True, env=dict(os.environ),
            )
            process_groups.register(ai_voice_proc.pid, "ai_voice")
        auto_listen = os.environ.get("MECANUM_AI_ALWAYS_LISTEN", "1") != "0"
        if auto_listen:
            ai_hint = "assistant tự nạp model và micro tự lắng nghe; nói trực tiếp"
        else:
            ai_hint = "assistant chờ nút AI trên dashboard để bật micro và chuyển NL"
        print(f"[app.py] Trợ lý AI bật (MECANUM_AI=1): {ai_hint}; "
              "DỪNG KHẨN để tắt (cài giọng nói: src/mecanum_ai/scripts/install_voice.sh).", flush=True)
    camera_health_stop = threading.Event()
    if os.environ.get("MECANUM_CAMERA_3D", "0") == "1":
        def _camera_health_loop():
            import json
            import urllib.request
            port = os.environ.get("MECANUM_CAMERA_HUB_PORT", "8090")
            warned = False
            while not camera_health_stop.is_set():
                try:
                    with urllib.request.urlopen(f"http://127.0.0.1:{port}/state", timeout=1.0) as resp:
                        state = json.loads(resp.read().decode("utf-8", "replace"))
                    fresh = state.get("upstream_connected") and (state.get("frame_age_s") or 999) < 2
                    if fresh:
                        warned = False
                    elif not warned:
                        print("[app.py] Camera hub chua co frame; waiting for portproxy/upstream (no app restart).", flush=True)
                        warned = True
                except Exception:
                    pass
                camera_health_stop.wait(5.0)
        threading.Thread(target=_camera_health_loop, daemon=True, name="camera-health").start()
    rclpy.init(args=args)
    ros_node = DashboardRosNode()
    window = Dashboard(ros_node)
    window.setMinimumSize(min(900, dashboard_geometry[2]), min(700, dashboard_geometry[3]))
    window.setGeometry(*dashboard_geometry)
    window.show()
    QTimer.singleShot(0, window.raise_)
    QTimer.singleShot(0, window.activateWindow)
    # RViz may finish creating its native window just after Dashboard.show()
    # and take focus back. Raise the dashboard once the bringup window settles.
    QTimer.singleShot(1500, window.raise_)
    QTimer.singleShot(1500, window.activateWindow)

    spin_thread = threading.Thread(target=spin_ros_node, args=(ros_node,), daemon=True)
    spin_thread.start()
    signal.signal(signal.SIGINT, lambda *_args: app.quit())
    signal.signal(signal.SIGTERM, lambda *_args: app.quit())
    try:
        return_code = app.exec_()
    finally:
        # Mỗi bước bọc riêng: một bước lỗi/treo từng làm bỏ qua phần dừng launch ⇒ controller/EKF/AI chạy mồ côi
        # sau Ctrl+C (2026-11-18). Launch Nav2/SLAM của dashboard và các nhóm con của app dừng TRƯỚC phần dọn Qt/ROS.
        def _safe(step, *a):
            try:
                step(*a)
            except Exception as exc:  # noqa: BLE001
                print(f"[app.py] Dọn dẹp: {getattr(step, '__name__', step)} lỗi: {exc}", file=sys.stderr, flush=True)

    if "camera_health_stop" in locals():
        camera_health_stop.set()
    _safe(ros_node.send_command, "both", "STOP")
    time.sleep(0.15)
    # QApplication.quit() from Ctrl+C does not reliably dispatch
    # Dashboard.closeEvent. Reap every launch/process started by its UI,
    # and stop the camera/fusion QThreads before Qt destroys them
    # ("QThread: Destroyed while thread is still running" -> Aborted).
    _safe(window.stop_all_navigation)
    for proc in (camera_3d_proc, ai_proc, ai_voice_proc):
        if proc is not None:
            _safe(stop_process_group, proc)
    if bringup is not None:
        _safe(stop_process_group, bringup)
        # ros2 launch can exit after reporting a stuck RViz while the Ogre
        # process remains re-parented. Catch that final orphan explicitly.
        _safe(lambda: cleanup_orphaned_project_rviz(workspace, force=True))
    _safe(process_groups.stop_registered)       # mọi nhóm còn lại (launch do dashboard mở)
    _safe(window.stop_background_threads)
    if rclpy.ok():
        _safe(rclpy.shutdown)
    spin_thread.join(timeout=1.0)
    _safe(ros_node.destroy_node)
    if rviz_temp_dir:
        shutil.rmtree(rviz_temp_dir, ignore_errors=True)
    return return_code


if __name__ == "__main__":
    raise SystemExit(main())
