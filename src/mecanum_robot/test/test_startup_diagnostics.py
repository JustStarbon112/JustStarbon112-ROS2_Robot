"""Startup diagnostics from the 2026-11-22 robot logs.

The launcher must wait for the Pi tunnel before SSH, retry a failed SSH once,
avoid recreating the same gateway twice in one launch, and surface the Pi power
/clock state that explains stale encoder telemetry and IMU clock skew.
"""

from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
APP_SOURCE = (PACKAGE_ROOT / "mecanum_robot" / "app.py").read_text(encoding="utf-8")
ROOT_APP_SOURCE = (PACKAGE_ROOT.parents[1] / "app.py").read_text(encoding="utf-8")
IMU_SOURCE = (PACKAGE_ROOT / "mecanum_robot" / "imu_timestamp_sync.py").read_text(encoding="utf-8")
RUN_ROBOT = (PACKAGE_ROOT.parents[1] / "run_robot.sh").read_text(encoding="utf-8")


def test_gateway_ssh_waits_for_tunnel_and_retries_once():
    assert 'MECANUM_PI_TUNNEL_WAIT_S' in APP_SOURCE
    assert "tunnel_ok = subprocess.run(" in APP_SOURCE
    assert "if not tunnel_ok:" in APP_SOURCE
    assert "for _ssh_attempt in range(2):" in APP_SOURCE
    assert "if not gateway_ssh_ok and _ssh_attempt == 0:" in APP_SOURCE


def test_gateway_recreate_logs_device_epochs_and_pi_power_state():
    assert "device_epoch=${device_epoch}" in APP_SOURCE
    assert "container_epoch=${container_epoch}" in APP_SOURCE
    assert "get_throttled" in APP_SOURCE
    # Khi gateway khoẻ và được giữ nguyên thì vẫn phải in trạng thái nguồn Pi,
    # không bắt người dùng SSH thủ công mới thấy bit 0x10000/0x40000.
    healthy = APP_SOURCE.split(
        "giữ nguyên để tránh ngắt driver I2C'; ", 1
    )[1].split("fi; fi; ", 1)[0]
    assert "get_throttled" in healthy


def test_gateway_confirmation_log_does_not_claim_a_restart():
    assert "Đã xác nhận Pi gateway qua tunnel." in APP_SOURCE
    assert "đã được khởi động sau tunnel" not in APP_SOURCE


def test_dds_warning_says_probe_may_be_stale():
    assert "probe chưa thấy mẫu mới" in ROOT_APP_SOURCE
    assert "có thể do trễ tunnel/DDS" in ROOT_APP_SOURCE
    assert "Không tự restart dashboard" in ROOT_APP_SOURCE


def test_gateway_is_not_recreated_twice_in_one_launch():
    assert "gateway_recreated_this_run = False" in APP_SOURCE
    assert "not gateway_recreated_this_run" in APP_SOURCE


def test_imu_clock_warning_points_at_pi_time_sync():
    assert "timedatectl timesync-status --no-pager" in IMU_SOURCE


def test_run_robot_build_ignores_underlay_warning():
    assert "--allow-overriding mecanum_robot mecanum_ai" in RUN_ROBOT
