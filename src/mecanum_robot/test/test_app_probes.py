"""Startup DDS probes in app.py must retry after a subprocess timeout.

Before 2026-11-14 a single ``subprocess.TimeoutExpired`` (raised while the
Pi's DDS participants re-register after the tunnel comes up) returned False
immediately, skipping the remaining attempts, so app.py restarted the healthy
Pi gateway on every launch.
"""

import json
import subprocess
from unittest import mock

import pytest

app = pytest.importorskip("mecanum_robot.app")

# Đúng định dạng thật của `ros2 topic echo --once --field data`: JSON rồi dòng "---" (thiếu dòng này từng che lỗi parse).
STATUS = json.dumps({
    "src": "pi_hardware_bridge",
    "esp32_connected": True, "esp32_age_s": 0.05,
    "stm32_connected": True, "stm32_age_s": 0.3,
}) + "\n---\n"


@pytest.fixture
def workspace(tmp_path):
    (tmp_path / "install").mkdir()
    (tmp_path / "install" / "setup.bash").write_text("", encoding="utf-8")
    return tmp_path


def _completed(stdout):
    return subprocess.CompletedProcess(args=[], returncode=0, stdout=stdout, stderr="")


def test_status_probe_retries_after_timeouts(workspace):
    effects = [subprocess.TimeoutExpired("ros2", 5.0)] * 2 + [_completed(STATUS)]
    with mock.patch.object(app.subprocess, "run", side_effect=effects) as run, \
            mock.patch.object(app.time, "sleep"):
        assert app.pi_hardware_status_visible(workspace, "10.200.0.1:11812") is True
    assert run.call_count == 3


def test_status_probe_gives_up_after_all_attempts_time_out(workspace):
    with mock.patch.object(app.subprocess, "run",
                           side_effect=subprocess.TimeoutExpired("ros2", 5.0)) as run, \
            mock.patch.object(app.time, "sleep"):
        assert app.pi_hardware_status_visible(workspace, "10.200.0.1:11812") is False
    assert run.call_count == 6


def test_stm32_subscriber_probe_retries_after_timeout(workspace):
    effects = [subprocess.TimeoutExpired("python3", 5.0), _completed("1\n")]
    with mock.patch.object(app.subprocess, "run", side_effect=effects), \
            mock.patch.object(app.time, "sleep"):
        assert app.pi_stm32_command_subscriber_visible(workspace, "10.200.0.1:11812") is True


def test_missing_ros2_binary_still_fails_fast(workspace):
    with mock.patch.object(app.subprocess, "run", side_effect=OSError("no bash")) as run:
        assert app.pi_hardware_status_visible(workspace, "10.200.0.1:11812") is False
    assert run.call_count == 1


def test_parse_status_probe_real_cli_output():
    assert app.parse_status_probe(STATUS)["src"] == "pi_hardware_bridge"
    assert app.parse_status_probe("WARNING: x\n" + STATUS)["stm32_age_s"] == 0.3
    assert app.parse_status_probe("---\n") is None
    assert app.parse_status_probe("{bad json\n---") is None


def test_status_probe_accepts_real_output_on_first_try(workspace):
    with mock.patch.object(app.subprocess, "run", return_value=_completed(STATUS)) as run, \
            mock.patch.object(app.time, "sleep"):
        assert app.pi_hardware_status_visible(workspace, "10.200.0.1:11812") is True
    assert run.call_count == 1


def test_stm32_subscriber_probe_counts_real_matches(workspace):
    """2026-11-19: probe dùng số subscriber ĐÃ KHỚP của một publisher thật (không publish), không dùng ``ros2 topic info``."""
    with mock.patch.object(app.subprocess, "run", return_value=_completed("0\n")):
        assert app.pi_stm32_command_subscriber_visible(workspace, "10.200.0.1:11812") is False
    with mock.patch.object(app.subprocess, "run", return_value=_completed("1\n")) as run:
        assert app.pi_stm32_command_subscriber_visible(workspace, "10.200.0.1:11812") is True
    cmd = run.call_args[0][0][-1]
    assert "get_subscription_count" in cmd and "topic info" not in cmd and "publish(" not in cmd
    assert "ROS_SUPER_CLIENT" not in run.call_args[1]["env"]
