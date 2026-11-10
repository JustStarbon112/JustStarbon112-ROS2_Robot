import os
import shutil
from pathlib import Path

import pytest

from mecanum_robot.wsl_gamepad import (
    DEFAULT_UDP_PORT,
    SENDER_RELATIVE,
    find_sender_path,
    is_wsl,
    sender_command,
    sender_hosts,
    to_windows_path,
)


def test_is_wsl_detects_microsoft_kernel():
    assert is_wsl("6.18.33.2-microsoft-standard-WSL2") is True
    assert is_wsl("5.15.0-91-generic") is False


def test_default_port_is_shared_contract():
    assert DEFAULT_UDP_PORT == 9978


def test_find_sender_path_finds_repo_copy():
    root = Path(__file__).resolve().parents[3]
    found = find_sender_path(Path("/tmp/does-not-exist"), root)
    assert found is not None
    assert found.name == "joy_win_sender.py"
    assert str(SENDER_RELATIVE) in str(found)


def test_sender_command_joins_hosts_and_port():
    command = sender_command(
        "/mnt/c/python.exe", r"\\wsl.localhost\x.py", ["127.0.0.1", "192.168.1.105"]
    )
    assert command[0] == "/mnt/c/python.exe"
    assert command[1] == r"\\wsl.localhost\x.py"
    assert command[command.index("--host") + 1] == "127.0.0.1,192.168.1.105"
    assert command[command.index("--port") + 1] == str(DEFAULT_UDP_PORT)


def test_sender_command_defaults_to_loopback():
    command = sender_command("py.exe", r"\\wsl.localhost\x.py", [])
    assert command[command.index("--host") + 1] == "127.0.0.1"


def test_sender_hosts_contains_loopback():
    assert sender_hosts()[0] == "127.0.0.1"


def test_to_windows_path_translates_project(tmp_path):
    if shutil.which("wslpath") is None:
        pytest.skip("wslpath not available (not running under WSL)")
    probe = tmp_path / "probe.txt"
    probe.write_text("x")
    translated = to_windows_path(probe)
    assert translated
    assert translated.endswith("probe.txt")


def test_sender_relative_points_at_windows_helper():
    assert SENDER_RELATIVE == Path("tools") / "windows" / "joy_win_sender.py"
    assert os.sep in str(SENDER_RELATIVE)
