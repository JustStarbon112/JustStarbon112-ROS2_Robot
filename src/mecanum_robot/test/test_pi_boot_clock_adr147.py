"""ADR-147: phát hiện Pi vừa khởi động lại + chờ đồng hồ Pi đồng bộ; probe localization không tranh lifecycle manager."""
from pathlib import Path

from mecanum_robot.app import PI_BOOT_CLOCK_REMOTE, parse_pi_boot_clock

PKG = Path(__file__).resolve().parents[1] / "mecanum_robot"


def test_remote_command_is_read_only():
    for needle in ("/proc/uptime", "NTPSynchronized", "date +%s"):
        assert needle in PI_BOOT_CLOCK_REMOTE
    for forbidden in ("docker", "restart", "sudo", "reboot", "start_gateway"):
        assert forbidden not in PI_BOOT_CLOCK_REMOTE


def test_parse_recent_reboot_and_offset():
    out = "PI_UPTIME=180\nPI_THROTTLED=0x50000\nPI_WAIT_SYNC\nPI_SYNC=yes\nPI_EPOCH=1000.5\n"
    info = parse_pi_boot_clock(out, 1000.0)
    assert info["uptime_s"] == 180 and info["synced"] is True and info["waited"] is True
    assert info["throttled"] == "0x50000"
    assert abs(info["offset_s"] - 0.5) < 1e-6


def test_parse_unsynced_large_offset():
    info = parse_pi_boot_clock("PI_UPTIME=60\nPI_SYNC=no\nPI_EPOCH=910\n", 1000.0)
    assert info["synced"] is False and info["offset_s"] == -90.0


def test_parse_garbage_is_empty():
    assert parse_pi_boot_clock("", 0.0) == {}


def test_localization_probe_waits_for_lifecycle_manager():
    src = (PKG / "dashboard.py").read_text(encoding="utf-8")
    i = src.index('self._start_launch("localization", "localization.launch.py"')
    block = src[i:i + 1500]
    assert "20000," in block and "40000," in block
    assert "            5000,\n" not in block and "            15000," not in block
