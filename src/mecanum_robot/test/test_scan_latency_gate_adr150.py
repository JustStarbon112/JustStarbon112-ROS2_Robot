"""ADR-150: scan bị tunnel giữ lại không được đưa vào /scan/local như scan mới."""
from pathlib import Path

from mecanum_robot.control_logic import ScanLatencyGate

ROOT = Path(__file__).resolve().parents[1]


def _feed(gate, t, latency):
    return gate.is_late(t, t - latency)


def test_constant_clock_offset_is_not_late():
    gate = ScanLatencyGate(0.35, 30.0)
    # Pi clock 5 s behind + 0.05 s transport: steady, never dropped.
    assert not any(_feed(gate, 100.0 + 0.1 * i, 5.05) for i in range(50))


def test_scan_delayed_one_second_is_dropped():
    gate = ScanLatencyGate(0.35, 30.0)
    for i in range(20):
        assert not _feed(gate, 100.0 + 0.1 * i, 0.05)
    assert _feed(gate, 102.1, 1.05)
    assert 0.95 <= gate.last_extra_s <= 1.05
    assert not _feed(gate, 102.2, 0.06)          # backlog cleared


def test_baseline_slides_out_after_window():
    gate = ScanLatencyGate(0.35, 5.0)
    _feed(gate, 100.0, 0.05)
    for i in range(1, 80):                       # latency now 0.25 s steadily
        _feed(gate, 100.0 + 0.1 * i, 0.25)
    assert abs(gate.baseline() - 0.25) < 1e-9


def test_sustained_offset_step_rebaselines_instead_of_blocking_forever():
    gate = ScanLatencyGate(0.35, 30.0, rebaseline_after_s=3.0)
    for i in range(20):
        _feed(gate, 100.0 + 0.1 * i, 0.05)
    late = [_feed(gate, 102.0 + 0.1 * i, 2.05) for i in range(40)]   # Pi clock stepped 2 s
    assert late[0] and not late[-1]
    assert gate.rebaselines == 1
    assert sum(late) <= 31


def test_zero_threshold_disables_gate():
    gate = ScanLatencyGate(0.0, 30.0)
    assert not _feed(gate, 100.0, 0.05)
    assert not _feed(gate, 100.1, 5.0)


def test_controller_drops_late_scans_before_local_publish_and_yaml_param():
    src = (ROOT / "mecanum_robot" / "laptop_controller.py").read_text(encoding="utf-8")
    gate = src.index("self.scan_latency_gate.is_late(")
    assert src.index("self.lidar_cm = laser_sector_clearances_cm(") < gate   # safety sectors still raw
    assert gate < src.index("scan_duration_s = laser_scan_duration_s(")        # before restamp/publish
    yaml_text = (ROOT / "config" / "robot.yaml").read_text(encoding="utf-8")
    assert "scan_max_extra_latency_s: 0.35" in yaml_text
