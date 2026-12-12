"""Regression checks for the motion-test tab and LabVIEW removal."""

from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
SRC = PKG / "mecanum_robot"


def test_labview_runtime_is_removed():
    dashboard = (SRC / "dashboard.py").read_text(encoding="utf-8")
    bridge = (SRC / "ros_bridge.py").read_text(encoding="utf-8")
    setup = (PKG / "setup.py").read_text(encoding="utf-8")
    launches = "\n".join(
        path.read_text(encoding="utf-8")
        for path in (PKG / "launch").glob("*.launch.py")
    )
    for text in (dashboard, bridge, setup, launches):
        assert "LabVIEW" not in text
        assert "labview" not in text
    assert not (SRC / "labview_tcp_sender.py").exists()
    assert not (SRC / "labview_delivery_bridge.py").exists()
    assert not (PKG.parents[1] / "pi" / "labview_telemetry_proxy.py").exists()


def test_motion_test_tab_has_required_sections_and_wiring():
    dashboard = (SRC / "dashboard.py").read_text(encoding="utf-8")
    for text in (
        'self.tabs.addTab(self.motion_test_tab, "Kiểm thử && Báo cáo")',
        "def build_motion_test",
        "self.motion_points_table",
        "self.motion_error_table",
        "self.motion_point_results",
        "self.motion_detail_table",
        "class MotionChart",
        "self.sync_motion_test_points(map_path, items)",
        "self._motion_on_nav_finished",
        "min_scan_range",
        "summarize_results",
    ):
        assert text in dashboard, text
    # The tab must not use AI scene/YOLO data for its measurements.
    start = dashboard.index("def build_motion_test")
    end = dashboard.index("def _refresh_motion_test_status", start)
    block = dashboard[start:end]
    for forbidden in ("self.ros.signals.scene", "signals.ai_", "send_ai_request"):
        assert forbidden not in block
