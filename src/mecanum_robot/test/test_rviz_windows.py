"""The 3D robot window is optional.

app.py must open only two windows: the dashboard and the 2D map view.  The
3D robot view is opened and closed from a button in the dashboard, so the
operator decides when the extra RViz window (and its GPU cost) is needed.
"""

import re
from pathlib import Path

import pytest

PACKAGE_DIR = Path(__file__).resolve().parents[1]
LAUNCH_DIR = PACKAGE_DIR / "launch"


def _launch_text(name: str) -> str:
    return (LAUNCH_DIR / name).read_text(encoding="utf-8")


@pytest.mark.parametrize("name", ["desktop.launch.py", "laptop.launch.py"])
def test_bringup_does_not_start_the_3d_window_by_default(name):
    text = _launch_text(name)
    # The 3D window is included conditionally ...
    assert "rviz_3d.launch.py" in text
    assert 'DeclareLaunchArgument("rviz_3d", default_value="false"' in text
    # ... and the 3D RViz node itself is not declared inline any more.
    assert 'name="rviz_robot_3d"' not in text


def test_standalone_3d_launch_exists():
    text = _launch_text("rviz_3d.launch.py")
    assert 'name="rviz_robot_3d"' in text
    # Closing the window must stick, so no respawn here.
    assert "respawn=False" in text


def test_app2_still_opens_both_windows():
    app2 = (PACKAGE_DIR.parents[1] / "app2.py")
    if not app2.exists():                     # installed layout
        app2 = Path(__file__).resolve().parents[3] / "app2.py"
    if not app2.exists():
        pytest.skip("app2.py not available next to the package")
    text = app2.read_text(encoding="utf-8")
    assert "rviz_3d:=true" in text


def test_dashboard_has_a_toggle_for_the_3d_window():
    text = (PACKAGE_DIR / "mecanum_robot" / "dashboard.py").read_text(encoding="utf-8")
    assert "def toggle_rviz_3d" in text
    assert "rviz_3d_button" in text
    # The button opens the standalone 3D launch and closes the window again.
    assert 'rviz_3d.launch.py' in text
    assert re.search(r'_rviz_3d_pids', text)
