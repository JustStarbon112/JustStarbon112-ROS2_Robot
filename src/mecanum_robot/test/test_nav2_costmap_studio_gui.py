"""Nav2 Costmap Studio — GUI offscreen, Save-only, không đụng map gốc."""
from __future__ import annotations

import hashlib
import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import cv2
import numpy as np
import pytest
import yaml
from PyQt5.QtWidgets import QApplication, QPushButton

from mecanum_robot import nav2_virtual
from mecanum_robot.nav2_costmap_studio import main_window
from mecanum_robot.nav2_costmap_studio.profile import (
    DEFAULT_PRESET, apply_profile_to_nav2_params, nav2_param_template,
)


@pytest.fixture(scope="module")
def qt_app():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def tiny_map(tmp_path):
    gray = np.full((48, 48), 255, dtype=np.uint8)
    gray[14:34, 12:15] = 0
    image = tmp_path / "tiny.pgm"
    assert cv2.imwrite(str(image), gray)
    config = {
        "image": "tiny.pgm",
        "resolution": 0.05,
        "origin": [0.0, 0.0, 0.0],
        "negate": False,
        "free_thresh": 0.196,
        "occupied_thresh": 0.65,
    }
    yaml_path = tmp_path / "tiny.yaml"
    yaml_path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    return yaml_path


def _digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def test_gui_defaults_preview_polygon_and_save_new_files(qt_app, tiny_map, tmp_path, monkeypatch):
    studio_dir = tmp_path / "studio"
    monkeypatch.setattr(main_window, "STUDIO_DIR", studio_dir)
    monkeypatch.setattr(nav2_virtual, "save_local", lambda *args: (True, "stub: không gọi service"))

    source_digest = _digest(tiny_map)
    source_image_digest = _digest(tiny_map.with_suffix(".pgm"))
    window = main_window.MainWindow(str(tiny_map))
    try:
        assert window.preset_combo.currentText() == DEFAULT_PRESET
        assert window.profile.cost_scaling_factor == pytest.approx(3.0)
        assert window.view.interactive_goal is False
        assert window.runtime_check.isChecked() is False

        polygon_button = next(
            button for button in window.findChildren(QPushButton)
            if button.text() == "Vẽ polygon"
        )
        polygon_button.click()
        assert window.view.edit_tool == "virtual_polygon"

        window._on_virtual_shape({
            "kind": "polygon",
            "points": [(0.2, 0.2), (0.6, 0.2), (0.6, 0.6)],
            "closed": True,
            "cost": 254,
            "thickness_m": 0.0,
        })
        assert len(window.shapes) == 1
        assert window.view.virtual_shapes[0].cost == 254

        preview_button = next(
            button for button in window.findChildren(QPushButton)
            if button.text().startswith("XEM TRƯỚC")
        )
        preview_button.click()
        assert window.preview_dialog is not None
        window.preview_dialog.close()

        window.save_all()
        saved_yaml = next(studio_dir.rglob("*_studio.yaml"))
        saved_pgm = saved_yaml.with_suffix(".pgm")
        forms = next(studio_dir.rglob("*_virtual_forms.yaml"))
        profile_path = next(studio_dir.rglob("*_costmap_profile.yaml"))
        assert saved_pgm.is_file()
        assert "forms:" in forms.read_text(encoding="utf-8")
        assert "COST:254" in forms.read_text(encoding="utf-8")

        profile = main_window.read_profile(profile_path)
        assert profile.inflation_radius_m == pytest.approx(0.34)
        params, warnings = apply_profile_to_nav2_params(
            nav2_param_template(profile), profile_path)
        glob = params["global_costmap"]["global_costmap"]["ros__parameters"]
        assert glob["inflation_layer"]["cost_scaling_factor"] == pytest.approx(3.0)
        assert not any("không được phép" in item for item in warnings)

        assert _digest(tiny_map) == source_digest
        assert _digest(tiny_map.with_suffix(".pgm")) == source_image_digest
        assert "Không gọi reload_shapes" in window.save_log.toPlainText()
    finally:
        if window.preview_dialog is not None:
            window.preview_dialog.close()
        window.close()
