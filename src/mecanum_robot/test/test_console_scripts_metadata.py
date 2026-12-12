"""Guard: metadata console_scripts phải khớp setup.py và launch.

Regression cho lỗi 2026-11-23: egg-info cũ trong source tree thiếu
``costmap_visualizer`` / ``imu_timestamp_sync`` làm
wrapper easy-install ném ``StopIteration`` và launch respawn liên tục.
"""

import ast
import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
PKG = REPO / "src" / "mecanum_robot"
EGG_ENTRY_POINTS = PKG / "mecanum_robot.egg-info" / "entry_points.txt"


def _setup_console_scripts():
    tree = ast.parse((PKG / "setup.py").read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name):
            continue
        if node.func.id != "setup":
            continue
        for kw in node.keywords:
            if kw.arg != "entry_points" or not isinstance(kw.value, ast.Dict):
                continue
            for key, value in zip(kw.value.keys, kw.value.values):
                if not isinstance(key, ast.Constant) or key.value != "console_scripts":
                    continue
                if not isinstance(value, (ast.List, ast.Tuple)):
                    continue
                return {
                    item.value.split("=", 1)[0].strip()
                    for item in value.elts
                    if isinstance(item, ast.Constant) and "=" in item.value
                }
    raise AssertionError("setup.py không khai báo console_scripts")


def _egg_console_scripts():
    names = set()
    section = None
    for raw in EGG_ENTRY_POINTS.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("["):
            section = line
        elif section == "[console_scripts]" and "=" in line:
            names.add(line.split("=", 1)[0].strip())
    return names


def _launch_executables():
    pattern = re.compile(
        r'package\s*=\s*["\']mecanum_robot["\']\s*,\s*'
        r'executable\s*=\s*["\']([^"\']+)["\']',
        re.S,
    )
    names = set()
    for launch in (PKG / "launch").glob("*.launch.py"):
        names.update(pattern.findall(launch.read_text(encoding="utf-8")))
    return names


def test_egg_entry_points_match_setup():
    assert _egg_console_scripts() == _setup_console_scripts()


def test_launch_executables_are_declared_in_setup():
    missing = _launch_executables() - _setup_console_scripts()
    assert not missing, f"executable trong launch nhưng thiếu console_scripts: {sorted(missing)}"
