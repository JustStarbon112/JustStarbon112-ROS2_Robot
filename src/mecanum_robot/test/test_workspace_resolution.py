"""Repo root phải được tìm đúng cả khi module chạy từ bản cài trong install/.

Reproduce 2026-11-24: dashboard khởi động bằng ``ros2 run`` nên package app.py
nằm ở ``install/mecanum_robot/lib/python3.10/site-packages/mecanum_robot``;
``parents[3]`` khi đó là ``install/mecanum_robot/lib`` ⇒ mất profile FastDDS,
setup.sh và cấu hình RViz.
"""
from pathlib import Path

from mecanum_robot.dds_health import fastdds_profile_path, resolve_workspace

REPO = Path(__file__).resolve().parents[3]
SOURCE_APP = REPO / "src" / "mecanum_robot" / "mecanum_robot" / "app.py"


def _make_repo(root: Path) -> None:
    (root / "install").mkdir(parents=True, exist_ok=True)
    (root / "install" / "setup.bash").write_text("", encoding="utf-8")
    profile = root / "tools" / "fastdds" / "laptop.xml"
    profile.parent.mkdir(parents=True)
    profile.write_text("<dds/>", encoding="utf-8")


def test_source_layout_resolves_to_repo_root(monkeypatch):
    monkeypatch.delenv("MECANUM_WORKSPACE", raising=False)
    assert resolve_workspace(SOURCE_APP) == REPO
    assert fastdds_profile_path().is_file()
    assert fastdds_profile_path().name == "laptop.xml"


def test_installed_layout_resolves_to_repo_root(tmp_path, monkeypatch):
    root = tmp_path / "repo"
    _make_repo(root)
    installed = (
        root / "install" / "mecanum_robot" / "lib" / "python3.10"
        / "site-packages" / "mecanum_robot" / "app.py"
    )
    installed.parent.mkdir(parents=True)
    installed.write_text("", encoding="utf-8")

    monkeypatch.delenv("MECANUM_WORKSPACE", raising=False)
    # parents[3] của installed chính là .../lib — phải bỏ qua nó.
    assert installed.resolve().parents[3] == root / "install" / "mecanum_robot" / "lib"
    assert resolve_workspace(installed) == root


def test_workspace_override_wins(tmp_path, monkeypatch):
    custom = tmp_path / "custom_root"
    custom.mkdir()
    monkeypatch.setenv("MECANUM_WORKSPACE", str(custom))
    assert resolve_workspace(SOURCE_APP) == custom
