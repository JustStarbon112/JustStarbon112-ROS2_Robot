"""FastDDS profile env phải luôn trỏ một file tồn tại (tránh XMLPARSER Error trong RViz)."""
from pathlib import Path

from mecanum_robot.dds_health import (
    dds_probe_env,
    fastdds_profile_path,
    sanitized_dds_env,
)

ENDPOINT = "10.200.0.1:11812"


def test_valid_profile_is_set_without_marker(tmp_path: Path):
    profile = fastdds_profile_path(tmp_path)
    profile.parent.mkdir(parents=True, exist_ok=True)
    profile.write_text("<dds/>", encoding="utf-8")

    env = sanitized_dds_env(
        ENDPOINT,
        {"FASTRTPS_DEFAULT_PROFILES_FILE": "/tmp/stale.xml"},
        tmp_path,
    )
    assert env["FASTRTPS_DEFAULT_PROFILES_FILE"] == str(profile)
    assert "MECANUM_DDS_PROFILE_MISSING" not in env
    assert env["ROS_SUPER_CLIENT"] == "TRUE"


def test_missing_profile_is_removed_instead_of_passed_to_rviz(tmp_path: Path):
    env = sanitized_dds_env(
        ENDPOINT,
        {"FASTRTPS_DEFAULT_PROFILES_FILE": "/tmp/does-not-exist.xml"},
        tmp_path,
    )
    assert "FASTRTPS_DEFAULT_PROFILES_FILE" not in env
    assert env["MECANUM_DDS_PROFILE_MISSING"].endswith("tools/fastdds/laptop.xml")


def test_generated_profile_adds_current_wsl_address(tmp_path: Path, monkeypatch):
    """ADR-117: lifecycle service Nav2 cần IP eth0/WSL trong whitelist DDS."""
    profile = fastdds_profile_path(tmp_path)
    profile.parent.mkdir(parents=True, exist_ok=True)
    profile.write_text(
        '<dds><profiles><transport_descriptors><transport_descriptor>'
        "<interfaceWhiteList><address>10.200.0.1</address>"
        "<address>127.0.0.1</address></interfaceWhiteList>"
        "</transport_descriptor></transport_descriptors></profiles></dds>",
        encoding="utf-8",
    )
    runtime = tmp_path / "runtime"
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(runtime))
    monkeypatch.setattr(
        "mecanum_robot.dds_health._local_ipv4_addresses",
        lambda: ["172.30.66.16"],
    )

    env = sanitized_dds_env(ENDPOINT, {}, tmp_path)
    generated = Path(env["FASTRTPS_DEFAULT_PROFILES_FILE"])
    assert generated == runtime / "mecanum_robot" / "fastdds" / "laptop.xml"
    text = generated.read_text(encoding="utf-8")
    assert "<address>172.30.66.16</address>" in text
    assert "<address>10.200.0.1</address>" in text
    assert "<address>127.0.0.1</address>" in text


def test_real_workspace_probe_env_uses_existing_profile():
    env = dds_probe_env(ENDPOINT)
    profile = Path(env["FASTRTPS_DEFAULT_PROFILES_FILE"])
    assert profile.is_file()
    assert profile.name == "laptop.xml"
