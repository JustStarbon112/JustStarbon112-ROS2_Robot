"""ADR-093: nhập map SAS xuất ra thành file MỚI trong ~/maps, không ghi đè."""
import hashlib

import pytest
import yaml

from mecanum_robot.sas_map_editor import import_edited_map, validate_edited_map


def _write_pgm(path, width=3, height=2, maxval=255):
    payload = bytes((0, 128, 255, 64, 32, 16)[: width * height])
    path.write_bytes(f"P5\n{width} {height}\n{maxval}\n".encode() + payload)


def _write_map(directory, stem="room_edited", *, image=None, keepout=False, **overrides):
    directory.mkdir(parents=True, exist_ok=True)
    image_name = image or f"{stem}.pgm"
    _write_pgm(directory / image_name)
    config = {
        "image": image_name,
        "mode": "trinary",
        "resolution": 0.05,
        "origin": [1.0, 2.0, 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25,
    }
    config.update(overrides)
    yaml_path = directory / f"{stem}.yaml"
    yaml_path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    if keepout:
        keepout_image = f"{stem}_keepout.pgm"
        _write_pgm(directory / keepout_image)
        (directory / f"{stem}_keepout.yaml").write_text(
            yaml.safe_dump({**config, "image": keepout_image}, sort_keys=False),
            encoding="utf-8",
        )
    return yaml_path


def test_validate_exported_pair_and_keepout(tmp_path):
    source = tmp_path / "downloads"
    yaml_path = _write_map(source, keepout=True)
    pair = validate_edited_map(yaml_path)
    assert pair.resolution == 0.05
    assert pair.origin == (1.0, 2.0, 0.0)
    assert pair.image_path == source / "room_edited.pgm"
    assert pair.keepout == (
        source / "room_edited_keepout.yaml", source / "room_edited_keepout.pgm"
    )


def test_import_creates_new_map_without_touching_source(tmp_path):
    source = tmp_path / "downloads"
    yaml_path = _write_map(source)
    before = {
        path.name: hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(source.iterdir())
    }
    maps_dir = tmp_path / "maps"
    maps_dir.mkdir()

    result = import_edited_map(yaml_path, maps_dir)
    assert result["name"] == "room_edited"
    assert (maps_dir / "room_edited.yaml").is_file()
    assert (maps_dir / "room_edited.pgm").is_file()
    written = yaml.safe_load((maps_dir / "room_edited.yaml").read_text(encoding="utf-8"))
    assert written["image"] == "room_edited.pgm"
    assert written["resolution"] == 0.05

    after = {
        path.name: hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(source.iterdir())
    }
    assert after == before

    # Lần nhập thứ hai không đè lên map đã có.
    second = import_edited_map(yaml_path, maps_dir)
    assert second["name"] == "room_edited_2"
    assert (maps_dir / "room_edited.pgm").read_bytes() == (maps_dir / "room_edited_2.pgm").read_bytes()


def test_import_copies_keepout_pair_alongside_map(tmp_path):
    source = tmp_path / "downloads"
    yaml_path = _write_map(source, keepout=True)
    maps_dir = tmp_path / "maps"
    maps_dir.mkdir()

    result = import_edited_map(yaml_path, maps_dir)
    assert result["keepout"]["yaml"].endswith("room_edited_keepout.yaml")
    assert (maps_dir / "room_edited_keepout.pgm").is_file()
    keepout_config = yaml.safe_load(
        (maps_dir / "room_edited_keepout.yaml").read_text(encoding="utf-8")
    )
    assert keepout_config["image"] == "room_edited_keepout.pgm"


@pytest.mark.parametrize(
    "mutate,message",
    [
        (lambda path: path.with_name(path.stem + ".pgm").unlink(), "Không tìm thấy file PGM"),
        (lambda path: path.write_text("image: /etc/passwd\nresolution: 0.05\norigin: [0,0,0]\n"), "không hợp lệ"),
        (lambda path: path.write_text("image: bad.pgm\nresolution: 0.001\norigin: [0,0,0]\n"), "quá nhỏ"),
        (lambda path: path.with_name(path.stem + ".pgm").write_bytes(b"P5\n2 2\n65535\n"), "8-bit"),
    ],
)
def test_rejects_bad_maps(tmp_path, mutate, message):
    source = tmp_path / "downloads"
    yaml_path = _write_map(source)
    mutate(yaml_path)
    with pytest.raises(ValueError, match=message):
        import_edited_map(yaml_path, tmp_path / "maps")


def test_import_same_directory_is_rejected(tmp_path):
    maps_dir = tmp_path / "maps"
    yaml_path = _write_map(maps_dir)
    with pytest.raises(ValueError, match="đã nằm trong"):
        import_edited_map(yaml_path, maps_dir)
