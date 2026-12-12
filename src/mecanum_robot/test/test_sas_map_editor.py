"""ADR-093/094: SAS Map Editor vendor đầy đủ + API Pre-Nav trên localhost."""
import base64
import hashlib
import json
import urllib.error
import urllib.request
from pathlib import Path
from urllib.parse import quote

from mecanum_robot import sas_map_editor


def test_vendored_editor_is_complete_and_matches_upstream_hashes():
    root = sas_map_editor.web_root()
    html = (root / "index.html").read_text(encoding="utf-8")
    lowered = html.lower()

    # Tất cả nhóm công cụ của upstream đều còn; integration không cắt bớt gì.
    for token in (
        'data-shape-kind="freepath"', 'data-shape-kind="line"',
        'data-shape-kind="polyline"', 'data-shape-kind="rect"',
        'data-shape-kind="rrect"', 'data-shape-kind="polygon"',
        'data-shape-kind="circle"', 'data-shape-kind="ellipse"',
        'data-shape-kind="arc"', 'data-shape-kind="bezier"',
        'target-keepout', 'btn-undo', 'btn-save-project', 'btn-load-project',
        'assets/sas-logo.png', '.sasmap.json',
    ):
        assert token in lowered, f"Thiếu công cụ upstream: {token}"

    # Không CDN/kịch bản từ mạng; đây là bản chạy offline.
    assert '<script src="http' not in lowered
    assert '<link rel="stylesheet" href="http' not in lowered
    assert 'cdn.' not in lowered

    # ADR-094: provenance upstream nằm riêng; SHA256SUMS hiện mô tả bản đã patch.
    upstream = (root / "SHA256SUMS.upstream").read_text(encoding="utf-8").splitlines()
    assert len(upstream) == 3
    for line in upstream:
        expected, name = line.split()
        actual = hashlib.sha256((root / name).read_bytes()).hexdigest()
        if name == "index.html":
            # upstream index đã được patch 3 hook nhỏ, xem PATCH_NOTES.md.
            assert actual != expected
            continue
        assert actual == expected, f"Hash không khớp upstream: {name}"

    patched = (root / "SHA256SUMS").read_text(encoding="utf-8").splitlines()
    for line in patched:
        expected, name = line.split()
        actual = hashlib.sha256((root / name).read_bytes()).hexdigest()
        assert actual == expected, f"Hash không khớp bản đã patch: {name}"
    assert 'href="pre_nav.css"' in html
    assert 'src="pre_nav.js"' in html


def test_server_serves_index_and_stops_cleanly():
    server = sas_map_editor.MapEditorServer(
        root=sas_map_editor.web_root(), host="127.0.0.1", ports=(0,)
    )
    url = server.start()
    try:
        assert server.running
        assert url.startswith("http://127.0.0.1:")
        with urllib.request.urlopen(url + "index.html", timeout=5.0) as response:
            body = response.read()
        assert body.startswith(b"<!DOCTYPE html>")
        assert response.headers["Cache-Control"] == "no-store"
        # start() lại không mở thêm server thứ hai.
        assert server.start() == url
    finally:
        server.stop()
    assert not server.running
    server.stop()  # idempotent, gọi lại lúc đóng app không lỗi


def test_localhost_json_api_validate_and_clean():
    server = sas_map_editor.MapEditorServer(
        root=sas_map_editor.web_root(), host="127.0.0.1", ports=(0,)
    )
    url = server.start()
    try:
        gray = bytes([255] * 400)  # 20x20, toàn trống
        payload = {
            "meta": {"resolution": 0.05, "origin": [0, 0, 0], "width": 20, "height": 20,
                     "occupied_thresh": 0.65, "free_thresh": 0.25, "negate": 0},
            "map_data_b64": base64.b64encode(gray).decode("ascii"),
            "virtual_shapes": [{
                "kind": "polygon", "points_world": [[1, 1], [2, 1], [2, 2]],
                "cost": 254, "filled": True, "enabled": True,
            }],
            "cost_profiles": {"virtual": {"cost_mode": "legacy"}},
        }
        def post(route, body):
            request = urllib.request.Request(
                url + route, data=json.dumps(body).encode("utf-8"),
                headers={"Content-Type": "application/json"}, method="POST",
            )
            with urllib.request.urlopen(request, timeout=5.0) as response:
                return response.status, json.loads(response.read())

        status, result = post("api/validate", payload)
        assert status == 200 and result["ok"] is True
        assert result["forms"][0].startswith("POLYGON((),")

        status, result = post("api/clean", {**payload, "op": "remove_specks"})
        assert status == 200 and result["ok"] is True
        assert result["accepted"] is True
        assert base64.b64decode(result["map_data_b64"]) == gray
    finally:
        server.stop()


def test_save_all_notifies_dashboard_callback_with_map_yaml(tmp_path, monkeypatch):
    maps = tmp_path / "maps"
    maps.mkdir()
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("MECANUM_SAS_MAPS_DIR", str(maps))
    meta = tmp_path / ".config" / "mecanum_robot" / "virtual_layer_meta.json"
    meta.parent.mkdir(parents=True, exist_ok=True)
    meta.write_text('{"map_yaml": "/old/map.yaml"}', encoding="utf-8")
    calls = []
    server = sas_map_editor.MapEditorServer(
        root=sas_map_editor.web_root(), host="127.0.0.1", ports=(0,),
        on_map_saved=calls.append,
    )
    url = server.start()
    try:
        gray = bytes([255] * 400)  # 20x20, toàn trống
        payload = {
            "name": "unit_save",
            "meta": {"resolution": 0.05, "origin": [0, 0, 0], "width": 20, "height": 20,
                     "occupied_thresh": 0.65, "free_thresh": 0.25, "negate": 0},
            "map_data_b64": base64.b64encode(gray).decode("ascii"),
            "virtual_shapes": [],
            "cost_profiles": {},
            "apply_to_amcl_nav2": True,
        }
        request = urllib.request.Request(
            url + "api/save-all", data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"}, method="POST",
        )
        with urllib.request.urlopen(request, timeout=5.0) as response:
            result = json.loads(response.read())
        assert result["ok"] is True
        assert result["dashboard_notified"] is True
        assert result["map_yaml"] == calls[0]
        assert Path(result["map_yaml"]).is_file()
        assert Path(result["map_yaml"]).parent.parent == maps
        assert Path(result["map_yaml"]).parent.name == "unit_save_edited"
        pointer = tmp_path / ".config" / "mecanum_robot" / "sas_last_saved.json"
        assert pointer.is_file()
        saved = json.loads(pointer.read_text(encoding="utf-8"))
        assert saved["map_yaml"] == result["map_yaml"]
        assert Path(saved["forms"]).name == "virtual_layer_forms.yaml"
        assert Path(saved["costmap_profile"]).name == "nav2_cost_profiles.yaml"
        assert json.loads(meta.read_text(encoding="utf-8"))["map_yaml"] == "/old/map.yaml"
    finally:
        server.stop()


def _write_map_yaml(path: Path, image: str, resolution: float = 0.05) -> None:
    path.write_text(
        "image: " + image + "\n"
        f"resolution: {resolution}\n"
        "origin: [0.0, 0.0, 0.0]\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.25\n",
        encoding="utf-8",
    )


def test_list_saved_maps_includes_slam_and_pre_nav_but_not_forms(tmp_path, monkeypatch):
    maps = tmp_path / "maps"
    maps.mkdir()
    _write_map_yaml(maps / "room.yaml", "room.pgm")
    (maps / "room.pgm").write_bytes(b"P5\n1 1\n255\n\xff")
    child = maps / "room_pre_nav_20261201_000000"
    child.mkdir()
    _write_map_yaml(child / "map.yaml", "map.pgm", 0.025)
    (child / "map.pgm").write_bytes(b"P5\n1 1\n255\n\x00")
    (maps / "room_virtual_forms.yaml").write_text("forms: []\n", encoding="utf-8")
    monkeypatch.setenv("MECANUM_SAS_MAPS_DIR", str(maps))

    entries = sas_map_editor.list_saved_maps()
    by_kind = {entry["kind"] for entry in entries}
    assert by_kind == {"slam", "pre_nav"}
    names = [entry["name"] for entry in entries]
    assert "room" in names
    assert child.name in names
    assert not any("virtual_forms" in name for name in names)

    pre_nav = next(entry for entry in entries if entry["kind"] == "pre_nav")
    assert pre_nav["yaml_href"].startswith("/api/map-file?path=")
    assert pre_nav["pgm_href"].startswith("/api/map-file?path=")
    assert sas_map_editor.editor_url("http://127.0.0.1:9/", pre_nav["path"]).startswith(
        "http://127.0.0.1:9/?load=%2F"
    )


def test_localhost_map_list_and_file_api_are_read_only_and_confined(tmp_path, monkeypatch):
    maps = tmp_path / "maps"
    maps.mkdir()
    _write_map_yaml(maps / "room.yaml", "room.pgm", 0.04)
    (maps / "room.pgm").write_bytes(b"P5\n1 1\n255\n\xff")
    child = maps / "room_pre_nav_20261201_000000"
    child.mkdir()
    _write_map_yaml(child / "map.yaml", "map.pgm")
    (child / "map.pgm").write_bytes(b"P5\n1 1\n255\n\x00")
    outside = tmp_path / "outside.yaml"
    _write_map_yaml(outside, "x.pgm")
    monkeypatch.setenv("MECANUM_SAS_MAPS_DIR", str(maps))

    server = sas_map_editor.MapEditorServer(
        root=sas_map_editor.web_root(), host="127.0.0.1", ports=(0,)
    )
    url = server.start()
    try:
        with urllib.request.urlopen(url + "api/maps", timeout=5.0) as response:
            payload = json.loads(response.read())
        assert payload["ok"] is True
        assert len(payload["maps"]) == 2
        assert response.headers["Cache-Control"] == "no-store"

        target = next(entry for entry in payload["maps"] if entry["kind"] == "pre_nav")
        with urllib.request.urlopen(url + target["yaml_href"].lstrip("/"), timeout=5.0) as response:
            text = response.read().decode("utf-8")
        assert "resolution: 0.05" in text
        assert response.headers["X-Content-Type-Options"] == "nosniff"

        with urllib.request.urlopen(url + target["pgm_href"].lstrip("/"), timeout=5.0) as response:
            assert response.read().startswith(b"P5")

        try:
            urllib.request.urlopen(
                url + "api/map-file?path=" + quote(str(outside), safe=""), timeout=5.0
            )
        except urllib.error.HTTPError as exc:
            assert exc.code == 400
        else:
            raise AssertionError("api/map-file phải từ chối path ngoài ~/maps")
    finally:
        server.stop()


def test_pre_nav_js_defaults_to_outside_clean_and_stable_save():
    root = sas_map_editor.web_root()
    js = (root / "pre_nav.js").read_text(encoding="utf-8")
    assert "LÀM SẠCH NGOÀI MAP" in js
    assert "outside_only" in js
    assert "LÀM SẠCH SÂU" in js
    assert "savedMapVersion" in js
    assert "target_map_yaml" in js
    assert "updateSaveButtonState" in js
    assert "map.yaml + map.pgm" in js


def test_pre_nav_js_has_map_picker_and_costmap_toggle():
    root = sas_map_editor.web_root()
    js = (root / "pre_nav.js").read_text(encoding="utf-8")
    for token in (
        "pn-map-select", "pn-map-refresh", "pn-map-open",
        "pn-costmap-toggle", "costmapVisible", "pn-save-reload",
        "/api/maps", "URLSearchParams", "handleFiles(",
        "pn-clean-run", "LÀM SẠCH NGOÀI MAP", "outside_only",
        "pn-clean-deep", "auto_pipeline",
        "pn-clean-undo", "pn-clean-view-before", "pn-clean-view-after", "pn-clean-view-diff",
        "saveAndSendToAmclNav2", "apply_to_amcl_nav2", "dashboard_notified",
        "pn-export-project", "Lưu & gửi AMCL/Nav2",
    ):
        assert token in js, f"Thiếu hook Phase 5 trong pre_nav.js: {token}"
    assert "cleanButtons" not in js
    assert "a.download" not in js


def test_open_in_browser_uses_webbrowser_on_native(monkeypatch):
    monkeypatch.setattr(sas_map_editor, "is_wsl", lambda: False)
    called = []
    monkeypatch.setattr(
        sas_map_editor.webbrowser, "open", lambda url, new: called.append((url, new)) or True
    )
    assert sas_map_editor.open_in_browser("http://127.0.0.1:8765/") is True
    assert called == [("http://127.0.0.1:8765/", 2)]


def test_adr139_map_list_groups_by_slam_map_and_skips_quarantine(tmp_path):
    """ADR-139: danh sách SAS nhóm theo map SLAM (SLAM gốc trước, bản đã sửa sau), bỏ thư mục quarantine_*."""
    from mecanum_robot.sas_map_editor import list_saved_maps, map_group
    pgm = b"P5\n4 4\n255\n" + bytes([254] * 16)

    def pair(folder: Path, stem: str):
        folder.mkdir(parents=True, exist_ok=True)
        (folder / f"{stem}.pgm").write_bytes(pgm)
        (folder / f"{stem}.yaml").write_text(
            f"image: {stem}.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")

    pair(tmp_path, "room_map")
    pair(tmp_path / "room_map_edited", "map")
    pair(tmp_path / "quarantine_20261206" / "room_map_pre_nav_20261204_161430", "map")
    entries = list_saved_maps(tmp_path)
    names = [(e["kind"], e["group"]) for e in entries]
    assert names == [("slam", "room_map"), ("pre_nav", "room_map")]
    assert map_group("room_map_pre_nav_20261204_161430") == "room_map" and map_group("room_map_edited") == "room_map"
