"""SAS Map Editor integration: local static server, browser opener and safe map import.

The editor is the upstream single-page app vendored under
``sas_map_editor_web/`` with three small integration hooks (ADR-094; see
``PATCH_NOTES.md``).  This module serves those static files on localhost,
exposes the internal JSON endpoints ``/api/clean``, ``/api/validate`` and
``/api/save-all``, and writes one stable ``map.yaml`` + ``map.pgm`` pair in
``~/maps`` (in place when the editor opened a working map, with a one-time
``.bak`` backup).

ADR-094 Phase 5 thêm hai route GET chỉ đọc: ``/api/maps`` liệt kê occupancy
map trong ``~/maps`` (kể cả thư mục ``*_pre_nav_*`` do Save All ghi), và
``/api/map-file`` trả nội dung YAML/PGM đó cho browser.  HTTP thread không gọi
ROS trực tiếp; ``/api/save-all`` chỉ phát callback sang dashboard Qt khi
payload yêu cầu ``apply_to_amcl_nav2`` (ADR-098).
"""

from __future__ import annotations

import functools
import http.server
import json
import logging
import os
import re
import shutil
import subprocess
import threading
import webbrowser
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Iterable, Mapping, Sequence
from urllib.parse import parse_qs, quote, urlparse

import yaml

LOG = logging.getLogger(__name__)

WEB_DIR_NAME = "sas_map_editor_web"
SHARE_DIR_NAME = "sas_map_editor"
DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 8765
PORT_CANDIDATES = tuple(range(DEFAULT_PORT, DEFAULT_PORT + 11))
MAX_MAP_PIXELS = 40_000_000
MIN_RESOLUTION_M = 0.01
VALID_MODES = ("trinary", "scale", "raw")


# ---------------------------------------------------------------------------
# Static web root / browser
# ---------------------------------------------------------------------------
def web_root() -> Path:
    """Find the vendored editor, preferring the source tree over installed share."""
    source = Path(__file__).resolve().parent / WEB_DIR_NAME
    if (source / "index.html").is_file():
        return source
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory("mecanum_robot")) / SHARE_DIR_NAME
    except Exception:  # PackageNotFoundError / ament not sourced yet
        share = Path()
    if (share / "index.html").is_file():
        return share
    raise FileNotFoundError(
        f"SAS Map Editor chưa được đóng gói: không tìm thấy index.html trong {source} hoặc {share}"
    )


def maps_root(root: str | Path | None = None) -> Path:
    """Thư mục map mà SAS được phép đọc (mặc định ``~/maps``).

    ``MECANUM_SAS_MAPS_DIR`` chỉ là công cụ để test hermetic; dashboard và
    runtime vẫn dùng ``~/maps`` như cũ.
    """
    if root is not None:
        return Path(root).expanduser().resolve()
    override = os.environ.get("MECANUM_SAS_MAPS_DIR")
    if override:
        return Path(override).expanduser().resolve()
    return (Path.home() / "maps").resolve()


def _inside(root: Path, candidate: Path) -> bool:
    try:
        return candidate.is_relative_to(root)
    except (AttributeError, TypeError):  # pragma: no cover - Python >=3.9
        return str(candidate).startswith(str(root) + os.sep)


def _map_entry(yaml_path: Path, name: str, kind: str, root: Path) -> dict | None:
    """Tạo một entry đọc-only cho browser; trả None nếu thiếu PGM đi kèm."""
    try:
        config = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
    except (OSError, UnicodeDecodeError, yaml.YAMLError):
        return None
    if not isinstance(config, dict):
        return None
    image = str(config.get("image") or "").strip()
    if not image:
        return None
    pgm = Path(image)
    pgm = (pgm if pgm.is_absolute() else yaml_path.parent / pgm).resolve()
    if pgm.suffix.lower() != ".pgm" or not pgm.is_file() or not _inside(root, pgm):
        return None
    if not _inside(root, yaml_path.resolve()):
        return None
    try:
        resolution = float(config.get("resolution") or 0.05)
        mtime = yaml_path.stat().st_mtime
    except (OSError, TypeError, ValueError):
        return None
    return {
        "name": name,
        "kind": kind,
        "path": str(yaml_path.resolve()),
        "yaml_path": str(yaml_path.resolve()),
        "pgm_path": str(pgm),
        "yaml_href": "/api/map-file?path=" + quote(str(yaml_path.resolve()), safe=""),
        "pgm_href": "/api/map-file?path=" + quote(str(pgm), safe=""),
        "resolution": resolution,
        "mtime": mtime,
    }


def list_saved_maps(root: str | Path | None = None) -> list[dict]:
    """Occupancy map trong ``~/maps``, gồm cả map Save All cấp con.

    Chỉ đọc YAML/PGM. Các file form/cost profile bị ``map_files`` loại; map
    dẫn xuất được gom theo base logic để không tràn danh sách như combo AMCL.
    """
    directory = maps_root(root)
    if not directory.is_dir():
        return []
    from .map_files import is_occupancy_map_yaml, list_logical_maps

    entries: list[dict] = []
    seen: set[str] = set()
    try:
        logical = list_logical_maps(directory)
    except (OSError, TypeError, ValueError, yaml.YAMLError):
        logical = []
    for item in logical:
        path = Path(str(item["path"])).resolve()
        entry = _map_entry(path, str(item["name"]), "slam", directory)
        if entry is not None:
            entry["group"] = path.stem                          # ADR-139: nhóm theo map SLAM
        if entry is not None and entry["path"] not in seen:
            seen.add(entry["path"])
            entries.append(entry)

    # Save All (ADR-094) ghi map.yaml/map.pgm vào thư mục MỚI cấp con.
    try:
        children = sorted(directory.iterdir(), key=lambda p: p.name.lower())
    except OSError:
        children = []
    for child in children:
        if not child.is_dir() or child.name.startswith("quarantine"):
            continue                                            # ADR-139: thư mục cất bản cũ không hiện
        candidate = child / "map.yaml"
        if not is_occupancy_map_yaml(candidate):
            continue
        entry = _map_entry(candidate.resolve(), child.name, "pre_nav", directory)
        if entry is not None:
            entry["group"] = map_group(child.name)
        if entry is not None and entry["path"] not in seen:
            seen.add(entry["path"])
            entries.append(entry)

    # ADR-139: nhóm theo map SLAM (nhóm có bản mới nhất lên trên); trong nhóm: SLAM gốc trước, rồi bản đã sửa mới nhất.
    newest: dict[str, float] = {}
    for e in entries:
        g = str(e.get("group") or e["name"])
        e["group"] = g
        newest[g] = max(newest.get(g, 0.0), float(e["mtime"]))
    entries.sort(key=lambda e: (-newest[e["group"]], e["group"].lower(), e["kind"] != "slam", -float(e["mtime"])))
    return entries


def map_group(folder_name: str) -> str:
    """Tên map SLAM gốc của một thư mục bản sửa: ``x_edited`` / ``x_pre_nav_YYYYMMDD_HHMMSS`` ⇒ ``x``."""
    return re.sub(r"_(edited|pre_nav_\d{8}_\d{6})$", "", str(folder_name))


def resolve_map_file(raw_path: str, root: str | Path | None = None) -> Path:
    """Chỉ cho phép đọc YAML/PGM nằm thật trong ``~/maps``."""
    if not raw_path:
        raise ValueError("Thiếu path")
    directory = maps_root(root)
    path = Path(raw_path).expanduser().resolve()
    if path.suffix.lower() not in (".yaml", ".yml", ".pgm"):
        raise ValueError("Chỉ đọc file .yaml/.yml/.pgm trong ~/maps")
    if not _inside(directory, path):
        raise ValueError("Đường dẫn nằm ngoài ~/maps")
    if not path.is_file():
        raise FileNotFoundError("Không tìm thấy file map")
    if path.stat().st_size > 64 * 1024 * 1024:
        raise ValueError("File map quá lớn")
    return path


def is_wsl() -> bool:
    try:
        if "microsoft" in Path("/proc/version").read_text(encoding="utf-8", errors="ignore").lower():
            return True
    except OSError:
        pass
    return bool(os.environ.get("WSL_DISTRO_NAME"))


def windows_downloads_dir() -> Path | None:
    """Best-effort path to the Windows user's Downloads folder from WSL2."""
    if not is_wsl():
        return None
    cmd = shutil.which("cmd.exe")
    wslpath = shutil.which("wslpath")
    if cmd and wslpath:
        try:
            profile = subprocess.run(
                [cmd, "/c", "echo", "%USERPROFILE%"],
                capture_output=True, text=True, timeout=5.0, check=False,
            ).stdout.strip()
            if profile:
                unix = subprocess.run(
                    [wslpath, "-u", profile],
                    capture_output=True, text=True, timeout=5.0, check=False,
                ).stdout.strip()
                candidate = Path(unix) / "Downloads" if unix else None
                if candidate is not None and candidate.is_dir():
                    return candidate
        except (OSError, subprocess.SubprocessError):
            pass
    for candidate in sorted(Path("/mnt/c/Users").glob("*/Downloads")):
        if candidate.is_dir():
            return candidate
    return None


def candidate_download_dirs() -> list[Path]:
    """Directories offered as the initial location of the import dialog."""
    result: list[Path] = []
    for candidate in (
        windows_downloads_dir(),
        Path(os.environ.get("XDG_DOWNLOAD_DIR", "") or Path.home() / "Downloads"),
        Path.home() / "Downloads",
        Path.home() / "maps",
    ):
        path = Path(candidate).expanduser()
        if path.is_dir() and path not in result:
            result.append(path)
    return result or [Path.home()]


def editor_url(base_url: str, map_path: str | Path | None = None) -> str:
    """URL mở SAS, kèm ``?load=`` nếu dashboard đã chọn sẵn map trong ~/maps."""
    if map_path is None:
        return base_url
    return base_url + "?load=" + quote(str(map_path), safe="")


def open_in_browser(url: str) -> bool:
    """Open *url* in the default browser; prefer the Windows browser on WSL2."""
    if is_wsl() and shutil.which("cmd.exe"):
        try:
            subprocess.Popen(
                [str(shutil.which("cmd.exe")), "/c", "start", "", url],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                close_fds=True,
            )
            return True
        except OSError as exc:
            LOG.debug("cmd.exe opener failed: %s", exc)
    try:
        if webbrowser.open(url, new=2):
            return True
    except Exception as exc:  # browser modules are allowed to raise odd errors
        LOG.debug("webbrowser opener failed: %s", exc)
    for name in ("xdg-open", "wslview", "sensible-browser"):
        opener = shutil.which(name)
        if not opener:
            continue
        try:
            subprocess.Popen(
                [opener, url], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                close_fds=True,
            )
            return True
        except OSError as exc:
            LOG.debug("%s opener failed: %s", name, exc)
    return False


class _QuietHandler(http.server.SimpleHTTPRequestHandler):
    """Static handler without access-log spam and with no-cache headers."""

    def log_message(self, fmt: str, *args) -> None:
        LOG.debug("sas-http %s", fmt % args)

    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        super().end_headers()


class _PreNavHandler(_QuietHandler):
    """Static handler + JSON API cho Pre-Navigation Map Editor (ADR-094).

    Chỉ bind trên 127.0.0.1. HTTP thread không gọi ROS hay gửi goal; nếu
    dashboard truyền ``on_map_saved`` thì handler chỉ phát một callback sang
    Qt main thread sau khi ``save_all`` ghi xong map.
    """

    MAX_REQUEST_BYTES = 64 * 1024 * 1024
    ROUTES = {
        "/api/clean": "clean",
        "/api/validate": "validate",
        "/api/save-all": "save_all",
    }

    def __init__(self, *args, on_map_saved: Callable[[str], None] | None = None, **kwargs) -> None:
        self._on_map_saved = on_map_saved
        super().__init__(*args, **kwargs)

    def _send_json(self, status: int, body: dict) -> None:
        payload = json.dumps(body, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self) -> None:  # noqa: N802 - stdlib API
        parsed = urlparse(self.path)
        if parsed.path == "/api/maps":
            try:
                maps = list_saved_maps()
                self._send_json(200, {"ok": True, "root": str(maps_root()), "maps": maps})
            except Exception as exc:  # noqa: BLE001 - never kill the localhost server
                LOG.exception("SAS map list failed")
                self._send_json(500, {"ok": False, "error": f"Lỗi nội bộ: {exc}"})
            return
        if parsed.path == "/api/cost-profile":
            # Thông số costmap đã lưu của map (cùng file Nav2 sẽ đọc khi bật) ⇒ SAS điền sẵn ô Costmap settings khi mở map.
            raw = (parse_qs(parsed.query).get("path") or [""])[0]
            try:
                path = resolve_map_file(raw)
                from .nav2_virtual import preferred_costmap_profile_path
                profile_path = preferred_costmap_profile_path(path)
                profile = (yaml.safe_load(profile_path.read_text(encoding="utf-8")) or {}) if profile_path.is_file() else {}
                if not isinstance(profile, dict):
                    profile = {}
            except (ValueError, TypeError, OSError, yaml.YAMLError) as exc:
                self._send_json(400, {"ok": False, "error": str(exc)})
                return
            self._send_json(200, {"ok": True, "found": bool(profile), "path": str(profile_path), "profile": profile})
            return
        if parsed.path == "/api/map-file":
            raw = (parse_qs(parsed.query).get("path") or [""])[0]
            try:
                path = resolve_map_file(raw)
                payload = path.read_bytes()
            except (ValueError, TypeError, OSError) as exc:
                self._send_json(400, {"ok": False, "error": str(exc)})
                return
            content_type = "application/yaml; charset=utf-8" if path.suffix.lower() in (".yaml", ".yml") else "image/x-portable-graymap"
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(payload)
            return
        return super().do_GET()

    def do_POST(self) -> None:  # noqa: N802 - stdlib API
        route = self.ROUTES.get(self.path.split("?", 1)[0])
        if route is None:
            self._send_json(404, {"ok": False, "error": "API không tồn tại"})
            return
        try:
            length = int(self.headers.get("Content-Length") or "0")
        except ValueError:
            self._send_json(400, {"ok": False, "error": "Content-Length không hợp lệ"})
            return
        if length <= 0 or length > self.MAX_REQUEST_BYTES:
            self._send_json(413, {"ok": False, "error": "Request quá lớn hoặc rỗng"})
            return
        try:
            payload = json.loads(self.rfile.read(length).decode("utf-8"))
            if not isinstance(payload, dict):
                raise ValueError("body phải là object JSON")
            from mecanum_robot import pre_nav_api
            fn = {
                "clean": pre_nav_api.apply_clean_operation,
                "validate": pre_nav_api.validate_request,
                "save_all": pre_nav_api.save_all,
            }[route]
            result = fn(payload)
            if route == "save_all":
                map_yaml = result.get("map_yaml") or str(Path(str(result.get("output_dir", ""))) / "map.yaml")
                result["map_yaml"] = map_yaml
                result["dashboard_notified"] = False
                # ADR-115: nhớ map vừa lưu cho lần mở editor sau, tách khỏi
                # virtual_layer_meta.json runtime (chỉ đổi khi nạp AMCL/Nav2).
                if result.get("ok"):
                    try:
                        from mecanum_robot import nav2_virtual
                        out = Path(str(result.get("output_dir", "")))
                        nav2_virtual.remember_last_saved_map(
                            map_yaml,
                            out / "virtual_layer_forms.yaml",
                            out / "nav2_cost_profiles.yaml",
                        )
                        result["last_saved_map_yaml"] = map_yaml
                        result["last_saved_pointer"] = str(nav2_virtual.sas_last_saved_path())
                    except Exception as exc:  # noqa: BLE001 - save must survive pointer errors
                        LOG.warning("SAS last-saved pointer failed: %s", exc)
                        result["last_saved_error"] = str(exc)
                wants_dashboard = bool(payload.get("apply_to_amcl_nav2"))
                if wants_dashboard and result.get("ok") and self._on_map_saved is not None:
                    if Path(map_yaml).is_file():
                        try:
                            self._on_map_saved(str(map_yaml))
                            result["dashboard_notified"] = True
                        except Exception as exc:  # noqa: BLE001 - save must survive UI callback errors
                            LOG.warning("SAS dashboard notification failed: %s", exc)
                            result["dashboard_notice_error"] = str(exc)
            self._send_json(200 if result.get("ok", True) else 422, result)
        except (ValueError, TypeError, KeyError, OSError) as exc:
            LOG.warning("SAS pre-nav API %s failed: %s", route, exc)
            self._send_json(400, {"ok": False, "error": str(exc)})
        except Exception as exc:  # noqa: BLE001 - never kill the localhost server
            LOG.exception("SAS pre-nav API %s crashed", route)
            self._send_json(500, {"ok": False, "error": f"Lỗi nội bộ: {exc}"})

    def do_OPTIONS(self) -> None:  # noqa: N802 - stdlib API
        self.send_response(204)
        self.send_header("Allow", "GET, POST, OPTIONS")
        self.end_headers()


class MapEditorServer:
    """Thread-backed localhost HTTP server for the vendored editor."""

    def __init__(
        self,
        root: str | Path | None = None,
        *,
        host: str | None = None,
        ports: Sequence[int] | None = None,
        on_map_saved: Callable[[str], None] | None = None,
    ) -> None:
        self.root = Path(root) if root is not None else web_root()
        self.host = str(host or os.environ.get("MECANUM_SAS_BIND") or DEFAULT_HOST)
        self.ports = tuple(ports) if ports is not None else PORT_CANDIDATES
        self.on_map_saved = on_map_saved
        self._httpd: http.server.ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None
        self._url = ""

    @property
    def running(self) -> bool:
        return self._httpd is not None and self._thread is not None and self._thread.is_alive()

    @property
    def url(self) -> str:
        return self._url

    def start(self) -> str:
        """Start (or reuse) the server and return its URL."""
        if self.running:
            return self._url
        if not (self.root / "index.html").is_file():
            raise FileNotFoundError(f"Không tìm thấy index.html trong {self.root}")

        handler = functools.partial(
            _PreNavHandler,
            directory=str(self.root),
            on_map_saved=self.on_map_saved,
        )
        last_error: OSError | None = None
        for port in (*self.ports, 0):
            try:
                httpd = http.server.ThreadingHTTPServer((self.host, int(port)), handler)
            except OSError as exc:
                last_error = exc
                continue
            break
        else:
            raise RuntimeError(f"Không mở được port localhost cho SAS Map Editor: {last_error}")

        httpd.daemon_threads = True
        self._httpd = httpd
        self._url = f"http://127.0.0.1:{httpd.server_address[1]}/"
        self._thread = threading.Thread(
            target=httpd.serve_forever,
            kwargs={"poll_interval": 0.2},
            name="sas-map-editor-http",
            daemon=True,
        )
        self._thread.start()
        return self._url

    def stop(self) -> None:
        """Stop the server; safe to call repeatedly and during app shutdown."""
        httpd, thread = self._httpd, self._thread
        if httpd is not None:
            try:
                httpd.shutdown()
            except Exception as exc:  # shutdown must never break closeEvent
                LOG.debug("sas-http shutdown failed: %s", exc)
            try:
                httpd.server_close()
            except Exception as exc:
                LOG.debug("sas-http close failed: %s", exc)
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)
        self._httpd = None
        self._thread = None
        self._url = ""


# ---------------------------------------------------------------------------
# Safe import of an exported map
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class EditedMapPair:
    yaml_path: Path
    image_path: Path
    config: dict
    resolution: float
    origin: tuple[float, float, float]
    keepout: tuple[Path, Path] | None = None


def _read_config(path: Path) -> dict:
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
        raise ValueError(f"Không đọc được YAML map: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError("YAML map phải là một dict")
    missing = [key for key in ("image", "resolution", "origin") if key not in data]
    if missing:
        raise ValueError("YAML map thiếu khóa: " + ", ".join(missing))
    return data


def _image_path(yaml_path: Path, raw: str) -> Path:
    name = str(raw).strip()
    if not name or "\\" in name or name.startswith("/") or ".." in Path(name).parts:
        raise ValueError(f"Tên ảnh trong YAML không hợp lệ: {raw!r}")
    candidate = (yaml_path.parent / name).resolve()
    try:
        candidate.relative_to(yaml_path.parent.resolve())
    except ValueError as exc:
        raise ValueError("Ảnh map phải nằm cùng thư mục với YAML") from exc
    return candidate


def _validate_pgm(path: Path) -> tuple[int, int]:
    if not path.is_file():
        raise ValueError(f"Không tìm thấy file PGM: {path}")
    try:
        with path.open("rb") as stream:
            magic = stream.readline().strip()
            if magic not in (b"P5", b"P2"):
                raise ValueError("PGM phải có header P5 hoặc P2")

            def next_token_line():
                while True:
                    line = stream.readline()
                    if not line:
                        raise ValueError("PGM bị cụt header")
                    line = line.strip()
                    if line and not line.startswith(b"#"):
                        return line

            size = next_token_line().split()
            if len(size) < 2:
                raise ValueError("Header PGM thiếu width/height")
            width, height = int(size[0]), int(size[1])
            maxval = int(next_token_line().split()[0])
    except (OSError, ValueError, IndexError) as exc:
        if isinstance(exc, ValueError):
            raise
        raise ValueError(f"Không đọc được header PGM: {exc}") from exc
    if width <= 0 or height <= 0 or width * height > MAX_MAP_PIXELS:
        raise ValueError(f"Kích thước map không hợp lệ/ quá lớn: {width}×{height}")
    if maxval != 255:
        raise ValueError(f"SAS Map Editor xuất PGM 8-bit; maxval={maxval}")
    return width, height


def _validate_numeric_config(config: Mapping) -> tuple[float, tuple[float, float, float], str]:
    try:
        resolution = float(config["resolution"])
    except (TypeError, ValueError) as exc:
        raise ValueError("resolution không phải số") from exc
    if resolution < MIN_RESOLUTION_M:
        raise ValueError(f"resolution {resolution} m/ô quá nhỏ (< {MIN_RESOLUTION_M})")

    origin = config.get("origin")
    if not isinstance(origin, (list, tuple)) or len(origin) != 3:
        raise ValueError("origin phải là list 3 số [x, y, yaw]")
    try:
        origin_tuple = tuple(float(value) for value in origin)
    except (TypeError, ValueError) as exc:
        raise ValueError("origin chứa giá trị không phải số") from exc

    mode = str(config.get("mode", "trinary"))
    if mode not in VALID_MODES:
        raise ValueError(f"mode '{mode}' không hợp lệ")

    try:
        negate = int(config.get("negate", 0))
        occupied = float(config.get("occupied_thresh", 0.65))
        free = float(config.get("free_thresh", 0.25))
    except (TypeError, ValueError) as exc:
        raise ValueError("negate/occupied_thresh/free_thresh không hợp lệ") from exc
    if negate not in (0, 1) or not 0.0 <= free < occupied <= 1.0:
        raise ValueError("negate hoặc ngưỡng occupied/free không hợp lệ")
    return resolution, origin_tuple, mode  # type: ignore[return-value]


def validate_edited_map(yaml_path: str | Path) -> EditedMapPair:
    """Validate an exported YAML/PGM pair without writing anything."""
    path = Path(yaml_path).expanduser().resolve()
    if not path.is_file():
        raise ValueError(f"Không tìm thấy YAML: {path}")
    config = _read_config(path)
    resolution, origin, _mode = _validate_numeric_config(config)
    image = _image_path(path, str(config["image"]))
    _validate_pgm(image)

    keepout: tuple[Path, Path] | None = None
    keepout_yaml = path.with_name(path.stem + "_keepout.yaml")
    keepout_pgm = path.with_name(path.stem + "_keepout.pgm")
    if keepout_yaml.is_file():
        keepout_config = _read_config(keepout_yaml)
        _validate_numeric_config(keepout_config)
        keepout_image = _image_path(keepout_yaml, str(keepout_config["image"]))
        _validate_pgm(keepout_image)
        keepout = (keepout_yaml, keepout_image)
    elif keepout_pgm.is_file():
        raise ValueError("Có file keep-out PGM nhưng thiếu YAML đi kèm")

    return EditedMapPair(
        yaml_path=path,
        image_path=image,
        config=config,
        resolution=resolution,
        origin=origin,
        keepout=keepout,
    )


def _safe_stem(name: str) -> str:
    stem = "".join(ch if ch.isalnum() or ch in ("_", "-") else "_" for ch in name).strip("_")
    return stem or "sas_edited_map"


def _free_stem(stem: str, directory: Path) -> str:
    candidate = stem
    index = 2
    while any(
        (directory / f"{candidate}{suffix}").exists()
        for suffix in (".yaml", ".pgm", "_keepout.yaml", "_keepout.pgm")
    ):
        candidate = f"{stem}_{index}"
        index += 1
    return candidate


def _atomic_copy(source: Path, target: Path) -> None:
    temporary = target.with_name(f".{target.name}.sas-tmp")
    shutil.copy2(source, temporary)
    with temporary.open("rb") as stream:
        os.fsync(stream.fileno())
    os.replace(temporary, target)


def _atomic_yaml(config: Mapping, target: Path) -> None:
    temporary = target.with_name(f".{target.name}.sas-tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(dict(config), stream, sort_keys=False, allow_unicode=True)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, target)


def import_edited_map(
    yaml_path: str | Path,
    maps_dir: str | Path | None = None,
    *,
    name: str | None = None,
) -> dict:
    """Copy an exported map into *maps_dir* as a NEW map; never overwrite.

    Returns a small dict describing the created YAML/PGM (and optional keep-out
    pair).  The original source files are only read.
    """
    pair = validate_edited_map(yaml_path)
    directory = Path(maps_dir).expanduser().resolve() if maps_dir is not None else (Path.home() / "maps").resolve()
    if pair.yaml_path.parent == directory:
        raise ValueError("Map này đã nằm trong ~/maps; không cần nhập lại")
    directory.mkdir(parents=True, exist_ok=True)

    stem = _free_stem(_safe_stem(name or pair.yaml_path.stem), directory)
    target_yaml = directory / f"{stem}.yaml"
    target_pgm = directory / f"{stem}.pgm"
    config = dict(pair.config)
    config["image"] = f"{stem}.pgm"

    created: list[Path] = []
    try:
        _atomic_copy(pair.image_path, target_pgm)
        created.append(target_pgm)
        _atomic_yaml(config, target_yaml)
        created.append(target_yaml)
        keepout_paths: dict[str, str] = {}
        if pair.keepout is not None:
            source_yaml, source_pgm = pair.keepout
            keepout_yaml = directory / f"{stem}_keepout.yaml"
            keepout_pgm = directory / f"{stem}_keepout.pgm"
            keepout_config = dict(_read_config(source_yaml))
            keepout_config["image"] = f"{stem}_keepout.pgm"
            _atomic_copy(source_pgm, keepout_pgm)
            created.append(keepout_pgm)
            _atomic_yaml(keepout_config, keepout_yaml)
            created.append(keepout_yaml)
            keepout_paths = {"yaml": str(keepout_yaml), "pgm": str(keepout_pgm)}
    except Exception:
        for path in reversed(created):
            try:
                path.unlink(missing_ok=True)
            except OSError:
                pass
        raise

    return {
        "name": stem,
        "yaml": str(target_yaml),
        "pgm": str(target_pgm),
        "keepout": keepout_paths,
        "resolution": pair.resolution,
        "origin": list(pair.origin),
    }
