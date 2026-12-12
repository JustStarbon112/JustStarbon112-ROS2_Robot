"""Cầu nối tool chỉnh bản đồ → Nav2 virtual layer (Humble).

File form được xuất cạnh map (``<map>_virtual_forms.yaml``) và **cũng** copy
vào ``~/.config/mecanum_robot/virtual_layer_forms.yaml`` — đường dẫn ổn định
để launch/params trỏ tới, không phụ thuộc tên map.

Không tự bật plugin. **Lưu file** (``save_local``) và **áp dụng runtime**
(``apply_virtual_layer``) là hai việc riêng: Save không gọi service. Apply chỉ
gọi ``reload_shapes`` sau khi xác nhận service tồn tại; nếu Nav2 chưa chạy thì
báo rõ "chưa áp dụng runtime", không được hiểu là đã áp dụng.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import time
from pathlib import Path

STABLE_FORMS = Path.home() / ".config" / "mecanum_robot" / "virtual_layer_forms.yaml"
META_PATH = Path.home() / ".config" / "mecanum_robot" / "virtual_layer_meta.json"
# ADR-115: con trỏ "map SAS lưu gần nhất" tách khỏi META_PATH runtime.
SERVICES = (
    "/global_costmap/virtual_layer/reload_shapes",
    "/local_costmap/virtual_layer/reload_shapes",
)


def stable_forms_path() -> Path:
    return STABLE_FORMS


def sas_last_saved_path(path: str | Path | None = None) -> Path:
    """Đường dẫn con trỏ map SAS; đọc HOME/env lúc gọi để test hermetic."""
    if path:
        return Path(path).expanduser()
    env = os.environ.get("MECANUM_SAS_LAST_SAVED")
    if env:
        return Path(env).expanduser()
    return Path.home() / ".config" / "mecanum_robot" / "sas_last_saved.json"


def read_last_saved(path: str | Path | None = None) -> dict:
    """Đọc con trỏ map SAS đã lưu; lỗi/không có ⇒ dict rỗng."""
    try:
        data = json.loads(sas_last_saved_path(path).read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError, TypeError):
        return {}


def _atomic_write_json(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    try:
        os.chmod(temporary, 0o600)
    except OSError:
        pass
    os.replace(temporary, path)


def remember_last_saved_map(map_yaml: str | Path, forms_yaml: str | Path | None = None,
                            costmap_profile: str | Path | None = None,
                            path: str | Path | None = None) -> Path:
    """Ghi con trỏ map SAS lưu gần nhất, KHÔNG đổi metadata runtime.

    `virtual_layer_meta.json` chỉ được cập nhật khi người dùng thật sự nạp map
    vào AMCL/Nav2. Nhờ vậy Save ALL/Chỉ lưu không làm đổi runtime.
    """
    target = sas_last_saved_path(path)
    old = read_last_saved(target)
    meta = dict(old)
    meta.update({
        "map_yaml": str(Path(map_yaml).expanduser().resolve()),
        "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    })
    if forms_yaml is not None:
        meta["forms"] = str(Path(forms_yaml).expanduser().resolve())
    if costmap_profile is not None:
        meta["costmap_profile"] = str(Path(costmap_profile).expanduser().resolve())
    _atomic_write_json(target, meta)
    return target


def _read_meta() -> dict:
    try:
        return json.loads(META_PATH.read_text(encoding="utf-8")) or {}
    except (OSError, ValueError, TypeError):
        return {}


def publish_forms(
    path: str | Path, map_yaml: str | Path, costmap_profile: str | Path | None = None
) -> Path:
    """Copy form của map hiện tại sang đường dẫn ổn định + ghi metadata.

    Metadata là nguồn duy nhất để dashboard launch Nav2: nó phải nhớ cả
    ``costmap_profile`` vừa được ``LƯU`` để lần bật sau dùng đúng thông số.
    """
    source = Path(path).expanduser().resolve()
    if not source.is_file():
        raise FileNotFoundError(source)
    STABLE_FORMS.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, STABLE_FORMS)
    old = _read_meta()
    map_path = Path(map_yaml).expanduser().resolve()
    profile = costmap_profile or old.get("costmap_profile")
    if not profile:
        profile = map_path.with_name(f"{map_path.stem}_costmap_profile.yaml")
    meta = {
        "updated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "map_yaml": str(map_path),
        "forms": str(STABLE_FORMS),
        "costmap_profile": str(Path(profile).expanduser().resolve()),
    }
    META_PATH.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    return STABLE_FORMS


def remember_costmap_profile(map_yaml: str | Path, costmap_profile: str | Path) -> Path:
    """Cập nhật meta cho profile vừa LƯU, không đụng file hình học ảo.

    Dùng khi tool chỉnh bản đồ chỉ ghi map/profile (menu nâng cao) hoặc khi nút
    LƯU BẢN ĐỒ ghi lại profile sau cùng. Meta là nguồn dashboard đọc lúc
    launch Nav2, nên phải theo map/profile mới ngay cả khi forms không đổi.
    """
    STABLE_FORMS.parent.mkdir(parents=True, exist_ok=True)
    old = _read_meta()
    map_path = Path(map_yaml).expanduser().resolve()
    profile = Path(costmap_profile).expanduser().resolve()
    meta = {
        "updated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "map_yaml": str(map_path),
        "forms": str(old.get("forms") or STABLE_FORMS),
        "costmap_profile": str(profile),
    }
    META_PATH.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    return META_PATH


def preferred_costmap_profile_path(map_yaml: str | Path | None = None) -> Path:
    """Profile mà Nav2 phải dùng: sidecar của map hiện tại win meta cũ.

    Meta chỉ được tin khi nó trỏ cùng map (hoặc khi không có map được truyền
    vào). Điều này chặn lỗi app.py preview đúng map mới nhưng Nav2 vẫn đọc
    profile của map/phiên bản trước.
    """
    meta = _read_meta()
    candidate = meta.get("costmap_profile")
    meta_map = meta.get("map_yaml")
    raw = map_yaml or meta_map
    if raw:
        base = Path(raw).expanduser().resolve()
        sidecar = base.with_name(f"{base.stem}_costmap_profile.yaml").resolve()
        if sidecar.is_file():
            return sidecar
        # SAS lưu thông số costmap vào thư mục map (`<map>_edited/nav2_cost_profiles.yaml`), không theo tên `<stem>_costmap_profile`.
        # Trước đây bỏ sót ⇒ launch nhận file không tồn tại ⇒ Nav2 giữ 0.34/10 mặc định dù đã "Lưu & gửi".
        sas_profile = base.with_name("nav2_cost_profiles.yaml").resolve()
        if sas_profile.is_file():
            return sas_profile
        if candidate and Path(candidate).expanduser().is_file():
            if not map_yaml or not meta_map or Path(meta_map).expanduser().resolve() == base:
                return Path(candidate).expanduser().resolve()
        return sidecar
    if candidate and Path(candidate).expanduser().is_file():
        return Path(candidate).expanduser().resolve()
    return (STABLE_FORMS.parent / "virtual_layer_costmap_profile.yaml").resolve()


def _ros_env() -> dict[str, str]:
    env = os.environ.copy()
    # Dashboard/robot dùng Discovery Server; CLI cần SUPER_CLIENT (ADR-012).
    env.setdefault("ROS_SUPER_CLIENT", "TRUE")
    return env


def runtime_services(timeout_s: float = 4.0) -> list[str]:
    """Liệt kê service reload_shapes đang có; không gọi service, không đụng robot."""
    try:
        completed = subprocess.run(
            ["ros2", "service", "list", "--no-daemon"],  # ADR-152: daemon cũ không thấy server cục bộ
            capture_output=True, text=True, timeout=timeout_s, env=_ros_env(), check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return []
    listed = (completed.stdout or "").splitlines()
    return [name for name in SERVICES if name in listed]


def save_local(
    forms_path: str | Path,
    map_yaml: str | Path,
    costmap_profile: str | Path | None = None,
) -> tuple[bool, str]:
    """Ghi form + profile vào meta. KHÔNG gọi ROS service, không sửa nav2_params."""
    try:
        local = Path(forms_path).expanduser().resolve()
        stable = publish_forms(local, map_yaml, costmap_profile)
    except (OSError, ValueError) as exc:
        return False, f"Không ghi được file form: {exc}"
    return True, (
        f"Đã lưu cục bộ: {local}\n"
        f"Đã copy sang đường dẫn ổn định: {stable}\n"
        f"Profile Nav2 sẽ đọc: {preferred_costmap_profile_path(map_yaml)}\n"
        "Có hiệu lực khi bật lại AMCL/Nav2; không cần thao tác runtime."
    )


def reload_services(timeout_s: float = 4.0) -> tuple[bool, list[str]]:
    """Gọi reload_shapes cho global (và local nếu có). Trả (có_service_nào_chạy, log)."""
    logs: list[str] = []
    any_success = False
    for service in SERVICES:
        try:
            completed = subprocess.run(
                ["ros2", "service", "call", service, "std_srvs/srv/Trigger", "{}"],
                capture_output=True, text=True, timeout=timeout_s, env=_ros_env(), check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            logs.append(f"{service}: {exc}")
            continue
        output = (completed.stdout or "") + (completed.stderr or "")
        if completed.returncode == 0 and "success=True" in output:
            any_success = True
            logs.append(f"{service}: OK")
        else:
            logs.append(f"{service}: không phản hồi")
    return any_success, logs


def apply_virtual_layer(
    forms_path: str | Path, map_yaml: str | Path, *, timeout_s: float = 4.0
) -> tuple[bool, str]:
    """Xuất form ổn định và thử nạp vào Nav2 đang chạy."""
    try:
        stable = publish_forms(forms_path, map_yaml)
    except OSError as exc:
        return False, f"Không ghi được file form: {exc}"

    available = runtime_services(timeout_s)
    if not available:
        return False, (
            f"Đã lưu {stable}, NHƯNG chưa áp dụng lên Nav2 runtime: "
            "không thấy service reload_shapes.\n\n"
            "Nav2 có thể chưa chạy hoặc chưa bật virtual_layer:=true. "
            "Khởi động Nav2 với virtual_layer:=true rồi bấm 'Áp dụng cho Nav2' lại."
        )
    ok, logs = reload_services(timeout_s)
    if ok:
        return True, (
            f"Đã nạp hình học ảo vào Nav2 ({stable}).\n"
            "Global costmap đã reload; local layer mặc định TẮT."
        )
    return False, (
        f"Đã lưu {stable}, nhưng service virtual_layer không phản hồi "
        "(có thể vừa biến mất hoặc plugin chưa load xong).\n\n"
        "Chưa áp dụng lên runtime. Kiểm tra Nav2/log plugin rồi thử lại.\n\n"
        + "\n".join(logs)
    )


PLUGIN = "nav2_virtual_layer::VirtualLayer"


def forms_shape_count(path: str | Path | None = None) -> int:
    """Số hình trong file form ổn định (0 nếu không có / lỗi) — dùng để quyết định bật plugin khi khởi động Nav2."""
    target = Path(path) if path else STABLE_FORMS
    try:
        import yaml
        data = yaml.safe_load(target.read_text(encoding="utf-8")) or {}
    except (OSError, ValueError):
        return 0
    forms = data.get("forms") if isinstance(data, dict) else None
    if forms is None and isinstance(data, dict):
        for value in data.values():
            if isinstance(value, dict) and isinstance(value.get("forms"), list):
                forms = value["forms"]
                break
    return len(forms) if isinstance(forms, list) else 0


def add_virtual_layer(
    params: dict,
    forms_file: str | Path,
    local: bool = False,
    *,
    cost_mode: str = "legacy",
    virtual_inflation_radius: float = 0.0,
    virtual_cost_scaling_factor: float | None = None,
) -> dict:
    """ADR-051 + ADR-094: chèn plugin hình học ảo vào costmap.

    * ``legacy`` (mặc định): static → virtual → inflation — giữ đúng upstream.
    * ``independent`` (opt-in): static → inflation → virtual; plugin tự decay
      rồi ``max(current, cost)``. Không thêm InflationLayer thứ hai.

    Không sửa dict gốc và không đụng file YAML tĩnh.
    """
    import copy

    mode = str(cost_mode or "legacy").lower()
    if mode not in ("legacy", "independent"):
        mode = "legacy"
    radius = max(0.0, float(virtual_inflation_radius or 0.0))
    scaling = float(virtual_cost_scaling_factor) if virtual_cost_scaling_factor is not None else 10.0
    if mode == "legacy":
        radius = 0.0  # legacy để inflation layer lo phần phình — không double decay.
    out = copy.deepcopy(params)
    names = [("global_costmap", True)] + ([("local_costmap", False)] if local else [])
    for name, is_global in names:
        p = out.get(name, {}).get(name, {}).get("ros__parameters")
        if p is None:
            continue
        plugins = [x for x in p.get("plugins", []) if x != "virtual_layer"]
        if mode == "independent":
            # Sau inflation (có thể là inflation cuối cùng) ⇒ layer này là cuối.
            idx = len(plugins)
        elif is_global and "static_layer" in plugins:
            idx = plugins.index("static_layer") + 1
        elif "inflation_layer" in plugins:
            idx = plugins.index("inflation_layer")
        else:
            idx = len(plugins)
        plugins.insert(idx, "virtual_layer")
        p["plugins"] = plugins
        vcfg = {
            "plugin": PLUGIN,
            "enabled": True,
            "forms_file": str(forms_file),
            "map_frame": "map",
            "default_cost_level": 200,
            "line_thickness": 0.015,
            "enable_visualization": False,
            "enable_services": True,
            # ADR-094 — tham số mới, upstream mặc định legacy/radius=0.
            "cost_mode": mode,
            "virtual_inflation_radius": radius,
            "virtual_cost_scaling_factor": scaling,
        }
        p["virtual_layer"] = vcfg
    return out
