"""Ngữ cảnh bản đồ + costmap cho trợ lý AI (ADR-031) — thuần numpy, có test.

LLM không đọc nổi lưới costmap ⇒ code rút gọn thành vài câu: robot ở đâu trên bản đồ, cách từng điểm đến đã lưu bao xa và hướng nào,
Nav2 đang làm gì, và khoảng TRỐNG theo 8 hướng mecanum đo trên local costmap (ô chi phí ≥ 99 = thân robot sẽ chạm vật).
"""
from __future__ import annotations

import math
import time

import numpy as np

# (tên, góc so với thân robot) — +x trước, +y trái
DIRS8 = (("trước", 0.0), ("chéo trước-trái", 45.0), ("trái", 90.0), ("chéo sau-trái", 135.0),
         ("sau", 180.0), ("chéo sau-phải", -135.0), ("phải", -90.0), ("chéo trước-phải", -45.0))
LETHAL_LEVEL = 99            # OccupancyGrid của costmap: 99 = inscribed, 100 = lethal


def free_space_8dirs(levels, resolution: float, origin_xy: tuple, robot_xy_yaw: tuple, max_m: float = 3.0) -> dict:
    """Khoảng trống (m) theo 8 hướng tới ô ≥ 99; ra khỏi lưới ⇒ trả giá trị đã đi được (đánh dấu ≥)."""
    grid = np.asarray(levels, dtype=np.int16)
    h, w = grid.shape
    x0, y0, yaw = robot_xy_yaw
    step = max(resolution * 0.5, 0.01)
    out = {}
    for name, deg in DIRS8:
        a = yaw + math.radians(deg)
        ca, sa = math.cos(a), math.sin(a)
        d, hit = 0.0, False
        while d < max_m:
            d += step
            c = int((x0 + d * ca - origin_xy[0]) / resolution)
            r = int((y0 + d * sa - origin_xy[1]) / resolution)
            if not (0 <= c < w and 0 <= r < h):
                break
            if grid[r, c] >= LETHAL_LEVEL:
                hit = True
                break
        out[name] = (round(d, 2), hit)
    return out


BLOCKED_M = 0.35
NARROW_M = 0.60


def free_label(d: float, hit: bool) -> str:
    if hit and d < BLOCKED_M:
        return "BỊ CHẮN"
    if hit and d < NARROW_M:
        return "hẹp"
    return "trống"


def _bearing_text(dx: float, dy: float, yaw: float) -> str:
    rel = math.degrees(math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw)))
    if abs(rel) <= 20:
        return "phía trước"
    if abs(rel) >= 160:
        return "phía sau"
    return f"{'bên trái' if rel > 0 else 'bên phải'} {abs(rel):.0f}°"


def map_summary(pose_map: tuple | None, destinations: list, nav: dict | None, free: dict | None,
                plan_len_m: float | None = None) -> str:
    """Câu tóm tắt cho LLM. ``destinations``: [(nhãn, x, y)], ``nav``: route_status gần nhất, ``free``: kết quả free_space_8dirs."""
    parts = []
    if pose_map is None:
        parts.append("Bản đồ: chưa định vị (chưa bật AMCL/SLAM).")
    else:
        x, y, yaw = pose_map
        parts.append(f"Bản đồ: robot tại ({x:.2f}, {y:.2f}) m, hướng {math.degrees(yaw):.0f}°.")
        if destinations:
            near = sorted(((math.hypot(dx - x, dy - y), lab, dx, dy) for lab, dx, dy in destinations))[:6]
            parts.append("Điểm đến đã lưu: " + "; ".join(
                f"{lab} cách {d:.1f} m {_bearing_text(dx - x, dy - y, yaw)}" for d, lab, dx, dy in near) + ".")
    if nav and nav.get("status") in ("ACTIVE", "SENDING"):
        txt = f"Nav2: đang đi tới “{nav.get('goal_label', 'đích')}”"
        if plan_len_m:
            txt += f", đường còn khoảng {plan_len_m:.1f} m"
        parts.append(txt + ".")
    elif nav and nav.get("status"):
        parts.append(f"Nav2: {str(nav.get('status')).lower()}.")
    if free:
        # Gắn nhãn sẵn (đo 2026-11-18: chỉ đưa con số thì LLM nhỏ trả lời "trống" dù trước mặt chỉ còn 0.4 m).
        items = [f"{n}: {free_label(d, hit)} ({'≥' if not hit else ''}{d:.2f} m)" for n, (d, hit) in free.items()]
        blocked = [n for n, (d, hit) in free.items() if hit and d < BLOCKED_M]
        narrow = [n for n, (d, hit) in free.items() if hit and BLOCKED_M <= d < NARROW_M]
        parts.append("Khoảng trống quanh robot (costmap): " + "; ".join(items) + "."
                     + (f" BỊ CHẮN: {', '.join(blocked)}." if blocked else "")
                     + (f" HẸP (không nên đi xa): {', '.join(narrow)}." if narrow else ""))
    return " ".join(parts)


def path_length(points) -> float:
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    return float(np.sum(np.hypot(*np.diff(pts, axis=0).T))) if len(pts) > 1 else 0.0


# ---------------------------------------------------------------- khoảng trống LiDAR quanh thân xe (2026-11-19)
def _body_half() -> tuple:
    """ADR-044: nửa dài/rộng thân xe (+1 cm, giống footprint Nav2) từ thông số xe chung; lỗi ⇒ 0.19 × 0.14."""
    try:
        from mecanum_robot import vehicle_store
        d = vehicle_store.derived(vehicle_store.load())
        return round(d["half_length_m"], 4), round(d["half_width_m"], 4)
    except Exception:  # noqa: BLE001
        return 0.19, 0.14


HALF_LENGTH_M, HALF_WIDTH_M = _body_half()      # footprint Nav2 (mặc định ±0.19 × ±0.14 m)
CORRIDOR_MARGIN_M = 0.05


def lidar_clearance(points_base, max_m: float = 6.0) -> dict:
    """Điểm LiDAR (base_link, Nx2+) ⇒ khoảng trống (m) từ THÂN XE tới vật gần nhất trong hành lang rộng thân xe theo 4 hướng; None = trống."""
    pts = np.asarray(points_base, dtype=float)
    out = {"trước": None, "trái": None, "phải": None, "sau": None}
    if pts.size == 0:
        return out
    x, y = pts[:, 0], pts[:, 1]
    hw, hl = HALF_WIDTH_M + CORRIDOR_MARGIN_M, HALF_LENGTH_M + CORRIDOR_MARGIN_M
    sel = {"trước": (x > HALF_LENGTH_M) & (np.abs(y) <= hw), "sau": (x < -HALF_LENGTH_M) & (np.abs(y) <= hw),
           "trái": (y > HALF_WIDTH_M) & (np.abs(x) <= hl), "phải": (y < -HALF_WIDTH_M) & (np.abs(x) <= hl)}
    gap = {"trước": x - HALF_LENGTH_M, "sau": -x - HALF_LENGTH_M, "trái": y - HALF_WIDTH_M, "phải": -y - HALF_WIDTH_M}
    for k, m in sel.items():
        if m.any():
            g = float(np.min(gap[k][m]))
            out[k] = round(g, 2) if g <= max_m else None
    return out


def lidar_clearance_text(clear: dict) -> str:
    parts = [f"{k} {'trống (> 6 m hoặc ngoài tầm)' if v is None else f'{v:.2f} m'}" for k, v in clear.items()]
    return "LiDAR quanh xe (đo thật, khoảng cách từ thân xe tới vật gần nhất theo hành lang rộng bằng xe): " + ", ".join(parts) + "."


# ---------------------------------------------------------------- ADR-041: AI báo bằng lời khi Nav2 gặp vật cản / đổi đường
class NavEventMonitor:
    """Sự kiện Nav2 đáng nói (hàm thuần theo thời gian truyền vào; mỗi loại tối đa 1 câu / ``cooldown_s``)."""

    DETOUR_MIN_M = 0.5
    DETOUR_MIN_RATIO = 0.30
    AHEAD_MAX_M = 1.5
    AHEAD_HALF_WIDTH_M = 0.35

    def __init__(self, cooldown_s: float = 10.0):
        self.cooldown_s = cooldown_s
        self.last_said: dict = {}
        self.prev_plan: float | None = None

    def _ok(self, kind: str, now: float) -> bool:
        if now - self.last_said.get(kind, -1e9) < self.cooldown_s:
            return False
        self.last_said[kind] = now
        return True

    def plan(self, length: float | None, now: float) -> list:
        """Đường mới dài hơn đường trước ≥ 0.5 m và ≥ 30 % ⇒ vật cản mới chắn lối, planner vẽ đường vòng."""
        prev, self.prev_plan = self.prev_plan, length
        if prev is None or length is None or prev <= 0.05:
            return []
        extra = length - prev
        if extra >= self.DETOUR_MIN_M and extra >= self.DETOUR_MIN_RATIO * prev and self._ok("detour", now):
            return [("detour", f"Có vật cản mới chắn đường, mình đổi sang đường vòng dài thêm khoảng {extra:.1f} mét.")]
        return []

    def reset_plan(self) -> None:
        self.prev_plan = None

    def path_status(self, status: dict | None, now: float) -> list:
        """ADR-048: bộ lọc đối chiếu bản đồ báo lộ trình bị vật MỚI chặn (đã xác nhận bằng LiDAR/camera)."""
        if status and status.get("has_plan") and status.get("localized_ok") is False:
            # ADR-050: scan không khớp map ⇒ không kết luận vật mới; báo định vị lệch.
            if not self._ok("localization_off", now):
                return []
            return [("localization_off", f"LiDAR chỉ khớp {int(100 * float(status.get('map_match', 0)))} % với bản đồ — định vị đang lệch, "
                                         "mình không kết luận vật cản mới. Hãy đặt lại 2D Pose Estimate nếu robot đi sai.")]
        if not status or status.get("clear", True) or not status.get("has_plan"):
            return []
        if not self._ok("path_blocked", now):
            return []
        src = " và ".join(status.get("sources") or []) or "cảm biến"
        return [("path_blocked", f"{src[0].upper() + src[1:]} xác nhận có vật cản mới (không có trong bản đồ) trên lộ trình, cách khoảng "
                                 f"{status.get('blocked_at_m', 0):.1f} mét — mình đổi đường.")]

    def scene(self, scene: dict | None, now: float) -> list:
        out = []
        if not scene:
            return out
        if scene.get("person_near") and self._ok("person", now):
            out.append(("person", "Camera thấy có người phía trước, mình đi chậm lại."))
        ahead = [o for o in scene.get("objects") or []
                 if o.get("label") != "person" and o.get("certain", True) and o.get("x_m") is not None
                 and o.get("y_m") is not None and 0.0 < o["x_m"] <= self.AHEAD_MAX_M and abs(o["y_m"]) <= self.AHEAD_HALF_WIDTH_M]
        if ahead:
            o = min(ahead, key=lambda k: k["x_m"])
            if self._ok("ahead", now):
                d = o.get("distance_m") or o["x_m"]
                out.append(("ahead", f"Camera thấy {o.get('label_vi') or o.get('label')} trên lối đi, cách khoảng {d:.1f} mét, "
                                     "mình tránh vật này."))
        return out


# ---------------------------------------------------------------- Hợp nhất LiDAR + camera (+ costmap Nav2) theo hướng (2026-11-19)
def depth_front_clearance(points_base, half_width_m: float = HALF_WIDTH_M + CORRIDOR_MARGIN_M,
                          z_min: float = 0.08, z_max: float = 0.60) -> float | None:
    """Đám mây depth camera (base_link N×3) ⇒ khe từ mũi xe tới điểm gần nhất trong hành lang rộng thân xe; None = không có điểm."""
    pts = np.asarray(points_base, dtype=float).reshape((-1, 3))
    if pts.size == 0:
        return None
    m = (pts[:, 0] > HALF_LENGTH_M) & (np.abs(pts[:, 1]) <= half_width_m) & (pts[:, 2] >= z_min) & (pts[:, 2] <= z_max)
    return round(float(np.min(pts[m, 0]) - HALF_LENGTH_M), 2) if m.any() else None


CORNERS = (("trước-trái", 1, 1), ("trước-phải", 1, -1), ("sau-trái", -1, 1), ("sau-phải", -1, -1))


def lidar_corners(points_base, max_m: float = 3.0) -> dict:
    """4 góc chéo (camera không nhìn tới ⇒ chỉ LiDAR 360°): khoảng cách từ GÓC thân xe tới điểm LiDAR gần nhất nằm chéo ngoài góc đó."""
    pts = np.asarray(points_base, dtype=float)
    out = {name: None for name, _, _ in CORNERS}
    if pts.size == 0:
        return out
    x, y = pts[:, 0], pts[:, 1]
    for name, sx, sy in CORNERS:
        m = (sx * x > HALF_LENGTH_M) & (sy * y > HALF_WIDTH_M)
        if m.any():
            d = float(np.min(np.hypot(sx * x[m] - HALF_LENGTH_M, sy * y[m] - HALF_WIDTH_M)))
            out[name] = round(d, 2) if d <= max_m else None
    return out


def _level(d: float | None) -> str:
    if d is None:
        return "TRỐNG"
    return "BỊ CHẮN" if d < BLOCKED_M else ("HẸP" if d < NARROW_M else "có vật")


def fuse_obstacles(lidar_clear: dict, depth_front: float | None = None, cam_view: dict | None = None,
                   yolo_ahead: list | None = None, costmap_free: dict | None = None, agree_m: float = 0.25,
                   corners: dict | None = None) -> str:
    """Câu cho LLM: mỗi hướng một dòng (PHÍA TRƯỚC đầu tiên) — khoảng cách, mức, NGUỒN xác nhận.

    PHÍA TRƯỚC: LiDAR hành lang + LiDAR trong khung camera + depth 3D + tên vật YOLO. Hai nguồn lệch ≤ ``agree_m`` ⇒ CHẮC CHẮN.
    Các hướng khác: camera không nhìn tới ⇒ "chỉ LiDAR (ngoài tầm camera)". Có costmap Nav2 ⇒ thêm số costmap (như RViz).
    """
    lines = []
    lid = lidar_clear.get("trước")
    cam = None
    if cam_view and cam_view.get("count"):
        cam = cam_view["nearest"]["d"]
    sources = []
    if lid is not None:
        sources.append(("LiDAR", lid))
    if depth_front is not None:
        sources.append(("camera depth", depth_front))
    elif cam is not None and lid is None:
        sources.append(("LiDAR trong khung camera", cam))
    if sources:
        d = min(v for _, v in sources)
        names = [n for n, v in sources if v - d <= agree_m]
        if len(names) >= 2:
            how = "CHẮC CHẮN (" + " + ".join(names) + " cùng thấy)"
        elif names[0] == "camera depth":
            how = "chỉ camera thấy (vật thấp/nhỏ dưới mặt quét LiDAR) — cần thận trọng"
        else:
            how = "LiDAR thấy" + (", camera chưa xác nhận" if depth_front is None else f", camera thấy xa hơn ({depth_front:.2f} m)")
        text = f"PHÍA TRƯỚC: {_level(d)} — vật gần nhất cách mũi xe {d:.2f} m, {how}"
    else:
        text = "PHÍA TRƯỚC: TRỐNG — LiDAR và camera không thấy vật trong hành lang rộng bằng xe"
    if yolo_ahead:
        text += "; camera nhận ra: " + ", ".join(yolo_ahead)
    if cam is not None:
        text += f"; trong khung camera vật gần nhất {cam:.2f} m"
    lines.append(text + ".")
    for k, name in (("trái", "BÊN TRÁI"), ("phải", "BÊN PHẢI"), ("sau", "PHÍA SAU")):
        v = lidar_clear.get(k)
        lines.append(f"{name}: {_level(v)}" + (f" — cách thân xe {v:.2f} m (LiDAR)." if v is not None
                                                 else " — LiDAR không thấy vật trong hành lang rộng bằng xe."))
    for k, v in (corners or {}).items():
        lines.append(f"GÓC {k.upper()}: {_level(v)}" + (f" — cách góc xe {v:.2f} m (LiDAR)." if v is not None
                                                          else " — LiDAR không thấy vật trong 3 m."))
    if costmap_free:
        items = [f"{n} {free_label(d, hit)} {d:.2f} m" for n, (d, hit) in costmap_free.items()]
        lines.append("Costmap Nav2 quanh robot (như RViz, gộp LiDAR + camera): " + "; ".join(items) + ".")
    return ("Vật cản quanh robot — camera CHỈ nhìn phía trước (xác nhận cùng LiDAR); mọi hướng và góc còn lại theo LiDAR 360°:\n"
            + "\n".join(lines))


# ---------------------------------------------------------------- ADR-042: vị trí realtime + vị trí ban đầu
def _yaw_deg(yaw: float) -> int:
    return int(round(math.degrees(yaw)))


def start_pose_text(start: dict | None, pose_map: tuple | None, odom_now: tuple | None = None,
                    odom_start: tuple | None = None) -> str:
    """Câu cho LLM về vị trí ban đầu (2D Pose Estimate / lần đặt gần nhất) và quãng cách tới hiện tại."""
    parts = []
    if start:
        when = time.strftime("%H:%M %d/%m", time.localtime(float(start.get("time", 0)))) if start.get("time") else "?"
        parts.append(f"Vị trí ban đầu trên bản đồ ({start.get('source', '2D Pose Estimate')}, lúc {when}): "
                     f"({float(start['x']):.2f}, {float(start['y']):.2f}) m, hướng {_yaw_deg(float(start['yaw']))}°.")
        if pose_map is not None:
            dx, dy = pose_map[0] - float(start["x"]), pose_map[1] - float(start["y"])
            d = math.hypot(dx, dy)
            parts.append("Hiện robot vẫn ở đúng vị trí ban đầu." if d < 0.05 else
                         f"Hiện cách vị trí ban đầu {d:.2f} m ({_bearing_text(-dx, -dy, pose_map[2])} so với hướng robot đang quay).")
    else:
        parts.append("Vị trí ban đầu: chưa đặt (chưa có 2D Pose Estimate cho bản đồ này).")
    if pose_map is None and odom_now is not None and odom_start is not None:
        parts.append(f"Chưa định vị trên bản đồ; theo odometry robot đã dời {math.hypot(odom_now[0] - odom_start[0], odom_now[1] - odom_start[1]):.2f} m "
                     "so với lúc mở app.")
    return " ".join(parts)


def freshness_header(now_wall: float, ages: dict) -> str:
    """Dòng đầu dữ liệu: giờ đo + tuổi từng nguồn (None ⇒ không có)."""
    items = [f"{k} {'không có' if v is None else f'{v:.1f} s trước'}" for k, v in ages.items()]
    return f"Thời điểm đo {time.strftime('%H:%M:%S', time.localtime(now_wall))} (dữ liệu realtime: " + ", ".join(items) + ")."
