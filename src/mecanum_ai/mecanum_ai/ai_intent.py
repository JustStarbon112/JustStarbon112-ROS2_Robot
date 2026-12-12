"""Trợ lý AI (ADR-030) — phần TẤT ĐỊNH: đọc JSON của LLM, đổi đơn vị, kẹp giới hạn, 8 hướng mecanum, kiểm lối đi.

LLM (Qwen2.5:0.5B) chỉ nói Ý ĐỊNH và con số nguyên văn người dùng nói ("50 cm"); đo 2026-11-18: để LLM tự đổi đơn vị thì
"50 cm" ⇒ 50 m. Mọi quyết định an toàn (dừng khi lối đi bị chắn, có người phía trước) nằm ở đây — không phụ thuộc LLM.
Thuần Python/numpy, không ROS ⇒ test được.
"""
from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field

import numpy as np

from .search_targets import resolve_target, supported_targets

INTENTS = ("move", "turn", "goto", "stop", "answer", "look", "search")
# Hướng trong base_link: x tiến, y sang trái (ROS). Mecanum đi được cả 8 hướng không cần quay.
DIRECTIONS = {
    "forward": (1.0, 0.0), "backward": (-1.0, 0.0), "left": (0.0, 1.0), "right": (0.0, -1.0),
    "forward_left": (1.0, 1.0), "forward_right": (1.0, -1.0),
    "backward_left": (-1.0, 1.0), "backward_right": (-1.0, -1.0),
}
TURN_SIGN = {"left": 1.0, "right": -1.0}            # ROS: +wz ngược chiều kim đồng hồ = quay trái
UNIT_TO_M = {"m": 1.0, "met": 1.0, "mét": 1.0, "cm": 0.01, "phan": 0.01, "phân": 0.01, "mm": 0.001}
UNIT_DEG = {"deg", "do", "độ", "degree", "degrees"}

# ADR-037: KHÔNG giới hạn quãng đường ở chế độ AI tự do (trước: 1 m, rồi 3 m — ADR-035). LiDAR kiểm 10 lần/s, gặp vật cản thì dừng.
UNTIL_BLOCKED = math.inf  # không nói quãng ("tiến lên", "đi tới khi gặp vật cản") ⇒ đi tới khi LiDAR thấy vật cản
UNITLESS_METRE_MAX = 10.0  # số không đơn vị ≤ 10 ⇒ mét ("tiến 2"), lớn hơn ⇒ cm ("tiến 50")
MAX_RUN_S = 600.0          # an toàn: một lệnh AI chạy tối đa 10 phút
MAX_TURN_DEG = 180.0
DEFAULT_TURN_DEG = 90.0


ROBOT_NAME = "Robot Mecanum"
ROBOT_IDENTITY = (
    "Bạn là Robot Mecanum — CHÍNH con robot mecanum 4 bánh này (không phải trợ lý bên ngoài). Bạn nói ở ngôi thứ nhất, xưng "
    "'mình', gọi người dùng là 'bạn'. Các linh kiện là BỘ PHẬN của bạn, không phải bạn: 4 bánh mecanum (đi ngang/chéo được), "
    "LiDAR SLAMTEC C1M1, camera Icon Q20, IMU ICM-20948, ESP32 (encoder, siêu âm, dừng khẩn cục bộ) + STM32 (PID 4 động cơ), "
    "Raspberry Pi 4 (chỉ là cổng kết nối, không chạy AI). Bộ não của bạn chạy trên laptop RTX 4050: ROS 2 Humble, SLAM Toolbox, "
    "AMCL, Nav2 MPPI, nhận diện vật YOLO11n (ONNX, GPU), độ sâu Depth Anything V2 Small, nghe bằng PhoWhisper-small, đọc bằng "
    "TTS local, suy nghĩ bằng mô hình ngôn ngữ Qwen2.5 0.5B qua Ollama. Ví dụ đúng: hỏi 'Pi làm gì?' ⇒ 'Raspberry Pi 4 của mình "
    "là cổng kết nối…'; SAI: 'Mình là Raspberry Pi'. Bạn luôn là Robot Mecanum."
)

_PART = r"(Raspberry\s*Pi(?:\s*4)?|Pi\s*4|ESP32|STM32|LiDAR(?:\s+SLAMTEC)?(?:\s+C1M?1?)?|camera(?:\s+Icon\s+Q20)?|IMU(?:\s+ICM-20948)?|laptop)"
_SELF_AS_PART = re.compile(rf"(^|[.!?]\s+)(?:Mình|Tôi|mình|tôi)\s+là\s+{_PART}\s*,?\s*(?:và\s+)?(?:mình|tôi)?\s*", re.I)


def fix_self_reference(say: str) -> str:
    """Model nhỏ hay nói 'Mình là ESP32, mình xử lý…' ⇒ 'ESP32 của mình xử lý…' (robot là Robot Mecanum, linh kiện là bộ phận)."""
    return _SELF_AS_PART.sub(lambda m: f"{m.group(1)}{m.group(2)} của mình ", str(say or "")).replace("  ", " ").strip()


def system_prompt(stations: list[str]) -> str:
    names = ", ".join(stations) if stations else "(chưa có điểm đến đã lưu)"
    return (
        f"{ROBOT_IDENTITY} Bạn KHÔNG điều khiển motor trực tiếp; bạn chỉ nêu ý định, "
        "bộ điều khiển của chính bạn sẽ kiểm tra an toàn rồi thực hiện. Trả về MỘT đối tượng JSON, không giải thích ngoài JSON. Lược đồ: "
        '{"intent": "move|turn|goto|stop|answer|look", '
        '"direction": "forward|backward|left|right|forward_left|forward_right|backward_left|backward_right|none", '
        '"value": con số đúng như người dùng nói (không đổi đơn vị), "unit": "m|cm|mm|deg|none", '
        '"station": tên điểm đến hoặc "", "say": câu trả lời ngắn bằng tiếng Việt}. '
        "move = tịnh tiến, KHÔNG giới hạn quãng đường; người dùng không nói quãng ('tiến lên', 'đi thẳng tới khi gặp vật cản') "
        "thì để value = 0 và unit = none: bạn sẽ đi tới khi LiDAR thấy vật cản thì tự dừng (mecanum đi ngang/chéo được: 'sang trái' là move left, 'chéo lên bên phải' là move forward_right, "
        "KHÔNG phải quay). turn = quay tại chỗ (direction left/right). 'phân' nghĩa là cm. "
        "goto = đi tới điểm đến đã lưu bằng Nav2. stop = dừng. look = cần nhìn ảnh camera (chỉ khi KHÔNG có ảnh kèm; có ảnh kèm thì trả lời luôn bằng answer dựa trên ảnh). "
        "answer = chỉ trả lời. Dùng phần 'Cảnh' (camera + LiDAR) để trả lời câu hỏi về phía trước, phần 'Bản đồ' và "
        "'Khoảng trống quanh robot (costmap)' để trả lời nên đi đường nào, chỗ nào trống, điểm đến ở đâu. "
        "Câu hỏi về dự án/cấu tạo/phần mềm của bạn: trả lời bằng phần 'Tài liệu dự án' nếu có, không bịa. "
        "Câu 'say' NGẮN, tối đa 2 câu, xưng 'mình'. "
        "CHỈ trả lời đúng câu hỏi hiện tại; KHÔNG tự thêm cảnh báo vật cản/khoảng cách/vị trí/an toàn nếu người dùng không hỏi. "
        "Không tự chào khi AI vừa bật. "
        f"Điểm đến đã lưu: {names}."
    )


def parse_llm_json(text: str) -> dict:
    """JSON đầu tiên trong câu trả lời (LLM đôi khi thêm chữ hoặc ```json)."""
    text = str(text or "").strip()
    try:
        out = json.loads(text)
        return out if isinstance(out, dict) else {}
    except json.JSONDecodeError:
        m = re.search(r"\{.*\}", text, re.S)
        if m:
            try:
                out = json.loads(m.group(0))
                return out if isinstance(out, dict) else {}
            except json.JSONDecodeError:
                pass
    return {}


def _number(value) -> float | None:
    if isinstance(value, (int, float)) and math.isfinite(value):
        return float(value)
    m = re.search(r"-?\d+(?:[.,]\d+)?", str(value or ""))
    return float(m.group(0).replace(",", ".")) if m else None


@dataclass
class Intent:
    kind: str                         # move | turn | goto | stop | answer | look | invalid
    say: str = ""
    direction: str = "none"
    distance_m: float = 0.0
    angle_deg: float = 0.0
    station: str = ""
    target: str = ""                  # tên thân thiện của vật cần tìm
    target_label: str = ""            # nhãn model, vd. sports_ball
    notes: list = field(default_factory=list)

    @property
    def unit_vector(self) -> tuple[float, float]:
        vx, vy = DIRECTIONS.get(self.direction, (0.0, 0.0))
        n = math.hypot(vx, vy)
        return (vx / n, vy / n) if n else (0.0, 0.0)


def _match_station(name: str, stations: list[str]) -> str:
    """Khớp tên điểm đến không phân biệt hoa thường/dấu cách ('trạm sạc' ↔ 'Sạc', 'station a' ↔ 'Station A')."""
    def norm(s):
        s = str(s).lower().replace("trạm", "").replace("station", "").replace("điểm", "")
        return re.sub(r"\s+", "", s)
    want = norm(name)
    for s in stations:
        if want and norm(s) == want:          # khớp CHÍNH XÁC (chuỗi con từng khớp "bếp" với "Station B")
            return s
    return ""


def validate(raw: dict, stations: list[str]) -> Intent:
    """Ý định đã kiểm: đơn vị đổi bằng code, quãng KHÔNG giới hạn (ADR-037), quay ≤ 180°, hướng hợp lệ, điểm đến phải có thật."""
    kind = str(raw.get("intent", "")).strip().lower()
    say = fix_self_reference(str(raw.get("say", "") or "").strip())
    if kind not in INTENTS:
        return Intent("invalid", say or "Mình chưa hiểu yêu cầu, bạn nói lại giúp mình nhé.")
    direction = str(raw.get("direction", "none") or "none").strip().lower().replace("-", "_").replace(" ", "_")
    unit = str(raw.get("unit", "none") or "none").strip().lower()
    value = _number(raw.get("value"))
    it = Intent(kind, say, direction)
    if kind == "move":
        if direction not in DIRECTIONS:
            return Intent("invalid", "Bạn muốn đi hướng nào (tiến, lùi, trái, phải hay chéo)?")
        if value is None or value <= 0:
            dist = UNTIL_BLOCKED
            it.notes.append("đi tới khi LiDAR thấy vật cản")
        elif unit in UNIT_TO_M:
            dist = value * UNIT_TO_M[unit]
        elif unit in ("none", ""):
            dist = value if value <= UNITLESS_METRE_MAX else value * 0.01
            it.notes.append("không có đơn vị")
        else:
            return Intent("invalid", f"Đơn vị '{unit}' không dùng cho di chuyển.")
        it.distance_m = dist
    elif kind == "turn":
        if direction not in TURN_SIGN:
            return Intent("invalid", "Quay trái hay quay phải?")
        deg = DEFAULT_TURN_DEG if value is None or value <= 0 else value
        if unit not in UNIT_DEG and unit not in ("none", ""):
            return Intent("invalid", f"Đơn vị '{unit}' không dùng cho quay.")
        it.angle_deg = min(deg, MAX_TURN_DEG)
    elif kind == "goto":
        match = _match_station(str(raw.get("station") or raw.get("value") or ""), stations)
        if not match:
            names = ", ".join(stations) or "chưa có"
            return Intent("invalid", f"Không có điểm đến đó. Điểm đến đã lưu: {names}.")
        it.station = match
    elif kind == "search":
        res = resolve_target(str(raw.get("target") or raw.get("value") or ""))
        if res is None:
            names = ", ".join(supported_targets(15)) or "chưa có"
            return Intent("invalid", f"Model hiện tại chưa nhận diện được vật đó. Mình tìm được: {names}.")
        it.target_label, it.target = res
    return it


# ---------------------------------------------------------------- an toàn tất định
ROBOT_HALF_LENGTH_M = 0.19     # footprint ADR-025 (thân + 1 cm)
ROBOT_HALF_WIDTH_M = 0.14
SIDE_MARGIN_M = 0.03           # = MPPI collision_margin_distance (ADR-025)


def path_clearance(points_base: np.ndarray, direction_xy: tuple[float, float]) -> float:
    """Khoảng trống (m) phía trước thân robot dọc ``direction_xy`` trong hành lang rộng bằng thân + lề.

    Điểm LiDAR đổi sang hệ trục quay theo hướng đi; vật nằm trong hành lang (|ngang| ≤ nửa bề rộng hiệu dụng) và phía trước
    ⇒ khoảng cách từ mép thân tới vật. Không có vật ⇒ inf.
    """
    pts = np.asarray(points_base, dtype=float).reshape(-1, 2)
    ux, uy = direction_xy
    n = math.hypot(ux, uy)
    if pts.size == 0 or n == 0:
        return math.inf
    ux, uy = ux / n, uy / n
    along = pts[:, 0] * ux + pts[:, 1] * uy
    across = -pts[:, 0] * uy + pts[:, 1] * ux
    # nửa kích thước thân theo hướng đi / ngang (đi chéo ⇒ dùng đường chéo nửa thân cho chắc)
    half_along = abs(ux) * ROBOT_HALF_LENGTH_M + abs(uy) * ROBOT_HALF_WIDTH_M
    half_across = abs(uy) * ROBOT_HALF_LENGTH_M + abs(ux) * ROBOT_HALF_WIDTH_M + SIDE_MARGIN_M
    ahead = (along > half_along * 0.5) & (np.abs(across) <= half_across)
    if not ahead.any():
        return math.inf
    return float(max(0.0, along[ahead].min() - half_along))


def turn_clearance(points_base: np.ndarray) -> float:
    """Khoảng trống quanh robot khi quay tại chỗ: vật gần nhất ngoài bán kính quét của thân."""
    pts = np.asarray(points_base, dtype=float).reshape(-1, 2)
    if pts.size == 0:
        return math.inf
    sweep = math.hypot(ROBOT_HALF_LENGTH_M, ROBOT_HALF_WIDTH_M)
    return float(max(0.0, np.hypot(pts[:, 0], pts[:, 1]).min() - sweep))


def camera_front_clearance(camera_objects, half_angle_deg: float = 28.0,
                           exclude_label: str = "") -> float:
    """Khoảng trống phía trước từ YOLO 3D (base_link), đã trừ nửa chiều dài thân.

    Chỉ dùng vật ``certain`` có distance + bearing. Vật mục tiêu đang tìm được
    loại khỏi cổng chặn để robot không tự coi "quả bóng cần tìm" là vật cản.
    """
    best = math.inf
    for obj in camera_objects or []:
        if not isinstance(obj, dict) or not obj.get("certain", True):
            continue
        if exclude_label and str(obj.get("label", "")) == exclude_label:
            continue
        d, bearing = obj.get("distance_m"), obj.get("bearing_deg")
        if d is None or bearing is None:
            continue
        try:
            d, bearing = float(d), abs(float(bearing))
        except (TypeError, ValueError):
            continue
        if bearing <= half_angle_deg:
            best = min(best, max(0.0, d - ROBOT_HALF_LENGTH_M))
    return best


STOP_CLEARANCE_M = 0.30        # còn ít hơn ⇒ lối đi bị chắn ⇒ dừng khẩn (ở 0.12 m/s)
STOP_MARGIN_S = 1.0            # ADR-035: đi nhanh hơn 0.12 m/s ⇒ khoảng dừng thêm 1.0 s × phần tốc độ vượt
SLOW_SPEED_MPS = 0.12


def stop_clearance_for(speed_mps: float | None) -> float:
    """Khoảng trống tối thiểu phía trước theo tốc độ: 0.30 m ở 0.12 m/s, 0.43 m ở 0.25 m/s (tối đa slider)."""
    if speed_mps is None:
        return STOP_CLEARANCE_M
    return STOP_CLEARANCE_M + STOP_MARGIN_S * max(0.0, float(speed_mps) - SLOW_SPEED_MPS)


def slider_speed(slider_pwm: int, max_wheel_mps: float) -> float:
    """Tốc độ bánh ứng với thanh kéo PWM — cùng cách tính với tay cầm đẩy hết cần (dashboard ``_set_gamepad_enabled``).

    ADR-039: thang 100–200 — 100 ≈ 30 rpm (½ tốc độ tối đa), 200 ≈ 60 rpm (tối đa)."""
    pwm = max(100, min(200, int(slider_pwm)))
    return float(max_wheel_mps) * pwm / 200.0


def twist_for(intent: "Intent", slider_pwm: int, max_wheel_mps: float, half_span_m: float) -> tuple[float, float, float]:
    """(vx, vy, wz) cho chuyển động AI theo thanh kéo PWM (ADR-035).

    Tịnh tiến: chuẩn hoá theo |ux| + |uy| để bánh quay nhanh nhất đúng bằng tốc độ slider (đi chéo không vượt phong bì MANUAL).
    Quay: wz = tốc độ slider / nửa tổng cơ sở bánh (giống tay cầm).
    """
    v = slider_speed(slider_pwm, max_wheel_mps)
    if intent.kind == "move":
        ux, uy = DIRECTIONS.get(intent.direction, (0.0, 0.0))
        n = abs(ux) + abs(uy)
        return ((v * ux / n, v * uy / n, 0.0) if n else (0.0, 0.0, 0.0))
    if intent.kind == "turn":
        return (0.0, 0.0, TURN_SIGN.get(intent.direction, 0.0) * v / max(1e-6, float(half_span_m)))
    return (0.0, 0.0, 0.0)
TURN_STOP_CLEARANCE_M = 0.05


def motion_blocked(intent: Intent, points_base: np.ndarray, person_near: bool,
                   speed_mps: float | None = None, depth_front: float | None = None,
                   camera_objects=None, exclude_label: str = "") -> str:
    """Lý do KHÔNG được chạy, "" nếu an toàn.

    ADR-136: phía trước lấy min(LiDAR 360, depth camera, YOLO 3D). Camera bổ
    sung vật thấp/nhỏ dưới mặt quét LiDAR; LiDAR vẫn là nguồn 360°.
    """
    if intent.kind == "move":
        ux, _uy = intent.unit_vector
        if person_near and ux > 0.3:
            return "có người ở gần phía trước"
        c_lidar = path_clearance(points_base, intent.unit_vector)
        c_depth = float(depth_front) if depth_front is not None and math.isfinite(float(depth_front)) else math.inf
        c_cam = camera_front_clearance(camera_objects, exclude_label=exclude_label) if ux > 0.3 else math.inf
        c = min(c_lidar, c_depth, c_cam)
        if c < stop_clearance_for(speed_mps):
            if c_depth <= c_lidar and c_depth <= c_cam:
                src = "camera depth"
            elif c_cam < c_lidar:
                src = "camera/YOLO 3D"
            else:
                src = "LiDAR"
            return f"lối đi bị chắn (vật cách thân robot {c * 100:.0f} cm; {src})"
    elif intent.kind == "turn":
        c = turn_clearance(points_base)
        if c < TURN_STOP_CLEARANCE_M:
            return f"không đủ chỗ quay (vật cách {c * 100:.0f} cm)"
    return ""


def scene_context(scene: dict | None, age_s: float | None) -> str:
    """Tóm tắt /scene cho LLM (cũ hơn 3 s ⇒ báo không có)."""
    if not scene or age_s is None or age_s > 3.0:
        return "Cảnh: chưa có dữ liệu camera mới (nhận diện vật thể tắt hoặc camera chưa chạy)."
    q = scene.get("image_quality", "tốt")
    summary = str(scene.get("summary", ""))
    if not scene.get("objects") and (scene.get("lidar") or {}).get("count"):
        # YOLO không gọi được tên ≠ phía trước trống: LiDAR vẫn thấy vật ⇒ đừng để model nói "không có vật cản".
        raw = scene.get("raw_detections")
        if raw == 0:
            summary = "YOLO không phát hiện vật nào trong khung, nhưng LiDAR có thấy vật — xem số LiDAR."
        elif raw is not None and int(raw) > 0:
            summary = "YOLO có detection nhưng chưa xác nhận được vật (bị lọc/khung xác nhận), LiDAR có thấy vật — xem số LiDAR."
        else:
            summary = "YOLO chưa xác nhận được vật nào (có thể bị lọc/khung xác nhận), nhưng LiDAR có thấy vật — xem số LiDAR."
    text = f"Cảnh (camera + LiDAR, chất lượng ảnh: {q}): {summary}"
    if scene.get("lidar_summary"):           # 2026-11-19: khoảng cách LiDAR thật trong khung camera (có cả khi YOLO không thấy vật)
        text += f" {scene['lidar_summary']}"
    return text


def scene_status_context(status: dict | None, age_s: float | None = None, max_age_s: float = 5.0) -> str:
    """Trạng thái YOLO/camera cho LLM — phân biệt 'không thấy vật' với 'có detection nhưng bị lọc'.

    Chỉ trả chuỗi khi status còn mới; không suy đoán nếu node chưa chạy.
    """
    if not isinstance(status, dict) or (age_s is not None and age_s > max_age_s):
        return ""
    if status.get("error"):
        return f"Camera/YOLO: lỗi — {str(status['error'])[:160]}."
    parts = []
    raw = status.get("raw_detections")
    objs = status.get("objects")
    pre = status.get("prefilter_detections")
    confirmed = status.get("confirmed_detections")
    if raw is not None:
        parts.append(f"{int(raw)} detection thô")
    if pre is not None:
        parts.append(f"{int(pre)} qua prefilter")
    if confirmed is not None:
        parts.append(f"{int(confirmed)} xác nhận")
    if objs is not None:
        parts.append(f"{int(objs)} vật")
    if raw == 0:
        parts.append("không phát hiện vật nào trong khung")
    elif raw is not None and raw > 0 and objs == 0:
        parts.append("có detection nhưng chưa qua lọc/xác nhận nhiều khung")
    if status.get("skipped"):
        parts.append(f"khung bị bỏ vì {status['skipped']}")
    if status.get("frame_age_s") is not None:
        parts.append(f"khung {float(status['frame_age_s']):.2f} s trước")
    if status.get("model_ms") is not None:
        parts.append(f"YOLO {float(status['model_ms']):.0f} ms")
    return ("Camera/YOLO: " + ", ".join(parts) + ".") if parts else ""


# ---------------------------------------------------------------- "dừng" đi đường tắt (không chờ LLM)
STOP_WORDS = ("dung", "dung lai", "dung ngay", "dung lai ngay", "dung xe", "stop", "thoi dung", "phanh", "khoan")


def _unaccent(text: str) -> str:
    import unicodedata
    t = unicodedata.normalize("NFD", str(text).lower().replace("đ", "d"))
    t = "".join(c for c in t if unicodedata.category(c) != "Mn")
    return " ".join(re.sub(r"[^a-z0-9 ]", " ", t).split())


_NUM_WORDS = {
    "khong": 0, "mot": 1, "hai": 2, "ba": 3, "bon": 4, "tu": 4,
    "nam": 5, "lam": 5, "sau": 6, "bay": 7, "tam": 8, "chin": 9,
    "muoi": 10, "muoi_": 10, "tram": 100,
}


def _words_number(tokens: list[str]) -> float | None:
    """Đọc số tiếng Việt đơn giản: 'hai mươi lăm' ⇒ 25, 'một trăm lẻ một' ⇒ 101."""
    total, current, seen, frac = 0.0, 0.0, False, 0.0
    for word in tokens:
        if word in _NUM_WORDS and word not in ("muoi", "tram"):
            current += _NUM_WORDS[word]
            seen = True
        elif word == "muoi":
            current = (current or 1.0) * 10.0
            seen = True
        elif word == "tram":
            total += (current or 1.0) * 100.0
            current = 0.0
            seen = True
        elif word in ("le", "linh"):
            continue
        elif word == "ruoi":
            frac = 0.5
        else:
            break
    return total + current + frac if seen else None


def _extract_value_unit(text: str) -> tuple[float | None, str]:
    """Tách số + đơn vị từ câu đã bỏ dấu; ưu tiên chữ số, fallback số bằng chữ."""
    m = re.search(r"(?<!\d)(\d+(?:[.,]\d+)?)", text)
    value = float(m.group(1).replace(",", ".")) if m else None
    tokens = text.split()
    if value is None:
        for i, word in enumerate(tokens):
            if word in _NUM_WORDS or word in ("le", "linh"):
                value = _words_number(tokens[i:])
                break
    unit = "none"
    if re.search(r"\b(cm|xang\s*ti\s*met|xen\s*ti\s*met|centimet|phan)\b", text):
        unit = "cm"
    elif re.search(r"\b(mm|mi\s*li\s*met)\b", text):
        unit = "mm"
    elif re.search(r"\b(m|met)\b", text):
        unit = "m"
    elif re.search(r"\b(do|deg|degree|degrees)\b", text):
        unit = "deg"
    return value, unit


def parse_simple_command(text: str) -> Intent | None:
    """Lệnh di chuyển/quay rõ ràng ⇒ Intent tất định, không phụ thuộc LLM.

    ADR-135: Qwen 0.5B từng đổi "tiến hai mươi cm" thành 20 m, rất nguy hiểm.
    Chỉ nhận khi có động từ hướng rõ ràng; câu chat/điểm đến trả ``None`` để
    LLM xử lý như cũ.
    """
    t = _unaccent(text)
    if not t:
        return None
    # Câu hỏi ("quay trái có gì?", "tiến lên có vật cản không?") phải đi đường
    # trả lời cảm biến, không được biến thành lệnh chạy.
    if re.search(r"\b(gi|gi\s+vay|co\s+gi|khong|bao\s+nhieu|the\s+nao|o\s+dau|dau)\b", t):
        return None
    # Quay tại chỗ trước, để "quay trái" không bị hiểu là đi ngang trái.
    if re.search(r"\b(quay|xoay)\b", t):
        direction = ""
        if re.search(r"\b(trai|left)\b", t):
            direction = "left"
        elif re.search(r"\b(phai|right)\b", t):
            direction = "right"
        if not direction:
            return None
        value, unit = _extract_value_unit(t)
        if unit not in ("deg", "none"):
            unit = "deg" if value is not None else "none"
        return validate({"intent": "turn", "direction": direction,
                         "value": value if value is not None else 0, "unit": unit, "say": ""}, [])
    # Tịnh tiến 8 hướng. "đi tới/đến <trạm>" để LLM/Nav2 xử lý.
    direction = ""
    if re.search(r"\bcheo\b", t):
        if re.search(r"\b(trai|left)\b", t):
            direction = "backward_left" if re.search(r"\b(xuong|sau)\b", t) else "forward_left"
        elif re.search(r"\b(phai|right)\b", t):
            direction = "backward_right" if re.search(r"\b(xuong|sau)\b", t) else "forward_right"
    if not direction and re.search(r"\b(tien|forward)\b", t):
        direction = "forward"
    elif not direction and re.search(r"\b(lui|backward)\b", t):
        direction = "backward"
    elif not direction and re.search(r"\b(di\s+thang|di\s+len|ve\s+phia\s+truoc)\b", t):
        direction = "forward"
    elif not direction and re.search(r"\b(sang|qua|ngang|dich)\s+(trai|left)\b", t):
        direction = "left"
    elif not direction and re.search(r"\b(sang|qua|ngang|dich)\s+(phai|right)\b", t):
        direction = "right"
    if not direction:
        return None
    value, unit = _extract_value_unit(t)
    # "tiến tới bếp" không có số ⇒ để LLM nhận goto, không chạy mù tới khi chặn.
    if value is None and re.search(r"\b(toi|den)\b", t) and "gap vat can" not in t:
        return None
    return validate({"intent": "move", "direction": direction,
                     "value": value if value is not None else 0, "unit": unit, "say": ""}, [])


def parse_search_command(text: str) -> Intent | None:
    """Câu "tìm <đồ vật>" ⇒ Intent search; target phải có trong model hiện tại."""
    raw = " ".join(str(text or "").split())
    # ADR-141: "tìm hiểu", "tìm cách", "kiếm tiền"… là câu đời thường, không phải lệnh tìm đồ vật.
    plain = _words(raw)
    for phrase in NON_ACTION_PHRASES:
        plain = plain.replace(" " + phrase + " ", " ")
    t = _unaccent(plain)
    if not re.search(r"\b(tim|kiem)\b", t):
        return None
    res = resolve_target(raw)
    if res is None:
        names = ", ".join(supported_targets(15)) or "chưa có"
        return Intent("invalid", f"Model hiện tại chưa nhận diện được vật đó. Mình tìm được: {names}.")
    label, name = res
    return Intent("search", target=name, target_label=label,
                  notes=[f"tìm {name} bằng camera/YOLO, LiDAR + depth bảo vệ"])


VISION_HINTS = (
    "nhìn", "thấy", "phía trước", "trước mặt", "vật gì", "màu", "hình dạng",
    "người", "ghế", "bàn", "cửa", "ảnh", "trước mắt", "bên trái", "bên phải",
    "cao bao nhiêu", "to hay nhỏ", "đang cầm", "mặc gì",
)

# ADR-106: câu phủ định/chat thường không được kích hoạt cảm biến.
_SENSOR_NEGATIONS = (
    "không hỏi", "không cần", "đâu phải", "không phải", "chỉ muốn nói",
    "đang nói chuyện", "nói chuyện với", "không bàn", "không liên quan",
    "đừng báo", "đừng nhắc", "không cảnh báo",
)


def _is_negated_sensor_question(text: str) -> bool:
    t = str(text or "").lower()
    return any(h in t for h in _SENSOR_NEGATIONS)


def needs_vision(text: str) -> bool:
    """Câu hỏi có cần gửi ảnh camera không (ADR-099/106)."""
    t = str(text or "").lower()
    if _is_negated_sensor_question(t):
        return False
    return any(h in t for h in VISION_HINTS)


OBSTACLE_HINTS = (
    "vật cản", "chướng ngại", "phía trước", "trước mặt", "trước mắt", "lối đi",
    "khoảng cách", "bao xa", "xa không", "gần không", "an toàn",
    "đi được", "tránh", "va chạm", "chắn", "trống",
    "xung quanh", "bên trái", "bên phải", "phía sau", "sau lưng",
    "cách robot", "cách mũi", "bao nhiêu xăng", "bao nhiêu cm", "bao nhiêu mét",
    # Camera/YOLO là nguồn nhãn vật phía trước (ADR-110). Chỉ khớp câu hỏi
    # thị giác, không khớp câu kỹ thuật kiểu “camera của bạn là gì”.
    "camera thấy", "camera nhìn", "camera đang thấy", "camera đang nhìn",
    "camera có thấy", "yolo thấy", "yolo nhìn", "yolo đang thấy", "yolo đang nhìn",
    "nhận diện được", "vật thể", "đồ vật", "trong khung", "khung ảnh", "vật gì trước",
)
MAP_HINTS = (
    "ở đâu", "vị trí", "tọa độ", "toạ độ", "bản đồ", "map", "điểm đến", "trạm",
    "đường đi", "lộ trình", "nav2", "mục tiêu", "goal", "đang đứng",
)
FUSION_HINTS = (
    "3d", "fusion", "point cloud", "đám mây điểm", "calibration", "hiệu chuẩn",
    "camera + lidar", "camera và lidar", "depth", "độ sâu", "điểm 3d",
)


def needs_obstacle_context(text: str) -> bool:
    """Chỉ đưa LiDAR/khoảng cách vào prompt khi người dùng thực sự hỏi."""
    t = str(text or "").lower()
    if _is_negated_sensor_question(t):
        return False
    return any(h in t for h in OBSTACLE_HINTS)


def needs_map_context(text: str) -> bool:
    """Chỉ đưa pose/map/điểm đến vào prompt khi người dùng hỏi vị trí/đường đi."""
    t = str(text or "").lower()
    if _is_negated_sensor_question(t):
        return False
    return any(h in t for h in MAP_HINTS)


def needs_fusion_context(text: str) -> bool:
    """Hỏi về chất lượng 3D/calibration/fusion."""
    t = str(text or "").lower()
    return not _is_negated_sensor_question(t) and any(h in t for h in FUSION_HINTS)


# ADR-106: câu lệnh robot rõ ràng; chat thường không đi qua JSON/action.
ACTION_HINTS = (
    "tiến", "lùi", "đi thẳng", "quay trái", "quay phải", "rẽ trái", "rẽ phải",
    "dừng lại", "dừng xe", "stop", "đi tới", "tới trạm", "tới điểm", "goto",
    "sang trái", "sang phải", "đi ngang", "chéo", "tìm", "tìm kiếm", "kiếm",
)


# ADR-141: cụm từ đời thường chứa từ lệnh nhưng KHÔNG phải lệnh robot — bỏ trước khi khớp.
NON_ACTION_PHRASES = (
    "tiến độ", "tiến bộ", "tiến sĩ", "tiến triển", "tiến hành", "tiến trình", "tìm hiểu", "tìm việc", "tìm cách",
    "kiếm tiền", "kiếm sống", "quay phim", "quay video", "quay clip", "lùi lịch", "lùi ngày", "lùi hạn", "đi tới đâu rồi",
)


def _words(text: str) -> str:
    """Chuỗi thường, chỉ chữ/số, cách nhau đúng một khoảng trắng, có đệm hai đầu — để khớp cụm từ TRỌN VẸN."""
    t = re.sub(r"[^\w]+", " ", str(text or "").lower(), flags=re.UNICODE)
    return " " + " ".join(t.split()) + " "


def has_phrase(text: str, phrases) -> bool:
    """ADR-141: khớp theo từ trọn vẹn ("tiến" KHÔNG khớp "tiếng"), không theo chuỗi con."""
    w = _words(text)
    return any(" " + " ".join(p.lower().split()) + " " in w for p in phrases)


def needs_action(text: str) -> bool:
    w = _words(text)
    for phrase in NON_ACTION_PHRASES:
        w = w.replace(" " + phrase + " ", " ")
    return has_phrase(w, ACTION_HINTS)


CHAT_SYSTEM_PROMPT = (
    "Bạn là Robot Mecanum — một robot thật đang trò chuyện với người dùng. "
    "Chỉ nói về robot và công việc của robot (di chuyển, bản đồ, điều hướng, cảm biến, camera). Câu ngoài lề: đáp một câu ngắn "
    "rồi hỏi người dùng cần robot làm gì — không giảng giải chuyện ngoài lề. "
    "Bạn không phải ChatGPT, mô hình ngôn ngữ hay trợ lý bên ngoài. Hãy trả lời tự nhiên như một người bạn, "
    "xưng 'mình', gọi người dùng là 'bạn'. Bạn có biểu cảm/niềm vui riêng và được phép đáp lại thân thiện khi "
    "được khen hoặc yêu mến; TUYỆT ĐỐI không trả lời kiểu 'tôi là mô hình ngôn ngữ, không có cảm xúc'. "
    "Trả lời đúng câu hỏi hiện tại, ngắn gọn, có thể hỏi lại nếu chưa rõ. "
    "KHÔNG tự báo cáo cảm biến, vật cản, khoảng cách, vị trí hay trạng thái robot nếu người dùng không hỏi. "
    "KHÔNG tự chào. KHÔNG nói mình là ChatGPT."
)


def is_stop_command(text: str) -> bool:
    """Câu NGẮN (≤ 5 từ) có từ dừng (bỏ dấu: "dừng"/"đứng"/"dung"/"stop"…) ⇒ dừng ngay.

    Thiên về DỪNG: nhận nhầm thì robot chỉ dừng (an toàn); giọng nói qua Whisper đôi khi mất dấu ("dung lai").
    """
    t = _unaccent(text)
    words = t.split()
    if not words or len(words) > 5:
        return False
    return t in STOP_WORDS or words[0] in ("dung", "stop", "phanh") or "dung lai" in t


_FAST_GREETINGS = {
    "xin chao", "chao", "chao ban", "hello", "hi", "helo",
    "xin chao ban", "chao robot", "chao robot mecanum",
}
_FAST_IDENTITY = {"ban la ai", "ban ten gi", "may la ai", "robot la gi"}
_FAST_THANKS = {"cam on", "cam on ban", "thank you", "thanks"}
_FAST_AFFECTION = {
    "yeu robot", "yeu ro bot", "yeu ban", "yeu em", "thuong robot",
    "thuong ban", "i love you", "love you", "robot de thuong",
}
_FAST_BYE = {"tam biet", "bye", "chao nhe"}


def fast_reply(text: str) -> str:
    """Câu xã giao ngắn trả lời ngay, không gọi LLM/cảm biến (ADR-105).

    Giúp "xin chào" luôn nhận được câu chào tự nhiên, không kèm cảnh báo vật
    cản hay báo "không có dữ liệu cảm biến".
    """
    t = _unaccent(str(text or "")).strip(" .,!?;:")
    if t in _FAST_GREETINGS:
        return "Xin chào! Mình là Robot Mecanum. Bạn cần mình giúp gì?"
    if t in _FAST_IDENTITY:
        return ("Mình là Robot Mecanum — trợ lý AI chạy trên robot của bạn. "
                "Mình có thể trò chuyện, xem vật phía trước và hỗ trợ điều hướng.")
    if t in _FAST_THANKS:
        return "Không có gì. Cần gì bạn cứ nói với mình."
    if t in _FAST_AFFECTION:
        return "Mình cũng yêu bạn! Ở cạnh bạn là việc mình thích nhất. Bạn muốn mình làm gì tiếp không?"
    if t in _FAST_BYE:
        return "Tạm biệt bạn. Mình vẫn ở đây khi bạn cần."
    return ""


ROBOT_DOMAIN_WORDS = (
    "mecanum", "lidar", "camera", "yolo", "imu", "bánh", "bánh xe", "động cơ", "motor", "pin",
    "sạc", "bản đồ", "map", "trạm", "vật cản", "chướng ngại", "dừng",
    "tốc độ", "pwm", "nav2", "amcl", "slam", "costmap", "depth", "3d", "encoder", "cảm biến",
    "phía trước", "phía sau", "bên trái", "bên phải", "khoảng cách", "vật thể", "đồ vật",
    # ADR-141: câu hỏi về chính robot / điều hướng
    "điểm đến", "vị trí", "ở đâu", "định vị", "chế độ", "trạng thái", "làm được gì", "điều hướng", "lộ trình",
    "đường đi", "xung quanh", "nhìn thấy", "thấy gì", "an toàn",
)


def is_robot_related(text: str) -> bool:
    """Câu có thuộc miền robot không — dùng để bỏ chat ngoài chuyên môn.

    Không tính riêng chữ "robot": "robot thời tiết hôm nay" vẫn phải bị bỏ.
    """
    t = str(text or "").lower()
    if is_stop_command(t) or needs_action(t) or needs_obstacle_context(t) or needs_map_context(t):
        return True
    if needs_fusion_context(t) or parse_search_command(t) is not None:
        return True
    if has_phrase(t, ("camera", "yolo", "ảnh", "trong khung", "vật gì trước")):
        return True
    if fast_reply(t):
        return True
    return has_phrase(t, ROBOT_DOMAIN_WORDS)


ROBOT_FOCUS_REPLY = ("Mình là Robot Mecanum, mình chỉ hỗ trợ việc của robot: di chuyển, bản đồ, Nav2, camera và LiDAR. "
                     "Bạn cần mình làm gì cho robot?")


def robot_focus_reply(text: str) -> str:
    """ADR-141: câu ngoài chuyên môn robot ⇒ câu trả lời ngắn cố định (không gọi LLM); câu thuộc robot ⇒ chuỗi rỗng."""
    return "" if is_robot_related(text) else ROBOT_FOCUS_REPLY
