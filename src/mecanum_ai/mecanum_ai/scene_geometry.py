"""Nhận biết vật phía trước (ADR-027) — phần thuần numpy/OpenCV, không ROS, có test.

YOLO11n (ONNX, COCO 80 lớp) cho hộp 2D + nhãn; vị trí 3D lấy từ điểm đã có:
* ``/camera/points_3d`` (Depth Anything + LiDAR, base_link) khi còn mới;
* chấm LiDAR 2D chiếu vào ảnh (luôn có, chỉ ở độ cao mặt quét).
Điểm nào chiếu vào lõi hộp (bỏ 15 % mép) thì thuộc vật ⇒ khoảng cách = phân vị 25 % tầm (mặt gần của vật),
góc = trung vị, rộng/cao theo phân vị 10–90 %.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import cv2
import numpy as np

COCO = ("person bicycle car motorcycle airplane bus train truck boat traffic_light fire_hydrant stop_sign "
        "parking_meter bench bird cat dog horse sheep cow elephant bear zebra giraffe backpack umbrella handbag tie "
        "suitcase frisbee skis snowboard sports_ball kite baseball_bat baseball_glove skateboard surfboard "
        "tennis_racket bottle wine_glass cup fork knife spoon bowl banana apple sandwich orange broccoli carrot "
        "hot_dog pizza donut cake chair couch potted_plant bed dining_table toilet tv laptop mouse remote keyboard "
        "cell_phone microwave oven toaster sink refrigerator book clock vase scissors teddy_bear hair_drier "
        "toothbrush").split()
assert len(COCO) == 80
# Lớp đang dùng: COCO (YOLO11) hoặc từ vựng "nướng sẵn" của YOLOE (ADR-034, file <model>.json cạnh .onnx).
CLASS_NAMES: tuple = COCO
CUSTOM_VOCAB = False


def set_class_names(names) -> None:
    """Đổi bộ nhãn (YOLOE từ vựng mở đã cố định). Lớp tuỳ biến ⇒ bỏ lọc "lớp trong nhà" (người dùng tự chọn từ vựng)."""
    global CLASS_NAMES, CUSTOM_VOCAB
    names = tuple(str(n).strip() for n in names)
    CLASS_NAMES, CUSTOM_VOCAB = (names, True) if names else (COCO, False)

VI = {"person": "người", "chair": "ghế", "couch": "sofa", "dining_table": "bàn", "bed": "giường",
      "bottle": "chai", "cup": "cốc", "backpack": "ba lô", "handbag": "túi xách", "suitcase": "vali",
      "potted_plant": "chậu cây", "tv": "TV", "laptop": "laptop", "book": "sách", "cat": "mèo", "dog": "chó",
      "bicycle": "xe đạp", "motorcycle": "xe máy", "refrigerator": "tủ lạnh", "toilet": "bồn cầu",
      "sink": "bồn rửa", "vase": "bình hoa", "clock": "đồng hồ", "umbrella": "ô", "bench": "ghế dài",
      "keyboard": "bàn phím", "mouse": "chuột", "cell_phone": "điện thoại", "teddy_bear": "gấu bông",
      "sports_ball": "quả bóng", "bowl": "bát", "microwave": "lò vi sóng", "oven": "lò nướng",
      # từ vựng YOLOE trong nhà (ADR-034)
      "cardboard box": "thùng carton", "box": "hộp", "shoe": "giày", "sneaker": "giày", "bag": "túi", "shopping bag": "túi mua sắm",
      "cable": "dây cáp", "door": "cửa", "wall": "tường", "table": "bàn", "desk": "bàn làm việc", "shelf": "kệ",
      "wire shelf": "kệ lưới", "curtain": "rèm", "trash can": "thùng rác", "fan": "quạt", "pillow": "gối", "cup": "cốc",
      "robot": "robot", "plant": "cây cảnh", "monitor": "màn hình", "cabinet": "tủ", "stairs": "cầu thang", "ball": "quả bóng"}


@dataclass
class Detection:
    x1: float
    y1: float
    x2: float
    y2: float
    score: float
    cls: int
    # ADR-099: top-2 để phát hiện ca mơ hồ "person ~ chair" thay vì tin argmax.
    score2: float = 0.0
    cls2: int = -1
    ambiguous: bool = False

    @property
    def label(self) -> str:
        return CLASS_NAMES[self.cls] if 0 <= self.cls < len(CLASS_NAMES) else str(self.cls)

    @property
    def label2(self) -> str:
        return CLASS_NAMES[self.cls2] if 0 <= self.cls2 < len(CLASS_NAMES) else str(self.cls2)


@dataclass
class SceneObject:
    label: str
    label_vi: str
    score: float
    box_px: list            # [x1, y1, x2, y2] trên ảnh gốc
    distance_m: float | None = None      # mặt gần của vật, từ tâm base_link
    bearing_deg: float | None = None     # + = bên trái robot
    x_m: float | None = None
    y_m: float | None = None
    width_m: float | None = None
    height_m: float | None = None        # đỉnh cao nhất thấy được (base_link z)
    points: int = 0
    source: str = "none"                 # "cloud" | "lidar" | "none"
    certain: bool = True                 # False: kích thước 3D vô lý cho lớp này ⇒ có thể nhận nhầm
    ambiguous: bool = False              # top-2 class sát nhau (vd. person ~ chair)

    def to_dict(self) -> dict:
        d = asdict(self)
        for k, v in d.items():
            if isinstance(v, float):
                d[k] = round(v, 3)
        d["box_px"] = [int(round(x)) for x in self.box_px]
        return d


def letterbox(bgr: np.ndarray, size: int = 640) -> tuple[np.ndarray, float, tuple[int, int]]:
    """Ảnh vuông ``size`` giữ tỉ lệ, viền xám 114 (chuẩn Ultralytics) ⇒ (ảnh, tỉ lệ, (pad_x, pad_y))."""
    h, w = bgr.shape[:2]
    r = min(size / w, size / h)
    nw, nh = int(round(w * r)), int(round(h * r))
    px, py = (size - nw) // 2, (size - nh) // 2
    out = np.full((size, size, 3), 114, np.uint8)
    out[py:py + nh, px:px + nw] = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    return out, r, (px, py)


def to_blob(letterboxed_bgr: np.ndarray, fp16: bool = False) -> np.ndarray:
    x = cv2.cvtColor(letterboxed_bgr, cv2.COLOR_BGR2RGB).transpose(2, 0, 1)[None].astype(np.float32) / 255.0
    return x.astype(np.float16) if fp16 else x


def decode_yolo(output: np.ndarray, ratio: float, pad: tuple[int, int], image_w: int, image_h: int,
                conf: float = 0.35, iou: float = 0.5, classes=None, max_det: int = 30) -> list[Detection]:
    """Đầu ra YOLOv8/11 ONNX (1, 4+nc, N): cx, cy, w, h (pixel letterbox) + điểm lớp ⇒ hộp trên ảnh gốc sau NMS."""
    pred = np.asarray(output, dtype=np.float32)
    pred = pred[0] if pred.ndim == 3 else pred
    nc = len(CLASS_NAMES)
    rows_ok = (4 + nc, 4 + nc + 32)                            # detect | seg (YOLOE/-seg thêm 32 hệ số mặt nạ)
    if pred.shape[0] not in rows_ok and pred.shape[1] in rows_ok:   # (N, 4+nc[+32]) ⇒ (4+nc[+32], N)
        pred = pred.T
    scores_all = pred[4:4 + nc]                                # bỏ hệ số mặt nạ nếu có
    cls = scores_all.argmax(0)
    row = np.arange(scores_all.shape[1])
    score = scores_all[cls, row]
    if nc > 1:
        second = scores_all.copy()
        second[cls, row] = -1.0
        cls2 = second.argmax(0)
        score2 = second[cls2, row]
    else:
        cls2 = np.full_like(cls, -1)
        score2 = np.zeros_like(score)
    keep = score >= conf
    if classes is not None:
        keep &= np.isin(cls, list(classes))
    if not keep.any():
        return []
    cx, cy, bw, bh = (pred[i][keep] for i in range(4))
    cls, score, cls2, score2 = cls[keep], score[keep], cls2[keep], score2[keep]
    x1 = (cx - bw / 2 - pad[0]) / ratio
    y1 = (cy - bh / 2 - pad[1]) / ratio
    x2 = (cx + bw / 2 - pad[0]) / ratio
    y2 = (cy + bh / 2 - pad[1]) / ratio
    x1, x2 = np.clip(x1, 0, image_w - 1), np.clip(x2, 0, image_w - 1)
    y1, y2 = np.clip(y1, 0, image_h - 1), np.clip(y2, 0, image_h - 1)
    # NMS theo lớp: dịch hộp mỗi lớp ra vùng riêng.
    off = cls.astype(np.float32) * 10000.0
    rects = np.stack([x1 + off, y1, x2 - x1, y2 - y1], 1).tolist()
    idx = cv2.dnn.NMSBoxes(rects, score.tolist(), conf, iou)
    idx = np.asarray(idx).reshape(-1)[:max_det] if len(idx) else []
    # ADR-099: nếu lớp đầu là person mà lớp 2 (chair/couch/...) chỉ kém
    # < 0.08 thì đánh dấu ambiguous; không khẳng định "người" từ một argmax.
    return [Detection(float(x1[i]), float(y1[i]), float(x2[i]), float(y2[i]), float(score[i]), int(cls[i]),
                      float(score2[i]), int(cls2[i]),
                      bool(float(score[i]) - float(score2[i]) < 0.08))
            for i in idx]


def project_base_points(points_base: np.ndarray, T_base_opt: np.ndarray, K: np.ndarray,
                        image_w: int, image_h: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Điểm base_link ⇒ (u, v, điểm base_link tương ứng) cho điểm nằm trước camera và trong ảnh (không méo)."""
    pts = np.asarray(points_base, dtype=np.float64).reshape((-1, 3))
    if pts.shape[0] == 0:
        e = np.zeros(0)
        return e, e, pts
    T_opt_base = np.linalg.inv(T_base_opt)
    opt = (T_opt_base[:3, :3] @ pts.T + T_opt_base[:3, 3:4]).T
    front = opt[:, 2] > 0.05
    opt, pts = opt[front], pts[front]
    u = K[0, 0] * opt[:, 0] / opt[:, 2] + K[0, 2]
    v = K[1, 1] * opt[:, 1] / opt[:, 2] + K[1, 2]
    inside = (u >= 0) & (u < image_w) & (v >= 0) & (v < image_h)
    return u[inside], v[inside], pts[inside]


def locate(det: Detection, u: np.ndarray, v: np.ndarray, pts_base: np.ndarray, shrink: float = 0.15,
           shrink_v: float | None = None, min_points: int = 3) -> dict | None:
    """Vị trí vật từ các điểm chiếu vào lõi hộp; None khi quá ít điểm.

    ``shrink_v`` (mặc định = ``shrink``): LiDAR chỉ là một dải ngang ⇒ đặt 0 để không cắt mất dải ở mép trên/dưới hộp.
    """
    if pts_base.shape[0] == 0:
        return None
    sv = shrink if shrink_v is None else shrink_v
    w, h = det.x2 - det.x1, det.y2 - det.y1
    inside = ((u >= det.x1 + shrink * w) & (u <= det.x2 - shrink * w)
              & (v >= det.y1 + sv * h) & (v <= det.y2 - sv * h))
    p = pts_base[inside]
    if p.shape[0] < min_points:
        return None
    rng = np.hypot(p[:, 0], p[:, 1])
    # Bỏ nền phía sau vật: chỉ giữ điểm trong 35 cm sau mặt gần nhất (phân vị 20 %).
    near = np.percentile(rng, 20)
    p, rng = p[rng <= near + 0.35], rng[rng <= near + 0.35]
    if p.shape[0] < min_points:
        return None
    bearing = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
    return {"distance_m": float(np.percentile(rng, 25)), "bearing_deg": float(np.median(bearing)),
            "x_m": float(np.median(p[:, 0])), "y_m": float(np.median(p[:, 1])),
            "width_m": float(np.percentile(p[:, 1], 90) - np.percentile(p[:, 1], 10)),
            "height_m": float(np.percentile(p[:, 2], 95)), "points": int(p.shape[0])}


def box_size_m(det: Detection, point_base, K: np.ndarray, T_base_opt: np.ndarray) -> tuple[float, float]:
    """(rộng, đỉnh cao) của vật theo hộp ảnh ở độ sâu của điểm đại diện — không bị hụt như phân vị điểm trong lõi hộp."""
    T_opt_base = np.linalg.inv(T_base_opt)
    z = float((T_opt_base[:3, :3] @ np.asarray(point_base, float) + T_opt_base[:3, 3])[2])
    width = (det.x2 - det.x1) * z / K[0, 0]
    top_opt = np.array([(0.5 * (det.x1 + det.x2) - K[0, 2]) / K[0, 0] * z, (det.y1 - K[1, 2]) / K[1, 1] * z, z])
    top = T_base_opt[:3, :3] @ top_opt + T_base_opt[:3, 3]
    return float(width), float(top[2])


def describe(detections, sources, K: np.ndarray | None = None, T_base_opt: np.ndarray | None = None
             ) -> list[SceneObject]:
    """Ghép hộp với vị trí 3D. ``sources`` = [(tên, u, v, pts_base), …] theo thứ tự ưu tiên.

    Có ``K`` + ``T_base_opt`` ⇒ rộng/cao tính từ hộp ảnh ở độ sâu của vật (chính xác hơn điểm trong lõi hộp).
    """
    objects = []
    for det in detections:
        obj = SceneObject(det.label, VI.get(det.label, det.label.replace("_", " ")), det.score,
                          [det.x1, det.y1, det.x2, det.y2],
                          ambiguous=bool(getattr(det, "ambiguous", False)))
        for name, u, v, pts in sources:
            loc = locate(det, u, v, pts, shrink_v=0.0 if name == "lidar" else None)
            if loc is not None:
                for k, val in loc.items():
                    setattr(obj, k, val)
                obj.source = name
                if K is not None and T_base_opt is not None:
                    obj.width_m, obj.height_m = box_size_m(det, (obj.x_m, obj.y_m, loc["height_m"] / 2), K, T_base_opt)
                break
        objects.append(obj)
    objects.sort(key=lambda o: math.inf if o.distance_m is None else o.distance_m)
    return objects


def person_near(objects, max_distance_m: float = 1.2, half_angle_deg: float = 35.0,
                min_score: float = 0.0) -> bool:
    """Có người trong ``max_distance_m`` và trong nón ±``half_angle_deg`` phía trước (chỉ báo, không điều khiển)."""
    return any(o.label == "person" and o.certain and o.distance_m is not None and o.distance_m <= max_distance_m
               and float(getattr(o, "score", 1.0) or 0.0) >= float(min_score)
               and abs(o.bearing_deg or 0.0) <= half_angle_deg for o in objects)


def summary_vi(objects) -> str:
    """Một câu tiếng Việt ngắn cho dashboard / AI hỏi đáp sau này."""
    if not objects:
        return "Phía trước không nhận ra vật nào."
    parts = []
    for o in objects[:5]:
        name = o.label_vi if o.certain else f"có thể là {o.label_vi}"
        if o.distance_m is None:
            parts.append(f"{name} (chưa rõ khoảng cách)")
        else:
            side = "thẳng" if abs(o.bearing_deg) < 10 else ("trái" if o.bearing_deg > 0 else "phải")
            parts.append(f"{name} {o.distance_m:.2f} m {side} {abs(o.bearing_deg):.0f}°")
    return "Phía trước: " + "; ".join(parts) + "."


# ------------------------------------------------------------------ lọc sau YOLO (giảm nhận sai)
# Lớp COCO hợp lý trong nhà / phòng thí nghiệm; lớp ngoài trời (máy bay, hươu, voi…) gần như luôn là nhận nhầm.
INDOOR_CLASSES = ("person bicycle motorcycle bench bird cat dog backpack umbrella handbag suitcase sports_ball "
                  "skateboard bottle wine_glass cup fork knife spoon bowl banana apple orange chair couch "
                  "potted_plant bed dining_table toilet tv laptop mouse remote keyboard cell_phone microwave oven "
                  "toaster sink refrigerator book clock vase scissors teddy_bear hair_drier toothbrush").split()

# (rộng tối thiểu, rộng tối đa, đỉnh cao tối đa thấy được) m — chỉ dùng khi đã có khoảng cách.
SIZE_LIMITS = {
    "person": (0.12, 1.5, 2.3), "chair": (0.25, 1.2, 1.4), "couch": (0.5, 3.0, 1.3), "bed": (0.6, 2.5, 1.5),
    "dining_table": (0.4, 3.0, 1.2), "bottle": (0.03, 0.25, 0.6), "cup": (0.03, 0.25, 0.4),
    "backpack": (0.15, 0.7, 0.9), "suitcase": (0.2, 0.9, 1.0), "potted_plant": (0.1, 1.2, 2.0),
    "tv": (0.3, 2.0, 2.2), "laptop": (0.2, 0.6, 1.2), "book": (0.05, 0.5, 2.0), "cat": (0.1, 0.8, 0.6),
    "dog": (0.15, 1.2, 1.0), "refrigerator": (0.4, 1.2, 2.2), "toilet": (0.3, 0.8, 0.9),
}
SMALL_CLASSES = {"bottle", "cup", "wine_glass", "fork", "knife", "spoon", "mouse", "remote", "cell_phone",
                 "scissors", "toothbrush", "book", "clock", "vase", "banana", "apple", "orange", "sports_ball"}


@dataclass(frozen=True)
class FilterConfig:
    enabled: bool = True
    indoor_only: bool = True
    conf_person: float = 0.40
    conf_small: float = 0.45           # vật nhỏ dễ nhầm (cốc, chai, điện thoại…)
    conf_default: float = 0.32
    min_box_px: float = 20.0           # cạnh ngắn của hộp trên ảnh 640×480
    confirm_hits: int = 2              # phải thấy ≥ confirm_hits trong confirm_window khung gần nhất
    confirm_window: int = 3
    match_iou: float = 0.20
    # ADR-111: ngưỡng riêng cho vật cản Nav2 — AI có thể thấy nhãn mềm hơn
    # nhưng costmap chỉ nhận vật đủ chắc để tránh vật cản giả.
    obstacle_min_score: float = 0.45
    size_check: bool = True
    # ADR-099: người đứng thật có thân cao; ghế thấp/bè bị hạ xuống uncertain.
    person_min_height_m: float = 1.10
    person_min_width_m: float = 0.25
    person_min_box_aspect: float = 1.10

    @classmethod
    def from_dict(cls, d: dict | None) -> "FilterConfig":
        return cls(**{k: v for k, v in (d or {}).items() if k in cls.__dataclass_fields__})


def class_threshold(label: str, cfg: FilterConfig) -> float:
    if label == "person":
        return cfg.conf_person
    return cfg.conf_small if label in SMALL_CLASSES else cfg.conf_default


def filter_reason(d, cfg: FilterConfig) -> str | None:
    """Lý do một Detection bị loại (None = giữ). Dùng chung cho prefilter và chẩn đoán status."""
    if not cfg.enabled:
        return None
    if cfg.indoor_only and not CUSTOM_VOCAB and d.label not in INDOOR_CLASSES:
        return "outdoor_class"
    if d.score < class_threshold(d.label, cfg):
        return "low_score"
    if min(d.x2 - d.x1, d.y2 - d.y1) < cfg.min_box_px:
        return "tiny_box"
    return None


def prefilter_with_reason(dets, cfg: FilterConfig) -> list[tuple]:
    """[(Detection, reason|None)] — reason để /scene/status giải thích vì sao rơi."""
    return [(d, filter_reason(d, cfg)) for d in dets]


def prefilter(dets, cfg: FilterConfig) -> list:
    """Bỏ lớp ngoài trời, điểm thấp theo lớp, hộp quá nhỏ (ít pixel ⇒ YOLO hay đoán bừa)."""
    return [d for d, reason in prefilter_with_reason(dets, cfg) if reason is None]


def iou(a, b) -> float:
    ix = max(0.0, min(a.x2, b.x2) - max(a.x1, b.x1))
    iy = max(0.0, min(a.y2, b.y2) - max(a.y1, b.y1))
    inter = ix * iy
    union = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter
    return inter / union if union > 0 else 0.0


class TemporalConfirm:
    """Vật chỉ được báo khi cùng lớp, chồng hộp (IoU) xuất hiện ≥ ``hits`` trong ``window`` khung gần nhất.

    Nhận nhầm của YOLO thường chỉ lóe 1 khung; vật thật lặp lại. Robot quay nhanh thì node đã bỏ khung (cổng chất lượng).
    """

    def __init__(self, hits: int = 2, window: int = 3, match_iou: float = 0.3):
        self.hits, self.window, self.match_iou = int(hits), int(window), float(match_iou)
        self.history: list[list] = []

    def reset(self) -> None:
        self.history.clear()

    def _update(self, dets) -> tuple[list, list[tuple]]:
        dets = list(dets)
        self.history.append(dets)
        self.history = self.history[-self.window:]
        seen_rows = []
        confirmed = []
        for d in dets:
            seen = 1 + sum(any(p.cls == d.cls and iou(p, d) >= self.match_iou for p in past)
                           for past in self.history[:-1])
            seen_rows.append((d, seen))
            if self.hits <= 1 or seen >= self.hits:
                confirmed.append(d)
        return confirmed, seen_rows

    def update(self, dets) -> list:
        return self._update(dets)[0]

    def update_with_debug(self, dets) -> tuple[list, list[dict]]:
        """Như update() nhưng trả thêm số khung đã thấy để chẩn đoán vì sao chưa xác nhận."""
        confirmed, rows = self._update(dets)
        debug = []
        for d, seen in rows:
            box = [int(round(v)) for v in (d.x1, d.y1, d.x2, d.y2)]
            debug.append({"label": d.label, "score": round(float(d.score), 3), "box_px": box,
                          "seen": int(seen), "needed": int(self.hits)})
        return confirmed, debug


def size_plausible(obj, cfg: FilterConfig) -> bool:
    """False khi kích thước/hình dạng vô lý cho lớp đó (vd. 'cốc' rộng 0.8 m, hoặc ghế bị gọi là người)."""
    if not cfg.size_check:
        return True
    # ADR-099: kiểm tra riêng person. Chiều cao 3D chỉ đáng tin khi có cloud
    # depth; LiDAR chỉ là một dải ngang nên không dùng height_m của lidar.
    if obj.label == "person":
        if obj.width_m is not None and obj.width_m < float(cfg.person_min_width_m):
            return False
        if obj.source == "cloud" and obj.height_m is not None and obj.height_m < float(cfg.person_min_height_m):
            return False
        box = list(getattr(obj, "box_px", []) or [])
        if len(box) == 4:
            bw = max(1.0, float(box[2]) - float(box[0]))
            bh = max(1.0, float(box[3]) - float(box[1]))
            if bh / bw < float(cfg.person_min_box_aspect):
                return False
    if obj.distance_m is None or obj.label not in SIZE_LIMITS:
        return True
    wmin, wmax, hmax = SIZE_LIMITS[obj.label]
    w_ok = obj.width_m is None or wmin * 0.6 <= obj.width_m <= wmax * 1.3
    h_ok = obj.height_m is None or obj.height_m <= hmax * 1.3
    return bool(w_ok and h_ok)


# ---------------------------------------------------------------- LiDAR trong khung camera (2026-11-19, tab Trợ lý AI)
def _front_edge() -> float:
    try:  # ADR-044: mũi xe theo thông số xe chung (mặc định 0.19 m)
        from mecanum_robot import vehicle_store
        return round(vehicle_store.derived(vehicle_store.load())["half_length_m"], 4)
    except Exception:  # noqa: BLE001
        return 0.19


FRONT_EDGE_M = _front_edge()   # mũi xe theo footprint Nav2 (base_link ở tâm)


def lidar_view(u, v, pts_base, image_w: int, front_edge_m: float = FRONT_EDGE_M, max_points: int = 90) -> dict:
    """Điểm LiDAR đã chiếu vào ảnh ⇒ dữ liệu cho AI/dashboard; khoảng cách d = tới MŨI XE (x − front_edge, ≥ 0), mét.

    Trả {"points": [[u, v, d], …] (≤ max_points, lấy đều theo u), "nearest": {"d","u","side"} | None,
         "thirds": {"trái","giữa","phải": d min | None}, "count": N}.
    """
    u = np.asarray(u, dtype=float).reshape(-1)
    v = np.asarray(v, dtype=float).reshape(-1)
    pts = np.asarray(pts_base, dtype=float).reshape((-1, 3))
    if u.size == 0:
        return {"points": [], "nearest": None, "thirds": {"trái": None, "giữa": None, "phải": None}, "count": 0}
    d = np.maximum(pts[:, 0] - float(front_edge_m), 0.0)
    order = np.argsort(u)
    pick = order if order.size <= max_points else order[np.linspace(0, order.size - 1, max_points).astype(int)]
    points = [[round(float(u[i]), 1), round(float(v[i]), 1), round(float(d[i]), 2)] for i in pick]

    def side_of(col: float) -> str:
        return "trái" if col < image_w / 3 else ("phải" if col >= 2 * image_w / 3 else "giữa")

    thirds = {"trái": None, "giữa": None, "phải": None}
    for i in range(u.size):
        s = side_of(u[i])
        if thirds[s] is None or d[i] < thirds[s]:
            thirds[s] = round(float(d[i]), 2)
    k = int(np.argmin(d))
    nearest = {"d": round(float(d[k]), 2), "u": round(float(u[k]), 1), "v": round(float(v[k]), 1), "side": side_of(u[k])}
    return {"points": points, "nearest": nearest, "thirds": thirds, "count": int(u.size)}


def lidar_summary_vi(view: dict | None) -> str:
    """Câu cho AI: khoảng cách LiDAR thật tới vật trong khung camera (tính từ mũi xe)."""
    if not view or not view.get("count"):
        return "LiDAR trong khung camera: không có điểm (phía trước trong tầm camera trống tới tầm đo hoặc chưa có scan mới)."
    n = view["nearest"]
    parts = [f"{k} {val:.2f} m" for k, val in view["thirds"].items() if val is not None]
    return (f"LiDAR trong khung camera (đo thật, tính từ mũi xe): CÓ vật/bề mặt gần nhất cách {n['d']:.2f} m (phần {n['side']} "
            "khung hình; YOLO không gọi được tên không có nghĩa là trống); " + ", ".join(parts) + ".")


# ---------------------------------------------------------------- YOLO ⇒ costmap Nav2 (ADR-041, "con mắt" camera)
OBSTACLE_MAX_M = 2.5
PERSON_MIN_WIDTH_M = 0.45      # người: bề rộng tối thiểu = biên an toàn
MIN_WIDTH_M = 0.10


def objects_to_obstacle_points(objects, max_range_m: float = OBSTACLE_MAX_M, step_m: float = 0.05,
                               min_score: float = 0.0) -> np.ndarray:
    """Vật YOLO đã có vị trí 3D (từ LiDAR/depth) ⇒ lưới điểm base_link (N×3 float32) cho VoxelLayer của Nav2.

    Mỗi vật ``certain`` trong ``max_range_m``: phủ bề rộng (vuông góc hướng nhìn từ robot) × chiều cao 0.10…min(cao, 0.55) m
    ⇒ ≥ 2 voxel 5 cm mỗi cột (vượt mark_threshold ADR-025, không bịt khe vì 1 điểm nhiễu).
    ``min_score`` tách ngưỡng an toàn Nav2 khỏi ngưỡng nhãn mềm cho AI (ADR-111).
    """
    pts = []
    for o in objects:
        get = (lambda k: o.get(k)) if isinstance(o, dict) else (lambda k: getattr(o, k, None))
        x, y = get("x_m"), get("y_m")
        if x is None or y is None or get("certain") is False:
            continue
        if min_score > 0.0:
            score = get("score")
            if score is None or float(score) < float(min_score):
                continue
        x, y = float(x), float(y)
        if not (0.0 < math.hypot(x, y) <= max_range_m):
            continue
        width = max(float(get("width_m") or 0.0), MIN_WIDTH_M)
        if get("label") == "person":
            width = max(width, PERSON_MIN_WIDTH_M)
        top = min(max(float(get("height_m") or 0.0), 0.20), 0.55)
        r = math.hypot(x, y)
        px, py = -y / r, x / r                     # vuông góc hướng nhìn
        offsets = np.arange(-width / 2, width / 2 + 1e-6, step_m)
        heights = np.arange(0.10, top + 1e-6, step_m)
        for s in offsets:
            for z in heights:
                pts.append((x + s * px, y + s * py, z))
    return np.asarray(pts, dtype=np.float32).reshape((-1, 3))
