"""Số liệu báo cáo theo mục 5 phiếu giao đề tài (HUTECH — Đồ án Robot), thuần Python, test được.

Năm chỉ tiêu, đúng thứ tự phiếu:
1. Độ trễ                      — tuổi dữ liệu cảm biến khi tới laptop, RTT tunnel, gửi goal → robot bắt đầu chạy, AI hỏi → trả lời.
2. Sai số odometry / định vị    — odometry so với thước đo; AMCL so với goal (lấy từ ``motion_test.summarize_results``).
3. Tránh vật cản               — goal gặp vật cản trên đường, tỷ lệ né thành công, dừng an toàn, khoảng cách nhỏ nhất.
4. Nhận diện                   — YOLO nhận đúng nhãn, sai số khoảng cách camera+LiDAR so với thước, thời gian suy luận.
5. Tỷ lệ thực thi lệnh đúng     — goal Nav2 hoàn thành; lệnh ngôn ngữ tự nhiên/giọng nói do người dùng chấm Đúng/Sai.
"""
from __future__ import annotations

import csv
import io
import math
from dataclasses import dataclass, field
from typing import Iterable, Optional, Sequence

OBSTACLE_NEAR_M = 0.50          # goal "gặp vật cản trên đường" khi LiDAR thấy vật ≤ 0.5 m (hoặc có recovery)


@dataclass(frozen=True)
class Stats:
    n: int
    mean: Optional[float]
    p95: Optional[float]
    max: Optional[float]
    min: Optional[float]


def stats(values: Iterable[Optional[float]]) -> Stats:
    vals = sorted(float(v) for v in values if v is not None and math.isfinite(float(v)))
    if not vals:
        return Stats(0, None, None, None, None)
    k = (len(vals) - 1) * 0.95
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    p95 = vals[lo] + (vals[hi] - vals[lo]) * (k - lo)
    return Stats(len(vals), sum(vals) / len(vals), p95, vals[-1], vals[0])


def fmt(value: Optional[float], digits: int = 2, suffix: str = "") -> str:
    return "--" if value is None else f"{value:.{digits}f}{suffix}"


# ------------------------------------------------------------------ 1. độ trễ
@dataclass
class LatencyProbe:
    """Mẫu độ trễ (giây) theo nguồn: tên ⇒ danh sách."""
    samples: dict = field(default_factory=dict)

    def add(self, name: str, seconds: Optional[float]) -> None:
        if seconds is None or not math.isfinite(seconds) or seconds < -1.0:
            return
        self.samples.setdefault(name, []).append(max(0.0, float(seconds)))

    def table(self) -> list[tuple[str, Stats]]:
        return [(name, stats(vals)) for name, vals in self.samples.items()]


# ------------------------------------------------------------------ 2. odometry
@dataclass(frozen=True)
class OdomTrial:
    kind: str                      # "thẳng" | "quay"
    measured: float                # thước: m (thẳng) hoặc độ (quay)
    odom_raw: Optional[float]      # bánh xe (encoder)
    odom_ekf: Optional[float]      # EKF (encoder + IMU)

    def error(self, which: str = "ekf") -> Optional[float]:
        value = self.odom_ekf if which == "ekf" else self.odom_raw
        return None if value is None else value - self.measured

    def error_pct(self, which: str = "ekf") -> Optional[float]:
        err = self.error(which)
        return None if err is None or abs(self.measured) < 1e-9 else 100.0 * abs(err) / abs(self.measured)


def odom_trial_from_poses(kind: str, measured: float, raw_start, raw_end, ekf_start, ekf_end) -> OdomTrial:
    """Quãng đường (m) hoặc góc quay (độ) odometry giữa hai pose (x, y, theta) — góc dùng tổng có dấu đã quấn."""
    def amount(a, b):
        if a is None or b is None:
            return None
        if kind == "quay":
            return abs(math.degrees(math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))))
        return math.hypot(b[0] - a[0], b[1] - a[1])
    return OdomTrial(kind, float(measured), amount(raw_start, raw_end), amount(ekf_start, ekf_end))


# ------------------------------------------------------------------ 3. tránh vật cản
@dataclass(frozen=True)
class AvoidanceSummary:
    goals: int
    with_obstacle: int
    avoided: int
    collisions: int
    avoid_rate: Optional[float]
    min_clearance_m: Optional[float]


def avoidance_summary(results: Sequence) -> AvoidanceSummary:
    """``results``: ``motion_test.TestResult``. Né thành công = gặp vật cản mà vẫn tới đích, không dừng do vật cản."""
    met = [r for r in results if obstacle_encountered(r)]
    avoided = [r for r in met if r.success and not r.collision]
    clearances = [r.min_clearance_m for r in results if r.min_clearance_m is not None]
    return AvoidanceSummary(
        goals=len(results), with_obstacle=len(met), avoided=len(avoided),
        collisions=sum(1 for r in results if r.collision),
        avoid_rate=(100.0 * len(avoided) / len(met)) if met else None,
        min_clearance_m=min(clearances) if clearances else None)


def obstacle_encountered(result) -> bool:
    return bool(result.collision or (result.recoveries or 0) > 0
                or (result.min_clearance_m is not None and result.min_clearance_m <= OBSTACLE_NEAR_M))


# ------------------------------------------------------------------ 4. nhận diện
@dataclass(frozen=True)
class DetectionTrial:
    truth_label: str
    truth_distance_m: Optional[float]
    detected_labels: tuple
    detected_distance_m: Optional[float]
    model_ms: Optional[float] = None

    @property
    def correct(self) -> bool:
        return self.truth_label.strip().lower() in {lab.strip().lower() for lab in self.detected_labels}

    @property
    def distance_error_m(self) -> Optional[float]:
        if not self.correct or self.truth_distance_m is None or self.detected_distance_m is None:
            return None
        return self.detected_distance_m - self.truth_distance_m


def detection_trial_from_scene(truth_label: str, truth_distance_m: Optional[float], scene: Optional[dict],
                               model_ms: Optional[float] = None) -> DetectionTrial:
    objects = (scene or {}).get("objects") or []
    labels = tuple(str(o.get("label", "")) for o in objects if o.get("label"))
    match = [o for o in objects if str(o.get("label", "")).strip().lower() == truth_label.strip().lower()]
    dist = None
    if match:
        with_dist = [o for o in match if o.get("distance_m") is not None]
        if with_dist:
            best = min(with_dist, key=lambda o: abs(float(o["distance_m"]) - (truth_distance_m or 0.0)))
            dist = float(best["distance_m"])
    return DetectionTrial(truth_label, truth_distance_m, labels, dist, model_ms)


def rate(ok: int, total: int) -> Optional[float]:
    return 100.0 * ok / total if total else None


# ------------------------------------------------------------------ 5. lệnh
@dataclass
class CommandRecord:
    text: str
    intent: str
    reply: str
    latency_s: Optional[float]
    correct: Optional[bool] = None          # người dùng chấm

    @property
    def is_stop(self) -> bool:
        from_text = self.text.lower()
        return "dừng" in from_text or "stop" in from_text or self.intent == "stop"


# ------------------------------------------------------------------ báo cáo
def summary_rows(latency: LatencyProbe, nav_response: Stats, ai_latency: Stats, loc, odom: Sequence[OdomTrial],
                 avoid: AvoidanceSummary, detections: Sequence[DetectionTrial], nav_completed: int, nav_attempts: int,
                 commands: Sequence[CommandRecord]) -> list[tuple[str, str, str]]:
    """Bảng tổng hợp 5 dòng đúng thứ tự mục 5 phiếu: (chỉ tiêu, số liệu, số mẫu)."""
    lat = dict(latency.table())
    parts = [f"{name} TB {fmt(s.mean * 1000 if s.mean is not None else None, 0)} ms / p95 "
             f"{fmt(s.p95 * 1000 if s.p95 is not None else None, 0)} ms" for name, s in lat.items() if s.n]
    if nav_response.n:
        parts.append(f"goal→chạy TB {fmt(nav_response.mean, 2)} s")
    if ai_latency.n:
        parts.append(f"AI hỏi→đáp TB {fmt(ai_latency.mean, 2)} s")
    n_lat = sum(s.n for s in lat.values()) + nav_response.n + ai_latency.n
    odom_pct = stats(t.error_pct("ekf") for t in odom)
    n_loc_raw = getattr(loc, "count", getattr(loc, "n", 0)) if loc is not None else 0
    loc_txt = (f"định vị điểm cuối TB {fmt(getattr(loc, 'mean_abs', getattr(loc, 'mean', None)), 3)} m, "
               f"max {fmt(getattr(loc, 'max_abs', getattr(loc, 'max', None)), 3)} m") if n_loc_raw else ""
    odom_txt = f"odometry sai TB {fmt(odom_pct.mean, 1)} %, max {fmt(odom_pct.max, 1)} %" if odom_pct.n else ""
    n_loc = getattr(loc, "count", getattr(loc, "n", 0)) if loc is not None else 0
    det_ok = sum(1 for d in detections if d.correct)
    det_err = stats(abs(d.distance_error_m) for d in detections if d.distance_error_m is not None)
    det_txt = (f"nhận đúng {fmt(rate(det_ok, len(detections)), 1)} % ({det_ok}/{len(detections)}), "
               f"sai số khoảng cách TB {fmt(det_err.mean, 3)} m") if detections else ""
    judged = [c for c in commands if c.correct is not None]
    cmd_ok = sum(1 for c in judged if c.correct)
    cmd_parts = []
    if nav_attempts:
        cmd_parts.append(f"goal Nav2 {fmt(rate(nav_completed, nav_attempts), 1)} % ({nav_completed}/{nav_attempts})")
    if judged:
        cmd_parts.append(f"lệnh NL/giọng nói {fmt(rate(cmd_ok, len(judged)), 1)} % ({cmd_ok}/{len(judged)})")
    avoid_txt = (f"né thành công {fmt(avoid.avoid_rate, 1)} % ({avoid.avoided}/{avoid.with_obstacle}), "
                 f"dừng do vật cản {avoid.collisions}, gần nhất {fmt(avoid.min_clearance_m, 2)} m") if avoid.goals else ""
    return [
        ("1. Độ trễ", "; ".join(parts) or "chưa đo", str(n_lat)),
        ("2. Sai số odometry / định vị", "; ".join(p for p in (odom_txt, loc_txt) if p) or "chưa đo",
         f"{len(odom)} odom + {n_loc} định vị"),
        ("3. Tránh vật cản", avoid_txt or "chưa đo", str(avoid.goals)),
        ("4. Nhận diện", det_txt or "chưa đo", str(len(detections))),
        ("5. Tỷ lệ thực thi lệnh đúng", "; ".join(cmd_parts) or "chưa đo", f"{nav_attempts} goal + {len(judged)} lệnh"),
    ]


def markdown_table(header: Sequence[str], rows: Iterable[Sequence]) -> str:
    out = ["| " + " | ".join(header) + " |", "|" + "|".join("---" for _ in header) + "|"]
    for row in rows:
        out.append("| " + " | ".join(str(c).replace("|", "/") for c in row) + " |")
    return "\n".join(out)


def csv_text(header: Sequence[str], rows: Iterable[Sequence]) -> str:
    buf = io.StringIO()
    writer = csv.writer(buf)
    writer.writerow(header)
    writer.writerows(rows)
    return buf.getvalue()
