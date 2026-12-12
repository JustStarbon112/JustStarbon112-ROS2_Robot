"""Pure metric helpers for the dashboard motion-test tab.

This module deliberately has no ROS or Qt imports.  The dashboard feeds it
measured Nav2/AMCL/odometry/LiDAR samples; keeping the arithmetic here makes
the report numbers testable without hardware.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Optional, Sequence, Tuple


@dataclass(frozen=True)
class TestPoint:
    """One waypoint from the normalized map's destinations file."""

    label: str
    x: float
    y: float
    theta: float
    attempts: int = 1


@dataclass(frozen=True)
class PlannedAttempt:
    """One goal in the execution order (point + 1-based attempt number)."""

    point: TestPoint
    attempt_index: int


@dataclass(frozen=True)
class PoseError:
    """Signed final-pose error relative to the requested Nav2 goal."""

    x_m: float
    y_m: float
    theta_rad: float
    endpoint_m: float


@dataclass(frozen=True)
class MetricStats:
    """Mean/max/std for one signed error series."""

    count: int
    mean: float
    max_abs: float
    std: float
    mean_abs: float


@dataclass(frozen=True)
class TestResult:
    """Measured result of one NavigateToPose attempt."""

    point_label: str
    attempt_index: int
    success: bool
    collision: bool = False
    latency_s: Optional[float] = None
    x_error_m: Optional[float] = None
    y_error_m: Optional[float] = None
    theta_error_deg: Optional[float] = None
    endpoint_error_m: Optional[float] = None
    odom_drift_m: Optional[float] = None
    min_clearance_m: Optional[float] = None
    recoveries: int = 0
    response_s: Optional[float] = None       # gửi goal ⇒ robot bắt đầu chuyển động (độ trễ, phiếu giao đề tài mục 5)


@dataclass(frozen=True)
class PointSummary:
    """Per-waypoint counters used by the tab's result table."""

    label: str
    attempts: int
    completed: int
    collisions: int
    completion_rate: float
    endpoint_mean_m: Optional[float]
    endpoint_max_m: Optional[float]


@dataclass(frozen=True)
class TestSummary:
    """Whole-session counters and error statistics."""

    attempts: int
    completed: int
    collisions: int
    completion_rate: float
    latency_mean_s: Optional[float]
    latency_max_s: Optional[float]
    min_clearance_m: Optional[float]
    recoveries: int
    x: MetricStats
    y: MetricStats
    theta: MetricStats
    endpoint: MetricStats
    odom_drift: MetricStats
    per_point: Tuple[PointSummary, ...]


def normalize_angle(angle_rad: float) -> float:
    """Wrap an angle to [-pi, pi]."""

    return math.atan2(math.sin(float(angle_rad)), math.cos(float(angle_rad)))


def pose_error(
    target: Sequence[float],
    final: Sequence[float],
) -> PoseError:
    """Return signed X/Y/theta and Euclidean endpoint errors.

    ``target`` and ``final`` are ``(x, y, theta_rad)``.  The theta error is
    wrapped so a turn across +/-pi is not reported as almost 360 degrees.
    """

    if len(target) < 3 or len(final) < 3:
        raise ValueError("pose must contain (x, y, theta)")
    ex = float(final[0]) - float(target[0])
    ey = float(final[1]) - float(target[1])
    eth = normalize_angle(float(final[2]) - float(target[2]))
    return PoseError(ex, ey, eth, math.hypot(ex, ey))


def odom_drift_m(
    start_map: Sequence[float],
    end_map: Sequence[float],
    start_odom: Sequence[float],
    end_odom: Sequence[float],
) -> float:
    """Compare map-frame and odom-frame displacement for one attempt.

    The value is ``||delta_map - delta_odom||``; it is not an absolute pose
    difference because odom and map have different origins.
    """

    if min(len(start_map), len(end_map), len(start_odom), len(end_odom)) < 2:
        raise ValueError("pose must contain (x, y)")
    dmx = float(end_map[0]) - float(start_map[0])
    dmy = float(end_map[1]) - float(start_map[1])
    dox = float(end_odom[0]) - float(start_odom[0])
    doy = float(end_odom[1]) - float(start_odom[1])
    return math.hypot(dmx - dox, dmy - doy)


def min_scan_range(
    ranges: Iterable[float],
    range_min: float = 0.0,
    range_max: float = math.inf,
) -> Optional[float]:
    """Return the smallest finite, in-range LiDAR sample.

    ``None`` means the scan contained no usable samples, so the UI can show
    ``--`` instead of reporting a fake zero clearance.
    """

    lo = float(range_min)
    hi = float(range_max)
    best: Optional[float] = None
    for raw in ranges:
        try:
            value = float(raw)
        except (TypeError, ValueError):
            continue
        if not math.isfinite(value) or value < lo or value > hi:
            continue
        if best is None or value < best:
            best = value
    return best


def metric_stats(values: Iterable[Optional[float]]) -> MetricStats:
    """Calculate count/mean/max-abs/sample-std/mean-abs for a series."""

    clean = []
    for value in values:
        if value is None:
            continue
        try:
            numeric = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(numeric):
            clean.append(numeric)
    count = len(clean)
    if not count:
        return MetricStats(0, 0.0, 0.0, 0.0, 0.0)
    mean = sum(clean) / count
    max_abs = max(abs(value) for value in clean)
    mean_abs = sum(abs(value) for value in clean) / count
    if count < 2:
        std = 0.0
    else:
        variance = sum((value - mean) ** 2 for value in clean) / (count - 1)
        std = math.sqrt(variance)
    return MetricStats(count, mean, max_abs, std, mean_abs)


def build_attempt_plan(points: Sequence[TestPoint]) -> Tuple[PlannedAttempt, ...]:
    """Build a round-robin A/B/C plan with a per-point attempt count.

    Example: A=3, B=2, C=1 -> A,B,C / A,B / A.  Points with attempts <= 0
    are ignored.
    """

    usable = [point for point in points if int(point.attempts) > 0]
    if not usable:
        return ()
    max_attempts = max(int(point.attempts) for point in usable)
    plan = []
    for round_index in range(max_attempts):
        for point in usable:
            if round_index < int(point.attempts):
                plan.append(PlannedAttempt(point, round_index + 1))
    return tuple(plan)


def completion_rate(completed: int, attempts: int) -> float:
    """Return completed/attempts in [0, 1]."""

    attempts = max(0, int(attempts))
    if attempts == 0:
        return 0.0
    return max(0.0, min(1.0, float(completed) / attempts))


def _point_summary(label: str, rows: Sequence[TestResult]) -> PointSummary:
    completed_rows = [row for row in rows if row.success]
    endpoint_values = [
        float(row.endpoint_error_m)
        for row in completed_rows
        if row.endpoint_error_m is not None
    ]
    return PointSummary(
        label=label,
        attempts=len(rows),
        completed=len(completed_rows),
        collisions=sum(1 for row in rows if row.collision),
        completion_rate=completion_rate(len(completed_rows), len(rows)),
        endpoint_mean_m=(sum(endpoint_values) / len(endpoint_values))
        if endpoint_values
        else None,
        endpoint_max_m=max(endpoint_values) if endpoint_values else None,
    )


def summarize_results(
    results: Sequence[TestResult],
    points: Sequence[TestPoint] = (),
) -> TestSummary:
    """Aggregate runs for the KPI cards, tables, and charts.

    Pose accuracy and odom-drift statistics use only successful attempts:
    a failed/aborted run has no meaningful "final error".  Counters still
    include every recorded attempt, including collision failures.
    """

    rows = list(results)
    completed_rows = [row for row in rows if row.success]
    attempts = len(rows)
    completed = len(completed_rows)
    collisions = sum(1 for row in rows if row.collision)

    latency_values = [
        float(row.latency_s) for row in rows if row.latency_s is not None
    ]
    latency_mean = (
        sum(latency_values) / len(latency_values) if latency_values else None
    )
    latency_max = max(latency_values) if latency_values else None

    clearances = [
        float(row.min_clearance_m)
        for row in rows
        if row.min_clearance_m is not None
    ]

    labels = []
    for point in points:
        if point.label not in labels:
            labels.append(point.label)
    for row in rows:
        if row.point_label not in labels:
            labels.append(row.point_label)
    per_point = tuple(
        _point_summary(
            label,
            [row for row in rows if row.point_label == label],
        )
        for label in labels
    )

    return TestSummary(
        attempts=attempts,
        completed=completed,
        collisions=collisions,
        completion_rate=completion_rate(completed, attempts),
        latency_mean_s=latency_mean,
        latency_max_s=latency_max,
        min_clearance_m=min(clearances) if clearances else None,
        recoveries=sum(int(row.recoveries) for row in rows),
        x=metric_stats(row.x_error_m for row in completed_rows),
        y=metric_stats(row.y_error_m for row in completed_rows),
        theta=metric_stats(row.theta_error_deg for row in completed_rows),
        endpoint=metric_stats(row.endpoint_error_m for row in completed_rows),
        odom_drift=metric_stats(row.odom_drift_m for row in completed_rows),
        per_point=per_point,
    )
