"""Pure metric tests for the motion-test tab."""

import math

import pytest

from mecanum_robot.motion_test import (
    TestPoint as _TestPoint,
    TestResult as _TestResult,
    build_attempt_plan,
    metric_stats,
    min_scan_range,
    odom_drift_m,
    pose_error,
    summarize_results,
)


def test_pose_error_axes_theta_and_endpoint():
    error = pose_error((1.0, 2.0, math.pi), (1.1, 1.9, -math.pi + 0.1))
    assert error.x_m == pytest.approx(0.1)
    assert error.y_m == pytest.approx(-0.1)
    assert error.theta_rad == pytest.approx(0.1)
    assert error.endpoint_m == pytest.approx(math.hypot(0.1, -0.1))


def test_metric_stats_mean_max_std_mean_abs():
    stats = metric_stats([1.0, -2.0, 3.0])
    assert stats.count == 3
    assert stats.mean == pytest.approx(2.0 / 3.0)
    assert stats.max_abs == pytest.approx(3.0)
    assert stats.std == pytest.approx(math.sqrt(19.0 / 3.0))
    assert stats.mean_abs == pytest.approx(2.0)
    empty = metric_stats([None, float("nan")])
    assert empty.count == 0 and empty.mean == 0.0


def test_odom_drift_compares_displacements():
    # Map displacement (1, 0); odom displacement (0.9, 0.1).
    drift = odom_drift_m((0, 0), (1, 0), (10, 10), (10.9, 10.1))
    assert drift == pytest.approx(math.hypot(0.1, -0.1))


def test_min_scan_range_filters_invalid_samples():
    assert min_scan_range([float("nan"), 0.0, 0.8, 0.4, 99.0], 0.05, 10.0) == pytest.approx(0.4)
    assert min_scan_range([None, float("inf")], 0.05, 10.0) is None


def test_attempt_plan_is_round_robin_with_unequal_counts():
    points = [
        _TestPoint("A", 0, 0, 0, 3),
        _TestPoint("B", 1, 0, 0, 2),
        _TestPoint("C", 2, 0, 0, 1),
    ]
    plan = build_attempt_plan(points)
    assert [(item.point.label, item.attempt_index) for item in plan] == [
        ("A", 1), ("B", 1), ("C", 1), ("A", 2), ("B", 2), ("A", 3),
    ]


def test_summary_counts_all_attempts_but_errors_only_completed():
    points = [_TestPoint("A", 0, 0, 0, 2), _TestPoint("B", 1, 0, 0, 1)]
    results = [
        _TestResult("A", 1, True, latency_s=2.0, x_error_m=0.1, y_error_m=0.0,
                   theta_error_deg=1.0, endpoint_error_m=0.1, odom_drift_m=0.02,
                   min_clearance_m=0.5, recoveries=0),
        _TestResult("B", 1, False, collision=True, latency_s=3.0,
                   min_clearance_m=0.2, recoveries=2),
        _TestResult("A", 2, True, latency_s=4.0, x_error_m=0.3, y_error_m=0.0,
                   theta_error_deg=3.0, endpoint_error_m=0.3, odom_drift_m=0.04,
                   min_clearance_m=0.4, recoveries=1),
    ]
    summary = summarize_results(results, points)
    assert (summary.attempts, summary.completed, summary.collisions) == (3, 2, 1)
    assert summary.completion_rate == pytest.approx(2.0 / 3.0)
    assert summary.latency_mean_s == pytest.approx(3.0)
    assert summary.latency_max_s == pytest.approx(4.0)
    assert summary.min_clearance_m == pytest.approx(0.2)
    assert summary.recoveries == 3
    assert summary.x.count == 2 and summary.x.mean == pytest.approx(0.2)
    assert summary.endpoint.mean == pytest.approx(0.2)
    assert summary.endpoint.max_abs == pytest.approx(0.3)
    assert summary.odom_drift.mean == pytest.approx(0.03)
    by_label = {row.label: row for row in summary.per_point}
    assert by_label["A"].attempts == 2 and by_label["A"].completed == 2
    assert by_label["B"].attempts == 1 and by_label["B"].collisions == 1
    assert by_label["B"].endpoint_mean_m is None


def test_attempt_plan_global_loop_visits_each_point_n_times():
    points = [_TestPoint("A", 0, 0, 0, 2), _TestPoint("B", 1, 0, 0, 2),
              _TestPoint("C", 2, 0, 0, 2)]
    plan = build_attempt_plan(points)
    assert [(item.point.label, item.attempt_index) for item in plan] == [
        ("A", 1), ("B", 1), ("C", 1), ("A", 2), ("B", 2), ("C", 2),
    ]
