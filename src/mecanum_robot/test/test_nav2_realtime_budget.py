"""Guard cấu hình nhịp realtime đã đo trên laptop (2026-11-25 01:07, cập nhật ADR-075 2026-11-28).

Log user: ``BehaviorTreeEngine: tick rate 50.00 exceeded``,
``controller_server: Control loop missed 10.0000Hz`` và ``ekf_node: Failed to
meet update rate (50-77 ms)``. BT vẫn 25 Hz; ADR-075 nâng controller lên 20 Hz
nhưng giảm batch để tải MPPI thấp hơn ngưỡng 10 Hz x 1000 mẫu từng gây miss.
Limits tốc độ và critic an toàn vẫn không đụng (ADR-025/044).
"""

from pathlib import Path

CONFIG = Path(__file__).resolve().parents[1] / "config"
NAV2 = (CONFIG / "nav2_params.yaml").read_text(encoding="utf-8")
EKF = (CONFIG / "ekf.yaml").read_text(encoding="utf-8")


def test_bt_tick_rate_is_reduced_to_25hz():
    assert "bt_loop_duration: 40" in NAV2
    assert "bt_loop_duration: 20" not in NAV2


def test_controller_20hz_per_adr075():
    assert "controller_frequency: 20.0" in NAV2
    assert "controller_frequency: 10.0" not in NAV2
    # ADR-075: tăng nhịp nhưng giảm tải để không lặp lại "missed rate".
    assert "ADR-075" in NAV2


def test_mppi_batch_below_previous_miss_workload():
    # ADR-075 fallback: 20 Hz x 400 x 20 = 160k points/s.
    assert "batch_size: 400" in NAV2
    assert "batch_size: 500" not in NAV2
    assert "batch_size: 1000" not in NAV2
    assert "batch_size: 2000" not in NAV2
    # Horizon không đổi: 20 bước * 0.1 s = 2.0 s.
    assert "model_dt: 0.1" in NAV2
    assert "time_steps: 20" in NAV2
    # Giới hạn vận tốc và lề an toàn không đụng (ADR-025/044/075).
    assert "vx_max: 0.25" in NAV2
    assert "vy_max: 0.18" in NAV2
    assert "wz_max: 1.1" in NAV2
    assert "collision_margin_distance: 0.03" in NAV2
    assert "critical_weight: 10.0" in NAV2


def test_ekf_budget_is_10hz_without_diagnostics_flood():
    assert "frequency: 10.0" in EKF
    assert "frequency: 20.0" not in EKF
    assert "print_diagnostics: false" in EKF
    # TF vẫn được dự báo tới giờ hiện tại; không đổi sensor timeout hay 2D mode.
    assert "predict_to_current_time: true" in EKF
    assert "sensor_timeout: 0.25" in EKF
    assert "two_d_mode: true" in EKF
