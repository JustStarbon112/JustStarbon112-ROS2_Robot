"""STM32 reset/treo trên Pi gateway: telemetry dày (vừa reset) hoặc có lại sau im lặng ⇒ áp lại TEL,500; im lặng ⇒ đo được."""
from mecanum_robot.stm32_health import Stm32Health


def test_fast_telemetry_after_reset_requests_reconfigure_once():
    h = Stm32Health()
    t = 100.0
    for _ in range(30):                      # 17 Hz như firmware mặc định sau RESET
        h.frame(t)
        t += 0.058
    assert "Hz" in h.should_reconfigure(t)
    assert h.should_reconfigure(t + 1.0) == ""        # cooldown, không spam UART


def test_normal_2hz_does_not_reconfigure():
    h = Stm32Health()
    t = 0.0
    for _ in range(10):
        h.frame(t)
        t += 0.5
    assert h.should_reconfigure(t) == ""
    assert 1.5 <= h.rate_hz(t) <= 2.5


def test_silence_measured_and_resume_reconfigures():
    h = Stm32Health()
    assert h.silent_s(5.0) is None                    # chưa từng có frame
    h.frame(10.0)
    assert h.silent_s(16.0) == 6.0                    # treo 6 s
    h.frame(16.0)                                     # bấm RESET ⇒ có lại
    assert "im lặng" in h.should_reconfigure(16.1)
