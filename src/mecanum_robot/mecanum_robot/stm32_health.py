"""Theo dõi telemetry STM32 trên Pi gateway — phát hiện STM32 vừa khởi động lại / treo (thuần, test được).

Bối cảnh 2026-12-06: STM32 treo (sụt áp) ⇒ cổng serial vẫn mở nhưng im lặng; gateway chỉ cảnh báo khi STM32 *chưa từng* gửi.
Bấm RESET ⇒ firmware về telemetry mặc định 50 ms (~17 Hz) trong khi gateway chỉ gửi ``TEL,500`` một lần lúc mở cổng ⇒ telemetry dày
làm STM32 mất byte RX ⇒ lệnh WHEELRPM bị cắt ghép ⇒ bánh giật. Lớp này cho biết khi nào cần áp lại cấu hình telemetry/watchdog.
"""
from __future__ import annotations

from collections import deque


class Stm32Health:
    def __init__(self, window_s: float = 3.0, max_rate_hz: float = 5.0, silent_after_s: float = 3.0,
                 cooldown_s: float = 5.0) -> None:
        self.window_s = float(window_s)
        self.max_rate_hz = float(max_rate_hz)
        self.silent_after_s = float(silent_after_s)
        self.cooldown_s = float(cooldown_s)
        self.frames: deque[float] = deque()
        self.last_frame = 0.0
        self.was_silent = False
        self.resumed = False
        self.last_reconfig = -1e9

    def frame(self, now: float) -> None:
        if self.last_frame and now - self.last_frame > self.silent_after_s:
            self.resumed = True                       # có lại dữ liệu sau khi im lặng (vừa reset / hết treo)
        self.last_frame = now
        self.frames.append(now)
        while self.frames and now - self.frames[0] > self.window_s:
            self.frames.popleft()

    def rate_hz(self, now: float) -> float:
        while self.frames and now - self.frames[0] > self.window_s:
            self.frames.popleft()
        return len(self.frames) / self.window_s

    def silent_s(self, now: float) -> float | None:
        """Số giây im lặng kể từ frame cuối (None nếu chưa từng có frame)."""
        return None if not self.last_frame else now - self.last_frame

    def should_reconfigure(self, now: float) -> str:
        """Lý do cần gửi lại TEL/WATCHDOG ("" = không). Có cooldown để không spam UART."""
        if now - self.last_reconfig < self.cooldown_s:
            return ""
        reason = ""
        if self.resumed:
            reason = "STM32 có lại dữ liệu sau khi im lặng"
        elif len(self.frames) >= 3 and self.rate_hz(now) > self.max_rate_hz:
            reason = f"telemetry STM32 {self.rate_hz(now):.0f} Hz > {self.max_rate_hz:.0f} Hz (vừa khởi động lại?)"
        if reason:
            self.resumed = False
            self.last_reconfig = now
        return reason
