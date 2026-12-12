"""Cổng Silero hai mức cho voice_node (ADR-135).

Micro WSLg ``RDP Source`` thường chỉ đạt Silero 30–40 % khi nói bình thường.
Mức 0.45 cũ chặn câu trước khi ASR, nên lệnh không bao giờ tới ``/ai/request``.

Chính sách:

* ``ratio < action_ratio``: bỏ trước ASR (quá giống tiếng ồn).
* ``action_ratio <= ratio < min_ratio``: vẫn chạy ASR để cứu lệnh, nhưng chỉ
  chấp nhận nếu câu là lệnh robot hoặc lệnh dừng; chat/nhiễu bị bỏ.
* ``ratio >= min_ratio``: chấp nhận như cũ.
"""
from __future__ import annotations

from .ai_intent import is_stop_command, needs_action


def silero_asr_allowed(ratio: float, action_ratio: float) -> bool:
    """Có đáng chạy ASR không (kể cả vùng Silero thấp để cứu lệnh)."""
    return float(ratio) >= float(action_ratio)


def silero_text_allowed(text: str, ratio: float, min_ratio: float) -> bool:
    """Sau ASR: câu chat chỉ qua khi Silero đủ cao; lệnh/dừng được cứu ở mức thấp."""
    if float(ratio) >= float(min_ratio):
        return True
    return needs_action(text) or is_stop_command(text)
