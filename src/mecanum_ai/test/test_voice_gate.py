"""ADR-135: Silero hai mức — cứu lệnh khi mic RDP Source yếu, không cứu chat/nhiễu."""
from pathlib import Path

from mecanum_ai.voice_gate import silero_asr_allowed, silero_text_allowed


def test_run_asr_only_above_action_floor():
    assert silero_asr_allowed(0.20, 0.20)
    assert silero_asr_allowed(0.35, 0.20)
    assert not silero_asr_allowed(0.19, 0.20)


def test_low_silero_rescues_move_and_stop_but_not_chat_or_noise():
    assert silero_text_allowed("tiến 20 cm", 0.25, 0.30)
    assert silero_text_allowed("dừng lại", 0.21, 0.30)
    assert not silero_text_allowed("hôm nay trời đẹp", 0.25, 0.30)
    assert not silero_text_allowed("subscribe kênh", 0.10, 0.30)


def test_normal_silero_accepts_chat():
    assert silero_text_allowed("yêu robot", 0.31, 0.30)
    assert silero_text_allowed("phía trước có gì", 0.50, 0.30)


def test_voice_node_drops_asr_if_tts_starts_mid_transcription():
    src = (Path(__file__).resolve().parents[1] / "mecanum_ai" / "voice_node.py").read_text(encoding="utf-8")
    assert "Bỏ kết quả ASR vì TTS đã bắt đầu trong lúc nhận dạng" in src
    assert "self.speaking_until = max(self.speaking_until" in src


def test_voice_node_allows_short_action_without_wake_but_rejects_background():
    src = (Path(__file__).resolve().parents[1] / "mecanum_ai" / "voice_node.py").read_text(encoding="utf-8")
    assert "needs_action(text) or fast_reply(text)" in src
    assert "ASR không wake word nhưng là lệnh ngắn" in src
    assert "MECANUM_VOICE_DOMAIN_FILTER" in src
    assert "ASR bỏ vì ngoài miền robot" in src
