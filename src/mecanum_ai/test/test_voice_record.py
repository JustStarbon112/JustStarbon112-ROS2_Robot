"""ADR-113: cơ chế thu âm cho đăng ký/test giọng — cắt im lặng, thống kê, chọn micro (không cần micro thật)."""
import numpy as np
import pytest

from mecanum_ai.voice_record import FRAME, SAMPLE_RATE, frame_levels, speech_stats, trim_silence


def _tone(seconds: float, freq: float = 220.0, amp: float = 0.2, sr: int = SAMPLE_RATE) -> np.ndarray:
    t = np.arange(int(seconds * sr), dtype=np.float32) / sr
    return (amp * np.sin(2 * np.pi * freq * t)).astype(np.float32)


def test_frame_levels_and_trim_silence_removes_leading_and_trailing():
    sr = SAMPLE_RATE
    silence = np.zeros(int(0.5 * sr), np.float32)
    speech = _tone(1.0)
    audio = np.concatenate([silence, speech, silence])
    trimmed = trim_silence(audio, min_rms=0.004)
    assert trimmed.size < audio.size
    assert trimmed.size >= speech.size * 0.9
    # đầu/cuối đã cắt ⇒ không còn khung im lặng dài
    assert frame_levels(trimmed)[0] >= 0.004


def test_trim_silence_returns_empty_for_pure_silence():
    assert trim_silence(np.zeros(int(2 * SAMPLE_RATE), np.float32)).size == 0


def test_trim_silence_keeps_short_clip_untouched():
    tiny = np.zeros(10, np.float32)
    assert trim_silence(tiny).size == 10


def test_speech_stats_reports_rms_peak_and_ratio():
    audio = np.concatenate([np.zeros(int(0.4 * SAMPLE_RATE), np.float32), _tone(1.2, amp=0.3)])
    st = speech_stats(audio, min_rms=0.004)
    assert st["duration_s"] == pytest.approx(1.6, abs=0.05)
    assert st["peak"] == pytest.approx(0.3, abs=0.02)
    assert 0.0 < st["speech_ratio"] <= 1.0
    assert st["rms"] > 0.0


def test_speech_stats_empty_audio():
    st = speech_stats(np.zeros(0, np.float32))
    assert st["rms"] == 0.0 and st["duration_s"] == 0.0 and st["speech_ratio"] == 0.0


def test_frame_levels_shape():
    audio = _tone(0.5)
    levels = frame_levels(audio)
    assert levels.size == audio.size // FRAME
    assert np.all(levels > 0)
