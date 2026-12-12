"""Thu âm thanh từ micro cho đăng ký/test giọng (ADR-113) — thuần numpy + soundcard.

Tách khỏi ``voice_speaker`` (chỉ làm embedding) để:
- ``enroll_speaker.py`` dùng chế độ HƯỚNG DẪN: từng câu một, Enter để bắt đầu, cắt im lặng;
- ``test_speaker.py`` dùng chế độ đo nhanh: một câu, in score, lặp nhiều lần.

Không gửi audio đi đâu; script tự lo file tạm khi cần.
"""
from __future__ import annotations

import numpy as np

SAMPLE_RATE = 16000
FRAME = 480                      # 30 ms


def list_microphones() -> list:
    import soundcard as sc
    return list(sc.all_microphones(include_loopback=False))


def select_microphone(device: str = "", index: int = -1):
    """Chọn micro theo tên (không phân biệt hoa thường) hoặc chỉ số; trả (mic, tên)."""
    mics = list_microphones()
    if not mics:
        raise RuntimeError("không thấy micro nào (WSLg/Windows microphone)")
    if device:
        needle = device.lower()
        for mic in mics:
            if needle in str(mic.name).lower():
                return mic, str(mic.name)
        raise RuntimeError(f"không thấy micro '{device}'; có: " + ", ".join(str(m.name) for m in mics))
    if 0 <= index < len(mics):
        return mics[index], str(mics[index].name)
    import soundcard as sc
    mic = sc.default_microphone() or mics[0]
    return mic, str(mic.name)


def record_fixed(mic, seconds: float, gain: float = 2.0, sample_rate: int = SAMPLE_RATE) -> np.ndarray:
    """Ghi đúng ``seconds`` giây (không cắt VAD) — dùng cho chế độ hướng dẫn."""
    frames = max(1, int(round(float(seconds) * sample_rate / FRAME)))
    chunks = []
    with mic.recorder(samplerate=sample_rate, channels=1, blocksize=FRAME) as rec:
        for _ in range(frames):
            frame = np.asarray(rec.record(numframes=FRAME)[:, 0], dtype=np.float32)
            if gain != 1.0:
                frame = np.clip(frame * gain, -1.0, 1.0)
            chunks.append(frame)
    return np.concatenate(chunks).astype(np.float32) if chunks else np.zeros(0, np.float32)


def frame_levels(audio: np.ndarray, frame: int = FRAME) -> np.ndarray:
    """Mức RMS của từng khung 30 ms."""
    x = np.asarray(audio, dtype=np.float32).reshape(-1)
    n = max(1, x.size // frame)
    trimmed = x[: n * frame].reshape(n, frame)
    return np.sqrt(np.mean(trimmed.astype(np.float64) ** 2, axis=1))


def trim_silence(audio: np.ndarray, min_rms: float = 0.004, frame: int = FRAME) -> np.ndarray:
    """Cắt im lặng ở đầu/cuối; trả về đoạn có tiếng (hoặc rỗng nếu toàn im lặng)."""
    x = np.asarray(audio, dtype=np.float32).reshape(-1)
    if x.size < frame:
        return x
    levels = frame_levels(x, frame)
    if levels.size == 0:
        return x
    peak = float(np.percentile(levels, 90))
    threshold = max(float(min_rms), 0.15 * peak)
    loud = np.flatnonzero(levels >= threshold)
    if loud.size == 0:
        return np.zeros(0, np.float32)
    start = int(loud[0]) * frame
    end = min(x.size, (int(loud[-1]) + 1) * frame)
    return x[start:end]


def speech_stats(audio: np.ndarray, min_rms: float = 0.004, frame: int = FRAME) -> dict:
    """Thống kê ngắn cho 1 mẫu: rms, peak, tỉ lệ khung có tiếng, số giây tiếng."""
    x = np.asarray(audio, dtype=np.float32).reshape(-1)
    if x.size == 0:
        return {"rms": 0.0, "peak": 0.0, "speech_ratio": 0.0, "speech_s": 0.0, "duration_s": 0.0}
    levels = frame_levels(x, frame)
    voiced = float((levels >= min_rms).mean()) if levels.size else 0.0
    return {"rms": float(np.sqrt(np.mean(x.astype(np.float64) ** 2))),
            "peak": float(np.max(np.abs(x))),
            "speech_ratio": round(voiced, 3),
            "speech_s": round(voiced * x.size / SAMPLE_RATE, 2),
            "duration_s": round(x.size / SAMPLE_RATE, 2)}
