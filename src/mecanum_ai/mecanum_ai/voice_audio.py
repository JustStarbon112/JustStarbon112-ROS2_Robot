"""Tiền xử lý âm thanh cho voice_node (ADR-104).

Mục tiêu: giảm ù/ồn quạt và tiếng nền trước Silero/ASR nhưng **không** làm mất
phụ âm tiếng Việt. Chỉ dùng numpy/scipy, không thêm model/dependency.

- band-pass 80–7000 Hz (bỏ DC, ù trầm và hiss cao);
- notch 50/60 Hz cho nguồn điện;
- chuẩn hoá nhẹ do ``normalize_audio`` của voice_vad đảm nhiệm.
"""
from __future__ import annotations

import numpy as np


def preprocess_audio(audio: np.ndarray, rate: int = 16000, spectral_gate: bool = True) -> np.ndarray:
    """Lọc nhẹ một câu trước Silero/ASR; trả cùng độ dài, không NaN."""
    x = np.asarray(audio, dtype=np.float32).reshape(-1)
    if x.size < max(64, int(rate * 0.05)):
        return x
    try:
        from scipy.signal import butter, filtfilt, iirnotch, istft, sosfiltfilt, stft

        nyq = max(1.0, float(rate) / 2.0)
        low = min(80.0, nyq * 0.5) / nyq
        high = min(7000.0, nyq * 0.95) / nyq
        if 0.0 < low < high < 1.0:
            sos = butter(2, [low, high], btype="bandpass", output="sos")
            y = sosfiltfilt(sos, x)
        else:
            y = x
        # Notch chỉ khi đủ dài; tần số 50/60 Hz nằm trong dải thoại thấp.
        for freq in (50.0, 60.0):
            if freq < nyq * 0.9 and y.size >= 3 * int(rate):
                b, a = iirnotch(freq, 30.0, fs=float(rate))
                y = filtfilt(b, a, y)
        if spectral_gate and y.size >= int(rate * 0.25):
            # Giảm nền dải rộng (quạt/điều hoà) bằng spectral subtraction mềm.
            f, _t, z = stft(y, fs=float(rate), nperseg=512, noverlap=384)
            mag = np.abs(z)
            noise = np.percentile(mag, 20, axis=1, keepdims=True)
            mask = np.clip((mag - 1.35 * noise) / (mag + 1e-8), 0.0, 1.0)
            _f, gated = istft(z * mask, fs=float(rate), nperseg=512, noverlap=384)
            if gated.size:
                y = gated[:y.size]
        return np.nan_to_num(y, nan=0.0, posinf=0.0, neginf=0.0).astype(np.float32)
    except Exception:  # noqa: BLE001 - thiếu scipy/ngắn bất thường: giữ nguyên
        return x
