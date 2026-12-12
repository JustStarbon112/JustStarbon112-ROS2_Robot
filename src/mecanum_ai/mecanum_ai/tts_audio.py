"""Làm giọng đọc to, rõ, không rè trước khi phát ra loa (ADR-037 bổ sung) — numpy + scipy, không phụ thuộc ROS.

Đo 2026-11-18 (VieNeu "Thùy Dung"): 24 kHz mono, RMS −20 dBFS (nhỏ), gần như không có năng lượng > 6 kHz (đục); phát thẳng 24 kHz
mono vào loa ảo WSLg (RDP) với khối đệm nhỏ ⇒ rè/lụp bụp, chữ đầu bị cắt. Chuỗi xử lý:
  lọc thông cao 80 Hz → resample đa pha 48 kHz → nâng dải rõ chữ (shelf ~3 kHz) → nén nhẹ + chuẩn hoá loudness
  → giới hạn đỉnh mềm (không clip) → fade + đệm im đầu/cuối → stereo.
"""
from __future__ import annotations

import os

import numpy as np

OUT_RATE = 48000
TARGET_RMS_DBFS = -14.0          # ~ mức giọng trợ lý điện thoại (to, rõ) — chỉnh thêm bằng MECANUM_TTS_GAIN_DB
PEAK_DBFS = -1.0
LEAD_SILENCE_S = 0.15
TAIL_SILENCE_S = 0.10


def _db(x: float) -> float:
    return 20.0 * np.log10(max(float(x), 1e-12))


def _high_shelf(x: np.ndarray, rate: int, f0: float = 3000.0, gain_db: float = 4.0) -> np.ndarray:
    """Shelf cao bậc 2 (RBJ cookbook) — làm sáng phụ âm (s, t, ch) ⇒ rõ chữ hơn."""
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        from scipy.signal import lfilter
    a = 10 ** (gain_db / 40.0)
    w0 = 2 * np.pi * f0 / rate
    cos, sin = np.cos(w0), np.sin(w0)
    alpha = sin / 2 * np.sqrt(2.0)
    b0 = a * ((a + 1) + (a - 1) * cos + 2 * np.sqrt(a) * alpha)
    b1 = -2 * a * ((a - 1) + (a + 1) * cos)
    b2 = a * ((a + 1) + (a - 1) * cos - 2 * np.sqrt(a) * alpha)
    a0 = (a + 1) - (a - 1) * cos + 2 * np.sqrt(a) * alpha
    a1 = 2 * ((a - 1) - (a + 1) * cos)
    a2 = (a + 1) - (a - 1) * cos - 2 * np.sqrt(a) * alpha
    return lfilter([b0 / a0, b1 / a0, b2 / a0], [1.0, a1 / a0, a2 / a0], x)


def _low_shelf(x: np.ndarray, rate: int, f0: float = 250.0, gain_db: float = 2.0) -> np.ndarray:
    """Shelf thấp bậc 2 (RBJ) — thêm độ ấm/dày cho giọng, bớt cảm giác "thô mỏng"."""
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        from scipy.signal import lfilter
    a = 10 ** (gain_db / 40.0)
    w0 = 2 * np.pi * f0 / rate
    cos, sin = np.cos(w0), np.sin(w0)
    alpha = sin / 2 * np.sqrt(2.0)
    b0 = a * ((a + 1) - (a - 1) * cos + 2 * np.sqrt(a) * alpha)
    b1 = 2 * a * ((a - 1) - (a + 1) * cos)
    b2 = a * ((a + 1) - (a - 1) * cos - 2 * np.sqrt(a) * alpha)
    a0 = (a + 1) + (a - 1) * cos + 2 * np.sqrt(a) * alpha
    a1 = -2 * ((a - 1) + (a + 1) * cos)
    a2 = (a + 1) + (a - 1) * cos - 2 * np.sqrt(a) * alpha
    return lfilter([b0 / a0, b1 / a0, b2 / a0], [1.0, a1 / a0, a2 / a0], x)


def _deess(x: np.ndarray, rate: int, amount_db: float = 4.0) -> np.ndarray:
    """Giảm tiếng xì ở 5–9 kHz khi nó trội (phụ âm s/x) — nguồn chính của cảm giác "gắt"."""
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        from scipy.signal import butter, sosfilt
    band = sosfilt(butter(2, [5000, 9000], btype="bandpass", fs=rate, output="sos"), x)
    win = max(1, int(rate * 0.005))
    env_b = np.sqrt(np.convolve(band * band, np.ones(win) / win, mode="same") + 1e-12)
    env_x = np.sqrt(np.convolve(x * x, np.ones(win) / win, mode="same") + 1e-12)
    ratio = np.clip(env_b / env_x, 0.0, 1.0)                   # phần xì chiếm bao nhiêu
    reduce = 1.0 - (1.0 - 10 ** (-amount_db / 20.0)) * np.clip((ratio - 0.25) / 0.35, 0.0, 1.0)
    return x - band * (1.0 - reduce)


TONES = {   # (nâng âm cao dB @3 kHz, độ ấm dB @250 Hz, giảm xì dB)
    "am": (1.0, 2.0, 4.0),       # mặc định: mềm, ấm, không gắt (người dùng thấy "sáng" vẫn thô)
    "sang": (4.0, 0.0, 0.0),     # rõ chữ, sắc hơn
    "goc": (0.0, 0.0, 0.0),      # giữ nguyên âm sắc (giọng neural đám mây đã sạch — ADR-038)
}


def _compress(x: np.ndarray, rate: int, threshold_db: float = -24.0, ratio: float = 2.5) -> np.ndarray:
    """Nén nhẹ theo đường bao RMS 10 ms: âm nhỏ (cuối câu) nghe rõ hơn khi tăng loudness."""
    win = max(1, int(rate * 0.010))
    env = np.sqrt(np.convolve(x * x, np.ones(win) / win, mode="same") + 1e-12)
    level = 20 * np.log10(env)
    over = np.maximum(0.0, level - threshold_db)
    gain_db = -over * (1.0 - 1.0 / ratio)
    # làm mượt hệ số (attack/release ~ 20 ms) để không tạo tiếng rè do gain nhảy
    k = max(1, int(rate * 0.020))
    gain_db = np.convolve(gain_db, np.ones(k) / k, mode="same")
    return x * (10 ** (gain_db / 20.0))


def _soft_limit(x: np.ndarray, peak_dbfs: float) -> np.ndarray:
    """Giới hạn đỉnh mềm (tanh) — không cắt cứng ⇒ không méo rè."""
    ceiling = 10 ** (peak_dbfs / 20.0)
    return ceiling * np.tanh(x / ceiling)


def prepare_for_speaker(audio, rate: int, gain_db: float | None = None, stereo: bool = True, tone: str | None = None):
    """Âm thanh TTS thô ⇒ (mảng float32 48 kHz [N] hoặc [N, 2], 48000) to, rõ, an toàn cho loa WSLg."""
    import warnings
    from math import gcd
    with warnings.catch_warnings():     # scipy 1.8 hệ thống cảnh báo numpy 1.26 của venv — hàm dùng ở đây vẫn đúng
        warnings.simplefilter("ignore")
        from scipy.signal import butter, resample_poly, sosfilt
    x = np.asarray(audio, dtype=np.float64).reshape(-1)
    x = np.nan_to_num(x)
    if x.size == 0:
        x = np.zeros(int(rate * 0.05))
    x = x - float(np.mean(x))
    x = sosfilt(butter(2, 80.0, btype="highpass", fs=rate, output="sos"), x)
    if rate != OUT_RATE:
        g = gcd(int(rate), OUT_RATE)
        x = resample_poly(x, OUT_RATE // g, int(rate) // g)
    bright, warm, deess = TONES.get(os.environ.get("MECANUM_TTS_TONE", tone or "am"), TONES["am"])
    if bright:
        x = _high_shelf(x, OUT_RATE, gain_db=bright)
    if warm:
        x = _low_shelf(x, OUT_RATE, gain_db=warm)
    if deess:
        x = _deess(x, OUT_RATE, deess)
    x = _compress(x, OUT_RATE)
    if gain_db is None:
        gain_db = float(os.environ.get("MECANUM_TTS_GAIN_DB", "0") or 0)
    voiced = x[np.abs(x) > 1e-4]
    rms = np.sqrt(np.mean(voiced ** 2)) if voiced.size else 0.0
    if rms > 0:
        x = x * 10 ** ((TARGET_RMS_DBFS + gain_db - _db(rms)) / 20.0)
    x = _soft_limit(x, PEAK_DBFS)
    fade = int(OUT_RATE * 0.010)
    if x.size > 2 * fade:
        ramp = np.linspace(0.0, 1.0, fade)
        x[:fade] *= ramp
        x[-fade:] *= ramp[::-1]
    x = np.concatenate([np.zeros(int(OUT_RATE * LEAD_SILENCE_S)), x, np.zeros(int(OUT_RATE * TAIL_SILENCE_S))])
    x = x.astype(np.float32)
    return (np.stack([x, x], axis=1) if stereo else x), OUT_RATE
