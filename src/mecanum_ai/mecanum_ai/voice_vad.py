"""Tách câu nói từ micro luôn mở (ADR-030 bổ sung) — VAD năng lượng thích nghi + lọc câu nhận dạng. Thuần numpy, có test.

Micro qua WSLg ("RDP Source") có mức rất nhỏ khi im (RMS ~1e-4) và thay đổi theo máy ⇒ ngưỡng = max(ồn nền × ``ratio``, ``min_rms``),
ồn nền cập nhật chậm khi không có tiếng nói. Một câu: bắt đầu khi ≥ ``start_frames`` khung liên tiếp có tiếng, kết thúc khi im
``end_silence_s``, tối đa ``max_s``; giữ ``preroll_s`` trước điểm bắt đầu để không mất âm đầu.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np

SAMPLE_RATE = 16000
FRAME = 480                      # 30 ms


@dataclass
class VadConfig:
    ratio: float = 3.0
    min_rms: float = 0.004
    start_frames: int = 5        # 150 ms
    end_silence_s: float = 0.4     # ADR-099: 0.6 ⇒ 0.4 s; VAD 2 tầng vẫn lọc câu rác
    max_s: float = 10.0
    min_s: float = 0.35
    preroll_s: float = 0.3
    noise_alpha: float = 0.05


def rms(frame: np.ndarray) -> float:
    x = np.asarray(frame, dtype=np.float32).reshape(-1)
    return float(np.sqrt(np.mean(x * x))) if x.size else 0.0


class Segmenter:
    """Nhận khung 30 ms, trả mảng float32 của một câu khi câu kết thúc (ngược lại None)."""

    def __init__(self, cfg: VadConfig = VadConfig()):
        self.cfg = cfg
        self.noise = cfg.min_rms / cfg.ratio
        self.pre = deque(maxlen=max(1, int(cfg.preroll_s * SAMPLE_RATE / FRAME)))
        self.reset()

    def reset(self) -> None:
        self.active = False
        self.loud_run = 0
        self.silence = 0
        self.buf: list = []
        self.level = 0.0

    @property
    def threshold(self) -> float:
        return max(self.noise * self.cfg.ratio, self.cfg.min_rms)

    def flush(self):
        """Micro vừa tắt: trả đoạn đang ghi dở (đủ ``min_s``) thay vì bỏ — người dùng hay bấm tắt ngay sau khi hỏi (2026-11-19)."""
        audio = np.concatenate(self.buf) if self.active and getattr(self, "buf", None) else None
        self.reset()
        self.pre.clear()
        if audio is None or len(audio) / SAMPLE_RATE < self.cfg.min_s:
            return None
        return audio

    def push(self, frame: np.ndarray):
        f = np.asarray(frame, dtype=np.float32).reshape(-1)
        self.level = rms(f)
        loud = self.level >= self.threshold
        if not self.active:
            if not loud:
                self.noise += self.cfg.noise_alpha * (self.level - self.noise)
            self.loud_run = self.loud_run + 1 if loud else 0
            self.pre.append(f)
            if self.loud_run >= self.cfg.start_frames:
                self.active, self.silence = True, 0
                self.buf = list(self.pre)
            return None
        self.buf.append(f)
        self.silence = 0 if loud else self.silence + 1
        dur = len(self.buf) * FRAME / SAMPLE_RATE
        if self.silence * FRAME / SAMPLE_RATE >= self.cfg.end_silence_s or dur >= self.cfg.max_s:
            audio = np.concatenate(self.buf)
            self.reset()
            self.pre.clear()
            if len(audio) / SAMPLE_RATE < self.cfg.min_s:
                return None
            return audio
        return None


# Câu "ảo" quen thuộc của Whisper khi chỉ có tiếng ồn (dữ liệu YouTube tiếng Việt).
HALLUCINATIONS = ("subscribe", "đăng ký kênh", "cảm ơn các bạn đã xem", "cảm ơn các bạn đã theo dõi", "ghiền mì gõ",
                  "hẹn gặp lại các bạn", "like và share", "vietsub", "phụ đề")


def accept_transcript(text: str, no_speech_prob: float = 0.0, avg_logprob: float = 0.0) -> bool:
    """Chỉ gửi cho AI câu đủ tin cậy — tránh tiếng ồn biến thành lệnh.

    ADR-104: siết từ 0.6/-1.2 xuống 0.4/-0.8. Log thật cho thấy tiếng ồn
    phòng vẫn tạo câu dài kiểu "từng ngày tôi lại mệt mỏi…" nếu để lỏng.
    """
    t = " ".join(str(text or "").split()).strip(" .,!?…").lower()
    if len(t) < 2 or no_speech_prob > 0.4 or avg_logprob < -0.6:
        return False
    if any(h in t for h in HALLUCINATIONS):
        return False
    # Câu rác rất dài không có từ khoá robot thường là ảo giác của Whisper.
    words = t.split()
    if len(words) > 35 and not any(w in t for w in ("robot", "mecanum", "tiến", "lùi", "quay",
                                                     "dừng", "phía trước", "bản đồ", "trạm", "pin")):
        return False
    # Lặp từ vô nghĩa kiểu "xỉn dào xỉn dào xỉn dào".
    if len(words) >= 4 and len(set(words)) <= max(2, len(words) // 2):
        return False
    return True


def _plain_text(text: str) -> str:
    """Chữ thường, bỏ dấu, bỏ ký tự — để so wake word không phụ thuộc dấu/hoa thường."""
    import re
    import unicodedata
    t = unicodedata.normalize("NFD", str(text or "").lower().replace("đ", "d"))
    t = "".join(c for c in t if unicodedata.category(c) != "Mn")
    return " ".join(re.sub(r"[^a-z0-9 ]", " ", t).split())


def contains_wake_word(text: str, wake_word: str) -> bool:
    """True nếu câu có wake word (rỗng = luôn true, giữ hành vi nói trực tiếp)."""
    w = _plain_text(wake_word)
    return not w or w in _plain_text(text)


VI_CHARS = set("ăâđêôơưáàảãạắằẳẵặấầẩẫậéèẻẽẹếềểễệíìỉĩịóòỏõọốồổỗộớờởỡợúùủũụứừửữựýỳỷỹỵ")


def clean_transcript(text: str) -> str:
    """Bỏ đuôi "ảo" của Whisper sau câu chính (vd. "phía trước có gì. of. of. a man." ⇒ "phía trước có gì").

    Tách theo dấu câu; giữ mảnh đầu và các mảnh có chữ tiếng Việt có dấu hoặc chữ số; bỏ mảnh ngắn toàn chữ Latin không dấu.
    """
    import re
    # không cắt dấu chấm thập phân ("0.5 mét")
    parts = [p.strip() for p in re.split(r"(?<!\d)[.!?…]+|[.!?…]+(?!\d)", str(text or "")) if p.strip()]
    if not parts:
        return ""
    keep = [parts[0]] + [p for p in parts[1:]
                         if any(c in VI_CHARS for c in p.lower()) or any(ch.isdigit() for ch in p) or len(p.split()) > 3]
    return ", ".join(keep).strip()


# Whisper-small tiếng Việt hay nghe "tiến" thành "tiếng" và "xăng ti mét" thành
# nhiều biến thể. Chỉ sửa khi "tiếng" đứng ngay trước số/hướng lệnh để không phá
# câu chat như "tiếng Việt", "tiếng Anh có 3 từ".
_NUMBER_START = (
    r"(?:\d|không|một|hai|ba|bốn|tư|năm|lăm|sáu|bảy|tám|chín|mười|mươi|trăm|"
    r"lên|xuống|thẳng|tới|đi)"
)


def normalize_robot_transcript(text: str) -> str:
    """Sửa lỗi ASR phổ biến nhưng giữ nguyên câu chat.

    Ví dụ thật (2026-12-05, TTS qua RDP Sink):
    ``tiếng hai mươi xăng ti mét`` ⇒ ``tiến hai mươi cm``.
    """
    import re
    t = " ".join(str(text or "").split())
    if not t:
        return t
    # "tiếng" ở đầu câu lệnh gần như luôn là "tiến"; yêu cầu từ tiếp theo là
    # số/hướng để "tiếng Việt" không bị đổi.
    t = re.sub(rf"(?i)(^|(?<=robot\s))tiếng\s+(?={_NUMBER_START}\b)", r"\1tiến ", t)
    # Đơn vị Whisper tách rời: "xăng ti mét", "xăng-ti-mét", "xentimet"…
    t = re.sub(r"(?i)\b(?:xăng\s*[- ]?\s*ti\s*[- ]?\s*mét|xen\s*[- ]?\s*ti\s*[- ]?\s*mét|centimet)\b", "cm", t)
    return " ".join(t.split())


def normalize_audio(audio: np.ndarray, peak: float = 0.9, max_gain: float = 30.0) -> np.ndarray:
    """Bỏ thành phần DC và đưa đỉnh về ``peak`` (micro WSLg "RDP Source" rất nhỏ ⇒ Whisper nghe không rõ).

    Giới hạn hệ số khuếch đại ``max_gain`` để không thổi tiếng ồn thành "tiếng nói".
    """
    x = np.asarray(audio, dtype=np.float32).reshape(-1)
    if x.size == 0:
        return x
    x = x - float(np.mean(x))
    top = float(np.max(np.abs(x)))
    if top <= 1e-6:
        return x
    return np.clip(x * min(peak / top, max_gain), -1.0, 1.0).astype(np.float32)


def speech_ratio(audio: np.ndarray, timestamps_fn=None, threshold: float = 0.5) -> float:
    """Tỉ lệ thời lượng là TIẾNG NÓI theo Silero VAD (ADR-034, tầng gác cổng trước ASR).

    VAD năng lượng chỉ biết "to hơn ồn nền" (tiếng quạt, động cơ, va chạm cũng qua) ⇒ Silero (mạng nhỏ, CPU, ~10–50 ms / 2 s
    âm thanh) loại đoạn không phải giọng người trước khi tốn 1–4 s nhận dạng và có thể sinh lệnh ma.
    ``timestamps_fn`` để test; mặc định ``faster_whisper.vad.get_speech_timestamps``.
    """
    x = np.asarray(audio, dtype=np.float32).reshape(-1)
    if x.size == 0:
        return 0.0
    if timestamps_fn is None:
        from faster_whisper.vad import VadOptions, get_speech_timestamps
        stamps = get_speech_timestamps(x, VadOptions(threshold=threshold))
    else:
        stamps = timestamps_fn(x)
    voiced = sum(max(0, int(t["end"]) - int(t["start"])) for t in stamps)
    return min(1.0, voiced / float(x.size))


def level01(rms: float, floor_db: float = -55.0, top_db: float = -10.0) -> float:
    """Mức âm 0..1 theo dB (biểu đồ sóng trên dashboard): -55 dBFS ⇒ 0, -10 dBFS ⇒ 1."""
    if not np.isfinite(rms) or rms <= 0:
        return 0.0
    db = 20.0 * np.log10(rms)
    return float(np.clip((db - floor_db) / (top_db - floor_db), 0.0, 1.0))


def rms_envelope(audio: np.ndarray, rate: int, hop_s: float = 0.03) -> list:
    """Đường bao mức âm 0..1 mỗi ``hop_s`` giây (TTS: tính trước, phát theo thời gian đọc). Không gửi âm thanh qua DDS."""
    x = np.asarray(audio, dtype=np.float32).reshape(-1)
    hop = max(1, int(rate * hop_s))
    return [level01(float(np.sqrt(np.mean(x[i:i + hop] ** 2)))) for i in range(0, x.size, hop) if x[i:i + hop].size]
