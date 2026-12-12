"""Tiến trình giọng đọc DUY NHẤT của Robot Mecanum: Microsoft HoaiMy Neural (ADR-038) — chạy bằng venv ``~/.venvs/mecanum_tts``.

Chỉ một giọng (người dùng 2026-11-19: "khi tôi hỏi thì giọng nói mới phải là người nói chuyện với tôi") — KHÔNG còn dự phòng sang VieNeu/Piper.
Máy chủ đôi khi chậm (đo 0.5 → 3.9 s) hoặc trả rỗng (``NoAudioReceived``) ⇒ mỗi câu thử tối đa 3 lần (8 s/lần, kết nối mới); câu đã đọc được
cache trên đĩa (đọc lại ngay, không cần mạng). Hết 3 lần ⇒ trả khối rỗng: voice_node bỏ đọc câu đó (chữ vẫn hiện trong chat).
CẦN Internet: chỉ chữ câu trả lời được gửi lên Microsoft (micro/ảnh KHÔNG gửi).

Giao thức (một dòng JSON vào stdin ⇒ một khối nhị phân ra stdout):
  vào : {"text": "...", "voice": "vi-VN-HoaiMyNeural"}            (dòng rỗng / EOF ⇒ thoát)
  ra  : 8 byte header "<II" (số mẫu, tần số lấy mẫu) + mẫu float32 mono. Lỗi ⇒ số mẫu 0.
"""
from __future__ import annotations

import asyncio
import hashlib
import json
import os
import struct
import sys
from pathlib import Path

DEFAULT_VOICE = "vi-VN-HoaiMyNeural"
CLOUD_ALIASES = {"hoaimy": "vi-VN-HoaiMyNeural", "namminh": "vi-VN-NamMinhNeural"}
CACHE_DIR = Path(os.environ.get("MECANUM_TTS_CACHE", str(Path.home() / ".cache" / "mecanum_robot" / "tts")))
ATTEMPTS = 6                 # đo 2026-11-19: câu dài bị trả rỗng ~50 % mỗi lần, câu ngắn gần như luôn được
ATTEMPT_TIMEOUT_S = 4.0
# Hạn TỔNG cho một câu (mọi đoạn + mọi lần thử): trước đây 6 × 6 s ⇒ có lúc ~30 s im lặng rồi vẫn không đọc, câu trả lời sau phải chờ
# (người dùng: "AI trả lời khá chậm, đôi khi không trả lời", 2026-11-19). Hết hạn ⇒ câu đó chỉ hiện chữ.
SENTENCE_BUDGET_S = 10.0
# Đo 2026-11-19: máy chủ có câu trả rỗng 4/4 lần với cùng tham số nhưng đọc được ngay khi đổi tốc độ −1 % (tai không nhận ra) ⇒ mỗi lần
# thử lại đổi nhẹ tốc độ để tránh kết quả rỗng bị máy chủ lưu sẵn.
RETRY_VARIANTS = (("+0%", "+0Hz"), ("-1%", "+0Hz"), ("+0%", "-1Hz"), ("-2%", "+1Hz"), ("-1%", "-2Hz"), ("-3%", "+0Hz"))
CHUNK_CHARS = 180            # edge-tts 7.2.3 đọc câu dài ổn ⇒ chỉ cắt câu rất dài (ít yêu cầu hơn = ít bị máy chủ chặn)


def split_chunks(text: str, limit: int = CHUNK_CHARS) -> list[str]:
    """Đoạn ≤ ``limit`` ký tự, ưu tiên cắt sau dấu phẩy/chấm phẩy, rồi dấu cách."""
    text = " ".join(str(text).split())
    out = []
    while len(text) > limit:
        cut = max(text.rfind(",", 0, limit), text.rfind(";", 0, limit))
        cut = cut + 1 if cut > limit // 3 else text.rfind(" ", 0, limit)
        cut = cut if cut > 0 else limit
        out.append(text[:cut].strip())
        text = text[cut:].strip()
    if text:
        out.append(text)
    return out


def cloud_voice_id(name: str) -> str:
    """'HoaiMy' / 'vi-VN-HoaiMyNeural' / 'NamMinh' ⇒ id Microsoft; tên khác ⇒ HoaiMy (chỉ một họ giọng)."""
    key = str(name or "").strip()
    if key.lower().startswith("vi-vn-") and key.lower().endswith("neural"):
        return key
    return CLOUD_ALIASES.get(key.lower().replace(" ", ""), DEFAULT_VOICE)


def cache_path(text: str, voice: str) -> Path:
    return CACHE_DIR / (hashlib.sha1(f"{voice}\n{text}".encode()).hexdigest() + ".f32")


def cloud_synth(text: str, voice: str, stream_fn=None):
    """Câu ⇒ các đoạn ngắn ⇒ edge-tts từng đoạn (thử lại) ⇒ ghép float32 mono. Một đoạn hỏng hẳn ⇒ RuntimeError (không đọc nửa câu)."""
    import numpy as np
    cached = cache_path(text, voice)
    if cached.is_file():
        raw = cached.read_bytes()
        return np.frombuffer(raw[4:], dtype=np.float32).copy(), int(struct.unpack("<I", raw[:4])[0])
    import time
    deadline = time.monotonic() + SENTENCE_BUDGET_S
    parts, rate = [], None
    for chunk in split_chunks(text):
        audio, rate = _synth_chunk(chunk, voice, stream_fn, deadline)
        if parts:
            parts.append(np.zeros(int(rate * 0.06), np.float32))       # nghỉ 60 ms giữa hai đoạn
        parts.append(audio)
    audio = np.concatenate(parts) if parts else np.zeros(0, np.float32)
    try:
        CACHE_DIR.mkdir(parents=True, exist_ok=True)
        cached.write_bytes(struct.pack("<I", int(rate or 24000)) + audio.astype(np.float32).tobytes())
    except OSError:
        pass
    return audio, int(rate or 24000)


def _synth_chunk(text: str, voice: str, stream_fn=None, deadline: float | None = None):
    """Một đoạn ngắn: thử tối đa ATTEMPTS lần, không vượt ``deadline`` (monotonic) ⇒ (float32, rate)."""
    import time
    import numpy as np
    cached = cache_path(text, voice)
    if cached.is_file():
        raw = cached.read_bytes()
        rate = struct.unpack("<I", raw[:4])[0]
        return np.frombuffer(raw[4:], dtype=np.float32).copy(), int(rate)

    async def run(rate: str, pitch: str) -> bytes:
        import edge_tts
        buf = b""
        async for chunk in edge_tts.Communicate(text, voice, rate=rate, pitch=pitch).stream():
            if chunk["type"] == "audio":
                buf += chunk["data"]
        return buf

    last = None
    deadline = deadline if deadline is not None else time.monotonic() + SENTENCE_BUDGET_S
    attempt = -1
    for attempt in range(ATTEMPTS):
        if attempt:
            time.sleep(0.3)
        remaining = deadline - time.monotonic()
        if remaining < 0.8:                      # không đủ thời gian cho một lần thử ⇒ dừng, không chặn hàng đọc
            last = last or "hết hạn"
            break
        try:
            rate, pitch = RETRY_VARIANTS[attempt % len(RETRY_VARIANTS)]
            mp3 = stream_fn(text, voice) if stream_fn else asyncio.run(
                asyncio.wait_for(run(rate, pitch), min(ATTEMPT_TIMEOUT_S, remaining)))
            if mp3:
                import miniaudio
                d = miniaudio.decode(mp3, output_format=miniaudio.SampleFormat.FLOAT32, nchannels=1)
                audio = np.frombuffer(d.samples, dtype=np.float32).copy()
                try:
                    CACHE_DIR.mkdir(parents=True, exist_ok=True)
                    cached.write_bytes(struct.pack("<I", int(d.sample_rate)) + audio.tobytes())
                except OSError:
                    pass
                return audio, int(d.sample_rate)
            last = "máy chủ trả rỗng"
        except Exception as exc:  # noqa: BLE001 — mạng/timeout ⇒ thử lại
            last = exc
    raise RuntimeError(f"giọng HoaiMy lỗi sau {attempt + 1} lần ({SENTENCE_BUDGET_S:.0f} s): {last!r}")


def main() -> int:
    out = os.fdopen(os.dup(1), "wb", buffering=0)        # kênh nhị phân riêng
    os.dup2(2, 1)                                        # mọi print/log ⇒ stderr
    sys.stdout = sys.stderr
    print("tts_server: sẵn sàng (một giọng: Microsoft HoaiMy)", file=sys.stderr, flush=True)
    out.write(struct.pack("<II", 0, 1))                  # báo sẵn sàng
    for line in sys.stdin:
        line = line.strip()
        if not line:
            break
        try:
            req = json.loads(line)
            audio, rate = cloud_synth(str(req["text"]), cloud_voice_id(req.get("voice") or DEFAULT_VOICE))
            out.write(struct.pack("<II", audio.size, rate) + audio.tobytes())
        except Exception as exc:  # noqa: BLE001 — trả khối rỗng; KHÔNG đổi sang giọng khác
            print(f"tts_server: {exc}", file=sys.stderr, flush=True)
            out.write(struct.pack("<II", 0, 24000))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
