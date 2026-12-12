#!/usr/bin/env python3
"""Test giọng nói nhanh so với voiceprint đã đăng ký (ADR-113).

Không gọi AI, không đọc TTS, không điều khiển robot — chỉ ghi âm, in score.

    ~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/test_speaker.py
    ~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/test_speaker.py --repeat 5
    ~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/test_speaker.py --wav /path/to/other.wav
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mecanum_ai.voice_audio import preprocess_audio  # noqa: E402
from mecanum_ai.voice_record import (record_fixed, select_microphone, speech_stats,  # noqa: E402
                                     trim_silence)
from mecanum_ai.voice_speaker import (DEFAULT_MODEL, DEFAULT_PROFILE, DEFAULT_THRESHOLD,  # noqa: E402
                                      SpeakerVerifier)
from mecanum_ai.voice_vad import SAMPLE_RATE, normalize_audio  # noqa: E402

PROMPTS = [
    "Phía trước robot có những vật gì?",
    "Tiến lên một mét rồi dừng lại.",
    "Cho tôi biết vị trí hiện tại của robot.",
    "Đây là một câu thử giọng nói để đo điểm tương đồng.",
]


def _read_wav(path: Path):
    from scipy.io import wavfile
    rate, data = wavfile.read(str(path))
    x = np.asarray(data)
    if x.ndim > 1:
        x = x[:, 0]
    x = x.astype(np.float32)
    if np.issubdtype(np.asarray(data).dtype, np.integer):
        x /= max(1.0, float(np.iinfo(np.asarray(data).dtype).max))
    if rate != SAMPLE_RATE and x.size > 1:
        n = int(round(x.size * SAMPLE_RATE / float(rate)))
        x = np.interp(np.linspace(0, x.size - 1, n), np.arange(x.size), x).astype(np.float32)
    return x


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--profile", default=str(DEFAULT_PROFILE))
    ap.add_argument("--model", default=str(DEFAULT_MODEL))
    ap.add_argument("--threshold", type=float, default=DEFAULT_THRESHOLD)
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--mic-device", default="")
    ap.add_argument("--mic-index", type=int, default=-1)
    ap.add_argument("--gain", type=float, default=2.0)
    ap.add_argument("--min-rms", type=float, default=0.004)
    ap.add_argument("--wav", default="", help="đo file WAV thay vì micro (nhiều file: phân cách bằng dấu phẩy)")
    a = ap.parse_args(argv)

    verifier = SpeakerVerifier(a.profile, a.model, threshold=a.threshold, min_s=0.3)
    print(f"Profile: {a.profile} | ngưỡng = {verifier.threshold:.2f}")

    scores: list[float] = []
    accepts = 0
    trials = 0
    if a.wav:
        files = [Path(p) for p in str(a.wav).split(",") if p.strip()]
        for path in files:
            raw = _read_wav(path)
            speech = trim_silence(raw, min_rms=a.min_rms)
            clean = preprocess_audio(normalize_audio(speech), SAMPLE_RATE)
            chk = verifier.verify(clean, SAMPLE_RATE)
            st = speech_stats(speech, min_rms=a.min_rms)
            trials += 1
            scores.append(chk.score)
            accepts += int(chk.ok)
            print(f"{path.name}: score={chk.score:.3f} | {st['duration_s']:.2f}s | "
                  f"{'CHẤP NHẬN' if chk.ok else 'TỪ CHỐI'}")
    else:
        mic, name = select_microphone(a.mic_device, a.mic_index)
        print(f"Micro: {name}")
        for i in range(max(1, a.repeat)):
            prompt = PROMPTS[i % len(PROMPTS)]
            print(f"Lần {i + 1}/{a.repeat}: nói \"{prompt}\" ({a.seconds:.0f}s)")
            try:
                input("  Nhấn Enter để ghi… ")
            except EOFError:
                input("  Nhấn Enter để ghi… ")
            raw = record_fixed(mic, a.seconds, max(0.1, min(20.0, a.gain)))
            speech = trim_silence(raw, min_rms=a.min_rms)
            st = speech_stats(speech, min_rms=a.min_rms)
            clean = preprocess_audio(normalize_audio(speech), SAMPLE_RATE)
            chk = verifier.verify(clean, SAMPLE_RATE)
            trials += 1
            scores.append(chk.score)
            accepts += int(chk.ok)
            print(f"  -> {st['duration_s']:.2f}s tiếng | rms={st['rms']:.4f} | score={chk.score:.3f} | "
                  f"{'CHẤP NHẬN ✅' if chk.ok else 'TỪ CHỐI ❌'}")

    if scores:
        arr = np.asarray(scores, dtype=float)
        print(f"\nTóm tắt: {accepts}/{trials} được chấp nhận | score mean={arr.mean():.3f} "
              f"min={arr.min():.3f} max={arr.max():.3f}")
        if accepts == trials:
            print("→ Ngưỡng hiện tại OK. Thử với TV/người khác để kiểm tra từ chối.")
        elif accepts == 0:
            print("→ Không mẫu nào khớp. Có thể ngưỡng cao quá, hoặc profile chưa đúng giọng/micro.")
            print("  Thử: hạ ngưỡng 0.05 rồi đo lại, ví dụ --threshold 0.65")
        else:
            print("→ Chỉ một phần khớp. Cân nhắc đăng ký lại (--guided) hoặc chỉnh ngưỡng.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
