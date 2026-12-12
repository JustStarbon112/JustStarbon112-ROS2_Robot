#!/usr/bin/env python3
"""Đo nhiễu nền của micro và score của nhiễu nền so với profile (ADR-113).

Dùng để biết ngưỡng speaker phải cao hơn nhiễu nền bao nhiêu:
- thu N đoạn nền từ micro (không nói);
- nạp chúng làm profile;
- so điểm của các đoạn nền MỚI với profile đó.

Nếu nền vẫn score cao ⇒ môi trường ồn, cần micro gần miệng hơn hoặc ngưỡng cao hơn.
"""
from __future__ import annotations

import argparse
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mecanum_ai.voice_audio import preprocess_audio  # noqa: E402
from mecanum_ai.voice_record import record_fixed, select_microphone, speech_stats, trim_silence  # noqa: E402
from mecanum_ai.voice_speaker import SpeakerEmbedder, SpeakerVerifier, save_profile  # noqa: E402
from mecanum_ai.voice_vad import SAMPLE_RATE, normalize_audio  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--train", type=int, default=6, help="số đoạn nền dùng làm profile")
    ap.add_argument("--test", type=int, default=6, help="số đoạn nền mới để đo score")
    ap.add_argument("--gain", type=float, default=2.0)
    ap.add_argument("--mic-device", default="")
    ap.add_argument("--mic-index", type=int, default=-1)
    ap.add_argument("--model", default=None)
    a = ap.parse_args(argv)

    model = a.model
    if model is None:
        from mecanum_ai.voice_speaker import DEFAULT_MODEL
        model = str(DEFAULT_MODEL)
    mic, name = select_microphone(a.mic_device, a.mic_index)
    print(f"Micro: {name} | thu {a.train} đoạn nền (profile) + {a.test} đoạn nền mới (đo)")
    raw_train, raw_test = [], []
    for i in range(a.train):
        raw = record_fixed(mic, a.seconds, a.gain)
        raw_train.append(preprocess_audio(normalize_audio(trim_silence(raw)), SAMPLE_RATE))
        print(f"  train {i + 1}/{a.train} rms={np.sqrt(np.mean(raw ** 2)):.4f}")
    for i in range(a.test):
        raw = record_fixed(mic, a.seconds, a.gain)
        raw_test.append(preprocess_audio(normalize_audio(trim_silence(raw)), SAMPLE_RATE))
        print(f"  test  {i + 1}/{a.test} rms={np.sqrt(np.mean(raw ** 2)):.4f}")

    with tempfile.TemporaryDirectory() as tmp:
        profile = Path(tmp) / "noise.npz"
        embedder = SpeakerEmbedder(model)
        embs = [embedder.embed(x, SAMPLE_RATE) for x in raw_train]
        save_profile(profile, embs, {"kind": "background_noise"})
        verifier = SpeakerVerifier(profile, model, threshold=0.0, min_s=0.3)
        scores = [verifier.verify(x, SAMPLE_RATE).score for x in raw_test]
    arr = np.asarray(scores, dtype=float)
    print(f"\nScore của NHIỄU NỀN so với profile nền: mean={arr.mean():.3f} "
          f"min={arr.min():.3f} max={arr.max():.3f}")
    print("→ Ngưỡng speaker nên CAO HƠN max này + biên an toàn (ví dụ +0.05…0.10).")
    print("→ Nếu nền score cao (>0.6): dùng micro gần miệng, hoặc cân nhắc giảm nhạy VAD.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
