#!/usr/bin/env python3
"""Chọn ngưỡng speaker từ đo thật (ADR-113): giọng chủ vs nhiễu nền vs giọng người khác.

Cách dùng (sau khi đã đăng ký giọng bằng enroll_speaker.py --guided):

    # 1) đo nhiễu nền của phòng (không nói)
    ~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/calibrate_speaker.py --noise 8

    # 2) đo giọng người khác / TV (cho file WAV hoặc ghi trực tiếp)
    ~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/calibrate_speaker.py \
        --other-wav /path/nguoi_khac.wav --other-wav /path/tv.wav

Kết quả in ra ngưỡng đề xuất + dòng export để dùng.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mecanum_ai.voice_audio import preprocess_audio  # noqa: E402
from mecanum_ai.voice_record import record_fixed, select_microphone, trim_silence  # noqa: E402
from mecanum_ai.voice_speaker import (DEFAULT_MODEL, DEFAULT_PROFILE, SpeakerVerifier,  # noqa: E402
                                      set_profile_threshold)
from mecanum_ai.voice_vad import SAMPLE_RATE, normalize_audio  # noqa: E402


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


def _clean(raw):
    return preprocess_audio(normalize_audio(trim_silence(raw)), SAMPLE_RATE)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--profile", default=str(DEFAULT_PROFILE))
    ap.add_argument("--model", default=str(DEFAULT_MODEL))
    ap.add_argument("--noise", type=int, default=0, help="số đoạn nhiễu nền thu từ micro")
    ap.add_argument("--noise-seconds", type=float, default=3.0)
    ap.add_argument("--other-wav", action="append", default=[], help="WAV giọng người khác (lặp lại được)")
    ap.add_argument("--other-seconds", type=int, default=0, help="số đoạn giọng khác thu trực tiếp")
    ap.add_argument("--gain", type=float, default=2.0)
    ap.add_argument("--mic-device", default="")
    ap.add_argument("--mic-index", type=int, default=-1)
    ap.add_argument("--margin", type=float, default=0.07, help="biên an toàn trên score cao nhất của 'không phải mình'")
    ap.add_argument("--save", action="store_true", help="lưu ngưỡng đề xuất vào profile (voice_node tự dùng)")
    a = ap.parse_args(argv)

    verifier = SpeakerVerifier(a.profile, a.model, threshold=0.0, min_s=0.3)
    groups: dict[str, list[float]] = {"nhiễu nền": [], "người khác": []}

    if a.noise or a.other_seconds:
        mic, name = select_microphone(a.mic_device, a.mic_index)
        print(f"Micro: {name}")
        for i in range(a.noise):
            score = verifier.verify(_clean(record_fixed(mic, a.noise_seconds, a.gain)), SAMPLE_RATE).score
            groups["nhiễu nền"].append(score)
            print(f"  nhiễu nền {i + 1}/{a.noise}: score={score:.3f}")
        for i in range(a.other_seconds):
            try:
                input(f"  Nói bằng GIỌNG KHÁC (nhấn Enter để ghi {a.noise_seconds:.0f}s)… ")
            except EOFError:
                pass
            score = verifier.verify(_clean(record_fixed(mic, a.noise_seconds, a.gain)), SAMPLE_RATE).score
            groups["người khác"].append(score)
            print(f"  người khác {i + 1}/{a.other_seconds}: score={score:.3f}")

    for wav in a.other_wav:
        score = verifier.verify(_clean(_read_wav(Path(wav))), SAMPLE_RATE).score
        groups["người khác"].append(score)
        print(f"  WAV {Path(wav).name}: score={score:.3f}")

    others = groups["nhiễu nền"] + groups["người khác"]
    print("\n=== KẾT QUẢ ===")
    for name, scores in groups.items():
        if scores:
            arr = np.asarray(scores)
            print(f"{name:12s}: n={len(scores)} mean={arr.mean():.3f} min={arr.min():.3f} max={arr.max():.3f}")
    if not others:
        print("Chưa có mẫu 'không phải mình'. Hãy chạy --noise 8 và/hoặc --other-wav ...")
        print("Ngưỡng hiện tại:", verifier.threshold)
        return 0
    suggested = min(0.95, float(np.max(others)) + float(a.margin))
    print(f"\nNgưỡng ĐỀ XUẤT (max mẫu khác + {a.margin:.2f}): {suggested:.2f}")
    if a.save:
        try:
            set_profile_threshold(a.profile, suggested)
            print(f"Đã lưu ngưỡng {suggested:.2f} vào {a.profile} (voice_node sẽ tự dùng).")
        except Exception as exc:  # noqa: BLE001
            print(f"Không lưu được ngưỡng vào profile: {exc}")
    print(f"Dòng dùng trong terminal:\n  export MECANUM_SPEAKER_THRESHOLD={suggested:.2f}")
    print("Sau đó mở app: ./run_robot.sh")
    print("\nKiểm tra lại:")
    print(f"  ~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/test_speaker.py --threshold {suggested:.2f} --repeat 5")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
