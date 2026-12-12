#!/usr/bin/env python3
"""Đăng ký voiceprint cho Robot Mecanum (ADR-112/113) — chỉ lưu embedding, không lưu audio.

CÁCH DỄ (khuyến nghị) — hướng dẫn từng câu:

    ~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/enroll_speaker.py --guided

    → lần lượt hiện câu mẫu, nhấn Enter rồi nói (3 giây/câu), tự cắt im lặng,
      bỏ mẫu quá nhỏ và yêu cầu nói lại, cuối cùng lưu profile.

CÁCH CŨ — ghi liên tục (ít tin cậy hơn, VAD cắt 10 s/câu):

    ... enroll_speaker.py --seconds 40

Đăng ký từ WAV có sẵn (test / không cần micro):

    ... enroll_speaker.py --wav-dir /path/to/wav --out /tmp/profile.npz
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mecanum_ai.voice_audio import preprocess_audio  # noqa: E402
from mecanum_ai.voice_record import (record_fixed, select_microphone, speech_stats,  # noqa: E402
                                     trim_silence)
from mecanum_ai.voice_speaker import (DEFAULT_MIN_S, DEFAULT_MODEL, DEFAULT_PROFILE, DEFAULT_THRESHOLD,  # noqa: E402
                                      SpeakerEmbedder, cosine, save_profile)
from mecanum_ai.voice_vad import SAMPLE_RATE, normalize_audio  # noqa: E402

PROMPTS = [
    "Xin chào robot Mecanum.",
    "Phía trước robot có những vật gì?",
    "Tiến lên một mét rồi dừng lại.",
    "Quay trái chín mươi độ.",
    "Cho tôi biết vị trí hiện tại của robot.",
    "Robot hãy giới thiệu về các cảm biến đang dùng.",
    "Đi tới trạm sạc đi.",
    "Cảm ơn robot, tôi muốn hỏi thêm một câu.",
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


def _guided_samples(samples: int, sample_seconds: float, gain: float, device: str, index: int,
                    min_s: float, min_rms: float, max_tries: int):
    """Thu từng câu có hướng dẫn; bỏ mẫu quá nhỏ/yên và yêu cầu nói lại."""
    mic, name = select_microphone(device, index)
    print(f"Micro: {name} | cần {samples} câu, mỗi câu ~{sample_seconds:.0f}s")
    print("Nhấn Enter rồi nói. Ctrl+C để dừng.\n")
    kept = []
    for i in range(samples):
        prompt = PROMPTS[i % len(PROMPTS)]
        for attempt in range(1, max_tries + 1):
            print(f"Câu {i + 1}/{samples}" + (f" (lần {attempt})" if attempt > 1 else "") + f': "{prompt}"')
            try:
                input("  Nhấn Enter để bắt đầu ghi… ")
            except EOFError:
                input("  Nhấn Enter để bắt đầu ghi… ")
            raw = record_fixed(mic, sample_seconds, gain)
            speech = trim_silence(raw, min_rms=min_rms)
            st = speech_stats(speech, min_rms=min_rms)
            ok = st["duration_s"] >= min_s and st["speech_ratio"] >= 0.35
            flag = "OK" if ok else "BỎ (quá nhỏ hoặc không rõ giọng)"
            print(f"  -> {st['duration_s']:.2f}s tiếng | rms={st['rms']:.4f} | "
                  f"tỉ lệ tiếng={st['speech_ratio']:.0%} | {flag}")
            if ok:
                kept.append(speech)
                break
            print("     Hãy nói gần micro hơn / to hơn một chút, rồi thử lại câu này.")
    return kept, name


def _continuous_samples(seconds: float, gain: float, device: str, index: int):
    """Ghi liên tục, cắt câu bằng VAD (cách cũ)."""
    from mecanum_ai.voice_vad import FRAME, Segmenter, VadConfig
    mic, name = select_microphone(device, index)
    seg = Segmenter(VadConfig(min_rms=0.004, ratio=2.5, max_s=6.0))
    out = []
    total = int(max(1.0, seconds) * SAMPLE_RATE / FRAME)
    print(f"Micro: {name} | nói 6–10 câu trong {seconds:.0f}s…")
    with mic.recorder(samplerate=SAMPLE_RATE, channels=1, blocksize=FRAME) as rec:
        for _ in range(total):
            frame = np.asarray(rec.record(numframes=FRAME)[:, 0], dtype=np.float32)
            if gain != 1.0:
                frame = np.clip(frame * gain, -1.0, 1.0)
            audio = seg.push(frame)
            if audio is not None:
                out.append(audio)
                print(f"  câu {len(out)}: {len(audio) / SAMPLE_RATE:.2f}s")
    tail = seg.flush()
    if tail is not None:
        out.append(tail)
        print(f"  câu {len(out)}: {len(tail) / SAMPLE_RATE:.2f}s")
    return out, name


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(DEFAULT_PROFILE))
    ap.add_argument("--model", default=str(DEFAULT_MODEL))
    ap.add_argument("--guided", action="store_true", help="thu từng câu có hướng dẫn (khuyến nghị)")
    ap.add_argument("--samples", type=int, default=8, help="số câu ở chế độ --guided")
    ap.add_argument("--sample-seconds", type=float, default=3.0, help="giây ghi mỗi câu")
    ap.add_argument("--seconds", type=float, default=40.0, help="chế độ ghi liên tục (cũ)")
    ap.add_argument("--min-s", type=float, default=DEFAULT_MIN_S)
    ap.add_argument("--min-rms", type=float, default=0.004)
    ap.add_argument("--threshold", type=float, default=DEFAULT_THRESHOLD)
    ap.add_argument("--mic-device", default="")
    ap.add_argument("--mic-index", type=int, default=-1)
    ap.add_argument("--gain", type=float, default=2.0)
    ap.add_argument("--wav-dir", default="", help="đăng ký từ WAV thay vì micro")
    ap.add_argument("--min-samples", type=int, default=6)
    ap.add_argument("--max-tries", type=int, default=3, help="số lần nói lại mỗi câu")
    a = ap.parse_args(argv)

    if a.wav_dir:
        wavs = sorted(Path(a.wav_dir).expanduser().glob("*.wav"))
        if not wavs:
            print("Không có .wav trong --wav-dir")
            return 2
        audio = [_read_wav(p) for p in wavs]
        mic_name = f"wav:{a.wav_dir}"
        print(f"Đọc {len(audio)} WAV từ {a.wav_dir}")
    elif a.guided:
        audio, mic_name = _guided_samples(a.samples, a.sample_seconds, max(0.1, min(20.0, a.gain)),
                                          a.mic_device, a.mic_index, a.min_s, a.min_rms,
                                          max(1, a.max_tries))
    else:
        audio, mic_name = _continuous_samples(a.seconds, max(0.1, min(20.0, a.gain)),
                                               a.mic_device, a.mic_index)

    clean = [preprocess_audio(normalize_audio(x), SAMPLE_RATE) for x in audio
             if len(x) / SAMPLE_RATE >= a.min_s]
    if len(clean) < a.min_samples:
        print(f"Chỉ có {len(clean)} câu ≥ {a.min_s}s; cần ≥ {a.min_samples}. "
              f"Nói chậm/rõ hơn hoặc dùng --guided để thu từng câu.")
        return 2

    embedder = SpeakerEmbedder(a.model)
    embs = []
    for i, x in enumerate(clean, 1):
        e = embedder.embed(x, SAMPLE_RATE)
        if np.linalg.norm(e) > 1e-6:
            embs.append(e)
        print(f"  embedding {i}/{len(clean)}: {len(e)} chiều")
    if len(embs) < a.min_samples:
        print(f"Chỉ tạo được {len(embs)} embedding hợp lệ; cần ≥ {a.min_samples}.")
        return 2
    # Độ đồng nhất nội bộ: càng cao càng tốt; < 0.60 thường do thu lẫn tiếng/người khác.
    mean = np.mean(np.stack(embs), axis=0)
    sims = [cosine(e, mean) for e in embs]
    meta = {"model": str(Path(a.model).expanduser()), "mic": mic_name,
            "threshold": float(a.threshold), "min_s": float(a.min_s),
            "created": time.strftime("%Y-%m-%dT%H:%M:%S"), "samples": len(embs),
            "mode": "guided" if a.guided else ("wav" if a.wav_dir else "continuous"),
            "consistency_mean": round(float(np.mean(sims)), 4), "consistency_min": round(float(np.min(sims)), 4)}
    path = save_profile(a.out, embs, meta)
    print(f"Đã lưu {path} | consistency mean={meta['consistency_mean']:.3f} min={meta['consistency_min']:.3f}")
    if meta["consistency_min"] < 0.60:
        print("CẢNH BÁO: độ đồng nhất thấp — nên đăng ký lại ở phòng yên tĩnh, gần micro.")
    print(f"Kiểm tra nhanh: scripts/test_speaker.py --profile {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
