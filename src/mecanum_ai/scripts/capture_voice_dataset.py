#!/usr/bin/env python3
"""Thu audio môi trường/giọng để calibration speaker + VAD (ADR-112).

    python src/mecanum_ai/scripts/capture_voice_dataset.py \
      --mode user --label user_close --seconds 60 \
      --out debug_out/voice_tune/user_close

Ghi `audio.wav` + `meta.json` local. Không gửi mạng. Dùng cùng micro/gain với voice_node.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.io import wavfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mecanum_ai.voice_vad import FRAME, SAMPLE_RATE


def _mic(device: str = "", index: int = -1):
    import soundcard as sc
    mics = sc.all_microphones(include_loopback=False)
    if not mics:
        raise RuntimeError("không thấy micro nào")
    if device:
        needle = device.lower()
        for mic in mics:
            if needle in str(mic.name).lower():
                return mic, str(mic.name)
        raise RuntimeError(f"không thấy micro '{device}'; có: " + ", ".join(str(m.name) for m in mics))
    if 0 <= index < len(mics):
        return mics[index], str(mics[index].name)
    mic = sc.default_microphone() or mics[0]
    return mic, str(mic.name)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--mode", default="background", choices=["user", "other", "background", "mixed"])
    ap.add_argument("--label", default="")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--gain", type=float, default=2.0)
    ap.add_argument("--mic-device", default="")
    ap.add_argument("--mic-index", type=int, default=-1)
    a = ap.parse_args(argv)
    if a.seconds <= 0:
        ap.error("--seconds phải > 0")
    mic, name = _mic(a.mic_device, a.mic_index)
    out = Path(a.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    chunks = []
    total = int(a.seconds * SAMPLE_RATE / FRAME)
    print(f"Micro: {name} | mode={a.mode} | {a.seconds:.0f}s")
    with mic.recorder(samplerate=SAMPLE_RATE, channels=1, blocksize=FRAME) as rec:
        for i in range(total):
            frame = np.asarray(rec.record(numframes=FRAME)[:, 0], dtype=np.float32)
            if a.gain != 1.0:
                frame = np.clip(frame * a.gain, -1.0, 1.0)
            chunks.append(frame)
            if (i + 1) % max(1, int(SAMPLE_RATE / FRAME)) == 0:
                print(f"  {i + 1}/{total} khung", end="\r")
    audio = np.concatenate(chunks).astype(np.float32) if chunks else np.zeros(0, np.float32)
    pcm = np.clip(audio * 32767.0, -32768, 32767).astype(np.int16)
    wavfile.write(str(out / "audio.wav"), SAMPLE_RATE, pcm)
    rms = float(np.sqrt(np.mean(audio * audio))) if audio.size else 0.0
    peak = float(np.max(np.abs(audio))) if audio.size else 0.0
    meta = {"mode": a.mode, "label": a.label or a.mode, "seconds": round(len(audio) / SAMPLE_RATE, 3),
            "sample_rate": SAMPLE_RATE, "gain": a.gain, "mic": name,
            "rms": round(rms, 6), "peak": round(peak, 6),
            "captured_at": time.strftime("%Y-%m-%dT%H:%M:%S")}
    (out / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\nĐã lưu {out / 'audio.wav'} | rms={rms:.4f} peak={peak:.3f} | {meta['seconds']}s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
