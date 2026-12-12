#!/usr/bin/env python3
"""Đo VAD/Silero/speaker score trên dataset âm thanh (ADR-112) — không cần ROS.

Dataset do capture_voice_dataset.py tạo: mỗi thư mục có audio.wav + meta.json.
Kết quả dùng để chọn MECANUM_SPEAKER_THRESHOLD và kiểm tra false VAD.

    ~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/eval_voice_params.py \
      --data debug_out/voice_tune --profile ~/.config/mecanum_robot/speaker_profile.npz \
      --out debug_out/voice_tuning
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from scipy.io import wavfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mecanum_ai.voice_audio import preprocess_audio  # noqa: E402
from mecanum_ai.voice_speaker import DEFAULT_MODEL, DEFAULT_PROFILE, SpeakerVerifier  # noqa: E402
from mecanum_ai.voice_vad import (FRAME, SAMPLE_RATE, Segmenter, VadConfig, normalize_audio,  # noqa: E402
                                  speech_ratio)


def read_wav(path: Path):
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


def vulg(x):
    return float(np.sqrt(np.mean(np.asarray(x, np.float32) ** 2))) if len(x) else 0.0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", default="debug_out/voice_tuning")
    ap.add_argument("--profile", default=str(DEFAULT_PROFILE))
    ap.add_argument("--model", default=str(DEFAULT_MODEL))
    ap.add_argument("--threshold", type=float, default=0.72)
    ap.add_argument("--thresholds", default="0.60,0.65,0.70,0.72,0.75,0.78,0.80,0.85")
    ap.add_argument("--vad-min-rms", type=float, default=0.004)
    ap.add_argument("--vad-ratio", type=float, default=2.5)
    ap.add_argument("--silero-threshold", type=float, default=0.5)
    a = ap.parse_args(argv)
    root = Path(a.data).expanduser()
    items = []
    verifier = None
    try:
        verifier = SpeakerVerifier(a.profile, a.model, threshold=a.threshold)
    except Exception as exc:  # noqa: BLE001
        print(f"Không nạp speaker verifier ({exc}); chỉ đo VAD/Silero.")
    for meta_path in sorted(root.rglob("meta.json")):
        folder = meta_path.parent
        wav = folder / "audio.wav"
        if not wav.is_file():
            continue
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        raw = read_wav(wav)
        clean = preprocess_audio(normalize_audio(raw), SAMPLE_RATE)
        # Silero (nếu có); lỗi model thì bỏ qua chỉ số này.
        try:
            sr = speech_ratio(clean, threshold=a.silero_threshold)
        except Exception:  # noqa: BLE001
            sr = None
        seg = Segmenter(VadConfig(min_rms=a.vad_min_rms, ratio=a.vad_ratio))
        nseg = 0
        for i in range(0, len(clean) - FRAME + 1, FRAME):
            if seg.push(clean[i:i + FRAME]) is not None:
                nseg += 1
        if seg.flush() is not None:
            nseg += 1
        score = None
        if verifier is not None:
            try:
                score = verifier.verify(clean, SAMPLE_RATE).score
            except Exception:  # noqa: BLE001
                score = None
        items.append({"path": str(folder.relative_to(root)), "mode": meta.get("mode", ""),
                      "label": meta.get("label", ""), "seconds": round(len(raw) / SAMPLE_RATE, 3),
                      "rms": round(vulg(raw), 6), "peak": round(float(np.max(np.abs(raw))) if len(raw) else 0.0, 6),
                      "speech_ratio": None if sr is None else round(float(sr), 4),
                      "vad_segments": nseg, "vad_per_min": round(nseg / max(1e-6, len(raw) / SAMPLE_RATE) * 60, 3),
                      "speaker_score": score})
    if not items:
        print("Không tìm thấy audio.wav + meta.json", file=sys.stderr)
        return 2
    out = Path(a.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    with (out / "results.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(items[0]))
        writer.writeheader()
        writer.writerows(items)
    thresholds = [float(x) for x in str(a.thresholds).split(",") if x.strip()]
    summary = {}
    for mode in sorted({x["mode"] for x in items if x["mode"]}):
        rows = [x for x in items if x["mode"] == mode]
        scores = [x["speaker_score"] for x in rows if x["speaker_score"] is not None]
        srs = [x["speech_ratio"] for x in rows if x["speech_ratio"] is not None]
        summary[mode] = {"files": len(rows),
                         "speaker_score_mean": round(float(np.mean(scores)), 4) if scores else None,
                         "speaker_score_min": round(float(np.min(scores)), 4) if scores else None,
                         "speaker_score_max": round(float(np.max(scores)), 4) if scores else None,
                         "speech_ratio_mean": round(float(np.mean(srs)), 4) if srs else None,
                         "vad_per_min_mean": round(float(np.mean([x["vad_per_min"] for x in rows])), 3),
                         "accept_rate": {str(t): round(sum(1 for s in scores if s >= t) / len(scores), 3)
                                         for t in thresholds} if scores else {}}
    (out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    lines = ["# VOICE TUNING REPORT", "", f"- dataset: `{root}`", f"- files: {len(items)}", "",
             "## Theo mode", "", "| mode | files | speaker mean | min | max | Silero mean | VAD/phút |", "|---|---:|---:|---:|---:|---:|---:|"]
    for mode, s in summary.items():
        lines.append(f"| {mode} | {s['files']} | {s['speaker_score_mean']} | {s['speaker_score_min']} | "
                     f"{s['speaker_score_max']} | {s['speech_ratio_mean']} | {s['vad_per_min_mean']} |")
    lines += ["", "## Tỉ lệ chấp nhận theo threshold", "", "| mode | " + " | ".join(str(t) for t in thresholds) + " |",
              "|---|" + "---:|" * len(thresholds)]
    for mode, s in summary.items():
        lines.append(f"| {mode} | " + " | ".join(str(s["accept_rate"].get(str(t), "—")) for t in thresholds) + " |")
    (out / "VOICE_TUNING_REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    print(f"\nĐã ghi {out / 'results.csv'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
