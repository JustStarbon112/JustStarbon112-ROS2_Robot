#!/usr/bin/env python3
"""Sweep thông số YOLO trên dataset sequence (ADR-111) — không cần ROS.

Dataset do capture_yolo_dataset.py tạo: mỗi thư mục có frame_*.jpg + meta.json.
Script chạy model một lần cho mỗi IoU, cache detection thô, rồi sweep
conf/prefilter/TemporalConfirm. Kết quả: CSV + JSON + báo cáo Markdown.

    ~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/eval_yolo_params.py \
      --data debug_out/yolo_tune \
      --config src/mecanum_ai/config/scene_perception.yaml \
      --out debug_out/yolo_tuning

Không gửi ảnh/dữ liệu ra ngoài. Không sửa cấu hình runtime.
"""
from __future__ import annotations

import argparse
import csv
import itertools
import json
import sys
import time
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mecanum_ai.frame_quality import PreprocessConfig, enhance_low_light, frame_stats  # noqa: E402
from mecanum_ai.scene_geometry import (FilterConfig, TemporalConfirm, decode_yolo, letterbox,  # noqa: E402
                                       prefilter, set_class_names, to_blob)


def _split_floats(text: str):
    return [float(x) for x in str(text).split(",") if x.strip()]


def _load_names(model_path: Path):
    sidecar = model_path.with_suffix(".json")
    if sidecar.is_file():
        names = json.loads(sidecar.read_text(encoding="utf-8")).get("names") or []
        set_class_names(names)
        return list(names)
    set_class_names([])
    return []


class Detector:
    def __init__(self, model_path: Path, input_size: int = 640):
        import onnxruntime as ort
        try:
            ort.preload_dlls()
        except Exception:  # noqa: BLE001
            pass
        self.session = ort.InferenceSession(str(model_path), providers=["CUDAExecutionProvider", "CPUExecutionProvider"])
        self.input = self.session.get_inputs()[0].name
        self.fp16 = "float16" in self.session.get_inputs()[0].type
        self.size = int(input_size)
        self.names = _load_names(model_path)

    def detect(self, bgr: np.ndarray, iou: float, raw_conf: float):
        lb, ratio, pad = letterbox(bgr, self.size)
        out = self.session.run(None, {self.input: to_blob(lb, self.fp16)})[0]
        return decode_yolo(out, ratio, pad, bgr.shape[1], bgr.shape[0], raw_conf, iou)


def load_sequences(root: Path):
    seqs = []
    for meta_path in sorted(root.rglob("meta.json")):
        folder = meta_path.parent
        images = sorted(p for p in folder.iterdir() if p.suffix.lower() in (".jpg", ".jpeg", ".png"))
        if not images:
            continue
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except json.JSONDecodeError:
            meta = {}
        seqs.append({"name": str(folder.relative_to(root)), "folder": folder, "images": images,
                     "expected": [str(x) for x in (meta.get("expected") or [])],
                     "fps": float(meta.get("fps_requested") or 5.0), "meta": meta})
    return seqs


def eval_one(sequences, cache, base_filter: FilterConfig, params: dict, conf: float):
    """Trả metrics cho một cấu hình; cache[(seq_i, iou)] = [dets per frame]."""
    filt = replace(base_filter, **{k: v for k, v in params.items() if k in FilterConfig.__dataclass_fields__})
    expected_seqs = 0
    hit_seqs = 0
    latencies = []
    expected_frames = 0
    wrong_frames = 0
    total_frames = 0
    for si, seq in enumerate(sequences):
        dets_by_frame = cache[(si, params["_iou"])]
        tc = TemporalConfirm(filt.confirm_hits, filt.confirm_window, filt.match_iou)
        first = None
        for fi, dets in enumerate(dets_by_frame):
            total_frames += 1
            visible = prefilter([d for d in dets if float(d.score) >= conf], filt)
            confirmed = tc.update(visible)
            expected_hit = any(d.label in seq["expected"] for d in confirmed)
            wrong = [d for d in confirmed if d.label not in seq["expected"]]
            expected_frames += int(expected_hit)
            wrong_frames += len(wrong)
            if first is None and expected_hit:
                first = fi
        if seq["expected"]:
            expected_seqs += 1
            if first is not None:
                hit_seqs += 1
                latencies.append(first / max(1e-6, seq["fps"]))
    duration_s = sum(len(s["images"]) / max(1e-6, s["fps"]) for s in sequences)
    recall = hit_seqs / expected_seqs if expected_seqs else 0.0
    fp_per_min = (wrong_frames / duration_s * 60.0) if duration_s > 0 else 0.0
    precision = expected_frames / max(1, expected_frames + wrong_frames)
    return {"recall": round(recall, 4), "fp_per_min": round(fp_per_min, 3),
            "precision": round(precision, 4), "latency_s": round(float(np.mean(latencies)), 3) if latencies else None,
            "hit_sequences": hit_seqs, "expected_sequences": expected_seqs,
            "wrong_confirmations": wrong_frames, "frames": total_frames}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", required=True, help="thư mục dataset có các sequence/meta.json")
    ap.add_argument("--config", default="src/mecanum_ai/config/scene_perception.yaml")
    ap.add_argument("--model", default=None, help="mặc định theo config model.path")
    ap.add_argument("--out", default="debug_out/yolo_tuning")
    ap.add_argument("--raw-conf", type=float, default=0.15, help="conf tối thiểu để giữ detection cache")
    ap.add_argument("--conf", default="0.20,0.25,0.30")
    ap.add_argument("--iou", default="0.50")
    ap.add_argument("--conf-default", default="0.30,0.32,0.36,0.40")
    ap.add_argument("--conf-person", default="0.38,0.40,0.45")
    ap.add_argument("--conf-small", default="0.42,0.45,0.48")
    ap.add_argument("--min-box", default="16,20,24")
    ap.add_argument("--confirm", default="2/3,2/4,3/5", help="hits/window")
    ap.add_argument("--match-iou", default="0.20,0.25,0.30")
    ap.add_argument("--obstacle-score", type=float, default=0.45)
    ap.add_argument("--max-frames", type=int, default=0)
    a = ap.parse_args(argv)

    root = Path(a.data).expanduser()
    sequences = load_sequences(root)
    if not sequences:
        print(f"Không tìm thấy sequence/meta.json trong {root}", file=sys.stderr)
        return 2
    if a.max_frames:
        sequences = [{**s, "images": s["images"][:a.max_frames]} for s in sequences]
    cfg = yaml.safe_load(Path(a.config).read_text(encoding="utf-8")) or {}
    base_filter = FilterConfig.from_dict(cfg.get("filter"))
    model_path = Path(a.model or cfg.get("model", {}).get("path", "")).expanduser()
    if not model_path.is_file():
        print(f"Thiếu model {model_path}", file=sys.stderr)
        return 2
    detector = Detector(model_path, int(cfg.get("model", {}).get("input_size", 640)))
    ious = _split_floats(a.iou)
    out = Path(a.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)

    # Model inference một lần cho mỗi IoU; cache detection thô để sweep không chạy lại model.
    cache = {}
    for iou in ious:
        t0 = time.monotonic()
        for si, seq in enumerate(sequences):
            rows = []
            for path in seq["images"]:
                bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
                if bgr is None:
                    continue
                stats = frame_stats(bgr)
                bgr, _done = enhance_low_light(bgr, stats, PreprocessConfig.from_dict(cfg.get("preprocess")))
                rows.append(detector.detect(bgr, iou, a.raw_conf))
            cache[(si, iou)] = rows
        print(f"cache IoU={iou}: {len(sequences)} sequence, {time.monotonic() - t0:.1f}s")

    rows = []
    confirm_pairs = []
    for item in str(a.confirm).split(","):
        h, w = item.split("/")
        confirm_pairs.append((int(h), int(w)))
    for conf, cd, cp, cs, mb, (hits, window), mi in itertools.product(
            _split_floats(a.conf), _split_floats(a.conf_default), _split_floats(a.conf_person),
            _split_floats(a.conf_small), _split_floats(a.min_box), confirm_pairs, _split_floats(a.match_iou)):
        for iou in ious:
            params = {"conf_default": cd, "conf_person": cp, "conf_small": cs, "min_box_px": mb,
                      "confirm_hits": hits, "confirm_window": window, "match_iou": mi,
                      "obstacle_min_score": a.obstacle_score, "_iou": iou}
            metrics = eval_one(sequences, cache, base_filter, params, conf)
            rows.append({"iou": iou, "conf": conf, **{k: v for k, v in params.items() if not k.startswith("_")}, **metrics})

    def score(r):
        # Ưu tiên recall; phạt false positive và độ trễ. Chỉ để xếp hạng, không thay đổi runtime.
        return (-r["recall"], r["fp_per_min"], r["latency_s"] if r["latency_s"] is not None else 99)
    rows.sort(key=score)
    with (out / "results.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (out / "best.json").write_text(json.dumps(rows[:20], ensure_ascii=False, indent=2), encoding="utf-8")
    lines = ["# YOLO TUNING REPORT", "", f"- dataset: `{root}`", f"- model: `{model_path}`",
             f"- sequences: {len(sequences)}", f"- configs: {len(rows)}", "", "## Top 20", "",
             "| recall | FP/phút | precision | latency | conf | default | person | small | box | confirm | IoU |",
             "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|"]
    for r in rows[:20]:
        lines.append(f"| {r['recall']:.1%} | {r['fp_per_min']:.2f} | {r['precision']:.1%} | "
                     f"{r['latency_s'] if r['latency_s'] is not None else '—'} | {r['conf']} | {r['conf_default']} | "
                     f"{r['conf_person']} | {r['conf_small']} | {r['min_box_px']} | "
                     f"{r['confirm_hits']}/{r['confirm_window']} | {r['iou']} |")
    (out / "YOLO_TUNING_REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines[:30]))
    print(f"\nĐã ghi {out / 'results.csv'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
