#!/usr/bin/env python3
"""Thu dataset snapshot cho YOLO (ADR-111) — HTTP từ camera_hub, không cần ROS.

    python3 src/mecanum_ai/scripts/capture_yolo_dataset.py \
      --url http://127.0.0.1:8090/snapshot \
      --out debug_out/yolo_tune/chair_1.0m \
      --label chair --distance 1.0 --seconds 8 --fps 5

Mỗi thư mục là một sequence có `meta.json`; eval_yolo_params.py đọc các thư mục này.
Không gửi ảnh đi đâu; chỉ ghi vào debug_out (đã nằm trong .gitignore của dự án).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import time
import urllib.request
from pathlib import Path


def fetch(url: str, timeout: float = 1.5):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        data = r.read()
        seq = r.headers.get("X-Frame-Seq")
        received = r.headers.get("X-Frame-Received")
    return data, seq, received


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="http://127.0.0.1:8090/snapshot")
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default="", help="nhãn kỳ vọng, nhiều nhãn cách nhau bởi dấu phẩy")
    ap.add_argument("--distance", type=float, default=None, help="khoảng cách thật tới vật (m), chỉ để ghi meta")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--fps", type=float, default=5.0)
    ap.add_argument("--lighting", default="normal")
    ap.add_argument("--motion", default="static")
    ap.add_argument("--prefix", default="frame")
    a = ap.parse_args(argv)
    if a.fps <= 0 or a.seconds <= 0:
        ap.error("--fps và --seconds phải > 0")

    out = Path(a.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    labels = [s.strip() for s in str(a.label).split(",") if s.strip()]
    seen = set()
    saved = 0
    errors = 0
    t0 = time.monotonic()
    interval = 1.0 / float(a.fps)
    while time.monotonic() - t0 < float(a.seconds):
        tick = time.monotonic()
        try:
            data, seq, received = fetch(a.url)
            digest = hashlib.sha1(data).hexdigest()
            if digest not in seen:
                seen.add(digest)
                saved += 1
                path = out / f"{a.prefix}_{saved:05d}.jpg"
                path.write_bytes(data)
                print(f"  {path.name} {len(data) // 1024} KiB seq={seq or '?'} received={received or '?'}")
            errors = 0
        except Exception as exc:  # noqa: BLE001 — camera có thể chưa lên; thử lại tới hết thời gian
            errors += 1
            if errors <= 3:
                print(f"  lỗi snapshot: {exc}")
        time.sleep(max(0.0, interval - (time.monotonic() - tick)))

    meta = {"expected": labels, "distance_m": a.distance, "seconds": float(a.seconds),
            "fps_requested": float(a.fps), "frames": saved, "lighting": a.lighting,
            "motion": a.motion, "captured_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "source": a.url}
    (out / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"Đã lưu {saved} ảnh vào {out} | expected={labels or '(trống)'}")
    return 0 if saved else 1


if __name__ == "__main__":
    raise SystemExit(main())
