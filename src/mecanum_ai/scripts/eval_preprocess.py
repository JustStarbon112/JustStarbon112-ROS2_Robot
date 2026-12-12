#!/usr/bin/env python3
"""So YOLO có / không tiền xử lý trên một thư mục ảnh (ADR-027) — đo thay vì đoán.

    ~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/eval_preprocess.py <thư_mục_ảnh> [--dashboard-crop] [--out <thư_mục>]

--dashboard-crop: ảnh chụp màn hình dashboard ⇒ tự cắt vùng camera (giữa hai viền đen) và đưa về 640×480.
In mỗi ảnh: độ sáng, độ nét, nhiễu, số vật (thô / sau lọc) và điểm tin cậy cho hai trường hợp; ghi ảnh có khung vào --out.
"""
import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mecanum_ai.frame_quality import PreprocessConfig, enhance_low_light, frame_stats  # noqa: E402
from mecanum_ai.scene_geometry import (FilterConfig, decode_yolo, letterbox, prefilter,  # noqa: E402
                                       to_blob)

MODEL = Path.home() / ".local/share/mecanum_ai/models/yolo/yolo11n.onnx"


def dashboard_crop(bgr: np.ndarray) -> np.ndarray:
    """Vùng ảnh camera trong ảnh chụp dashboard: giữa hai viền đen (17,17,17), cao theo cột viền."""
    blk = (np.abs(bgr.astype(int) - 17).sum(2) < 6)
    w = blk.shape[1]
    col = int(np.argmax(blk[:, : w // 4].sum(0)))
    ys = np.where(blk[:, col])[0]
    y0, y1 = ys.min(), ys.max()
    bx = np.where(blk[(y0 + y1) // 2])[0]
    x0, x1 = bx[bx < w // 3].max() + 1, bx[bx > w // 2].min() - 1
    return cv2.resize(bgr[y0:y1 + 1, x0:x1 + 1], (640, 480), interpolation=cv2.INTER_AREA)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    ap.add_argument("--dashboard-crop", action="store_true")
    ap.add_argument("--model", default=str(MODEL))
    ap.add_argument("--out", default=None)
    ap.add_argument("--conf", type=float, default=0.25, help="ngưỡng thô thấp để thấy cả vật yếu")
    ap.add_argument("--clahe", type=float, default=None, help="thử CLAHE clip (mặc định theo cấu hình: tắt)")
    a = ap.parse_args(argv)
    import onnxruntime as ort
    try:
        ort.preload_dlls()          # thư viện CUDA/cuDNN cài qua pip trong venv
    except Exception:  # noqa: BLE001
        pass
    sess = ort.InferenceSession(a.model, providers=["CUDAExecutionProvider", "CPUExecutionProvider"])
    name = sess.get_inputs()[0].name
    pre, filt = PreprocessConfig(), FilterConfig()
    if a.clahe is not None:
        pre = PreprocessConfig(clahe_clip=a.clahe)
    out_dir = Path(a.out) if a.out else None
    if out_dir:
        out_dir.mkdir(parents=True, exist_ok=True)

    def detect(img):
        lb, r, pad = letterbox(img, 640)
        return decode_yolo(sess.run(None, {name: to_blob(lb)})[0], r, pad, 640, 480, a.conf, 0.5)

    files = sorted(p for p in Path(a.folder).iterdir() if p.suffix.lower() in (".png", ".jpg", ".jpeg"))
    for path in files:
        img = cv2.imread(str(path))
        if img is None:
            continue
        try:
            img = dashboard_crop(img) if a.dashboard_crop else cv2.resize(img, (640, 480))
        except ValueError:
            print(f"{path.name}: không tìm thấy vùng camera — bỏ qua")
            continue
        st = frame_stats(img)
        t0 = time.perf_counter()
        enh, done = enhance_low_light(img, st, pre)
        pre_ms = (time.perf_counter() - t0) * 1000
        rows = []
        for tag, im in (("gốc", img), ("tiền xử lý" if done else "gốc (đủ sáng)", enh)):
            raw = detect(im)
            kept = prefilter(raw, filt)
            desc = ", ".join(f"{d.label} {d.score:.2f}" for d in sorted(raw, key=lambda d: -d.score)[:6]) or "—"
            rows.append(f"    {tag:16} thô {len(raw):2d} | sau lọc {len(kept):2d} | {desc}")
            if out_dir:
                vis = im.copy()
                for d in raw:
                    ok = d in kept
                    cv2.rectangle(vis, (int(d.x1), int(d.y1)), (int(d.x2), int(d.y2)), (0, 200, 0) if ok else (0, 0, 255), 2)
                    cv2.putText(vis, f"{d.label} {d.score:.2f}", (int(d.x1), max(12, int(d.y1) - 4)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 0) if ok else (0, 0, 255), 1, cv2.LINE_AA)
                cv2.imwrite(str(out_dir / f"{path.stem}_{'pre' if im is enh and done else 'raw'}.jpg"), vis)
        print(f"{path.name}: sáng {st.luma:.0f} nét {st.sharpness:.0f} nhiễu {st.noise:.1f} | tăng sáng {done} ({pre_ms:.1f} ms)")
        print("\n".join(rows))
    return 0


if __name__ == "__main__":
    sys.exit(main())
