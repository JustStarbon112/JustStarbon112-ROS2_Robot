#!/usr/bin/env bash
# Chuyển YOLO ONNX fp32 đang dùng sang FP16 (vào/ra vẫn float32) ⇒ nhanh hơn + ít VRAM hơn trên RTX (ADR-034). Không cần torch.
#   ./src/mecanum_ai/scripts/yolo_to_fp16.sh [~/.local/share/mecanum_ai/models/yolo/yolo11n.onnx]
set -euo pipefail
SRC="${1:-${HOME}/.local/share/mecanum_ai/models/yolo/yolo11n.onnx}"
DST="${SRC%.onnx}_fp16.onnx"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
python3 -m venv "$WORK/venv"
export PATH="$WORK/venv/bin:$PATH" PIP_REQUIRE_VIRTUALENV=1
pip install -q "onnx==1.17.0" onnxconverter-common "numpy<2"
python - "$SRC" "$DST" <<'PY'
import sys, onnx
from onnxconverter_common import float16
onnx.save(float16.convert_float_to_float16(onnx.load(sys.argv[1]), keep_io_types=True), sys.argv[2])
print("OK", sys.argv[2])
PY
[ -f "${SRC%.onnx}.json" ] && cp "${SRC%.onnx}.json" "${DST%.onnx}.json" || true
echo "Đặt model.path: $DST trong src/mecanum_ai/config/scene_perception.yaml (đo: scripts/eval_preprocess.py --model $DST)."
