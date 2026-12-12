#!/usr/bin/env bash
# Tạo ~/.local/share/mecanum_ai/models/onnx/depth_metric_indoor_small.onnx (ADR-033): Depth Anything V2 Metric-Indoor-Small
# (độ sâu MÉT, Apache-2.0) cùng định dạng ONNX với model tương đối đang dùng (pixel_values → predicted_depth, B×H×W).
# Venv tạm (torch CPU + transformers) rồi xoá — không đụng ~/.venvs/mecanum_ai, không đụng Python hệ thống.
set -euo pipefail
OUT_DIR="${HOME}/.local/share/mecanum_ai/models/onnx"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
mkdir -p "$OUT_DIR"
python3 -m venv "$WORK/venv"
export PATH="$WORK/venv/bin:$PATH" PIP_REQUIRE_VIRTUALENV=1 HF_HOME="$WORK/hf"
pip install -q --index-url https://download.pytorch.org/whl/cpu torch==2.5.1
pip install -q "transformers==4.46.3" "onnx==1.17.0" "numpy<2" pillow
python - "$OUT_DIR/depth_metric_indoor_small.onnx" <<'PY'
import sys, torch
from transformers import AutoModelForDepthEstimation
m = AutoModelForDepthEstimation.from_pretrained("depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf").eval()
class Wrap(torch.nn.Module):
    def __init__(s, m): super().__init__(); s.m = m
    def forward(s, pixel_values): return s.m(pixel_values=pixel_values).predicted_depth
x = torch.randn(1, 3, 196, 266)
torch.onnx.export(Wrap(m), x, sys.argv[1], input_names=["pixel_values"], output_names=["predicted_depth"], opset_version=17,
                  dynamic_axes={"pixel_values": {0: "batch_size", 2: "height", 3: "width"},
                                "predicted_depth": {0: "batch_size", 1: "height", 2: "width"}})
print("OK", sys.argv[1])
PY
"${HOME}/.venvs/mecanum_ai/bin/python" -c "
import onnxruntime as o, numpy as np; s=o.InferenceSession('$OUT_DIR/depth_metric_indoor_small.onnx', providers=['CPUExecutionProvider'])
y=s.run(None, {'pixel_values': np.zeros((1,3,196,266), np.float32)})[0]; print('kiểm:', y.shape, 'độ sâu (m) trung vị', float(np.median(y)))"
echo "Xong. Bật bằng model.kind: metric trong src/mecanum_ai/config/depth_3d.yaml (ADR-033)."
