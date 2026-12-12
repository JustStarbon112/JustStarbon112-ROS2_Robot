#!/usr/bin/env bash
# Cài môi trường cho src/mecanum_ai (ADR-017) trên laptop WSL — không cần sudo, không đụng Pi.
#   venv ~/.venvs/mecanum_ai (--system-site-packages để dùng rclpy/cv2 của ROS)
#   onnxruntime-gpu + thư viện CUDA/cuDNN qua pip (~1 GB), numpy<2 (cv2 4.5 của Ubuntu 22.04)
#   model Depth Anything V2-Small ONNX (Apache-2.0) → ~/.local/share/mecanum_ai/models/onnx/
# Tuỳ chọn bản đồ 3D: sudo apt install -y ros-humble-octomap-server
set -euo pipefail
VENV="${MECANUM_AI_VENV:-$HOME/.venvs/mecanum_ai}"
MODELS="${MECANUM_AI_MODELS:-$HOME/.local/share/mecanum_ai/models}"

if [[ ! -x "$VENV/bin/python" ]]; then
  python3 -m venv --system-site-packages "$VENV"
fi
"$VENV/bin/python" -m pip install -q --upgrade pip
"$VENV/bin/python" -m pip install -q "onnxruntime-gpu[cuda,cudnn]" "numpy<2" huggingface_hub

mkdir -p "$MODELS"
"$VENV/bin/python" - "$MODELS" <<'PY'
import sys
from huggingface_hub import hf_hub_download
for f in ("onnx/model_fp16.onnx", "onnx/model.onnx"):
    print(hf_hub_download("onnx-community/depth-anything-v2-small", f, local_dir=sys.argv[1]))
PY

"$VENV/bin/python" - <<'PY'
import onnxruntime as ort
ort.preload_dlls()
print("onnxruntime", ort.__version__, ort.get_available_providers())
PY
echo "Xong. Bật chế độ 3D: MECANUM_CAMERA_3D=1 python3 app.py"
