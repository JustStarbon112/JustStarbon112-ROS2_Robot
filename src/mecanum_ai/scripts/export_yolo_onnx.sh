#!/usr/bin/env bash
# Tạo ~/.local/share/mecanum_ai/models/yolo/yolo11n.onnx (ADR-027). Chạy MỘT lần trên laptop.
# Dùng venv tạm (torch CPU + ultralytics) rồi xoá — không đụng venv ~/.venvs/mecanum_ai.
# Giấy phép: YOLO11 (Ultralytics) AGPL-3.0 — dùng cho đồ án / nội bộ.
set -euo pipefail
OUT_DIR="${HOME}/.local/share/mecanum_ai/models/yolo"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
mkdir -p "$OUT_DIR"
python3 -m venv "$WORK/venv"
"$WORK/venv/bin/pip" install -q --index-url https://download.pytorch.org/whl/cpu torch==2.5.1 torchvision==0.20.1
# onnxruntime cài sẵn trong venv tạm: thiếu nó Ultralytics tự "AutoUpdate" bằng pip đầu tiên trên PATH
# (= pip của Python HỆ THỐNG) ⇒ để rác trong ~/.local. PATH + YOLO_CONFIG_DIR giữ mọi thứ trong thư mục tạm.
"$WORK/venv/bin/pip" install -q ultralytics==8.3.40 onnx==1.17.0 onnxslim==0.1.42 onnxruntime==1.20.1 "numpy<2"
# 2026-11-17: bản đầu thiếu các dòng này ⇒ Ultralytics cài numpy 2.2.6 + onnxruntime vào ~/.local, làm hỏng cv2/ROS hệ thống.
export PATH="$WORK/venv/bin:$PATH" YOLO_CONFIG_DIR="$WORK/ultralytics_cfg" YOLO_AUTOINSTALL=false PIP_REQUIRE_VIRTUALENV=1
cd "$WORK"
"$WORK/venv/bin/python" -c "
from ultralytics import YOLO
print(YOLO('yolo11n.pt').export(format='onnx', imgsz=640, opset=17, simplify=True, dynamic=False))"
cp "$WORK/yolo11n.onnx" "$OUT_DIR/yolo11n.onnx"
# Kiểm model bằng onnxruntime của venv AI (đầu vào 1×3×640×640, đầu ra 1×84×8400).
"${HOME}/.venvs/mecanum_ai/bin/python" -c "
import onnxruntime as o; s=o.InferenceSession('$OUT_DIR/yolo11n.onnx', providers=['CPUExecutionProvider'])
print('input', s.get_inputs()[0].shape, 'output', s.get_outputs()[0].shape)"
echo "OK: $OUT_DIR/yolo11n.onnx ($(du -h "$OUT_DIR/yolo11n.onnx" | cut -f1))"
