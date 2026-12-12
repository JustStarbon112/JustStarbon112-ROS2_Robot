#!/usr/bin/env bash
# YOLOE (từ vựng mở) với bộ từ vựng TRONG NHÀ "nướng sẵn" ⇒ ONNX FP16 + danh sách lớp (ADR-034).
# Sau khi cố định từ vựng, YOLOE chạy như một detector thường (không cần mô hình văn bản lúc chạy) nhưng nhận được các vật COCO
# không có: thùng carton, giày, túi mua sắm, dây cáp, cửa, kệ… (YOLO11n bỏ sót khi thử 2026-11-17/18).
#
#   ./src/mecanum_ai/scripts/export_yoloe_onnx.sh            # từ vựng mặc định bên dưới
#   VOCAB="person,chair,cardboard box,shoe" ./src/mecanum_ai/scripts/export_yoloe_onnx.sh
#
# Rồi đặt trong src/mecanum_ai/config/scene_perception.yaml: model.path: ~/.local/share/mecanum_ai/models/yolo/yoloe11s_indoor.onnx
# Venv tạm (torch CPU + ultralytics) rồi xoá — mọi gói (kể cả gói ultralytics tự cài) chỉ vào venv tạm.
set -euo pipefail
OUT_DIR="${HOME}/.local/share/mecanum_ai/models/yolo"
VOCAB="${VOCAB:-person,chair,table,desk,sofa,bed,cardboard box,box,shoe,bag,shopping bag,backpack,bottle,cup,cable,door,laptop,book,monitor,trash can,fan,pillow,potted plant,ball,shelf,cabinet,stairs,robot}"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
mkdir -p "$OUT_DIR"
python3 -m venv "$WORK/venv"
export PATH="$WORK/venv/bin:$PATH" PIP_REQUIRE_VIRTUALENV=1 YOLO_CONFIG_DIR="$WORK/cfg"
pip install -q --index-url https://download.pytorch.org/whl/cpu torch==2.5.1 torchvision==0.20.1
pip install -q "ultralytics>=8.3.150,<8.4" "onnx==1.17.0" onnxslim onnxconverter-common "numpy<2" "git+https://github.com/ultralytics/CLIP.git"
cd "$WORK"
VOCAB="$VOCAB" python - "$OUT_DIR" <<'PY'
import json, os, sys
from pathlib import Path
import onnx
from onnxconverter_common import float16
from ultralytics import YOLOE
out = Path(sys.argv[1])
names = [n.strip() for n in os.environ["VOCAB"].split(",") if n.strip()]
model = YOLOE("yoloe-11s-seg.pt")
model.set_classes(names, model.get_text_pe(names))
path = Path(model.export(format="onnx", imgsz=640, opset=17, simplify=True, dynamic=False))
fp16 = float16.convert_float_to_float16(onnx.load(str(path)), keep_io_types=True)   # vào/ra vẫn float32
onnx.save(fp16, str(out / "yoloe11s_indoor.onnx"))
(out / "yoloe11s_indoor.json").write_text(json.dumps({"names": names, "source": "yoloe-11s-seg", "fp16": True},
                                                      ensure_ascii=False, indent=1), encoding="utf-8")
print("OK", out / "yoloe11s_indoor.onnx", len(names), "lớp")
PY
"${HOME}/.venvs/mecanum_ai/bin/python" -c "
import onnxruntime as o; s=o.InferenceSession('$OUT_DIR/yoloe11s_indoor.onnx', providers=['CPUExecutionProvider'])
print('vào', s.get_inputs()[0].shape, 'ra', [x.shape for x in s.get_outputs()])"
echo "Xong. Đặt model.path tới yoloe11s_indoor.onnx trong src/mecanum_ai/config/scene_perception.yaml rồi mở lại app."
