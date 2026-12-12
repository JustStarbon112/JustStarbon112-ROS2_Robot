#!/usr/bin/env bash
# Giọng nói cho Robot Mecanum (ADR-030/038): nghe = PhoWhisper-small (faster-whisper, venv AI); đọc = MỘT giọng duy nhất Microsoft HoaiMy
# (edge-tts, cần Internet) trong venv riêng ~/.venvs/mecanum_tts. Giọng cũ (Piper, VieNeu) đã gỡ 2026-11-19. Chạy MỘT lần trên laptop.
# Chỉ cài vào venv (không đụng Python hệ thống — PIP_REQUIRE_VIRTUALENV chặn lỡ tay).
set -euo pipefail
VENV="${HOME}/.venvs/mecanum_ai"
MODELS="${HOME}/.local/share/mecanum_ai/models"
export PIP_REQUIRE_VIRTUALENV=1
"$VENV/bin/pip" install -q "faster-whisper==1.1.1" "soundcard==0.4.3" "sherpa-onnx==1.13.8"
# faster-whisper kéo theo `onnxruntime` bản CPU — nó ĐÈ lên onnxruntime-gpu (cùng module) ⇒ depth_3d/YOLO mất CUDA
# (gặp 2026-11-18). Gỡ bản CPU và cài lại đúng bản GPU đang dùng.
GPU_VER="$("$VENV/bin/pip" show onnxruntime-gpu 2>/dev/null | awk '/^Version:/{print $2}')"
if "$VENV/bin/pip" show onnxruntime >/dev/null 2>&1 && [ -n "$GPU_VER" ]; then
  "$VENV/bin/pip" uninstall -y -q onnxruntime
  "$VENV/bin/pip" install -q --force-reinstall --no-deps "onnxruntime-gpu==$GPU_VER"
fi
"$VENV/bin/python" -c "import onnxruntime as o; o.preload_dlls(); p=o.get_available_providers(); assert 'CUDAExecutionProvider' in p, p; print('onnxruntime GPU OK')"
mkdir -p "$MODELS/whisper"
# PhoWhisper-small (VinAI) bản CT2 — nhận tiếng Việt tốt hơn whisper small (đo 2026-11-18, ADR-030 bổ sung).
"$VENV/bin/python" - "$MODELS/whisper" <<'PY'
import sys
from huggingface_hub import snapshot_download
from faster_whisper import WhisperModel
path = snapshot_download("mad1999/pho-whisper-small-ct2", cache_dir=sys.argv[1])
WhisperModel(path, device="cpu", compute_type="int8")
print("PhoWhisper-small OK:", path)
PY
# ADR-112: speaker embedding local (chỉ giọng đã đăng ký). Model 27 MB, không gửi audio lên mạng.
mkdir -p "$MODELS/speaker"
SPK="$MODELS/speaker/3dspeaker_speech_campplus_sv_zh_en_16k-common_advanced.onnx"
if [ ! -f "$SPK" ]; then
  curl -L --fail --retry 2 -o "$SPK" \
    "https://github.com/k2-fsa/sherpa-onnx/releases/download/speaker-recongition-models/3dspeaker_speech_campplus_sv_zh_en_16k-common_advanced.onnx" \
    || echo "CẢNH BÁO: chưa tải được model speaker; Speaker ID sẽ tắt (voice vẫn chạy)."
fi
"$VENV/bin/python" - "$SPK" <<'PY'
import sys
from pathlib import Path
p = Path(sys.argv[1])
if not p.is_file():
    print("Speaker model chưa có — bỏ qua")
    raise SystemExit(0)
import sherpa_onnx
cfg = sherpa_onnx.SpeakerEmbeddingExtractorConfig(model=str(p), num_threads=1, provider="cpu")
ext = sherpa_onnx.SpeakerEmbeddingExtractor(cfg)
print("Speaker embedding OK:", ext.dim, "chiều")
PY
# ADR-038: giọng đọc duy nhất Microsoft HoaiMy Neural (edge-tts) + giải mã MP3 không cần ffmpeg — venv riêng, ~110 MB.
# GHIM 7.2.3 (máy chủ api.msedgeservices.com): đo 2026-11-19 bản 7.3.1 (speech.platform.bing.com) đọc được 2/12 câu, 7.2.3 22/24.
TTS_VENV="${MECANUM_TTS_VENV:-$HOME/.venvs/mecanum_tts}"
[ -x "$TTS_VENV/bin/python" ] || python3 -m venv "$TTS_VENV"
"$TTS_VENV/bin/pip" install -q --upgrade pip
"$TTS_VENV/bin/pip" install -q "edge-tts==7.2.3" "miniaudio==1.71" "numpy<2"
"$TTS_VENV/bin/python" -c "import edge_tts, miniaudio; print('edge-tts OK (giọng HoaiMy, cần Internet)')"
echo "OK: giọng nói đã cài. Mở app với MECANUM_AI=1 rồi bấm micro trong tab Trợ lý AI."
