#!/usr/bin/env bash
# Chạy toàn bộ robot trên laptop bằng MỘT lệnh: tự kiểm + tự cài cái còn thiếu, build, rồi mở app
# (dashboard + RViz + camera 3D + YOLO + trợ lý AI qwen2.5:0.5b + giọng nói).
#
#   ./run_robot.sh                 # đủ tính năng
#   ./run_robot.sh --check         # chỉ kiểm/cài, không mở app
#   ./run_robot.sh --yoloe         # YOLOE từ vựng trong nhà (thùng carton, giày, cáp…) thay YOLO11n — export nếu chưa có
#   ./run_robot.sh --metric-depth  # depth Metric-Indoor (ADR-033) — export nếu chưa có
#   ./run_robot.sh --mapping       # chạy kèm OctoMap từ đầu (thường dashboard tự bật cùng SLAM)
#   ./run_robot.sh --free          # lái tự do nhẹ: controller + camera + YOLO; KHÔNG AMCL/Nav2/SLAM/RViz
#   ./run_robot.sh --free-ai       # như --free nhưng bật trợ lý AI + micro/giọng nói để điều khiển bằng lời
#   ./run_robot.sh --lite          # chế độ nhẹ cho Nav2/AMCL: tắt AI/YOLO/3D, giảm lag (khuyên dùng khi test Nav2)
#   ./run_robot.sh --no-ai --no-yolo --no-3d --skip-build    # tắt từng phần
#   ./run_robot.sh --stop          # dừng mọi tiến trình robot còn sót trên laptop (không đụng Pi)
#   ./run_robot.sh --no-person-slow  # Nav2 KHÔNG tự giảm tốc khi camera/YOLO thấy người (ADR-041)
#   ./run_robot.sh --slam-voxel --mapping  # bật gộp 3D→2D khi Save map; vẫn phải tick checkbox trong SLAM (ADR-079)
#   ./run_robot.sh --slam-voxel --voxel-global  # global costmap Static→Voxel→Inflation (ADR-080)
# Mỗi bước chỉ cài khi THIẾU; chạy lại nhiều lần an toàn. Cần sudo chỉ khi thiếu gói ROS (apt).
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV="${MECANUM_AI_VENV:-$HOME/.venvs/mecanum_ai}"
PY="$VENV/bin/python"
MODELS="${MECANUM_AI_MODELS:-$HOME/.local/share/mecanum_ai/models}"
ok()   { printf '  \033[32m✓\033[0m %s\n' "$*"; }
doing(){ printf '  \033[33m⟳\033[0m %s\n' "$*"; }
warn() { printf '  \033[31m⚠\033[0m %s\n' "$*"; }
step() { printf '\n\033[1m%s\033[0m\n' "$*"; }
AI=1 YOLO=1 CAM3D=1 MAPPING=0 CHECK=0 BUILD=1 YOLOE=0 METRIC=0 STOP=0 PERSONSLOW=1 LITE=0 FREE=0 FREE_AI=0
AI_MODEL="${MECANUM_AI_MODEL:-qwen2.5:0.5b}"
SLAM_VOXEL=0 VOXEL_GLOBAL=0
APP_ARGS=()
ARGS=("$@")
for ((i=0; i<${#ARGS[@]}; i++)); do
  a="${ARGS[i]}"
  while [[ "$a" == *[.,\;:] ]]; do a="${a%?}"; done   # "--yoloe." chép kèm dấu câu ⇒ vẫn hiểu
  case "$a" in
    --check) CHECK=1 ;; --no-ai) AI=0 ;; --no-yolo) YOLO=0 ;; --no-3d) CAM3D=0 ;; --mapping) MAPPING=1 ;;
    --skip-build) BUILD=0 ;; --yoloe) YOLOE=1 ;; --metric-depth) METRIC=1 ;;
    --stop) STOP=1 ;; --no-person-slow) PERSONSLOW=0 ;; --slam-voxel) SLAM_VOXEL=1 ;;
    --voxel-global) VOXEL_GLOBAL=1 ;;
    --free) FREE=1; FREE_AI=0; AI=0; YOLO=1; CAM3D=1; MAPPING=0; PERSONSLOW=0; LITE=0; SLAM_VOXEL=0; VOXEL_GLOBAL=0 ;;
    --free-ai) FREE=1; FREE_AI=1; AI=1; YOLO=1; CAM3D=1; MAPPING=0; PERSONSLOW=0; LITE=0; SLAM_VOXEL=0; VOXEL_GLOBAL=0 ;;
    --lite|--nav2) LITE=1; AI=0; YOLO=0; CAM3D=0; MAPPING=0; PERSONSLOW=0 ;;
    -h|--help) sed -n 2,18p "$0"; exit 0 ;;
    *) echo "Tham số lạ: $a (xem --help)"; exit 2 ;;
  esac
done
if ((LITE)); then
  warn "Chế độ --lite: tắt AI/YOLO/3D để giảm lag khi test AMCL/Nav2."
fi
if ((FREE)); then
  # --free is explicit: YOLO/camera stay on, everything Nav2/AMCL/SLAM is off.
  YOLO=1; CAM3D=1; MAPPING=0; PERSONSLOW=0
  SLAM_VOXEL=0; VOXEL_GLOBAL=0
  if ((FREE_AI)); then
    AI=1
    warn "Chế độ --free-ai: lái tự do + YOLO + trợ lý AI/giọng nói; tắt AMCL/Nav2/SLAM/RViz; bấm nút AI để bật micro/NL (chat nói 'robot ...')."
  else
    AI=0
    warn "Chế độ --free: lái tự do + YOLO; tắt AMCL/Nav2/SLAM/RViz để nhẹ nhất (dùng --free-ai để nói chuyện)."
  fi
fi
if ((SLAM_VOXEL)) && (( ! CAM3D )); then
  echo "--slam-voxel cần camera 3D (/camera/points_3d); bỏ --no-3d/--lite hoặc dùng --slam-voxel một mình." >&2
  exit 2
fi
if ((VOXEL_GLOBAL)) && (( ! SLAM_VOXEL )); then
  echo "--voxel-global cần --slam-voxel (cloud /slam/voxel_projected_cloud); xem ADR-080." >&2
  exit 2
fi
if ((VOXEL_GLOBAL)) && (( ! CAM3D )); then
  echo "--voxel-global cần camera 3D (/camera/points_3d); bỏ --no-3d/--lite." >&2
  exit 2
fi
((SLAM_VOXEL)) && APP_ARGS+=(--slam-voxel)
((VOXEL_GLOBAL)) && APP_ARGS+=(--voxel-global)
cd "$REPO"
# Tránh egg-info/source shadowing metadata install khi terminal có PYTHONPATH cũ.
if [[ -n "${PYTHONPATH:-}" ]]; then
  warn "bỏ PYTHONPATH cũ để tránh metadata ROS stale (${PYTHONPATH})"
  unset PYTHONPATH
fi

if ((STOP)); then
  step "Dừng tiến trình robot còn sót trên laptop"
  python3 - "$REPO" <<'PY'
import os, re, signal, sys, time
sys.path.insert(0, os.path.join(sys.argv[1], "src", "mecanum_robot"))
from mecanum_robot.process_groups import stop_groups, stop_registered
done = stop_registered()
# Quét thêm theo dòng lệnh (nhóm không có trong sổ, vd. lần chạy từ code cũ).
pat = re.compile(r"ros2 (launch|run) mecanum_(robot|ai)|mecanum_ai\.(voice_node|depth_3d_node|scene_perception_node|camera_hub)|"
                 r"/install/mecanum_(robot|ai)/lib/|"
                 r"fast-discovery-server -i 1 -l 127\.0\.0\.1")  # ADR-152: discovery cục bộ của app
me = os.getpgrp()
groups = set()
for pid in filter(str.isdigit, os.listdir("/proc")):
    try:
        cmd = open(f"/proc/{pid}/cmdline", "rb").read().replace(b"\0", b" ").decode(errors="ignore")
        if pat.search(cmd) and "run_robot.sh" not in cmd:
            groups.add(os.getpgid(int(pid)))
    except (OSError, ProcessLookupError):
        pass
groups.discard(me)
more = stop_groups(sorted(groups))
print(f"  ✓ đã dừng {len(done) + len(more)} nhóm tiến trình" if done or more else "  ✓ không còn tiến trình robot nào chạy")
PY
  # ADR-151: Discovery Server tích participant cũ qua mỗi lần bật/tắt — làm mới khi đã dừng hết node laptop.
  python3 - "$REPO" <<'PY' || true
import importlib.util, os, sys
spec = importlib.util.spec_from_file_location("mecanum_launcher", os.path.join(sys.argv[1], "app.py"))
launcher = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launcher)
launcher.refresh_discovery_server_if_stale()
PY
  exit 0
fi

step "1. Gói ROS 2 Humble (apt)"
APT=(python3-colcon-common-extensions python3-opencv python3-pyqt5 python3-serial python3-yaml ros-humble-cv-bridge
     ros-humble-imu-tools ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-robot-state-publisher ros-humble-rviz2
     ros-humble-robot-localization ros-humble-slam-toolbox ros-humble-joy ros-humble-octomap-server)
MISSING=()
for p in "${APT[@]}"; do dpkg -s "$p" >/dev/null 2>&1 || MISSING+=("$p"); done
if ((${#MISSING[@]})); then
  doing "cài ${MISSING[*]} (cần mật khẩu sudo)"
  sudo apt-get update -q && sudo apt-get install -y "${MISSING[@]}" || { warn "cài apt lỗi"; exit 1; }
else ok "đủ ${#APT[@]} gói"; fi
set +u; source /opt/ros/humble/setup.bash; set -u

if ((CAM3D || AI)); then
  step "2. Môi trường AI (venv $VENV) + model độ sâu"
  if [[ ! -x "$PY" || ! -f "$MODELS/onnx/model_fp16.onnx" ]]; then
    doing "tạo venv + onnxruntime-gpu + Depth Anything V2-Small"; ./scripts/install_mecanum_ai_env.sh || { warn "lỗi cài venv"; exit 1; }
  else ok "venv + Depth Anything V2-Small"; fi
  # Gói faster-whisper/piper từng kéo onnxruntime bản CPU đè lên bản GPU ⇒ depth/YOLO mất CUDA (gặp 2026-11-18).
  if ! "$PY" -c "import onnxruntime as o; o.preload_dlls(); assert 'CUDAExecutionProvider' in o.get_available_providers()" 2>/dev/null; then
    GPU_VER="$("$VENV/bin/pip" show onnxruntime-gpu 2>/dev/null | awk '/^Version:/{print $2}')"
    doing "onnxruntime mất CUDA ⇒ sửa (onnxruntime-gpu ${GPU_VER:-mới nhất})"
    PIP_REQUIRE_VIRTUALENV=1 "$VENV/bin/pip" uninstall -y -q onnxruntime >/dev/null 2>&1 || true
    PIP_REQUIRE_VIRTUALENV=1 "$VENV/bin/pip" install -q --force-reinstall --no-deps "onnxruntime-gpu${GPU_VER:+==$GPU_VER}"
    "$PY" -c "import onnxruntime as o; o.preload_dlls(); print('    providers', o.get_available_providers())" 2>/dev/null | grep -v "^\[W" || true
  else ok "onnxruntime có GPU (CUDA)"; fi
  if ((METRIC)); then
    if [[ -f "$MODELS/onnx/depth_metric_indoor_small.onnx" ]]; then ok "depth Metric-Indoor";
    else doing "export depth Metric-Indoor (~10 phút)"; ./src/mecanum_ai/scripts/export_depth_metric.sh || { warn "export lỗi ⇒ dùng depth tương đối"; METRIC=0; }; fi
  fi
fi

if ((YOLO && CAM3D)); then
  step "3. Nhận diện vật thể (YOLO)"
  if ((YOLOE)); then
    if [[ -f "$MODELS/yolo/yoloe11s_indoor.onnx" ]]; then ok "YOLOE từ vựng trong nhà";
    else doing "export YOLOE (~10 phút)"; ./src/mecanum_ai/scripts/export_yoloe_onnx.sh || { warn "export YOLOE lỗi ⇒ dùng YOLO11n"; YOLOE=0; }; fi
  fi
  if [[ -f "$MODELS/yolo/yolo11n.onnx" ]]; then ok "YOLO11n"; else doing "export YOLO11n"; ./src/mecanum_ai/scripts/export_yolo_onnx.sh || warn "export YOLO11n lỗi"; fi
fi

if ((AI)); then
  step "4. Giọng nói (nghe PhoWhisper, đọc Microsoft HoaiMy) và ${AI_MODEL} (Ollama trên Windows)"
  if "$PY" -c "import importlib.util as u, sys; sys.exit(any(u.find_spec(m) is None for m in ('faster_whisper','soundcard','sherpa_onnx')))" 2>/dev/null \
     && ls -d "$MODELS"/whisper/models--mad1999--pho-whisper-small-ct2 >/dev/null 2>&1 \
     && [ -f "$MODELS/speaker/3dspeaker_speech_campplus_sv_zh_en_16k-common_advanced.onnx" ] \
     && "$HOME/.venvs/mecanum_tts/bin/python" -c "import edge_tts, miniaudio, importlib.metadata as m; assert m.version('edge-tts') == '7.2.3'" 2>/dev/null; then
    ok "giọng nói đủ: nghe PhoWhisper, đọc ${MECANUM_TTS_VOICE:-Microsoft HoaiMy} (giọng duy nhất, cần Internet), phát qua Windows"
  else doing "cài giọng nói"; ./src/mecanum_ai/scripts/install_voice.sh || warn "cài giọng nói lỗi (vẫn chạy được, không có micro/giọng đọc)"; fi
  SPK_PROFILE="${MECANUM_SPEAKER_PROFILE:-$HOME/.config/mecanum_robot/speaker_profile.npz}"
  if [ -f "$SPK_PROFILE" ]; then ok "Speaker ID: đã có voiceprint ($(basename "$SPK_PROFILE"))";
  else doing "Speaker ID: chưa đăng ký giọng — chạy: ~/.venvs/mecanum_ai/bin/python src/mecanum_ai/scripts/enroll_speaker.py --guided"; fi
  GW="$(ip route show default | awk '{print $3; exit}')"
  TAGS="$(curl -s --max-time 3 "http://${GW}:11434/api/tags" || true)"
  if [[ -z "$TAGS" ]]; then warn "không gọi được Ollama ở ${GW}:11434 — mở ứng dụng Ollama trên Windows (biến OLLAMA_HOST=0.0.0.0)";
  elif grep -Fq "\"${AI_MODEL}\"" <<<"$TAGS"; then ok "Ollama + ${AI_MODEL}";
  else warn "Ollama chạy nhưng chưa có ${AI_MODEL} (đổi model: MECANUM_AI_MODEL=<tên>)"; fi
fi

if ((BUILD)); then
  step "5. Build"
  colcon build --symlink-install --packages-select mecanum_robot mecanum_ai --allow-overriding mecanum_robot mecanum_ai 2>&1 | tail -1
fi
set +u; source "$REPO/install/setup.bash"; set -u

if ((CHECK)); then step "Kiểm xong (--check) — không mở app."; exit 0; fi
step "6. Mở app"
export MECANUM_CAMERA_3D=$CAM3D MECANUM_PERCEPTION=$((YOLO && CAM3D)) MECANUM_AI=$AI MECANUM_CAMERA_3D_MAPPING=$MAPPING MECANUM_SLAM_VOXEL=$SLAM_VOXEL MECANUM_NAV_GLOBAL_VOXEL=$VOXEL_GLOBAL MECANUM_FREE_DRIVE=$FREE MECANUM_FREE_AI=$FREE_AI
export MECANUM_NAV_PERSON_SLOW=$((PERSONSLOW && YOLO && CAM3D))      # ADR-041: YOLO thấy người ⇒ Nav2 40 %
if ((FREE_AI)); then
  # ADR-135: AI/voice nodes start with the app, but do NOT auto-enable the mic
  # while the controller is still STOP. Pressing AI switches to NL, starts the
  # mic/TTS, and only then does /cmd_vel_nl become valid.
  export MECANUM_AI_ALWAYS_LISTEN="${MECANUM_AI_ALWAYS_LISTEN:-0}"
  export MECANUM_AI_TTS="${MECANUM_AI_TTS:-1}"
fi
if ((AI || FREE_AI)); then
  # ADR-135/141: chặn tiếng nền/TV bị Whisper "bịa" thành câu — cho MỌI chế độ có AI (trước chỉ --free). Lệnh trực tiếp
  # (tiến/lùi/quay/dừng) vẫn nhận không cần wake word; hỏi/trò chuyện cần "robot ...". Câu ngoài miền robot bị bỏ.
  export MECANUM_WAKE_WORD="${MECANUM_WAKE_WORD:-robot}"
  export MECANUM_VOICE_DOMAIN_FILTER="${MECANUM_VOICE_DOMAIN_FILTER:-1}"
  # ADR-141: AI chỉ tập trung việc robot; câu ngoài lề trả lời một câu ngắn (0 = trò chuyện tự do như cũ).
  export MECANUM_AI_ROBOT_FOCUS="${MECANUM_AI_ROBOT_FOCUS:-1}"
fi
((YOLOE)) && export MECANUM_YOLO_MODEL="$MODELS/yolo/yoloe11s_indoor.onnx"
((METRIC)) && export MECANUM_DEPTH_KIND=metric
echo "  MECANUM_CAMERA_3D=$MECANUM_CAMERA_3D MECANUM_PERCEPTION=$MECANUM_PERCEPTION MECANUM_AI=$MECANUM_AI MECANUM_FREE_DRIVE=$MECANUM_FREE_DRIVE MECANUM_FREE_AI=$MECANUM_FREE_AI MECANUM_SLAM_VOXEL=$MECANUM_SLAM_VOXEL MECANUM_NAV_GLOBAL_VOXEL=$MECANUM_NAV_GLOBAL_VOXEL${MECANUM_YOLO_MODEL:+ YOLO=$(basename "$MECANUM_YOLO_MODEL")}${MECANUM_DEPTH_KIND:+ depth=metric}"
exec python3 app.py "${APP_ARGS[@]}"
