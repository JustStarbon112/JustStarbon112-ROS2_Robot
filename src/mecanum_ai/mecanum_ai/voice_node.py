"""voice — nói chuyện với trợ lý AI bằng giọng nói (ADR-030 bổ sung, chỉ trên laptop, mặc định TẮT).

Bật micro trên dashboard (``/ai/voice/enable``) ⇒ robot LUÔN lắng nghe: micro Windows qua WSLg ("RDP Source", libpulse) →
``voice_vad.Segmenter`` tách từng câu → PhoWhisper-small (VinAI, huấn luyện tiếng Việt; bản CT2 cho faster-whisper) int8 trên CPU (GPU để cho bonsai/YOLO/depth) → lọc câu tin cậy thấp →
``/ai/request`` (ai_assistant xử lý như câu gõ) + ``/ai/voice/transcript`` (hiện trong khung chat).
Đọc trả lời (``/ai/voice/tts``): ``/ai/reply`` → MỘT giọng duy nhất Microsoft HoaiMy (ADR-038, ``tts_server``) → trình phát Windows.
Trong lúc đọc micro bị bỏ qua (không tự nghe chính mình).
Chạy bằng python của venv ``~/.venvs/mecanum_ai`` (cài: ``scripts/install_voice.sh``).
"""
from __future__ import annotations

import json
import os
import queue
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32MultiArray, String

from .ai_intent import fast_reply, is_robot_related, is_stop_command, needs_action
from .voice_audio import preprocess_audio
from .voice_gate import silero_asr_allowed, silero_text_allowed
from .voice_speaker import (DEFAULT_MIN_S, DEFAULT_THRESHOLD, SpeakerVerifier, model_path_from_env,
                            profile_path_from_env, profile_threshold)
from .voice_vad import (FRAME, SAMPLE_RATE, Segmenter, VadConfig, accept_transcript, clean_transcript,
                        contains_wake_word, level01, normalize_audio, normalize_robot_transcript,
                        rms_envelope, speech_ratio)

MIN_SPEECH_RATIO = 0.3     # Silero: < 30 % thời lượng là giọng người ⇒ bỏ trước ASR (ADR-034)
MIN_ACTION_SPEECH_RATIO = 0.2  # ADR-135: Silero thấp vẫn cứu lệnh/dừng, bỏ chat/nhiễu

LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
RELIABLE = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)
MODELS = Path.home() / ".local/share/mecanum_ai/models"
SPEAK_STATUSES = {"ok", "ready", "done", "stopped", "refused", "timeout", "error", "moving"}


def asr_device(min_free_mib: int = 700) -> str:
    """GPU khi còn ≥ ``min_free_mib`` VRAM trống (đo 2026-11-18: PhoWhisper-small GPU 1.15 s/câu, +451 MiB; CPU 4.4 s/câu,
    tới 13.8 s khi CPU bận). Thiếu VRAM (app + depth + YOLO + bonsai ≈ 5.4/6.1 GB) ⇒ CPU. ``MECANUM_ASR_DEVICE`` ghi đè."""
    forced = os.environ.get("MECANUM_ASR_DEVICE", "").strip().lower()
    if forced in ("cpu", "cuda"):
        return forced
    try:
        import subprocess
        out = subprocess.run(["nvidia-smi", "--query-gpu=memory.total,memory.used", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=3).stdout.split(",")
        free = int(out[0]) - int(out[1])
        if free < min_free_mib:
            return "cpu"
        import ctranslate2
        import onnxruntime
        try:
            onnxruntime.preload_dlls()      # thư viện CUDA/cuDNN pip trong venv cho CTranslate2
        except Exception:  # noqa: BLE001
            pass
        return "cuda" if ctranslate2.get_cuda_device_count() > 0 else "cpu"
    except Exception:  # noqa: BLE001
        return "cpu"


class VoiceNode(Node):
    def __init__(self):
        super().__init__("ai_voice")
        # Đo 2026-11-18 (giọng Piper tổng hợp): whisper small sai nhiều ("dừng lại" ⇒ "chào tạm biệt"); PhoWhisper-small
        # tốt hơn rõ, ~2 s/câu, 0.5 GB; medium/large-v3-turbo chậm 5–8 s/câu trên CPU. Đổi bằng MECANUM_WHISPER_MODEL.
        self.declare_parameter("whisper_model", os.environ.get("MECANUM_WHISPER_MODEL", "mad1999/pho-whisper-small-ct2"))
        # ADR-099: i7-13650HX có nhiều lõi; 4 thread cũ làm ASR CPU chậm.
        self.declare_parameter("cpu_threads", int(os.environ.get("MECANUM_ASR_THREADS", "8")))
        # ADR-099: AI luôn lắng nghe khi app chạy đủ AI; dashboard vẫn có thể mute.
        self.mic_on = (os.environ.get("MECANUM_AI_ALWAYS_LISTEN", "1") != "0"
                       and os.environ.get("MECANUM_AI", "0") == "1")
        # ADR-100: voice-first — mặc định đọc trả lời khi AI bật. Dashboard vẫn
        # có thể tắt bằng "/ai/voice/tts false"; MECANUM_AI_TTS=0 để tắt hẳn.
        self.tts_on = (os.environ.get("MECANUM_AI_TTS", "1") != "0"
                       and os.environ.get("MECANUM_AI", "0") == "1")
        # ADR-101: WSLg có thể expose nhiều "micro"; chọn đúng và cho phép gain.
        self.mic_device = os.environ.get("MECANUM_MIC_DEVICE", "").strip()
        # ADR-135: chỉ dùng cho kiểm thử vòng lặp (phát TTS vào RDP Sink rồi
        # thu lại Monitor); mặc định tắt để không nghe chính mình.
        self.mic_loopback = os.environ.get("MECANUM_MIC_LOOPBACK", "0") == "1"
        try:
            self.mic_index = int(os.environ.get("MECANUM_MIC_INDEX", "-1"))
        except ValueError:
            self.mic_index = -1
        try:
            # ADR-102: WSLg "RDP Source" đo RMS ~0.005; gain 2 giúp VAD bắt giọng
            # nói mà vẫn cho phép MECANUM_MIC_GAIN=1 cho mic khỏe.
            self.mic_gain = max(0.1, min(20.0, float(os.environ.get("MECANUM_MIC_GAIN", "2.0"))))
        except ValueError:
            self.mic_gain = 2.0
        try:
            self.vad_min_rms = max(0.0005, min(0.05, float(os.environ.get("MECANUM_VAD_MIN_RMS", "0.004"))))
        except ValueError:
            self.vad_min_rms = 0.004
        try:
            self.vad_ratio = max(1.2, min(8.0, float(os.environ.get("MECANUM_VAD_RATIO", "2.5"))))
        except ValueError:
            self.vad_ratio = 2.5
        try:
            # ADR-135: micro RDP Source thật thường chỉ 30–40 % Silero; 0.45 cũ
            # chặn trước ASR nên AI không bao giờ nhận lệnh.
            self.min_speech_ratio = max(0.0, min(1.0, float(
                os.environ.get("MECANUM_MIN_SPEECH_RATIO", str(MIN_SPEECH_RATIO)))))
        except ValueError:
            self.min_speech_ratio = MIN_SPEECH_RATIO
        try:
            self.action_speech_ratio = max(0.0, min(1.0, float(
                os.environ.get("MECANUM_ACTION_SPEECH_RATIO", str(MIN_ACTION_SPEECH_RATIO)))))
        except ValueError:
            self.action_speech_ratio = MIN_ACTION_SPEECH_RATIO
        self.action_speech_ratio = min(self.action_speech_ratio, self.min_speech_ratio)
        # ADR-136: chỉ đưa câu thuộc miền robot vào AI; chat ngoài chuyên môn bị bỏ.
        self.domain_filter = os.environ.get("MECANUM_VOICE_DOMAIN_FILTER", "0") == "1"
        # Chẩn đoán: 1 = bỏ Silero gate để xem ASR có nhận được chữ không.
        # Vận hành bình thường KHÔNG bật (nếu bỏ, tiếng ồn sẽ bị ASR "bịa" câu).
        self.skip_silero = os.environ.get("MECANUM_SKIP_SILERO", "0") == "1"
        try:
            self.asr_beam = max(1, min(8, int(os.environ.get("MECANUM_ASR_BEAM", "5"))))
        except ValueError:
            self.asr_beam = 5
        self.asr_prompt = os.environ.get(
            "MECANUM_ASR_PROMPT",
            "Robot Mecanum. Các lệnh: tiến, lùi, quay trái, quay phải, dừng lại, "
            "phía trước có gì, khoảng cách, bản đồ, điểm đến, trạm sạc.",
        )
        # ADR-110: tuỳ chọn chống giọng nền/TV. Rỗng = nói trực tiếp như cũ.
        self.wake_word = os.environ.get("MECANUM_WAKE_WORD", "").strip()
        # ADR-112: xác minh người nói local. auto = chỉ bật khi đã có profile.
        self.speaker_mode = os.environ.get("MECANUM_SPEAKER_ID", "auto").strip().lower()
        # Ngưỡng: biến môi trường > ngưỡng đã calibration trong profile > mặc định.
        env_threshold = os.environ.get("MECANUM_SPEAKER_THRESHOLD", "").strip()
        self.speaker_threshold = DEFAULT_THRESHOLD
        if env_threshold:
            try:
                self.speaker_threshold = max(0.0, min(1.0, float(env_threshold)))
            except ValueError:
                self.get_logger().warning(f"MECANUM_SPEAKER_THRESHOLD không hợp lệ: {env_threshold!r}")
        try:
            self.speaker_min_s = max(0.3, min(5.0, float(
                os.environ.get("MECANUM_SPEAKER_MIN_S", str(DEFAULT_MIN_S)))))
        except ValueError:
            self.speaker_min_s = DEFAULT_MIN_S
        self.speaker = None
        self.speaker_error = ""
        self.mic_name = ""
        self.speaking_until = 0.0
        self.whisper = None
        self.tts = None
        self.win_player = None
        self._tts_preloaded = False
        self.audio_q: queue.Queue = queue.Queue(maxsize=8)
        self.say_q: queue.Queue = queue.Queue(maxsize=4)
        self.request_pub = self.create_publisher(String, "/ai/request", RELIABLE)
        self.transcript_pub = self.create_publisher(String, "/ai/voice/transcript", RELIABLE)
        self.state_pub = self.create_publisher(String, "/ai/voice/state", RELIABLE)
        # Biểu đồ sóng trên dashboard: [nguồn 0=bạn/1=AI, 3 mức 0..1 mỗi 30 ms] ~11 Hz — chỉ mức, không phải âm thanh.
        self.level_pub = self.create_publisher(Float32MultiArray, "/ai/voice/level", 10)
        self.create_subscription(Bool, "/ai/voice/enable", self.on_enable, LATCHED)
        self.create_subscription(Bool, "/ai/voice/tts", self.on_tts, LATCHED)
        self.create_subscription(String, "/ai/reply", self.on_reply, RELIABLE)
        self._init_speaker()
        for target in (self.capture_loop, self.asr_loop, self.tts_loop):
            threading.Thread(target=target, daemon=True).start()
        if self.tts_on:
            self.preload_tts()
        self.get_logger().info(
            "Giọng nói AI sẵn sàng — %s%s" % (
                "đang lắng nghe liên tục (ADR-099)" if self.mic_on else "bật micro trên dashboard để bắt đầu",
                "; TTS bật" if self.tts_on else "; TTS tắt"))

    def levels(self, source: int, values) -> None:
        self.level_pub.publish(Float32MultiArray(data=[float(source)] + [float(v) for v in values]))

    def _play_envelope(self, env: list, hop_s: float, stop: threading.Event) -> None:
        """Phát mức âm TTS (tính trước) đồng bộ với thời gian đọc ⇒ sóng tím của AI trên dashboard."""
        t0 = time.monotonic()
        i = 0
        while i < len(env) and not stop.is_set():
            self.levels(1, env[i:i + 3])
            i += 3
            delay = t0 + i * hop_s - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        self.levels(1, [0.0, 0.0, 0.0])

    def state(self, status: str, **extra) -> None:
        self.state_pub.publish(String(data=json.dumps({"status": status, "time": time.time(), **extra}, ensure_ascii=False)))

    def _init_speaker(self) -> None:
        """Bật speaker verification nếu có profile + model; lỗi/thiếu thì fallback an toàn."""
        if self.speaker_mode in ("0", "off", "false", "no", "disabled"):
            self.get_logger().info("Speaker ID: TẮT (MECANUM_SPEAKER_ID=0)")
            return
        profile = profile_path_from_env()
        if not profile.is_file():
            if self.speaker_mode in ("1", "on", "true", "yes", "required"):
                self.get_logger().warning(f"Speaker ID bật nhưng chưa có profile: {profile} — tạm tắt")
            else:
                self.get_logger().info(f"Speaker ID auto: chưa đăng ký giọng ({profile}) — chưa lọc người nói")
            return
        model = model_path_from_env()
        try:
            # Ngưỡng đã calibration trong profile (nếu không có biến môi trường).
            if not os.environ.get("MECANUM_SPEAKER_THRESHOLD", "").strip():
                self.speaker_threshold = profile_threshold(profile, self.speaker_threshold)
            self.speaker = SpeakerVerifier(profile, model, threshold=self.speaker_threshold,
                                           min_s=self.speaker_min_s)
            self.get_logger().info(
                f"Speaker ID: BẬT | profile={profile} | threshold={self.speaker_threshold:.2f} "
                f"| min={self.speaker_min_s:.2f}s | dim={self.speaker.dim}")
        except Exception as exc:  # noqa: BLE001 — thiếu model/package không được làm chết voice
            self.speaker, self.speaker_error = None, str(exc)[:200]
            self.get_logger().warning(f"Speaker ID không nạp được, fallback tắt: {self.speaker_error}")
    # ------------------------------------------------------------------ điều khiển
    def on_enable(self, msg: Bool) -> None:
        self.mic_on = bool(msg.data)
        self.get_logger().info("Micro %s" % ("BẬT — đang lắng nghe" if self.mic_on else "TẮT"))
        self.state("listening" if self.mic_on else "off")

    def on_tts(self, msg: Bool) -> None:
        self.tts_on = bool(msg.data)
        self.get_logger().info("TTS %s" % ("BẬT" if self.tts_on else "TẮT"))
        if self.tts_on:
            self.preload_tts()

    def on_reply(self, msg: String) -> None:
        if not self.tts_on:
            return
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        say = str(data.get("say", "")).strip()
        if say and data.get("status") in SPEAK_STATUSES:
            # Chặn micro NGAY khi có câu trả lời, không chờ tới lúc synth xong:
            # ASR đang chạy có thể kịp gửi một câu rác từ loa vào /ai/request.
            self.speaking_until = max(self.speaking_until, time.monotonic() + 120.0)
            self.get_logger().info(f"Nhận câu để đọc: {say[:100]}")
            try:
                self.say_q.put_nowait(say[:400])
            except queue.Full:
                self.get_logger().warning("Hàng đợi TTS đầy — bỏ câu")

    # ------------------------------------------------------------------ micro → câu
    def _select_microphone(self):
        """Chọn micro theo MECANUM_MIC_DEVICE / MECANUM_MIC_INDEX, fallback default."""
        import soundcard as sc
        mics = sc.all_microphones(include_loopback=self.mic_loopback)
        if not mics:
            raise RuntimeError("không thấy micro nào (WSLg/Windows microphone)")
        if self.mic_device:
            needle = self.mic_device.lower()
            for mic in mics:
                if needle in str(mic.name).lower():
                    self.mic_name = str(mic.name)
                    return mic
            raise RuntimeError(f"không thấy micro '{self.mic_device}'; có: " + ", ".join(str(m.name) for m in mics))
        if 0 <= self.mic_index < len(mics):
            self.mic_name = str(mics[self.mic_index].name)
            return mics[self.mic_index]
        mic = sc.default_microphone() or mics[0]
        self.mic_name = str(mic.name)
        return mic

    def capture_loop(self) -> None:
        seg = Segmenter(VadConfig(min_rms=self.vad_min_rms, ratio=self.vad_ratio))
        last_level = 0.0
        vad_was = False
        wave: list = []
        while rclpy.ok():
            if not self.mic_on:
                time.sleep(0.2)
                seg.reset()
                continue
            try:
                mic = self._select_microphone()
                self.state("listening", detail=f"mic: {self.mic_name}")
                with mic.recorder(samplerate=SAMPLE_RATE, channels=1, blocksize=FRAME) as rec:
                    while rclpy.ok() and self.mic_on:
                        frame = np.asarray(rec.record(numframes=FRAME)[:, 0], dtype=np.float32)
                        if self.mic_gain != 1.0:
                            frame = np.clip(frame * self.mic_gain, -1.0, 1.0)
                        if time.monotonic() < self.speaking_until:    # đang đọc trả lời ⇒ không nghe chính mình
                            seg.reset()
                            wave.clear()
                            continue
                        wave.append(level01(float(np.sqrt(np.mean(frame.astype(np.float32) ** 2)))))
                        if len(wave) >= 3:
                            self.levels(0, wave)
                            wave = []
                        audio = seg.push(frame)
                        if seg.active != vad_was:
                            vad_was = seg.active
                            self.get_logger().info(
                                "VAD %s: rms=%.4f threshold=%.4f gain=%.1f mic=%s" % (
                                    "MỞ" if vad_was else "ĐÓNG", seg.level, seg.threshold,
                                    self.mic_gain, self.mic_name))
                        now = time.monotonic()
                        if now - last_level > 0.3:
                            last_level = now
                            self.state("hearing" if seg.active else "listening",
                                       level=round(seg.level / max(seg.threshold, 1e-6), 2),
                                       rms=round(float(seg.level), 5),
                                       threshold=round(float(seg.threshold), 5),
                                       vad=bool(seg.active), mic=self.mic_name,
                                       gain=round(float(self.mic_gain), 2),
                                       speaker=bool(self.speaker),
                                       speaker_threshold=round(float(self.speaker_threshold), 2))
                        if audio is not None:
                            try:
                                self.audio_q.put_nowait(audio)
                            except queue.Full:
                                self.get_logger().warning("Nhận dạng chậm hơn tốc độ nói — bỏ một câu")
                    # Micro vừa TẮT giữa câu / trước khi đủ 0.6 s im lặng ⇒ gửi phần đã nói đi nhận dạng, không bỏ câu hỏi.
                    tail = seg.flush()
                    if tail is not None and time.monotonic() >= self.speaking_until:
                        try:
                            self.audio_q.put_nowait(tail)
                        except queue.Full:
                            pass
            except Exception as exc:  # noqa: BLE001 — micro mất / WSLg chưa sẵn ⇒ thử lại
                self.state("error", detail=f"micro: {str(exc)[:180]}")
                time.sleep(2.0)

    def asr_loop(self) -> None:
        while rclpy.ok():
            audio = self.audio_q.get()
            # ADR-104: bỏ mọi đoạn thu được trong lúc TTS đang tổng hợp/phát
            # (loa có thể vọng vào mic; log cũ cho thấy VAD mở giữa lúc synth).
            if time.monotonic() < self.speaking_until:
                self.get_logger().info("Bỏ đoạn ASR vì TTS đang bận")
                continue
            # KHÔNG bỏ câu khi micro đã tắt: câu đã thu xong (kể cả lúc bấm tắt) vẫn được nhận dạng + gửi AI (2026-11-19).
            try:
                clean_audio = preprocess_audio(normalize_audio(audio), SAMPLE_RATE)
                ratio = 1.0
                if not self.skip_silero:
                    ratio = speech_ratio(clean_audio)
                    self.get_logger().info(
                        f"Silero: {ratio:.0%} (chat ≥ {self.min_speech_ratio:.0%}, "
                        f"lệnh ≥ {self.action_speech_ratio:.0%})")
                    if not silero_asr_allowed(ratio, self.action_speech_ratio):
                        self.state("ignored",
                                   detail=f"Silero {ratio:.0%} < {self.action_speech_ratio:.0%} "
                                          "(MECANUM_SKIP_SILERO=1 để thử bỏ cổng này)")
                        self.state("listening" if self.mic_on else "off")
                        continue
                    if ratio < self.min_speech_ratio:
                        self.get_logger().info(
                            f"Silero thấp {ratio:.0%} < {self.min_speech_ratio:.0%} — "
                            "vẫn ASR nhưng chỉ nhận lệnh/dừng, không nhận chat")
                else:
                    self.get_logger().warning("Silero: BỎ QUA (MECANUM_SKIP_SILERO=1) — chỉ dùng để chẩn đoán")
                    self.state("transcribing", detail="đã bỏ Silero gate để chẩn đoán")
                speaker_score, speaker_short = None, False
                if self.speaker is not None:
                    chk = self.speaker.verify(clean_audio, SAMPLE_RATE)
                    speaker_score = chk.score
                    if not chk.ok:
                        if chk.reason.startswith("short"):
                            # Câu quá ngắn chưa đủ embedding. Vẫn cho ASR để không chặn "dừng";
                            # sau ASR chỉ chấp nhận nếu đó là lệnh dừng (an toàn).
                            speaker_short = True
                            self.get_logger().info(f"Speaker: {chk.reason}; chờ ASR kiểm lệnh dừng")
                        else:
                            self.get_logger().info(
                                f"Speaker: BỎ giọng lạ score={chk.score:.3f} < {self.speaker_threshold:.3f}")
                            self.state("ignored",
                                       detail=f"giọng không khớp chủ ({chk.score:.2f} < {self.speaker_threshold:.2f})",
                                       speaker_score=chk.score)
                            self.state("listening" if self.mic_on else "off")
                            continue
                    else:
                        self.get_logger().info(f"Speaker: OK score={chk.score:.3f} ≥ {self.speaker_threshold:.3f}")
                if self.whisper is None:
                    self.state("loading", detail="đang nạp mô hình nhận dạng giọng nói (lần đầu ~5 s)")
                    from faster_whisper import WhisperModel
                    name = self.get_parameter("whisper_model").value
                    if "/" in name and not Path(name).exists():     # repo HF ⇒ bản đã tải bởi install_voice.sh (không mạng)
                        from huggingface_hub import snapshot_download
                        name = snapshot_download(name, cache_dir=str(MODELS / "whisper"), local_files_only=True)
                    device = asr_device()
                    self.whisper = WhisperModel(name, device=device,
                                                compute_type="int8_float16" if device == "cuda" else "int8",
                                                cpu_threads=int(self.get_parameter("cpu_threads").value),
                                                download_root=str(MODELS / "whisper"))
                    self.asr_device = device
                    self.state("listening", detail=f"nhận dạng trên {'GPU' if device == 'cuda' else 'CPU'}")
                self.state("transcribing")
                t = time.monotonic()
                segments, _info = self.whisper.transcribe(
                    clean_audio, language="vi", beam_size=self.asr_beam, vad_filter=True,
                    condition_on_previous_text=False, without_timestamps=True,
                    no_speech_threshold=0.5, log_prob_threshold=-0.6,
                    compression_ratio_threshold=2.0, temperature=0.0,
                    initial_prompt=self.asr_prompt,
                )
                segs = list(segments)
                segs = [s for s in segs if s.no_speech_prob < 0.6] or segs
                text = normalize_robot_transcript(clean_transcript(" ".join(s.text.strip() for s in segs)))
                nsp = max((s.no_speech_prob for s in segs), default=1.0)
                lp = min((s.avg_logprob for s in segs), default=-9.0)
                dt = round(time.monotonic() - t, 2)
                if accept_transcript(text, nsp, lp):
                    # TTS có thể bắt đầu trong lúc Whisper đang chạy; kiểm tra
                    # lại trước khi gửi lệnh để không nghe chính câu trả lời.
                    if time.monotonic() < self.speaking_until:
                        self.get_logger().info("Bỏ kết quả ASR vì TTS đã bắt đầu trong lúc nhận dạng")
                        self.state("listening" if self.mic_on else "off")
                        continue
                    if not silero_text_allowed(text, ratio, self.min_speech_ratio):
                        self.get_logger().info(
                            f"ASR bỏ chat vì Silero thấp ({ratio:.0%} < {self.min_speech_ratio:.0%}): {text[:80]}")
                        self.state("ignored", detail="Silero thấp — chỉ nhận lệnh robot/dừng",
                                   asr_s=dt)
                        self.state("listening" if self.mic_on else "off")
                        continue
                    stop_cmd = is_stop_command(text)
                    if speaker_short and not stop_cmd:
                        self.get_logger().info(f"Speaker bỏ câu ngắn không phải lệnh dừng: {text[:80]}")
                        self.state("ignored", detail="câu quá ngắn để xác minh giọng (không phải lệnh dừng)",
                                   speaker_score=speaker_score)
                        self.state("listening" if self.mic_on else "off")
                        continue
                    if not stop_cmd and not contains_wake_word(text, self.wake_word):
                        # Lệnh rõ ràng ("tiến 20 cm", "quay trái") vẫn nhận không
                        # cần wake word; chat/nhiễu phải có wake word để tránh
                        # Whisper biến tiếng TV/nền thành câu lệnh.
                        if not (needs_action(text) or fast_reply(text)):
                            self.get_logger().info(
                                f"ASR bỏ vì thiếu wake word “{self.wake_word}”: {text[:80]}")
                            self.state("ignored", detail=f"thiếu wake word: {self.wake_word}")
                            self.state("listening" if self.mic_on else "off")
                            continue
                        self.get_logger().info(f"ASR không wake word nhưng là lệnh ngắn: {text[:80]}")
                    if self.domain_filter and not is_robot_related(text):
                        self.get_logger().info(f"ASR bỏ vì ngoài miền robot: {text[:80]}")
                        self.state("ignored", detail="ngoài miền robot", asr_s=dt)
                        self.state("listening" if self.mic_on else "off")
                        continue
                    self.get_logger().info(f"ASR ({dt} s): {text}")
                    self.transcript_pub.publish(String(data=json.dumps(
                        {"text": text, "asr_s": dt, "device": getattr(self, "asr_device", "cpu"),
                         "speaker_score": speaker_score}, ensure_ascii=False)))
                    self.request_pub.publish(String(data=text))
                else:
                    self.get_logger().warning(
                        f"ASR bị lọc (nsp={nsp:.2f}, lp={lp:.2f}): {text[:100] or '<rỗng>'}")
                    self.state("ignored", detail=text[:80], asr_s=dt)
                self.state("listening" if self.mic_on else "off")
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"ASR lỗi: {exc}")
                self.state("error", detail=f"nhận dạng: {str(exc)[:120]}")

    # ------------------------------------------------------------------ đọc trả lời
    def _tts_backend(self):
        """Giọng duy nhất HoaiMy (ADR-038) — không có giọng dự phòng."""
        if self.tts is None:
            from .tts_backends import TtsClient
            self.tts = TtsClient()
            self.get_logger().info(f"Giọng đọc: {self.tts.voice} (duy nhất)")
        return self.tts

    def _synth(self, sentence: str):
        t = time.monotonic()
        result = self._tts_backend().synth(sentence)
        if result is None:
            # Mạng lỗi sau 3 lần thử ⇒ bỏ đọc câu này, KHÔNG đổi sang giọng khác.
            self.get_logger().error("TTS synth thất bại (edge-tts/mạng?)")
            self.state("error", detail="giọng đọc lỗi mạng — câu này chỉ hiện chữ")
        else:
            self.get_logger().info(f"TTS synth OK {len(result[0])/max(1, result[1]):.1f}s "
                                   f"({time.monotonic() - t:.1f}s xử lý)")
        return result

    def preload_tts(self) -> None:
        """Bật "Đọc trả lời" ⇒ mở sẵn TTS + WindowsPlayer + cache câu ngắn."""
        if self._tts_preloaded:
            return
        self._tts_preloaded = True

        def run():
            try:
                backend = self._tts_backend()
                if hasattr(backend, "start"):
                    backend.start()
                from .tts_backends import WindowsPlayer, preferred_player
                if preferred_player() == "windows":
                    if self.win_player is None:
                        self.win_player = WindowsPlayer()
                    self.win_player.start()
                # Warm cache để câu xã giao đầu tiên không phải chờ mạng.
                backend.synth("Xin chào.")
                self.state("tts_ready", detail=f"giọng: {getattr(backend, 'voice', '?')}")
                self.get_logger().info("TTS đã warm (server + WindowsPlayer + cache)")
            except Exception as exc:  # noqa: BLE001
                self._tts_preloaded = False
                self.get_logger().warning(f"Nạp giọng đọc lỗi: {exc}")
                self.state("error", detail=f"TTS: {str(exc)[:160]}")
        threading.Thread(target=run, daemon=True).start()

    def _play(self, audio, rate) -> None:
        """To + rõ + không rè: lọc/chuẩn hoá/48 kHz stereo (tts_audio), phát với khối đệm lớn (loa ảo WSLg hay thiếu đệm)."""
        import soundcard as sc
        from .tts_audio import prepare_for_speaker
        from .tts_backends import WindowsPlayer, is_cloud_voice, preferred_player
        cloud = self.tts is not None and is_cloud_voice(getattr(self.tts, "voice", ""))
        out, out_rate = prepare_for_speaker(audio, rate, tone="goc" if cloud and rate != 24000 else None)
        self.speaking_until = time.monotonic() + len(out) / out_rate + 0.6
        stop = threading.Event()
        threading.Thread(target=self._play_envelope, args=(rms_envelope(out[:, 0], out_rate, 0.03), 0.03, stop),
                         daemon=True).start()
        try:
            # Loa ảo WSLg (RDP) làm giọng rè ⇒ ưu tiên trình phát gốc Windows; không được thì về loa WSLg (khối đệm lớn).
            if preferred_player() == "windows":
                if self.win_player is None:
                    self.win_player = WindowsPlayer()
                if self.win_player.play(out, out_rate):
                    self.get_logger().info("TTS phát qua WindowsPlayer")
                    return
                self.get_logger().warning("WindowsPlayer thất bại — thử loa WSLg")
            with sc.default_speaker().player(samplerate=out_rate, channels=2, blocksize=4096) as player:
                player.play(out)
            self.get_logger().info("TTS phát qua WSLg speaker")
        finally:
            stop.set()

    def tts_loop(self) -> None:
        from concurrent.futures import ThreadPoolExecutor
        from .tts_text import speech_text, split_sentences
        pool = ThreadPoolExecutor(max_workers=1)
        while rclpy.ok():
            text = self.say_q.get()
            try:
                sentences = split_sentences(speech_text(text))
                if not sentences:
                    continue
                self.get_logger().info(f"TTS bắt đầu {len(sentences)} câu: {sentences[0][:80]}")
                # Chặn ASR trong toàn bộ thời gian synth + phát để không nghe
                # chính loa/tiếng ồn trong lúc TTS đang xử lý.
                self.speaking_until = time.monotonic() + 120.0
                try:
                    while True:
                        self.audio_q.get_nowait()
                except queue.Empty:
                    pass
                self.state("speaking")
                # Câu đầu đọc ngay; câu kế tiếp tổng hợp trong lúc đang phát câu trước.
                pending = pool.submit(self._synth, sentences[0])
                for i in range(len(sentences)):
                    result = pending.result()
                    if i + 1 < len(sentences):
                        pending = pool.submit(self._synth, sentences[i + 1])
                    if result is not None and self.tts_on:
                        self._play(*result)
                    if i + 1 < len(sentences):
                        self.speaking_until = time.monotonic() + 30.0      # micro im trong lúc chờ câu sau
            except Exception as exc:  # noqa: BLE001
                self.state("error", detail=f"đọc: {str(exc)[:120]}")
            finally:
                self.speaking_until = time.monotonic() + 0.6
                self.state("listening" if self.mic_on else "off")


def main(args=None):
    rclpy.init(args=args)
    node = VoiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node.tts is not None:
                node.tts.close()
            if node.win_player is not None:
                node.win_player.close()
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
