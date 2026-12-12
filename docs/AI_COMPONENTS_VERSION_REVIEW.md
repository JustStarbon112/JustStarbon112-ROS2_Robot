# AI COMPONENTS VERSION REVIEW — Mecanum Robot ROS 2

> Audit ngày 2026-12-05. Phạm vi: YOLO, Faster-Whisper, TTS và tương thích với
> Local LLM `qwen2.5:0.5b`. Không thay đổi Nav2, ROS 2, Raspberry Pi, STM32,
> camera, LiDAR hoặc Local LLM.

## 1. Môi trường triển khai

| Thành phần | Giá trị thực tế |
|---|---|
| Laptop | Windows 11 + WSL2 Ubuntu 22.04 |
| ROS | ROS 2 Humble |
| GPU | NVIDIA RTX 4050 Laptop, 6 GiB VRAM |
| RAM host / WSL | 16 GiB / ~7.6 GiB |
| Pi | Raspberry Pi 4, gateway cảm biến |
| Local LLM | `qwen2.5:0.5b` qua Ollama trên Windows |

## 2. YOLO hiện tại

| Nội dung | Giá trị |
|---|---|
| Model | YOLO11n ONNX |
| Model dùng trong build | `yolo11n_fp16.onnx` |
| Model rollback | `yolo11n.onnx` |
| Kích thước | 5.4 MB / 10.7 MB |
| Export | `ultralytics==8.3.40`, `onnx==1.17.0`, opset 17 |
| Runtime | `onnxruntime-gpu 1.23.2` |
| Provider | CUDA sau `onnxruntime.preload_dlls()` |
| Input/output | `1×3×640×640` / `1×84×8400` |
| Cấu hình | `src/mecanum_ai/config/scene_perception.yaml` |
| Tần số | 5 Hz; 2 Hz khi AI bận |

Đo ngày 2026-12-05 trên RTX 4050, snapshot camera thật:

```text
yolo11n.onnx       ~8.27 ms/frame
yolo11n_fp16.onnx  ~6.43 ms/frame
```

Cùng một detection trên snapshot. Chưa có sweep 50–100 khung; cần A/B trước khi
dùng fp16 lâu dài.

**Quyết định:** giữ YOLO11n, dùng fp16; fp32 giữ rollback. Không đổi
Ultralytics/ONNX Runtime, không dùng YOLO11s/YOLO26n/YOLOE làm mặc định.

## 3. Faster-Whisper hiện tại

| Nội dung | Giá trị |
|---|---|
| Package | `faster-whisper==1.1.1` |
| Backend | `ctranslate2==4.9.0` |
| Model | `mad1999/pho-whisper-small-ct2` |
| Kích thước | ~461 MB |
| Ngôn ngữ | `vi` |
| GPU | `int8_float16` |
| CPU fallback | `int8`, 8 thread |
| GPU threshold | free VRAM ≥ 700 MiB |
| VAD / beam | Có / 5 |
| Cấu hình | `voice_node.py` |

Đo cũ của dự án:

```text
GPU: ~1.15 s/câu, +451 MiB VRAM
CPU: ~4.4 s/câu, tới 13.8 s khi CPU bận
```

**Quyết định:** giữ nguyên. `pip check` báo thiếu `onnxruntime` là chủ ý vì dự án
dùng `onnxruntime-gpu`; không cài `onnxruntime` CPU. Không nâng 1.2.1 nếu chưa
có benchmark tiếng Việt local.

## 4. TTS hiện tại

**Dự án không dùng Piper.** Trạng thái thực tế:

| Nội dung | Giá trị |
|---|---|
| Backend | `edge-tts==7.2.3` |
| Voice | `vi-VN-HoaiMyNeural` |
| Venv | `~/.venvs/mecanum_tts` |
| Player | Windows `System.Media.SoundPlayer` |
| Offline | Không |
| Piper | Không cài |
| VieNeu | Không cài; đã gỡ 2026-11-19 |

Piper `vi_VN-vais1000-medium` là phương án offline:

```text
Piper model: ~63.2 MB, 22.05 kHz, CPU
Tốc độ: ~0.1 s/câu (đo cũ của dự án)
Chất lượng: thấp hơn HoaiMy; ADR-036 từng đánh giá "cứng/thô"
```

**Quyết định build hiện tại:** giữ edge-tts HoaiMy vì chất lượng và người dùng
đã chọn. Piper chỉ là backend offline opt-in nếu sau này offline là bắt buộc;
không tự động fallback để giữ đúng một giọng.

## 5. Local LLM hiện tại — không thay đổi

| Nội dung | Giá trị |
|---|---|
| Model | `qwen2.5:0.5b` |
| Runtime | Ollama Windows |
| Dung lượng | 397.8 MB |
| Quantization | Q4_K_M |
| Context | 32768; app dùng 4096 |
| VRAM thực tế | 483,645,193 bytes ≈ 0.46 GiB |
| Capabilities | `completion`, `tools` |
| Vision | **Không** |
| Offline | Có |

Kiểm tra thực tế:

- JSON “đi thẳng 50 cm” đúng schema.
- Latency warm: 3.5–10.3 s; lần nạp đầu ~54 s.
- Chat mở/identity còn yếu.
- Gửi ảnh: HTTP 400.

**Quyết định:** giữ model, sửa app để tương thích text-only:
tắt image cho `look`, map AI và câu hỏi thị giác; dùng `/scene` + LiDAR.

## 6. Phân bổ tài nguyên

| Thành phần | VRAM | Thiết bị |
|---|---:|---|
| Qwen2.5:0.5B (ctx 4096) | ~0.46 GiB | GPU Ollama |
| YOLO11n fp16 | ~0.09 GiB | GPU |
| Depth Anything V2 | ~1.25 GiB | GPU |
| PhoWhisper-small GPU | ~0.45 GiB | GPU |
| TTS edge-tts | 0 | CPU/network |
| **Tổng AI** | **~2.25 GiB + overhead** | RTX 4050 6 GiB |

Khuyến nghị:

- YOLO 5 Hz khi rảnh / 2 Hz khi AI bận hoặc controller ở mode NAV
  (`rate_hz_nav=2.0`).
- Depth 3 Hz khi chạy / 0.5 Hz khi đứng yên.
- `map_change` mặc định TẮT; chỉ bật bằng `MECANUM_MAP_CHANGE=1`.
- ASR chỉ chạy khi có câu nói; ưu tiên GPU nếu ≥700 MiB free.
- Qwen unload khi AI tắt; `keep_alive` ngắn.
- TTS chỉ chạy khi có câu trả lời.
- RViz chỉ 2D; tắt 3D, map_change, slam_voxel, OctoMap khi không cần.

## 7. Dọn dẹp đã thực hiện

Đã xóa:

```text
build/ install/ log/
src/mecanum_robot/build/
debug_out/ (~20 MB)
.pytest_cache/
__pycache__/
stale dashboard_patch*.py / ground_plot.py trong build/install
~/.ros/log/* (~38 MB)
~/.cache/pip (~3.1 GB)
/tmp/mecanum_rviz_* /tmp/mecanum_nav2_* /tmp/launch_params_*
```

Đã kill 2 process `python3 -` bị treo từ lần kiểm tra cũ.

Giữ lại:

```text
source code, maps, models đang dùng, ~/.venvs, backups,
reference/, virtual_layer config, Pi gateway
```

Ổ đĩa không đầy: 38 GB dùng / 1007 GB, còn 918 GB. Lag không do ổ đĩa.

## 8. File/dependency thay đổi

```text
src/mecanum_ai/config/scene_perception.yaml   # YOLO fp16
src/mecanum_ai/mecanum_ai/ai_assistant_node.py # default qwen + text-only
src/mecanum_ai/mecanum_ai/ai_intent.py         # identity prompt
run_robot.sh                                  # kiểm qwen2.5:0.5b
README.md                                     # mô tả model/vision
docs/STATUS.md / CHANGELOG.md / DECISIONS.md
```

Không đổi dependency Python, `nav2_params.yaml`, TF/EKF, controller/planner,
motor, map/PGM, Pi gateway.

## 9. Rủi ro và rollback

| Rủi ro | Rollback |
|---|---|
| YOLO fp16 giảm accuracy | đổi path về `yolo11n.onnx` |
| Qwen 0.5B chat yếu | dùng `fast_reply`/sensor answer; không đổi model |
| Qwen không vision | `MECANUM_AI_VISION=0` (mặc định), dùng YOLO/LiDAR |
| TTS edge mất mạng | chấp nhận hoặc chuyển Piper opt-in |
| ASR fallback CPU | giữ YOLO fp16 + Qwen nhỏ; kiểm tra VRAM |

## 10. Cần xác nhận thêm

- Có cần chuyển TTS sang Piper offline không? Hiện build giữ HoaiMy.
- Có cần xóa model Whisper medium (~1.46 GB) không? Hiện giữ làm fallback.
- Có cần sweep YOLO fp16 trên dataset 50–100 khung trước khi dùng lâu dài không?
