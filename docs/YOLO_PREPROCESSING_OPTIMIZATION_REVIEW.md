# YOLO PREPROCESSING OPTIMIZATION REVIEW — Mecanum Robot ROS 2

> Audit ngày 2026-12-05. Kết luận: pipeline hiện tại đã đúng hướng; không cần thêm
> ROI, CLAHE, blur, sharpen, super-resolution hay tracker. Không có thay đổi code
> nào trong lần audit này; dòng `cls2` từng nghi lặp đã kiểm tra lại và hiện chỉ
> còn một dòng trong source.

## 1. Tổng quan camera pipeline hiện tại

- Camera gắn trên Raspberry Pi, phát MJPEG qua `ustreamer` ở `640×480`, 6 FPS.
- Ảnh không đi qua DDS/tunnel; laptop nhận qua HTTP/Windows portproxy.
- `camera_hub` trên laptop giữ **một frame mới nhất** và phát lại nội bộ cho
  dashboard, YOLO và depth.
- YOLO lấy snapshot 5 Hz; khi controller ở `NAV` hoặc AI bận thì 2 Hz.
- Không có ROS image topic; không có QoS ảnh cần đổi.

## 2. Sơ đồ luồng dữ liệu hiện tại

```text
Pi camera
  ustreamer 640×480 MJPEG 6 FPS
        │ HTTP (không DDS/tunnel)
        ▼
camera_hub (laptop)
  FrameStore: latest frame only, không queue
  /stream → dashboard
  /snapshot → YOLO + depth
        │ JPEG + X-Frame-Seq + X-Frame-Received
        ▼
scene_perception_node
  snapshot 5 Hz (2 Hz khi NAV)
  cv2.imdecode → BGR
  frame_stats + quality_gate
  gamma nếu ảnh tối
  letterbox 640, pad 114
  BGR→RGB, /255, float32
  YOLO11n fp16 ONNX CUDA
  decode + NMS + lọc lớp/kích thước/temporal
        │
        ├── /scene JSON
        ├── /scene/markers
        └── /scene/obstacles
        ▼
Qwen2.5:0.5B (text-only) / Nav2 / dashboard
```

## 3. File, class và function liên quan

| Bước | File / function |
|---|---|
| Camera Pi | `pi/mecanum-media.service` |
| HTTP hub | `src/mecanum_ai/mecanum_ai/camera_hub.py` |
| Latest frame | `FrameStore.put`, `read_mjpeg`, `/snapshot` |
| Lấy snapshot | `scene_perception_node.py::fetch` |
| Giải mã JPEG | `scene_perception_node.py::process_once` |
| Thống kê ảnh | `frame_quality.py::frame_stats` |
| Cổng chất lượng | `frame_quality.py::quality_gate` |
| Tăng sáng | `frame_quality.py::enhance_low_light` |
| Letterbox | `scene_geometry.py::letterbox` |
| Tensor | `scene_geometry.py::to_blob` |
| YOLO load | `scene_perception_node.py::YoloModel` |
| Hậu xử lý | `scene_geometry.py::decode_yolo` |
| Lọc/temporal | `prefilter_with_reason`, `TemporalConfirm` |
| Output | `process_once` → `/scene` |

Legacy không nằm trong pipeline:

- `src/mecanum_robot/mecanum_robot/camera_node.py`
- `usb_camera` trong `robot.yaml` / `robot.launch.py`

Không xóa trong lần này vì `run_gateway.sh` vẫn truyền `camera:=...`; xóa sẽ phải
sửa launch contract phía Pi, ngoài phạm vi tối ưu YOLO.

## 4. Phân tích từng bước preprocessing

### 4.1. Camera acquisition

- Pi `ustreamer`, 640×480, MJPEG, 6 FPS, `encoder=NOOP`.
- `camera_hub` mở một kết nối tới Pi và phát lại nội bộ.
- Dashboard/YOLO/depth dùng chung một luồng Pi.
- Không publish ROS image topic.

Đánh giá: đúng kiến trúc; giữ nguyên. Chưa đo được latency capture→laptop vì
không có timestamp cảm biến; `X-Frame-Received` chỉ là giờ laptop nhận frame.

### 4.2. Frame buffering / latest frame

- `FrameStore` chỉ giữ JPEG mới nhất.
- Không queue nhiều frame.
- `/snapshot` trả frame mới nhất; chưa có frame thì 503.
- `scene_perception` bỏ qua nếu `seq` trùng.

Đánh giá: đúng; không tạo backlog khi inference chậm.

### 4.3. Image quality assessment

- `frame_stats`: luma median, dark_frac, bright_frac, sharpness, noise.
- `quality_gate`: bỏ frame nếu quá tối (`luma < 12`) hoặc nhoè khi đang chạy
  (`sharpness < 15`).
- `bright_frac`/`noise` hiện chỉ để chẩn đoán.

Đánh giá: đủ cho hiện tại. Chưa có bằng chứng cần thêm cổng overexposure/blank.

### 4.4. Image enhancement

- Gamma nhẹ khi `luma < 60`; mục tiêu luma ~80; giới hạn gamma 2×.
- CLAHE tắt; denoise tắt; không sharpen; không super-resolution.

Đánh giá: giữ nguyên. Đo cũ cho thấy CLAHE/denoise làm YOLO kém hơn; super-resolution
không tạo thông tin thật và tăng latency.

### 4.5. Color conversion

- `cv2.imdecode` → BGR.
- Gamma/letterbox giữ BGR.
- `to_blob` chuyển BGR→RGB **một lần**, `/255`, float32.
- Model fp16 có input float32; internal FP16.

Đánh giá: không có chuyển đổi màu lặp; giữ nguyên.

### 4.6. ROI

- Không dùng ROI.

Đánh giá: giữ nguyên. Camera 640×480; ROI dễ bỏ sót người/vật ở mép hoặc vật thấp.

### 4.7. Letterbox / resize

- Letterbox 640, giữ tỉ lệ, pad xám 114.
- Camera 640×480 ⇒ ảnh content 640×480 + pad trên/dưới.
- Không resize mất chi tiết.

Đánh giá: giữ nguyên. Chưa benchmark 512/416; không đổi vì chưa có bằng chứng.

### 4.8. Normalization / tensor

- `/255`, float32, NCHW.
- Không chuẩn hoá mean/std khác.
- Không chuyển BGR→RGB lặp.

Đánh giá: giữ nguyên.

### 4.9. YOLO inference

- YOLO11n fp16 ONNX, input 640, runtime `onnxruntime-gpu 1.23.2`, CUDA.
- `conf=0.20`, `iou=0.5`, `max_det=30`.
- Tần số 5 Hz; 2 Hz khi NAV hoặc AI bận.

Đánh giá: giữ nguyên.

### 4.10. Post-processing

- Decode output `1×84×8400`.
- Lọc confidence; NMS theo lớp `cv2.dnn.NMSBoxes`.
- Map box về ảnh gốc bằng `ratio` và `pad`.
- Lọc indoor class, box nhỏ, score theo lớp.
- Temporal confirm 2/3; kiểm tra kích thước 3D.

Đánh giá: phù hợp. Dòng `cls2` từng nghi lặp đã kiểm tra lại; source hiện chỉ có
một dòng, không cần sửa.

### 4.11. Object tracking

- Không có tracker; chỉ temporal confirm.

Đánh giá: chưa đủ dữ liệu để thêm ByteTrack/SORT. Temporal confirm đã giảm nhấp nháy.

### 4.12. Detection output

`/scene` gồm:

```text
stamp, seq, frame, image_size, image_quality, quality,
lidar, lidar_summary, person_near, summary, yolo_input,
objects[], raw_detections, prefilter_detections,
confirmed_detections, certain_objects, filter_reasons, best_raw
```

Mỗi object có:

```text
label, label_vi, score, box_px, distance_m, bearing_deg,
x_m, y_m, width_m, height_m, points, source, certain, ambiguous
```

Không có `track_id` vì không có tracker. Không gửi full frame cho Qwen.

## 5. Bảng so sánh / quyết định

| Hạng mục | Hiện tại | Đánh giá | Quyết định |
|---|---|---|---|
| Camera acquisition | Pi MJPEG 640×480@6 | Đúng | GIỮ NGUYÊN |
| Frame buffering | 1 frame mới nhất | Đúng | GIỮ NGUYÊN |
| Latest frame | Snapshot + seq | Đúng | GIỮ NGUYÊN |
| Image quality | luma/sharpness gate | Đủ | GIỮ NGUYÊN |
| Enhancement | Gamma có điều kiện | Đúng | GIỮ NGUYÊN |
| Color conversion | BGR→RGB 1 lần | Đúng | GIỮ NGUYÊN |
| ROI | Không dùng | An toàn | GIỮ NGUYÊN |
| Letterbox | 640, pad 114 | Đúng | GIỮ NGUYÊN |
| Normalization | /255, float32 | Đúng | GIỮ NGUYÊN |
| YOLO inference | fp16 CUDA | Đúng | GIỮ NGUYÊN |
| Post-processing | NMS + filter | Đúng | GIỮ NGUYÊN |
| Tracking | Không có | Chưa cần | KHÔNG BỔ SUNG |
| Detection output | `/scene` JSON | Đủ | GIỮ NGUYÊN |
| `camera_node.py` | Legacy | Ngoài pipeline | GIỮ / deprecated |
| `usb_camera` | Legacy | Ngoài pipeline | GIỮ / deprecated |

## 6. Những bước đang làm tốt

- Không dùng ROS image topic ⇒ không nghẽn DDS.
- Một luồng Pi duy nhất; không nhân đôi băng thông.
- Latest-frame, không backlog.
- Decode JPEG một lần; BGR→RGB một lần.
- Gamma chỉ khi tối; không phá miền màu COCO.
- Letterbox đúng chuẩn Ultralytics.
- NMS + lọc theo lớp + temporal confirm + kiểm tra 3D.
- Output có timestamp, seq, quality, objects và nguồn LiDAR/cloud.

## 7. Những bước dư thừa / chưa tối ưu

- `frame_stats` tính `noise` trên ảnh xám full-res; đo ~2–6 ms. Chưa đủ lớn để
  sửa; nếu cần giảm, có thể tính trên ảnh half-size, nhưng phải đo lại.
- `letterbox` vẫn gọi `cv2.resize` dù ảnh 640×480 giữ nguyên tỉ lệ; chi phí nhỏ
  (~0.2–0.4 ms), không đáng sửa.
- `camera_node.py`/`usb_camera` là legacy, không nằm trong pipeline; nên đánh dấu
  deprecated, không xóa trong build này.
- Không có `camera_status` riêng trong `/scene`; `image_quality` đã đủ.

## 8. Những bước cần bổ sung / thay thế

Không có bước bắt buộc. Các mục sau chỉ để cân nhắc sau khi có dữ liệu:

- Thêm `camera_status` nếu module cấp cao cần phân biệt rõ `ok`/`dark`/`blur`.
- Thêm capture timestamp nếu muốn đo end-to-end latency thật.
- Thêm tracker nếu cần ID ổn định; chưa có bằng chứng.

## 9. Pipeline tối ưu cuối cùng

```text
Pi: ustreamer 640×480 MJPEG 6 FPS
 → HTTP, không DDS
 → camera_hub latest-frame
 → snapshot 5 Hz (2 Hz khi NAV)
 → JPEG decode BGR
 → frame_stats + quality gate
 → gamma nếu tối
 → letterbox 640 pad 114
 → BGR→RGB, /255, float32
 → YOLO11n fp16 CUDA
 → NMS + class/temporal/size filter
 → /scene JSON + markers + obstacles
 → Qwen text-only / Nav2 / dashboard
```

## 10. Sơ đồ luồng dữ liệu đề xuất

Không đổi so với hiện tại. Chỉ giữ latest-frame, không queue; giữ HTTP; giữ
YOLO fp16; không thêm ROI/tracker/enhancement.

## 11. Latency và tài nguyên

Đo trên snapshot camera thật ngày 2026-12-05:

```text
JPEG decode:     1.8–4.6 ms
frame_stats:     1.9–6.1 ms
quality gate:    ~0.01 ms
gamma:           0–0.1 ms (không tăng sáng)
letterbox:       0.2–0.4 ms
BGR→RGB/blob:    1.1–3.5 ms
YOLO fp16:       8.8–16.6 ms
post-processing: 2.1–4.1 ms
```

Tổng ước tính ~20–35 ms/frame trên snapshot. Chưa đo end-to-end capture→result vì
không có timestamp cảm biến.

## 12. Benchmark đã thực hiện

- Ảnh 640×480 từ Pi qua `camera_hub`.
- YOLO11n fp16, CUDA, input 640.
- Một detection `toilet` ở cả fp32/fp16.
- Không có dataset 50–100 khung; precision/recall chưa đo.

## 13. Chưa đủ dữ liệu

- End-to-end latency thật.
- Precision/Recall trên dataset vật thật.
- Ảnh thiếu sáng/chuyển động.
- 512/416 input size.
- ROI/tracker benefit.
- Overexposure/blank-frame gate.

## 14. File dự kiến cần chỉnh sửa

Không có file code bắt buộc. Tài liệu:

```text
docs/YOLO_PREPROCESSING_OPTIMIZATION_REVIEW.md
docs/STATUS.md
docs/CHANGELOG.md
docs/DECISIONS.md
docs/CLAIMS.md
```

## 15. Kế hoạch triển khai và kiểm thử

1. Không sửa code pipeline.
2. Chạy full pytest.
3. Build `mecanum_robot` + `mecanum_ai`.
4. Chạy live `MECANUM_AI=0 MECANUM_CAMERA_3D=1 MECANUM_PERCEPTION=1`.
5. Kiểm `/scene`, `/scene/status`, `/scan/local`, camera FPS.
6. Đo `pre_ms`, `model_ms`, `total_ms`, `frame_age_s`.
7. Chạy docs_check.

## 16. Rủi ro và rollback

- Không đổi code ⇒ rủi ro gần như 0.
- Nếu sau này thêm ROI/tracker/enhancement, phải benchmark recall/precision trước.
- Rollback: chỉ cần hoàn nguyên docs; không có source change.
