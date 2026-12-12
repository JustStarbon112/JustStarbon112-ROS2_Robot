"""Tiền xử lý khung hình trước YOLO (ADR-027 bổ sung) — numpy/OpenCV thuần, không ROS, có test.

Nguyên tắc: YOLO học trên ảnh COCO đã tăng cường màu/độ sáng ⇒ ảnh BÌNH THƯỜNG giữ nguyên (không chuẩn hoá mean/std,
không làm nét, không cân bằng histogram trên RGB — lệch miền màu làm nhận sai nhiều hơn). Chỉ can thiệp khi ảnh xấu:
* hơi tối ⇒ CHỈ gamma nhẹ (đưa độ sáng trung vị về ~80). Đo 2026-11-17 bằng YOLO11n trên ảnh thật (scripts/eval_preprocess.py):
  người ở ảnh sáng 48: gốc 0.61 → gamma→80 0.63; nhưng CLAHE 0.33 (+ "vase" nhầm), làm mờ 3×3 + gamma 0.44 (+ "bed" nhầm),
  blur + gamma→110 + CLAHE 0.40 (+ "bed" 0.39). ⇒ CLAHE / khử nhiễu TẮT mặc định (vẫn có tuỳ chọn để thử);
* quá tối / quá nhoè ⇒ KHÔNG chạy YOLO và báo chất lượng ảnh, thay vì kết luận "không có vật".
"""
from __future__ import annotations

from dataclasses import asdict, dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class PreprocessConfig:
    enabled: bool = True
    dark_luma: float = 60.0          # Y trung vị < ngưỡng ⇒ tăng sáng
    min_luma: float = 12.0           # tối hơn nữa ⇒ không cứu được, bỏ khung
    target_luma: float = 80.0        # gamma đưa Y trung vị về quanh mức này (110 làm điểm người giảm)
    max_gamma_boost: float = 2.0     # giới hạn gamma (1/γ) để không thổi nhiễu
    clahe_clip: float = 0.0          # 0 = tắt (đo: CLAHE làm YOLO kém đi và sinh nhận nhầm)
    clahe_grid: int = 8
    denoise: bool = False            # Gaussian 3×3 — đo: làm mất chi tiết, giảm điểm, thêm nhận nhầm
    min_sharpness: float = 15.0      # phương sai Laplacian (ảnh xám 320×240) dưới mức ⇒ nhoè
    blur_check_only_when_moving: bool = True

    @classmethod
    def from_dict(cls, d: dict | None) -> "PreprocessConfig":
        known = {k: v for k, v in (d or {}).items() if k in cls.__dataclass_fields__}
        return cls(**known)


@dataclass
class FrameStats:
    luma: float                # Y trung vị 0–255
    dark_frac: float           # tỉ lệ pixel Y < 20
    bright_frac: float         # tỉ lệ pixel Y > 245
    sharpness: float           # phương sai Laplacian
    noise: float               # độ lệch chuẩn phần dư ảnh − làm mờ 5×5 (nhiễu + chi tiết mịn)

    def to_dict(self) -> dict:
        return {k: round(float(v), 3) for k, v in asdict(self).items()}


def frame_stats(bgr: np.ndarray) -> FrameStats:
    """Thống kê trên ảnh xám thu nhỏ một nửa (nhanh, ít nhạy nhiễu)."""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    small = cv2.resize(gray, (gray.shape[1] // 2, gray.shape[0] // 2), interpolation=cv2.INTER_AREA)
    lap = cv2.Laplacian(small, cv2.CV_32F)
    # Nhiễu: độ lệch chuẩn phần dư (ảnh gốc − làm mờ 5×5) ở độ phân giải gốc. (Bản MAD trên ảnh thu nhỏ bị lượng tử hoá —
    # luôn ra 4.45 khi đo A/B 2026-11-17.)
    g = gray.astype(np.float32)
    noise = float((g - cv2.GaussianBlur(g, (5, 5), 0)).std())
    return FrameStats(luma=float(np.median(small)), dark_frac=float((small < 20).mean()),
                      bright_frac=float((small > 245).mean()), sharpness=float(lap.var()), noise=noise)


def quality_gate(stats: FrameStats, cfg: PreprocessConfig, moving: bool = False) -> str | None:
    """None = dùng được; "tối" | "nhoè" = bỏ khung, báo lên /scene."""
    if not cfg.enabled:
        return None
    if stats.luma < cfg.min_luma:
        return "tối"
    if (moving or not cfg.blur_check_only_when_moving) and stats.sharpness < cfg.min_sharpness:
        return "nhoè"
    return None


def gamma_for(luma: float, cfg: PreprocessConfig) -> float:
    """γ < 1 làm sáng: chọn γ để trung vị ``luma`` lên ``target_luma`` (giới hạn ``max_gamma_boost``)."""
    x = min(max(luma, 1.0), 254.0) / 255.0
    t = cfg.target_luma / 255.0
    gamma = np.log(t) / np.log(x)
    return float(np.clip(gamma, 1.0 / cfg.max_gamma_boost, 1.0))


def enhance_low_light(bgr: np.ndarray, stats: FrameStats, cfg: PreprocessConfig) -> tuple[np.ndarray, bool]:
    """(ảnh, đã_tăng_sáng). Ảnh đủ sáng trả NGUYÊN BẢN (cùng đối tượng) — không đổi miền màu YOLO đã học."""
    if not cfg.enabled or stats.luma >= cfg.dark_luma:
        return bgr, False
    img = cv2.GaussianBlur(bgr, (3, 3), 0) if cfg.denoise else bgr
    gamma = gamma_for(stats.luma, cfg)
    lut = (np.clip((np.arange(256) / 255.0) ** gamma, 0, 1) * 255.0 + 0.5).astype(np.uint8)
    img = cv2.LUT(img, lut)
    if cfg.clahe_clip > 0:
        lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
        clahe = cv2.createCLAHE(clipLimit=cfg.clahe_clip, tileGridSize=(cfg.clahe_grid, cfg.clahe_grid))
        lab[..., 0] = clahe.apply(lab[..., 0])
        img = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)
    return img, True
