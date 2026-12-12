"""Xác minh người nói local (ADR-112) — chỉ nhận giọng đã đăng ký.

VAD/Silero chỉ biết “có tiếng người”, không biết ai. Module này dùng speaker
embedding ONNX (sherpa-onnx, không gửi audio lên mạng) để so câu vừa nói với
voiceprint đã đăng ký. Thuần numpy + onnxruntime/sherpa-onnx, test được phần cosine/profile.

Profile chỉ lưu embedding, không lưu audio thô:
``~/.config/mecanum_robot/speaker_profile.npz``.
"""
from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

import numpy as np

DEFAULT_MODEL = Path.home() / ".local/share/mecanum_ai/models/speaker/3dspeaker_speech_campplus_sv_zh_en_16k-common_advanced.onnx"
DEFAULT_PROFILE = Path.home() / ".config/mecanum_robot/speaker_profile.npz"
DEFAULT_THRESHOLD = 0.72
DEFAULT_MIN_S = 0.8


@dataclass
class SpeakerCheck:
    ok: bool
    score: float
    reason: str = ""


def _l2(v) -> np.ndarray:
    x = np.asarray(v, dtype=np.float32).reshape(-1)
    n = float(np.linalg.norm(x))
    return (x / n).astype(np.float32) if n > 1e-9 else np.zeros_like(x)


def cosine(a, b) -> float:
    """Cosine similarity 0..1 (embeddings đã hoặc chưa chuẩn hoá đều được)."""
    x, y = _l2(a), _l2(b)
    if x.size == 0 or y.size == 0 or x.size != y.size:
        return 0.0
    return float(np.clip(np.dot(x, y), -1.0, 1.0))


def load_profile(path=DEFAULT_PROFILE) -> dict:
    """Đọc profile .npz; trả embeddings (N×D), mean (D) và metadata."""
    p = Path(path).expanduser()
    if not p.is_file():
        raise FileNotFoundError(f"chưa có profile giọng: {p}")
    with np.load(p, allow_pickle=False) as z:
        if "embeddings" not in z:
            raise ValueError("profile thiếu embeddings")
        arr = np.asarray(z["embeddings"], dtype=np.float32)
        if arr.ndim == 1:
            arr = arr.reshape(1, -1)
        if arr.ndim != 2 or arr.shape[0] == 0 or arr.shape[1] == 0:
            raise ValueError("profile embeddings sai shape")
        arr = np.stack([_l2(x) for x in arr])
        mean = np.asarray(z["mean"], dtype=np.float32) if "mean" in z else arr.mean(axis=0)
        meta = {k: z[k].item() if getattr(z[k], "shape", ()) == () else z[k]
                for k in z.files if k not in ("embeddings", "mean")}
    return {"path": p, "embeddings": arr, "mean": _l2(mean), "meta": meta}


def save_profile(path, embeddings, meta: dict | None = None) -> Path:
    """Lưu N embedding đã đăng ký + mean; không lưu audio thô. File quyền 0600."""
    arr = np.asarray(embeddings, dtype=np.float32)
    if arr.ndim == 1:
        arr = arr.reshape(1, -1)
    if arr.ndim != 2 or arr.shape[0] == 0:
        raise ValueError("cần ít nhất một embedding")
    arr = np.stack([_l2(x) for x in arr])
    p = Path(path).expanduser()
    p.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(p, embeddings=arr, mean=_l2(arr.mean(axis=0)),
                        **{k: v for k, v in (meta or {}).items() if v is not None})
    try:
        os.chmod(p, 0o600)
    except OSError:
        pass
    return p


class SpeakerEmbedder:
    """Bọc sherpa-onnx SpeakerEmbeddingExtractor; model ONNX chạy CPU, ~10 ms/câu ngắn."""

    def __init__(self, model_path=DEFAULT_MODEL, num_threads: int = 2):
        self.model_path = Path(model_path).expanduser()
        self.num_threads = max(1, int(num_threads))
        self._extractor = None
        self._dim = 0

    @property
    def dim(self) -> int:
        self._ensure()
        return self._dim

    def _ensure(self):
        if self._extractor is not None:
            return
        if not self.model_path.is_file():
            raise FileNotFoundError(f"thiếu model speaker: {self.model_path}")
        try:
            import sherpa_onnx
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(
                "thiếu sherpa-onnx; cài trong venv AI: pip install sherpa-onnx") from exc
        cfg = sherpa_onnx.SpeakerEmbeddingExtractorConfig(
            model=str(self.model_path), num_threads=self.num_threads, provider="cpu")
        self._extractor = sherpa_onnx.SpeakerEmbeddingExtractor(cfg)
        self._dim = int(self._extractor.dim)

    def embed(self, audio, rate: int = 16000) -> np.ndarray:
        self._ensure()
        x = np.asarray(audio, dtype=np.float32).reshape(-1)
        if x.size == 0:
            return np.zeros(self._dim, np.float32)
        stream = self._extractor.create_stream()
        stream.accept_waveform(float(rate), x)
        stream.input_finished()
        if not self._extractor.is_ready(stream):
            return np.zeros(self._dim, np.float32)
        return _l2(self._extractor.compute(stream))


class SpeakerVerifier:
    """So embedding câu nói với voiceprint; ngưỡng cosine do caller/profile quyết định."""

    def __init__(self, profile_path=DEFAULT_PROFILE, model_path=DEFAULT_MODEL,
                 threshold: float = DEFAULT_THRESHOLD, min_s: float = DEFAULT_MIN_S,
                 num_threads: int = 2):
        self.profile = load_profile(profile_path)
        self.profile_path = Path(profile_path).expanduser()
        self.threshold = float(max(0.0, min(1.0, threshold)))
        self.min_s = float(max(0.1, min(10.0, min_s)))
        self.embedder = SpeakerEmbedder(model_path, num_threads)
        self.dim = int(self.profile["embeddings"].shape[1])
        if self.embedder.dim != self.dim:
            raise ValueError(f"profile dim {self.dim} != model dim {self.embedder.dim}")

    @property
    def model_path(self) -> Path:
        return self.embedder.model_path

    def verify(self, audio, rate: int = 16000) -> SpeakerCheck:
        duration = len(np.asarray(audio).reshape(-1)) / max(1, int(rate))
        if duration < self.min_s:
            return SpeakerCheck(False, 0.0, f"short({duration:.2f}s<{self.min_s:.2f}s)")
        emb = self.embedder.embed(audio, rate)
        score = cosine(emb, self.profile["mean"])
        return SpeakerCheck(score >= self.threshold, round(float(score), 3),
                            "ok" if score >= self.threshold else "mismatch")


def profile_path_from_env() -> Path:
    return Path(os.environ.get("MECANUM_SPEAKER_PROFILE", str(DEFAULT_PROFILE))).expanduser()


def model_path_from_env() -> Path:
    return Path(os.environ.get("MECANUM_SPEAKER_MODEL", str(DEFAULT_MODEL))).expanduser()


def profile_threshold(path=DEFAULT_PROFILE, default: float = DEFAULT_THRESHOLD) -> float:
    """Ngưỡng đã calibration lưu trong profile; không có thì trả ``default``.

    Cho phép `calibrate_speaker.py` ghi ngưỡng vào profile ⇒ người dùng không phải
    nhớ export biến môi trường; biến `MECANUM_SPEAKER_THRESHOLD` vẫn ưu tiên cao hơn.
    """
    try:
        prof = load_profile(path)
    except Exception:  # noqa: BLE001 — chưa có profile ⇒ dùng mặc định
        return float(default)
    value = prof.get("meta", {}).get("threshold")
    try:
        return float(value) if value is not None else float(default)
    except (TypeError, ValueError):
        return float(default)


def set_profile_threshold(path, threshold: float) -> Path:
    """Ghi lại ngưỡng đã calibration vào profile (giữ nguyên embeddings)."""
    prof = load_profile(path)
    meta = dict(prof.get("meta", {}))
    meta["threshold"] = float(threshold)
    return save_profile(path, prof["embeddings"], meta)
