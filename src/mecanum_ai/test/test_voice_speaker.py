"""ADR-112: voiceprint local — cosine/profile/speaker model, không cần ROS."""
from pathlib import Path

import numpy as np
import pytest

from mecanum_ai.voice_speaker import (DEFAULT_MIN_S, DEFAULT_THRESHOLD, SpeakerCheck, SpeakerEmbedder,
                                      SpeakerVerifier, cosine, load_profile, save_profile)


def test_cosine_normalizes_and_handles_bad_shapes():
    assert cosine([1, 0], [1, 0]) == pytest.approx(1.0)
    assert cosine([1, 0], [0, 1]) == pytest.approx(0.0)
    assert cosine([1, 0], [-1, 0]) == pytest.approx(-1.0)
    assert cosine([], [1.0]) == 0.0
    assert cosine([1, 0], [1, 0, 0]) == 0.0


def test_profile_roundtrip_and_permissions(tmp_path):
    p = tmp_path / "profile.npz"
    embs = np.array([[1.0, 0.0, 0.0], [0.9, 0.1, 0.0]], np.float32)
    out = save_profile(p, embs, {"mic": "test", "threshold": 0.72, "samples": 2})
    assert out == p and p.is_file()
    prof = load_profile(p)
    assert prof["embeddings"].shape == (2, 3)
    assert prof["mean"].shape == (3,)
    assert prof["meta"]["mic"] == "test"
    assert p.stat().st_mode & 0o777 == 0o600
    with pytest.raises(FileNotFoundError):
        load_profile(tmp_path / "missing.npz")


def test_profile_rejects_bad_shape(tmp_path):
    p = tmp_path / "bad.npz"
    np.savez_compressed(p, embeddings=np.zeros((0, 3), np.float32))
    with pytest.raises(ValueError):
        load_profile(p)


@pytest.mark.skipif(not (Path.home() / ".local/share/mecanum_ai/models/speaker/"
                        "3dspeaker_speech_campplus_sv_zh_en_16k-common_advanced.onnx").is_file(),
                    reason="chưa tải model speaker ONNX")
def test_speaker_onnx_embedding_and_verify_same_audio(tmp_path):
    pytest.importorskip("sherpa_onnx")
    sr = 16000
    t = np.arange(sr, dtype=np.float32) / sr
    audio = (0.15 * np.sin(2 * np.pi * 180 * t) + 0.05 * np.sin(2 * np.pi * 360 * t)).astype(np.float32)
    emb = SpeakerEmbedder().embed(audio, sr)
    assert emb.shape == (192,) and np.linalg.norm(emb) == pytest.approx(1.0, abs=1e-4)

    profile = tmp_path / "p.npz"
    save_profile(profile, [emb, emb.copy()], {"threshold": 0.5})
    verifier = SpeakerVerifier(profile, threshold=0.50, min_s=0.5)
    ok = verifier.verify(audio, sr)
    assert isinstance(ok, SpeakerCheck) and ok.ok and ok.score > 0.99

    short = verifier.verify(audio[: int(0.2 * sr)], sr)
    assert not short.ok and short.reason.startswith("short")


def test_defaults_are_documented_values():
    assert DEFAULT_THRESHOLD == 0.72
    assert DEFAULT_MIN_S == 0.8


def test_profile_threshold_roundtrip_and_missing_profile(tmp_path):
    """ADR-113: ngưỡng đã calibration lưu trong profile ⇒ voice_node tự dùng, không cần env."""
    from mecanum_ai.voice_speaker import profile_threshold, set_profile_threshold
    p = tmp_path / "p.npz"
    save_profile(p, [np.array([1.0, 0.0], np.float32)], {"threshold": 0.72})
    assert profile_threshold(p) == pytest.approx(0.72)
    set_profile_threshold(p, 0.83)
    assert profile_threshold(p) == pytest.approx(0.83)
    # profile hỏng / không có ⇒ dùng mặc định, không ném lỗi
    assert profile_threshold(tmp_path / "missing.npz", default=0.7) == pytest.approx(0.7)
    broken = tmp_path / "broken.npz"
    np.savez_compressed(broken, embeddings=np.zeros((0, 3), np.float32))
    assert profile_threshold(broken, default=0.7) == pytest.approx(0.7)


def test_set_profile_threshold_keeps_embeddings(tmp_path):
    from mecanum_ai.voice_speaker import load_profile, set_profile_threshold
    p = tmp_path / "p.npz"
    embs = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], np.float32)
    save_profile(p, embs, {"threshold": 0.72, "mic": "test"})
    set_profile_threshold(p, 0.77)
    prof = load_profile(p)
    assert prof["embeddings"].shape == (2, 3)
    assert prof["meta"]["mic"] == "test"
    assert prof["meta"]["threshold"] == pytest.approx(0.77)
