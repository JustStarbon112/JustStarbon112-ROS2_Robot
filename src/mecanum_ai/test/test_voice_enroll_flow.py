"""ADR-113: enroll --guided + test_speaker chạy đúng vòng lặp hướng dẫn (micro giả, không cần người thật)."""
import sys
from pathlib import Path

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(PKG / "scripts"))


class FakeMic:
    """Micro giả: mỗi lần ghi trả về giọng nói (tone) + im lặng ở đầu/cuối."""

    def __init__(self, seconds=3.0, sr=16000):
        self.seconds, self.sr = seconds, sr
        self.calls = 0

    def sample(self, numframes, sr=16000):
        t = np.arange(numframes, dtype=np.float32) / sr
        return (0.25 * np.sin(2 * np.pi * 200 * t)).reshape(-1, 1)

    def recorder(self, samplerate, channels, blocksize):
        mic = self

        class _Rec:
            def __enter__(self):
                return self

            def __exit__(self, *a):
                return False

            def record(self, numframes):
                mic.calls += 1
                return mic.sample(numframes, samplerate)

        return _Rec()


def test_guided_enrollment_collects_requested_samples(monkeypatch, tmp_path):
    import enroll_speaker as es
    mic = FakeMic()
    monkeypatch.setattr(es, "select_microphone", lambda d="", i=-1: (mic, "Fake"))
    monkeypatch.setattr("builtins.input", lambda *a, **k: "")

    class FakeEmbedder:
        dim = 4

        def embed(self, audio, rate):
            return np.array([1.0, 0.0, 0.0, 0.0], np.float32)

    monkeypatch.setattr(es, "SpeakerEmbedder", lambda *a, **k: FakeEmbedder())
    out = tmp_path / "p.npz"
    rc = es.main(["--guided", "--samples", "6", "--sample-seconds", "1", "--min-samples", "4",
                  "--out", str(out)])
    assert rc == 0 and out.is_file()
    assert mic.calls >= 6
    from mecanum_ai.voice_speaker import load_profile
    prof = load_profile(out)
    assert prof["embeddings"].shape == (6, 4)
    assert prof["meta"]["mode"] == "guided"


def test_guided_enrollment_retries_when_sample_too_quiet(monkeypatch, tmp_path):
    import enroll_speaker as es
    state = {"n": 0}

    class QuietMic(FakeMic):
        def sample(self, numframes, sr=16000):
            state["n"] += 1
            if state["n"] == 1:                    # lần đầu im lặng hoàn toàn
                return np.zeros((numframes, 1), np.float32)
            t = np.arange(numframes, dtype=np.float32) / sr
            return (0.25 * np.sin(2 * np.pi * 200 * t)).reshape(-1, 1)

    monkeypatch.setattr(es, "select_microphone", lambda d="", i=-1: (QuietMic(), "Fake"))
    monkeypatch.setattr("builtins.input", lambda *a, **k: "")

    class FakeEmbedder:
        dim = 4

        def embed(self, audio, rate):
            return np.array([1.0, 0.0, 0.0, 0.0], np.float32)

    monkeypatch.setattr(es, "SpeakerEmbedder", lambda *a, **k: FakeEmbedder())
    out = tmp_path / "p.npz"
    rc = es.main(["--guided", "--samples", "4", "--sample-seconds", "1", "--min-samples", "3",
                  "--out", str(out)])
    assert rc == 0 and out.is_file()
    assert state["n"] >= 5                         # có 1 lần bị bỏ và nói lại


def test_test_speaker_reports_accept_and_reject(monkeypatch, tmp_path, capsys):
    import test_speaker as ts
    from mecanum_ai.voice_speaker import SpeakerCheck, save_profile
    save_profile(tmp_path / "p.npz", [np.array([1.0, 0.0], np.float32)], {"threshold": 0.7})

    class FakeVerifier:
        threshold = 0.7
        dim = 2

        def verify(self, audio, rate):
            return SpeakerCheck(True, 0.91, "ok")

    monkeypatch.setattr(ts, "SpeakerVerifier", lambda *a, **k: FakeVerifier())
    monkeypatch.setattr(ts, "select_microphone", lambda d="", i=-1: (FakeMic(), "Fake"))
    monkeypatch.setattr("builtins.input", lambda *a, **k: "")
    rc = ts.main(["--profile", str(tmp_path / "p.npz"), "--repeat", "2", "--seconds", "1"])
    assert rc == 0
    out = capsys.readouterr().out
    assert "CHẤP NHẬN" in out and "2/2 được chấp nhận" in out
