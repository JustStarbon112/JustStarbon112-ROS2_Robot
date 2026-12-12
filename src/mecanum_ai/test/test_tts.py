"""Giọng đọc (ADR-036): chữ ⇒ câu đọc được, tách câu, client VieNeu qua tiến trình (server giả cùng giao thức)."""
import sys
import textwrap

import numpy as np
import pytest

from mecanum_ai.tts_text import int_words, number_words, speech_text, split_sentences


def test_numbers_and_units_to_vietnamese_words():
    assert [int_words(n) for n in (0, 11, 15, 21, 24, 25, 101, 1005)] == [
        "không", "mười một", "mười lăm", "hai mươi mốt", "hai mươi tư", "hai mươi lăm", "một trăm lẻ một",
        "một nghìn không trăm lẻ năm"]
    assert number_words("1.5") == "một phẩy năm"
    assert number_words("0.20") == "không phẩy hai"
    assert speech_text("Sang trái 30 cm, 0.20 m/s, góc 45°.") == \
        "Sang trái ba mươi xen ti mét, không phẩy hai mét trên giây, góc bốn mươi lăm độ."
    assert speech_text("AI 1.2 s · pin 85%") == "AI một phẩy hai giây, pin tám mươi lăm phần trăm"
    assert speech_text("đi tới Bàn 2") == "đi tới Bàn hai"


def test_split_sentences_merges_short_and_cuts_long():
    assert split_sentences("Ừ. Phía trước có thùng carton lớn! Bên trái còn trống nhé.") == [
        "Ừ. Phía trước có thùng carton lớn!", "Bên trái còn trống nhé."]
    long = "a" * 50 + ", " + "b" * 200
    parts = split_sentences(long, max_chars=120)
    assert all(len(p) <= 120 for p in parts) and "".join(parts).replace(" ", "").replace(",", "") == "a" * 50 + "b" * 200


FAKE_SERVER = textwrap.dedent('''
    import json, os, struct, sys
    out = os.fdopen(os.dup(1), "wb", buffering=0); os.dup2(2, 1)
    out.write(struct.pack("<II", 0, 1))
    for line in sys.stdin:
        req = json.loads(line)
        if req["text"] == "lỗi":
            out.write(struct.pack("<II", 0, 24000)); continue
        import array
        n = len(req["text"]) * 10
        out.write(struct.pack("<II", n, 24000) + array.array("f", [0.5] * n).tobytes())
''')


def test_vieneu_client_protocol_and_failure(tmp_path):
    from mecanum_ai.tts_backends import TtsClient
    server = tmp_path / "fake_server.py"
    server.write_text(FAKE_SERVER)
    client = TtsClient(voice="vi-VN-HoaiMyNeural", command=[sys.executable, str(server)])
    audio, rate = client.synth("xin chào")
    assert rate == 24000 and audio.dtype == np.float32 and audio.size == 80 and float(audio[0]) == 0.5
    assert client.synth("lỗi") is None                    # server báo lỗi ⇒ None ⇒ voice_node dùng Piper
    client.close()
    dead = TtsClient(command=[sys.executable, "-c", "import sys; sys.exit(1)"])
    assert dead.synth("xin chào") is None                 # server chết ⇒ None, không treo


def test_single_voice_server_no_fallback(tmp_path, monkeypatch):
    """ADR-038 (2026-11-19): chỉ MỘT giọng HoaiMy — lỗi sau 3 lần ⇒ RuntimeError (server trả khối rỗng), không có giọng khác."""
    from mecanum_ai import tts_server
    monkeypatch.setattr(tts_server, "CACHE_DIR", tmp_path)
    calls = []

    def failing(text, voice):
        calls.append(voice)
        return b""
    with pytest.raises(RuntimeError):
        tts_server.cloud_synth("xin chào", "vi-VN-HoaiMyNeural", stream_fn=failing)
    assert calls == ["vi-VN-HoaiMyNeural"] * tts_server.ATTEMPTS
    assert tts_server.cloud_voice_id("Thục Đoan") == "vi-VN-HoaiMyNeural"        # tên giọng cũ ⇒ vẫn HoaiMy
    assert not hasattr(tts_server, "FALLBACK_VOICE")
    import mecanum_ai.tts_backends as tb
    assert not hasattr(tb, "PiperClient") and not hasattr(tb, "preferred_backend")


def test_tts_disk_cache_reads_without_network(tmp_path, monkeypatch):
    import struct
    from mecanum_ai import tts_server
    monkeypatch.setattr(tts_server, "CACHE_DIR", tmp_path)
    path = tts_server.cache_path("Xong.", "vi-VN-HoaiMyNeural")
    path.write_bytes(struct.pack("<I", 24000) + np.full(240, 0.25, np.float32).tobytes())
    audio, rate = tts_server.cloud_synth("Xong.", "vi-VN-HoaiMyNeural", stream_fn=lambda *_: (_ for _ in ()).throw(AssertionError))
    assert rate == 24000 and audio.size == 240 and float(audio[0]) == 0.25


def test_prepare_for_speaker_loud_clean_48k_stereo():
    from mecanum_ai.tts_audio import LEAD_SILENCE_S, OUT_RATE, TARGET_RMS_DBFS, prepare_for_speaker
    sr = 24000
    t = np.arange(int(sr * 1.5)) / sr
    voice = (0.05 * np.sin(2 * np.pi * 220 * t) * (1 + 0.5 * np.sin(2 * np.pi * 4 * t))).astype(np.float32)   # giọng nhỏ ~ -29 dBFS
    for tone in ("am", "sang"):
        out, rate = prepare_for_speaker(voice, sr, gain_db=0.0, tone=tone)
        assert rate == OUT_RATE and out.ndim == 2 and out.shape[1] == 2 and np.isfinite(out).all()
        lead = int(OUT_RATE * LEAD_SILENCE_S)
        assert np.abs(out[:lead]).max() == 0.0                       # đệm im đầu: loa thức, không mất chữ đầu
        body = out[lead:, 0]
        rms_db = 20 * np.log10(np.sqrt(np.mean(body[np.abs(body) > 1e-4] ** 2)))
        assert abs(rms_db - TARGET_RMS_DBFS) < 2.5                   # đã chuẩn hoá to lên
        assert np.abs(out).max() <= 10 ** (-0.9 / 20)                # đỉnh mềm ≤ -1 dBFS, không clip ⇒ không rè
    louder, _ = prepare_for_speaker(voice, sr, gain_db=4.0)
    assert np.sqrt(np.mean(louder ** 2)) > np.sqrt(np.mean(out ** 2))


def test_player_choice_env(monkeypatch):
    from mecanum_ai import tts_backends
    monkeypatch.setenv("MECANUM_TTS_PLAYER", "wsl")
    assert tts_backends.preferred_player() == "wsl"
    monkeypatch.setenv("MECANUM_TTS_PLAYER", "windows")
    assert tts_backends.preferred_player() == "windows"
    assert tts_backends.DEFAULT_VOICE == "vi-VN-HoaiMyNeural" or "MECANUM_TTS_VOICE" in __import__("os").environ


def test_cloud_voice_names():
    from mecanum_ai.tts_backends import is_cloud_voice
    from mecanum_ai.tts_server import cloud_voice_id
    assert cloud_voice_id("vi-VN-HoaiMyNeural") == "vi-VN-HoaiMyNeural"
    assert cloud_voice_id("HoaiMy") == "vi-VN-HoaiMyNeural" and cloud_voice_id("Nam Minh") == "vi-VN-NamMinhNeural"
    assert cloud_voice_id("Thục Đoan") == "vi-VN-HoaiMyNeural"           # chỉ còn một họ giọng
    assert is_cloud_voice("vi-VN-NamMinhNeural") and is_cloud_voice("hoaimy") and not is_cloud_voice("Thục Đoan")


def test_tone_goc_keeps_spectrum_but_normalizes():
    from mecanum_ai.tts_audio import prepare_for_speaker
    sr = 44100
    t = np.arange(sr) / sr
    x = (0.05 * np.sin(2 * np.pi * 5000 * t)).astype(np.float32)
    flat, _ = prepare_for_speaker(x, sr, gain_db=0.0, tone="goc")
    warm, _ = prepare_for_speaker(x, sr, gain_db=0.0, tone="am")
    assert np.isfinite(flat).all() and np.abs(flat).max() <= 10 ** (-0.9 / 20)
    assert flat.shape == warm.shape


def test_tts_sentence_budget_stops_retrying(tmp_path, monkeypatch):
    """2026-11-19: một câu không được chặn hàng đọc quá ngân sách (trước: 6 lần × 6 s ⇒ ~30 s im lặng)."""
    import time
    from mecanum_ai import tts_server
    monkeypatch.setattr(tts_server, "CACHE_DIR", tmp_path)
    monkeypatch.setattr(tts_server, "SENTENCE_BUDGET_S", 1.5)
    calls = []

    def slow_empty(text, voice):
        calls.append(1)
        time.sleep(0.5)
        return b""
    t = time.monotonic()
    with pytest.raises(RuntimeError):
        tts_server.cloud_synth("câu thử hết hạn", "vi-VN-HoaiMyNeural", stream_fn=slow_empty)
    assert time.monotonic() - t < 2.5 and len(calls) < tts_server.ATTEMPTS
