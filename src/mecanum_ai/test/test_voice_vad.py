"""ADR-030 bổ sung: tách câu từ micro luôn mở + lọc câu Whisper 'ảo'."""
import numpy as np
import pytest

from mecanum_ai.voice_vad import FRAME, SAMPLE_RATE, Segmenter, VadConfig, accept_transcript

RNG = np.random.default_rng(1)


def _frames(seconds, amp):
    n = int(seconds * SAMPLE_RATE / FRAME)
    for _ in range(n):
        yield (RNG.normal(0, amp, FRAME)).astype(np.float32)


def _run(seg, chunks):
    out = []
    for secs, amp in chunks:
        for f in _frames(secs, amp):
            a = seg.push(f)
            if a is not None:
                out.append(a)
    return out


def test_one_sentence_between_silences_with_preroll():
    seg = Segmenter()
    out = _run(seg, [(1.0, 1e-4), (1.2, 0.05), (1.2, 1e-4)])
    assert len(out) == 1
    dur = len(out[0]) / SAMPLE_RATE
    assert 1.2 <= dur <= 1.2 + 0.3 + 0.85                      # câu + preroll + đuôi im


def test_noise_floor_adapts_and_short_clicks_ignored():
    seg = Segmenter()
    assert _run(seg, [(2.0, 0.003), (0.06, 0.05), (1.0, 0.003)]) == []   # tiếng "tách" 60 ms: bỏ
    assert seg.threshold >= 0.008                                          # ồn nền 0.003 × 3


def test_long_speech_is_cut_at_max():
    seg = Segmenter(VadConfig(max_s=3.0))
    out = _run(seg, [(0.5, 1e-4), (7.0, 0.05)])
    assert len(out) >= 2 and all(len(a) / SAMPLE_RATE <= 3.4 for a in out)


def test_accept_transcript_filters_noise_and_hallucinations():
    assert accept_transcript("sang trái hai mươi phân")
    assert not accept_transcript("Hãy subscribe cho kênh Ghiền Mì Gõ")
    assert not accept_transcript("phía trước có gì", no_speech_prob=0.8)
    assert not accept_transcript(".")


def test_clean_transcript_drops_whisper_tail():
    from mecanum_ai.voice_vad import clean_transcript
    assert clean_transcript("phía trước có gì. of. of. a man.") == "phía trước có gì"
    assert clean_transcript("tiến lên 50 cm. rồi quay phải.") == "tiến lên 50 cm, rồi quay phải"
    assert clean_transcript("") == ""
    assert clean_transcript("lùi lại 0.5 mét.") == "lùi lại 0.5 mét"


def test_normalize_robot_transcript_fixes_real_asr_mishears():
    from mecanum_ai.voice_vad import normalize_robot_transcript
    assert normalize_robot_transcript("tiếng hai mươi xăng ti mét") == "tiến hai mươi cm"
    assert normalize_robot_transcript("xăng-ti-mét") == "cm"
    # Chat thường không bị đổi "tiếng" thành "tiến".
    assert normalize_robot_transcript("tiếng Việt rất đẹp") == "tiếng Việt rất đẹp"
    assert normalize_robot_transcript("tiếng Anh có 3 từ") == "tiếng Anh có 3 từ"


def test_normalize_audio_boosts_quiet_mic_but_limits_noise_gain():
    from mecanum_ai.voice_vad import normalize_audio
    quiet = 0.01 * np.sin(np.linspace(0, 200, 16000)).astype(np.float32) + 0.002
    out = normalize_audio(quiet)
    assert abs(float(out.mean())) < 1e-3 and np.max(np.abs(out)) == pytest.approx(0.3, abs=0.02)   # ×30 tối đa
    loud = 0.5 * np.sin(np.linspace(0, 200, 16000)).astype(np.float32)
    assert np.max(np.abs(normalize_audio(loud))) == pytest.approx(0.9, abs=0.01)


def test_optional_wake_word_gate_is_accent_insensitive_and_empty_means_always_on():
    from mecanum_ai.voice_vad import contains_wake_word
    assert contains_wake_word("Robot Mecanum, phía trước có gì", "robot mecanum")
    assert contains_wake_word("ROBOT MÊ-CA-NUM ơi tiến lên", "robot me-ca-num")
    assert not contains_wake_word("phía trước có gì", "robot mecanum")
    assert contains_wake_word("phía trước có gì", "")       # rỗng ⇒ nói trực tiếp như cũ


def test_speech_ratio_gate_with_injected_vad():
    from mecanum_ai.voice_vad import speech_ratio
    audio = np.zeros(32000, np.float32)
    assert speech_ratio(audio, lambda x: []) == 0.0
    assert speech_ratio(audio, lambda x: [{"start": 0, "end": 16000}]) == pytest.approx(0.5)
    assert speech_ratio(audio, lambda x: [{"start": 0, "end": 40000}]) == 1.0
    assert speech_ratio(np.zeros(0, np.float32), lambda x: []) == 0.0


def test_speech_ratio_real_silero_rejects_white_noise():
    pytest.importorskip("faster_whisper")
    from mecanum_ai.voice_vad import speech_ratio
    noise = np.random.default_rng(0).normal(0, 0.05, 32000).astype(np.float32)
    assert speech_ratio(noise) < 0.3


def test_level01_and_envelope():
    from mecanum_ai.voice_vad import level01, rms_envelope
    assert level01(0.0) == 0.0 and level01(1.0) == 1.0
    assert 0.3 < level01(0.03) < 0.7                     # ~ -30 dBFS: giọng nói bình thường ở giữa thang
    sr = 16000
    audio = np.concatenate([np.zeros(sr // 2, np.float32), 0.3 * np.ones(sr // 2, np.float32)])
    env = rms_envelope(audio, sr, 0.03)
    assert len(env) == int(np.ceil(sr / (sr * 0.03)))
    assert env[0] == 0.0 and env[-1] > 0.8


def test_segmenter_flush_keeps_question_when_mic_turned_off():
    """2026-11-19: bấm TẮT micro ngay sau khi hỏi (chưa đủ 0.6 s im lặng) ⇒ đoạn đã nói vẫn được gửi nhận dạng, không bị bỏ."""
    import numpy as np
    from mecanum_ai.voice_vad import FRAME, Segmenter
    seg = Segmenter()
    quiet = np.zeros(FRAME, np.float32)
    loud = (0.2 * np.sin(np.arange(FRAME) / 3.0)).astype(np.float32)
    for _ in range(20):
        seg.push(quiet)
    for _ in range(40):                       # ~1.2 s nói, KHÔNG có im lặng cuối
        assert seg.push(loud) is None
    audio = seg.flush()
    assert audio is not None and audio.size >= 40 * FRAME
    assert seg.flush() is None                # đã reset
    for _ in range(6):                        # đoạn quá ngắn (< min_s) ⇒ None
        seg.push(loud)
    assert seg.flush() is None


def test_preprocess_audio_bandpass_keeps_speech_band_and_finite():
    from mecanum_ai.voice_audio import preprocess_audio
    sr = 16000
    t = np.arange(sr, dtype=np.float32) / sr
    speech = 0.15 * np.sin(2 * np.pi * 440 * t) + 0.03 * np.sin(2 * np.pi * 60 * t)
    out = preprocess_audio(speech, sr, spectral_gate=False)
    assert out.shape == speech.shape and np.isfinite(out).all()
    # 60 Hz bị notch; 440 Hz còn lại rõ hơn DC/ù.
    assert abs(float(out.mean())) < 0.01
    assert float(np.sqrt(np.mean(out * out))) > 0.05


def test_accept_transcript_rejects_low_confidence():
    from mecanum_ai.voice_vad import accept_transcript
    assert not accept_transcript("phía trước có gì", no_speech_prob=0.5, avg_logprob=-0.2)
    assert not accept_transcript("phía trước có gì", no_speech_prob=0.1, avg_logprob=-1.0)
    assert accept_transcript("phía trước có gì", no_speech_prob=0.1, avg_logprob=-0.2)
