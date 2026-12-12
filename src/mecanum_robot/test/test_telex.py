"""ADR-030 bổ sung: bộ gõ Telex tích hợp (ô chat AI qua WSLg làm hỏng chữ của Unikey/EVKey)."""
import pytest

from mecanum_robot.telex import convert_completed_words, telex_text, telex_word


@pytest.mark.parametrize("raw,vi", [
    ("tieesn", "tiến"), ("tieens", "tiến"), ("leen", "lên"), ("sang", "sang"), ("trais", "trái"), ("traais", "trấi"), ("phair", "phải"),
    ("ddi", "đi"), ("Ddi", "Đi"), ("toiws", "tới"), ("tram5", "tram5"), ("traamj", "trậm"), ("sacj", "sạc"),
    ("dduwngf", "đừng"), ("duwngf", "dừng"), ("laij", "lại"), ("quay", "quay"), ("phias", "phía"), ("truwowcs", "trước"),
    ("cos", "có"), ("gif", "gì"), ("nguwowif", "người"), ("hoaf", "hòa"), ("khoong", "không"), ("mootj", "một"),
    ("mets", "mét"), ("cm", "cm"), ("Station", "Station"), ("muwowif", "mười"), ("cheos", "chéo"), ("ruwowuj", "rượu"), ("dduwowngf", "đường"), ("lufi", "lùi"),
])
def test_words(raw, vi):
    assert telex_word(raw) == vi


def test_sentence_and_live_typing():
    assert telex_text("tieens leen 30 cm") == "tiến lên 30 cm"
    assert telex_text("ddi tows Station A") == "đi tớ Station A"
    assert telex_text("ddi toiws Station A") == "đi tới Station A"
    assert convert_completed_words("phias truwowcs cos gif") == "phía trước có gif"     # từ đang gõ chưa đổi
    assert convert_completed_words("tiến lên ") == "tiến lên "                           # chữ đã có dấu giữ nguyên


def test_words_already_typed_by_windows_ime_are_untouched():
    assert telex_text("trước sạch người xe") == "trước sạch người xe"
    assert telex_text("đi toiws trạm sacj") == "đi tới trạm sạc"
