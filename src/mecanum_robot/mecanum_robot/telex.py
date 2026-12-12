"""Bộ gõ Telex tích hợp cho ô chat trợ lý AI (ADR-030 bổ sung) — thuần Python, có test.

Dashboard chạy qua WSLg: bộ gõ Windows (Unikey/EVKey) gửi chuỗi backspace + ký tự thay thế, WSLg hay mất/đảo phím ⇒ chữ sai.
Cách chắc chắn: gõ Telex KHÔNG DẤU (tắt bộ gõ Windows hoặc chế độ E), app tự đổi từng từ khi gõ dấu cách/Enter:
"tieesn leen 30 cm" ⇒ "tiến lên 30 cm". Từ có chữ số, chữ đã có dấu, hoặc không có nguyên âm ⇒ giữ nguyên.
Đặt dấu thanh kiểu cũ (hóa, thủy) — đủ cho AI hiểu.
"""
from __future__ import annotations

import re

TONES = {"s": 1, "f": 2, "r": 3, "x": 4, "j": 5}
VOWELS = "aăâeêioôơuưy"
TONE_TABLE = {
    "a": "aáàảãạ", "ă": "ăắằẳẵặ", "â": "âấầẩẫậ", "e": "eéèẻẽẹ", "ê": "êếềểễệ", "i": "iíìỉĩị",
    "o": "oóòỏõọ", "ô": "ôốồổỗộ", "ơ": "ơớờởỡợ", "u": "uúùủũụ", "ư": "ưứừửữự", "y": "yýỳỷỹỵ",
}
DOUBLE = {"a": "â", "e": "ê", "o": "ô"}
HAT_MARKS = set("ăâêôơư")


def _vowel_span(base: list) -> tuple[int, int]:
    """(đầu, cuối+1) của cụm nguyên âm cuối cùng; bỏ 'u' sau 'q' và 'i' sau 'g' khi còn nguyên âm khác."""
    idx = [i for i, c in enumerate(base) if c in VOWELS]
    if not idx:
        return -1, -1
    end = idx[-1]
    start = end
    while start - 1 >= 0 and base[start - 1] in VOWELS:
        start -= 1
    if start > 0 and end > start:
        prev = base[start - 1]
        if (prev == "q" and base[start] == "u") or (prev == "g" and base[start] == "i"):
            start += 1
    return start, end + 1


def _place_tone(base: list, tone: int) -> list:
    s, e = _vowel_span(base)
    if s < 0 or tone == 0:
        return base
    cluster = base[s:e]
    hats = [i for i, c in enumerate(cluster) if c in HAT_MARKS]
    if hats:
        joined = "".join(cluster)
        pos = joined.index("ơ") if "ươ" in joined else hats[0]      # "người", "rượu", "đường": dấu trên ơ
    elif len(cluster) == 1:
        pos = 0
    elif len(cluster) == 3:
        pos = 1
    else:  # 2 nguyên âm: có phụ âm cuối ⇒ nguyên âm sau; không ⇒ nguyên âm đầu ("hóa", "múa")
        pos = 1 if e < len(base) else 0
    i = s + pos
    base = list(base)
    base[i] = TONE_TABLE[base[i]][tone]
    return base


def telex_word(word: str) -> str:
    """Đổi MỘT từ Telex không dấu sang tiếng Việt; từ không hợp lệ giữ nguyên."""
    if not word or not re.fullmatch(r"[A-Za-z]+", word):
        return word
    upper = [c.isupper() for c in word]
    base: list = []
    tone = 0
    raw_tail = []                       # phím dấu bị bấm 2 lần ⇒ ra chữ thường (vd. "ss" ⇒ "s")
    for ch in word.lower():
        has_vowel = any(c in VOWELS for c in base)
        if ch in TONES and has_vowel and not raw_tail:
            if tone == TONES[ch]:
                tone = 0
                raw_tail.append(ch)
            else:
                tone = TONES[ch]
            continue
        if ch == "z" and has_vowel:
            tone = 0
            continue
        if ch == "d" and base and base[-1] == "d":
            base[-1] = "đ"
            continue
        if ch in DOUBLE and base and ch in base:
            s, e = _vowel_span(base)
            j = max((i for i in range(len(base)) if base[i] == ch), default=-1)
            if s <= j < e or (j == len(base) - 1):
                base[j] = DOUBLE[ch]
                continue
        if ch == "w":
            s, e = _vowel_span(base)
            cluster = "".join(base[s:e]) if s >= 0 else ""
            if "uo" in cluster:
                k = s + cluster.index("uo")
                base[k], base[k + 1] = "ư", "ơ"
                continue
            for k in range(e - 1, s - 1, -1) if s >= 0 else []:
                if base[k] in "aou":
                    base[k] = {"a": "ă", "o": "ơ", "u": "ư"}[base[k]]
                    break
            else:
                base.append("ư")
            continue
        base.append(ch)
    out = _place_tone(base, tone) + raw_tail
    text = "".join(out)
    # giữ chữ hoa ở vị trí đầu như người gõ ("Ddi" ⇒ "Đi")
    return text[0].upper() + text[1:] if upper and upper[0] else text


# Từ TOÀN chữ không dấu (không dính chữ có dấu hai bên) — không đụng "tr" bên trong "trước" do bộ gõ Windows gõ sẵn.
WORD = r"(?<![^\W\d_])[A-Za-z]+(?![^\W\d_])"


def telex_text(text: str) -> str:
    """Đổi các từ Telex đã gõ xong (giữ nguyên từ cuối chưa có dấu cách nếu ``keep_last``)."""
    return re.sub(WORD, lambda m: telex_word(m.group(0)), text)


def convert_completed_words(text: str) -> str:
    """Dùng khi gõ: chỉ đổi các từ ĐÃ kết thúc (theo sau là khoảng trắng/dấu câu), từ đang gõ để nguyên."""
    m = re.search(r"(?<![^\W\d_])[A-Za-z]+$", text)
    head, tail = (text[: m.start()], m.group(0)) if m else (text, "")
    return telex_text(head) + tail
