"""Chuẩn bị chữ cho giọng đọc (không phụ thuộc ROS/model — test được).

* ``speech_text``: đổi số/đơn vị thành chữ tiếng Việt ("1.5 m" ⇒ "một phẩy năm mét", "45°" ⇒ "bốn mươi lăm độ") để mọi
  giọng (VieNeu/Piper) đọc đúng, không đọc "1.5" thành "mười lăm" hay bỏ ký hiệu.
* ``split_sentences``: tách câu để đọc câu đầu ngay trong khi tổng hợp câu sau (giảm thời gian chờ).
"""
from __future__ import annotations

import re

DIGITS = ("không", "một", "hai", "ba", "bốn", "năm", "sáu", "bảy", "tám", "chín")


def _below_thousand(n: int, full: bool) -> str:
    hundreds, rest = divmod(n, 100)
    tens, ones = divmod(rest, 10)
    words = []
    if hundreds or full:
        words += [DIGITS[hundreds], "trăm"]
    if tens > 1:
        words += [DIGITS[tens], "mươi"]
        if ones == 1:
            words.append("mốt")
        elif ones == 4:
            words.append("tư")
        elif ones == 5:
            words.append("lăm")
        elif ones:
            words.append(DIGITS[ones])
    elif tens == 1:
        words.append("mười")
        if ones == 5:
            words.append("lăm")
        elif ones:
            words.append(DIGITS[ones])
    elif ones:
        if hundreds or full:
            words.append("lẻ")
        words.append(DIGITS[ones])
    return " ".join(words)


def int_words(n: int) -> str:
    """Số nguyên ⇒ chữ (đủ cho câu trả lời robot: < 1 tỉ)."""
    n = int(n)
    if n < 0:
        return "âm " + int_words(-n)
    if n < 10:
        return DIGITS[n]
    parts = []
    for value, name in ((1_000_000, "triệu"), (1000, "nghìn")):
        if n >= value:
            head, n = divmod(n, value)
            parts.append(f"{int_words(head)} {name}")
            if n == 0:
                return " ".join(parts)
    parts.append(_below_thousand(n, full=bool(parts)))
    return " ".join(p for p in parts if p)


def number_words(token: str) -> str:
    """"1.5" / "1,5" ⇒ "một phẩy năm"; "0.20" ⇒ "không phẩy hai"; "30" ⇒ "ba mươi"."""
    token = token.replace(",", ".")
    if "." in token:
        whole, frac = token.split(".", 1)
        frac = frac.rstrip("0")
        head = int_words(int(whole or 0))
        if not frac:
            return head
        tail = int_words(int(frac)) if len(frac) <= 2 and not frac.startswith("0") else " ".join(DIGITS[int(d)] for d in frac)
        return f"{head} phẩy {tail}"
    return int_words(int(token))


UNITS = (  # thứ tự: dài trước ngắn
    (r"m/s", "mét trên giây"), (r"°/s", "độ trên giây"), (r"rad/s", "ra đi an trên giây"),
    (r"km", "ki lô mét"), (r"cm", "xen ti mét"), (r"mm", "mi li mét"), (r"m²", "mét vuông"), (r"m2", "mét vuông"),
    (r"m", "mét"), (r"°", "độ"), (r"%", "phần trăm"), (r"s", "giây"), (r"ms", "mi li giây"),
)
_UNIT_RE = "|".join(re.escape(u) if u != r"m/s" else r"m/s" for u, _ in sorted(UNITS, key=lambda x: -len(x[0])))
_NUM_UNIT = re.compile(rf"(?<![\w.,])(-?\d+(?:[.,]\d+)?)\s*({_UNIT_RE})?(?![\w/²])")
_UNIT_WORD = dict(UNITS)


def speech_text(text: str) -> str:
    """Câu hiển thị ⇒ câu để đọc: số + đơn vị thành chữ, bỏ ký hiệu khó đọc."""
    def repl(m: re.Match) -> str:
        num, unit = m.group(1), m.group(2)
        words = number_words(num.lstrip("-"))
        if num.startswith("-"):
            words = "âm " + words
        return f"{words} {_UNIT_WORD[unit]}" if unit else words

    out = _NUM_UNIT.sub(repl, str(text))
    out = out.replace("→", " sang ").replace("⇒", ", ").replace("·", ", ").replace("—", ", ").replace("–", ", ")
    out = re.sub(r"[*_#`“”\"]", "", out)
    out = re.sub(r"\s+", " ", out)
    out = re.sub(r"\s+([,.!?;])", r"\1", out)
    return re.sub(r"([,;])(?:\s*[,;])+", r"\1", out).strip()


def split_sentences(text: str, max_chars: int = 200, min_chars: int = 25) -> list[str]:
    """Tách theo . ! ? … ; câu quá ngắn gộp với câu sau, câu quá dài cắt ở dấu phẩy gần nhất."""
    raw = [s.strip() for s in re.split(r"(?<=[.!?…;])\s+", str(text).strip()) if s.strip()]
    merged: list[str] = []
    for s in raw:
        if merged and len(merged[-1]) < min_chars:
            merged[-1] = f"{merged[-1]} {s}"
        else:
            merged.append(s)
    out: list[str] = []
    for s in merged:
        while len(s) > max_chars:
            cut = s.rfind(",", 0, max_chars)
            cut = cut if cut > min_chars else s.rfind(" ", 0, max_chars)
            end = cut + 1 if cut > 0 else max_chars          # cắt sau dấu phẩy/dấu cách, không có thì cắt cứng
            out.append(s[:end].strip())
            s = s[end:].strip()
        if s:
            out.append(s)
    return out
