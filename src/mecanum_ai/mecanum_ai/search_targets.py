"""Chuẩn hóa tên đồ vật người dùng nói ⇒ nhãn YOLO đang dùng (ADR-136).

Không hard-code riêng quả bóng: mọi target đều đi qua bảng alias này. Nếu model
hiện tại không có lớp tương ứng thì trả None để AI báo "chưa hỗ trợ", không bịa.
"""
from __future__ import annotations

import re
import unicodedata

from . import scene_geometry as sg

# Từ đệm trong câu tìm kiếm; bỏ để "tìm quả bóng màu xanh" ⇒ "bong mau xanh".
_STOP = {
    "tim", "kiem", "timkiem", "giup", "minh", "giupminh", "trong", "phong",
    "cai", "chiec", "qua", "trai", "con", "mot", "hay", "di", "robot", "oi",
    "toi", "cua", "co", "the", "nao", "voi", "nhe", "a", "la",
}

# Alias bổ sung ngoài VI/CLASS_NAMES. Key đã bỏ dấu, value là nhãn model.
_EXTRA = {
    "bong": "sports_ball", "bong da": "sports_ball", "bong ro": "sports_ball",
    "chai nuoc": "bottle", "chai": "bottle", "dien thoai": "cell_phone",
    "dien thoai di dong": "cell_phone", "balo": "backpack", "ba lo": "backpack",
    "quyen sach": "book", "cuon sach": "book", "sach": "book",
    "ly": "cup", "coc": "cup", "ghe": "chair", "cai ghe": "chair",
    "ban": "dining_table", "cai ban": "dining_table",
    "nguoi": "person", "meo": "cat", "cho": "dog", "ga": "dog",
    "binh hoa": "vase", "lo hoa": "vase", "guong": "mirror",
}


def _fold(text: str) -> str:
    t = unicodedata.normalize("NFD", str(text or "").lower().replace("đ", "d"))
    t = "".join(c for c in t if unicodedata.category(c) != "Mn")
    return " ".join(re.sub(r"[^a-z0-9 ]", " ", t).split())


def _tokens(text: str) -> list[str]:
    return [t for t in _fold(text).split() if t not in _STOP]


def _alias_table() -> dict[str, str]:
    out: dict[str, str] = {}
    for label in getattr(sg, "CLASS_NAMES", ()):
        key = _fold(label)
        if key:
            out[key] = label
        vi = sg.VI.get(label)
        if vi:
            k = _fold(vi)
            if k:
                out.setdefault(k, label)
    for alias, label in _EXTRA.items():
        out[alias] = label
    return out


def resolve_target(text: str) -> tuple[str, str] | None:
    """Trả (label_model, tên_tiếng_việt) hoặc None nếu model không có lớp đó."""
    q = " ".join(_tokens(text))
    if not q:
        return None
    aliases = _alias_table()
    # Khớp dài trước: "chai nuoc" trước "chai"; "dien thoai" trước "dien".
    for alias in sorted(aliases, key=len, reverse=True):
        if not alias:
            continue
        if q == alias or f" {alias} " in f" {q} ":
            label = aliases[alias]
            if label not in getattr(sg, "CLASS_NAMES", ()):
                return None
            return label, sg.VI.get(label, label)
    return None


def supported_targets(limit: int = 40) -> list[str]:
    """Tên thân thiện để báo khi target không có trong model hiện tại."""
    out: list[str] = []
    seen: set[str] = set()
    for label in getattr(sg, "CLASS_NAMES", ()):
        name = sg.VI.get(label, label)
        key = _fold(name)
        if key and key not in seen:
            seen.add(key)
            out.append(name)
    return out[:max(1, int(limit))]
