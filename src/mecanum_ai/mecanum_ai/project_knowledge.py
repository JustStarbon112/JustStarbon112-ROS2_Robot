"""Robot Mecanum biết dự án của chính mình (ADR-037) — chỉ ĐỌC tài liệu/mã nguồn, không ghi gì.

Mô hình nhỏ (bonsai-2, ngữ cảnh 4096 token) không nạp được cả repo ⇒ chỉ mục các đoạn tài liệu (README, AGENTS, docs/*.md theo tiêu
đề) + một dòng mô tả cho từng module Python, rồi mỗi câu hỏi chọn vài đoạn liên quan nhất bằng điểm từ khoá kiểu BM25 trên chữ
không dấu. Thuần Python, không thêm thư viện.
"""
from __future__ import annotations

import ast
import math
import re
import time
import unicodedata
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

DOC_FILES = ("README.md", "AGENTS.md", "docs/PROTOCOL.md", "docs/GOAL.md", "docs/STATUS.md", "docs/DECISIONS.md",
             "docs/PLAN_CAMERA_LIDAR_AI.md", "docs/CAMERA_DIAGNOSIS.md", "tools/TUNNEL.md")
STOP = set("va la cua cho cac nhung mot co khong duoc trong khi thi de nay do voi tu den tren duoi o ra vao bang the "
           "nao gi sao ban minh toi robot the a an the is of to in and or for with on at by from".split())


def fold(text: str) -> str:
    """Chữ thường, bỏ dấu tiếng Việt (đ ⇒ d)."""
    text = unicodedata.normalize("NFD", str(text).lower().replace("đ", "d"))
    return "".join(ch for ch in text if unicodedata.category(ch) != "Mn")


def tokens(text: str) -> list[str]:
    return [t for t in re.findall(r"[a-z0-9_]+(?:-[0-9]+)?", fold(text)) if len(t) > 1 and t not in STOP]


PROJECT_WORDS = set("""code module file adr linh kien pi raspberry esp32 stm32 lidar slamtec c1 imu icm camera q20 yolo yoloe nav2 slam amcl ekf madgwick costmap mppi octomap
depth firmware giao thuc protocol topic node launch ros ros2 dds tunnel gateway docker cai dat hieu chuan calibration pid pwm encoder
bonsai ollama whisper phowhisper piper vieneu dashboard rviz mit app.py run_robot changelog status test build colcon
motor mecanum odometry version""".split())


def is_project_question(query: str) -> bool:
    """Chỉ tra tài liệu khi câu hỏi nói về dự án/cấu tạo/phần mềm (lệnh di chuyển, chào hỏi ⇒ không tốn token)."""
    q = fold(query)
    if re.search(r"adr-?\d+", q):
        return True
    words = set(re.findall(r"[a-z0-9_.]+", q))
    joined = " ".join(re.findall(r"[a-z0-9_.]+", q))
    multi = {w for w in PROJECT_WORDS if " " in w}
    return bool(words & PROJECT_WORDS) or any(m in joined for m in multi) or any(
        f"{a} {b}" in joined for a, b in (("du", "an"), ("ma", "nguon"), ("phan", "mem"), ("phan", "cung"), ("cau", "tao"),
                                         ("kien", "truc"), ("cam", "bien"), ("dong", "co"), ("ban", "do"), ("hieu", "chuan"),
                                         ("cai", "dat"), ("giao", "thuc"), ("phien", "ban")))


@dataclass
class Chunk:
    source: str
    title: str
    text: str


def _split_markdown(source: str, text: str, size: int = 800) -> list[Chunk]:
    chunks: list[Chunk] = []
    title, buf = source, []

    def flush():
        body = "\n".join(buf).strip()
        while body:
            chunks.append(Chunk(source, title, body[:size]))
            body = body[size:].strip()

    for line in text.splitlines():
        if re.match(r"^#{1,3} ", line):
            flush()
            title, buf = line.lstrip("# ").strip(), []
        else:
            buf.append(line)
    flush()
    return chunks


def _module_line(path: Path) -> str:
    try:
        doc = ast.get_docstring(ast.parse(path.read_text(encoding="utf-8", errors="ignore"))) or ""
    except (SyntaxError, ValueError, OSError):
        doc = ""
    return doc.strip().splitlines()[0][:160] if doc.strip() else ""


class ProjectKnowledge:
    def __init__(self, root: Path, refresh_s: float = 600.0):
        self.root = Path(root)
        self.refresh_s = refresh_s
        self.built = 0.0
        self.chunks: list[Chunk] = []
        self.tf: list[Counter] = []
        self.df: Counter = Counter()
        self.avg_len = 1.0

    def build(self) -> None:
        chunks: list[Chunk] = []
        for rel in DOC_FILES:
            path = self.root / rel
            if path.is_file():
                chunks += _split_markdown(rel, path.read_text(encoding="utf-8", errors="ignore"))
        modules = []
        for pkg in sorted((self.root / "src").glob("*/*/")):
            if not (pkg / "__init__.py").is_file():
                continue
            for py in sorted(pkg.glob("*.py")):
                line = _module_line(py)
                if line and py.name != "__init__.py":
                    modules.append(f"{py.relative_to(self.root)}: {line}")
        for i in range(0, len(modules), 12):
            chunks.append(Chunk("src", "Các module mã nguồn", "\n".join(modules[i:i + 12])))
        self.chunks = chunks
        self.tf = [Counter(tokens(c.title + " " + c.text)) for c in chunks]
        self.df = Counter(t for tf in self.tf for t in tf)
        self.avg_len = max(1.0, sum(sum(tf.values()) for tf in self.tf) / max(1, len(self.tf)))
        self.built = time.monotonic()

    def search(self, query: str, k: int = 2, max_chars: int = 1500, min_score: float = 1.0) -> list[Chunk]:
        if not self.chunks or time.monotonic() - self.built > self.refresh_s:
            self.build()
        q = set(tokens(query))
        if not q:
            return []
        n = len(self.chunks)
        scored = []
        for chunk, tf in zip(self.chunks, self.tf):
            length = sum(tf.values())
            s = 0.0
            for t in q:
                if t in tf:
                    idf = math.log(1 + (n - self.df[t] + 0.5) / (self.df[t] + 0.5))
                    s += idf * tf[t] * 2.2 / (tf[t] + 1.2 * (0.25 + 0.75 * length / self.avg_len))
            if s >= min_score:
                scored.append((s, chunk))
        scored.sort(key=lambda x: -x[0])
        out, used = [], 0
        for _s, chunk in scored[:k]:
            if used + len(chunk.text) > max_chars:
                chunk = Chunk(chunk.source, chunk.title, chunk.text[:max(0, max_chars - used)])
            if chunk.text:
                out.append(chunk)
                used += len(chunk.text)
        return out

    def context(self, query: str) -> str:
        if not is_project_question(query):
            return ""
        hits = self.search(query)
        if not hits:
            return ""
        parts = []
        for c in hits:
            body = re.sub(r"\s+", " ", c.text)
            parts.append(f"[{c.source} — {c.title}] {body}")
        return "Tài liệu dự án liên quan (dự án của chính bạn): " + " || ".join(parts)
