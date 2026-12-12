"""Mô hình hình học ảo (vùng cấm / vùng chi phí) + xuất nhập WKT cho Nav2.

Định dạng form tương thích ``nav2_virtual_layer`` (ADR-051/060):

* ``CIRCLE(x y r) [COST:254] [ID:1]``
* ``LINESTRING(x1 y1, x2 y2) [COST:200] [THICKNESS:0.08] [ID:2]``
* ``POLYGON((), x1 y1, x2 y2, x3 y3) [COST:254] [ID:3]``  (đóng, tô đầy)
* ``POLYGON(x1 y1, x2 y2, x3 y3, x1 y1) [COST:254] [THICKNESS:0.05]``
  (mở, chỉ vẽ đường viền)

Quy tắc xuất (Runtime Compatibility):

* Plugin C++ đọc ``[THICKNESS:...]`` của cả LINESTRING và POLYGON mở. Với
  polygon mở, plugin chỉ vẽ các đoạn liên tiếp nên ``form()`` lặp điểm đầu ở
  cuối để đường viền đủ cạnh cuối; đây không phải polygon tô đầy.
* Một polyline logic nhiều điểm được tách thành nhiều ``LINESTRING`` 2 điểm
  khi ghi vào ``forms:``; đối tượng gốc vẫn nằm trọn trong khối ``shapes:``
  để editor hiểu đúng.
* Form mở cũ vẫn được đọc và chuyển thành ``line``/outline để không mất dữ
  liệu người dùng.
* ``COST:254`` là lethal/seed inflation; ``200/128/50`` là chi phí mềm,
  không được đánh đồng.

Toạ độ tính bằng **mét trong frame map**, không phải pixel. ``THICKNESS`` là
**bán kính** (nửa bề rộng) — giữ đúng ngữ nghĩa của plugin gốc; UI phải ghi rõ.
"""

from __future__ import annotations

import copy
import math
import re
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any, Iterable, Sequence

import yaml

DEFAULT_COST = 254
DEFAULT_THICKNESS_M = 0.05  # Phase 2: thống nhất Python/C++, WKT thiếu tag = 0.05 m
MAX_COST = 254
MIN_COST = 1
GEOM_EPS_M = 1e-4
GEOM_AREA_EPS_M2 = 1e-4


@dataclass(frozen=True)
class ValidationIssue:
    """Một lỗi/cảnh báo validation hình học."""

    code: str
    message: str
    severity: str = "error"  # error | warning
    vertex_indices: tuple[int, ...] = ()
    edge_indices: tuple[int, ...] = ()
_TAG_RE = re.compile(r"\[\s*([A-Z_]+)\s*:\s*([^\]]+)\]")


class VirtualGeometryError(ValueError):
    """Dữ liệu hình học ảo không hợp lệ."""


def _fmt(value: float) -> str:
    text = f"{float(value):.4f}".rstrip("0").rstrip(".")
    return "0" if text in ("", "-0") else text


def _point(value: Sequence[float]) -> tuple[float, float]:
    if len(value) != 2:
        raise VirtualGeometryError("Mỗi điểm phải có đúng 2 toạ độ (x, y)")
    x, y = float(value[0]), float(value[1])
    if not (math.isfinite(x) and math.isfinite(y)):
        raise VirtualGeometryError("Toạ độ hình học ảo phải là số hữu hạn")
    if abs(x) > 10000 or abs(y) > 10000:
        raise VirtualGeometryError("Toạ độ hình học ảo nằm ngoài phạm vi hợp lý")
    return x, y


def _points(values: Iterable[Sequence[float]]) -> tuple[tuple[float, float], ...]:
    result = tuple(_point(value) for value in values)
    if not result:
        raise VirtualGeometryError("Hình học ảo cần ít nhất một điểm")
    return result


def _orient(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _point_close(a: tuple[float, float], b: tuple[float, float], eps: float = GEOM_EPS_M) -> bool:
    return abs(a[0] - b[0]) <= eps and abs(a[1] - b[1]) <= eps


def _edge_length(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _polygon_signed_area(points: Sequence[tuple[float, float]]) -> float:
    total = 0.0
    for (x1, y1), (x2, y2) in zip(points, points[1:] + points[:1]):
        total += x1 * y2 - x2 * y1
    return total / 2.0


def _on_segment(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float], eps: float = GEOM_EPS_M) -> bool:
    """b nằm trên đoạn a-c (collinear đã kiểm tra bên ngoài)."""
    return (min(a[0], c[0]) - eps <= b[0] <= max(a[0], c[0]) + eps and
            min(a[1], c[1]) - eps <= b[1] <= max(a[1], c[1]) + eps)


def _segments_intersect(a: tuple[float, float], b: tuple[float, float],
                        c: tuple[float, float], d: tuple[float, float],
                        eps: float = GEOM_EPS_M) -> bool:
    """Giao nhau thực sự hoặc chồng lấn/tiếp xúc collinear."""
    o1 = _orient(a, b, c)
    o2 = _orient(a, b, d)
    o3 = _orient(c, d, a)
    o4 = _orient(c, d, b)
    if abs(o1) <= eps and _on_segment(a, c, b, eps):
        return True
    if abs(o2) <= eps and _on_segment(a, d, b, eps):
        return True
    if abs(o3) <= eps and _on_segment(c, a, d, eps):
        return True
    if abs(o4) <= eps and _on_segment(c, b, d, eps):
        return True
    return ((o1 > eps and o2 < -eps) or (o1 < -eps and o2 > eps)) and \
           ((o3 > eps and o4 < -eps) or (o3 < -eps and o4 > eps))


def _segments_cross(a: tuple[float, float], b: tuple[float, float],
                    c: tuple[float, float], d: tuple[float, float]) -> bool:
    """Tương thích cũ: giao cắt thật (không tính kề nhau)."""
    o1, o2, o3, o4 = _orient(a, b, c), _orient(a, b, d), _orient(c, d, a), _orient(c, d, b)
    return ((o1 > 0 and o2 < 0) or (o1 < 0 and o2 > 0)) and \
           ((o3 > 0 and o4 < 0) or (o3 < 0 and o4 > 0))


def validate_geometry(shape: "VirtualShape", *, bounds: Sequence[float] | None = None) -> list[ValidationIssue]:
    """Trả về danh sách issue. Không tự sửa geometry."""
    issues: list[ValidationIssue] = []
    pts = tuple((float(x), float(y)) for x, y in shape.points)
    sid = int(getattr(shape, "id", 0) or 0)

    # Toạ độ hữu hạn/phạm vi đã được __post_init__ kiểm; vẫn kiểm tra phòng thủ.
    for idx, (x, y) in enumerate(pts):
        if not (math.isfinite(x) and math.isfinite(y)):
            issues.append(ValidationIssue("NON_FINITE", f"Hình ID {sid} có toạ độ không hữu hạn tại đỉnh {idx + 1}.", vertex_indices=(idx,)))

    # Đỉnh trùng
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            if _point_close(pts[i], pts[j]):
                issues.append(ValidationIssue("DUPLICATE_POINT", f"Hình ID {sid} có đỉnh trùng/gần trùng {i + 1} và {j + 1}.", vertex_indices=(i, j)))

    # Cạnh độ dài 0/gần 0
    if shape.kind in ("line", "polygon"):
        ring = pts + (pts[:1] if shape.kind == "polygon" and shape.closed else ())
        edges = list(zip(ring, ring[1:]))
        for i, (a, b) in enumerate(edges):
            if _edge_length(a, b) <= GEOM_EPS_M:
                issues.append(ValidationIssue("ZERO_LENGTH_EDGE", f"Hình ID {sid} có cạnh {i + 1} dài gần 0.", edge_indices=(i,)))

    if shape.kind == "polygon":
        if shape.closed and len(pts) < 3:
            issues.append(ValidationIssue("TOO_FEW_POINTS", f"Polygon ID {sid} cần ít nhất 3 đỉnh."))
        if shape.closed and len(pts) >= 3:
            area = abs(_polygon_signed_area(pts))
            if area <= GEOM_AREA_EPS_M2:
                issues.append(ValidationIssue("NEAR_ZERO_AREA", f"Polygon ID {sid} có diện tích gần 0 ({area:.8f} m²)."))
            # Self-intersection / overlap
            edges = list(zip(pts, pts[1:] + pts[:1]))
            n = len(edges)
            for i, (a, b) in enumerate(edges):
                for j, (c, d) in enumerate(edges[i + 1:], start=i + 1):
                    if j == i or j == i + 1 or (i == 0 and j == n - 1):
                        continue
                    if _segments_intersect(a, b, c, d):
                        issues.append(ValidationIssue("SELF_INTERSECTION", f"Polygon ID {sid} tự giao cắt/chồng cạnh tại cạnh {i + 1}/{j + 1}.", edge_indices=(i, j)))
            # Kiểm tra polygon có thể đóng hợp lệ (điểm đầu/cuối trùng đã bị DUPLICATE_POINT; thêm kiểm tra điểm cuối giống đầu)
            if _point_close(pts[0], pts[-1]) and len(pts) > 1:
                issues.append(ValidationIssue("UNCLOSABLE", f"Polygon ID {sid} có điểm đầu/cuối trùng nhau; hãy dùng đỉnh riêng.", vertex_indices=(0, len(pts) - 1)))

    if shape.kind == "circle" and getattr(shape, "radius_m", 0.0) <= 0:
        issues.append(ValidationIssue("INVALID_RADIUS", f"Circle ID {sid} có bán kính không hợp lệ."))

    if bounds is not None:
        min_x, min_y, max_x, max_y = bounds
        for x, y in pts:
            if x < min_x or x > max_x or y < min_y or y > max_y:
                issues.append(ValidationIssue("OUT_OF_BOUNDS", f"Hình ID {sid} có điểm ngoài phạm vi map ({x:.2f}, {y:.2f}).", severity="warning"))
                break

    if not shape.enabled:
        issues.append(ValidationIssue("DISABLED", f"Hình ID {sid} đang TẮT — sẽ không gửi cho Nav2.", severity="warning"))
    if shape.cost == 254:
        scope = "vùng kín" if getattr(shape, "closed", True) else "đường viền"
        issues.append(ValidationIssue(
            "LETHAL_COST",
            f"Hình ID {sid} ({scope}) dùng COST:254 (lethal) — inflate 0.34 m quanh {scope} này.",
            severity="warning",
        ))

    # De-duplicate identical messages
    seen = set()
    unique: list[ValidationIssue] = []
    for issue in issues:
        key = (issue.code, issue.message, issue.vertex_indices, issue.edge_indices, issue.severity)
        if key not in seen:
            seen.add(key)
            unique.append(issue)
    return unique


def validate_shape(shape: "VirtualShape", *, bounds: Sequence[float] | None = None) -> list[str]:
    """Tương thích cũ: trả về warnings; raise nếu có lỗi hình học."""
    issues = validate_geometry(shape, bounds=bounds)
    errors = [i for i in issues if i.severity == "error"]
    if errors:
        raise VirtualGeometryError(errors[0].message)
    return [i.message for i in issues if i.severity == "warning"]


@dataclass
class VirtualShape:
    """Một hình học ảo đã kiểm tra hợp lệ."""

    kind: str
    points: tuple[tuple[float, float], ...]
    cost: int = DEFAULT_COST
    id: int = 0
    thickness_m: float = 0.0
    radius_m: float = 0.0
    closed: bool = True
    duration_s: float | None = None
    visible: bool = True
    enabled: bool = True
    name: str = ""
    source: str = "user"
    group_id: str = ""

    def __post_init__(self) -> None:
        self.kind = str(self.kind).strip().lower()
        if self.kind not in ("circle", "line", "polygon"):
            raise VirtualGeometryError(f"Loại hình học không hỗ trợ: {self.kind}")
        self.points = _points(self.points)
        self.cost = int(self.cost)
        if not (MIN_COST <= self.cost <= MAX_COST):
            raise VirtualGeometryError(f"Cost phải trong {MIN_COST}..{MAX_COST}; nhận {self.cost}")
        if self.kind == "circle":
            if len(self.points) != 1:
                raise VirtualGeometryError("Circle cần đúng 1 tâm")
            self.radius_m = float(self.radius_m)
            if not (0.01 <= self.radius_m <= 100.0):
                raise VirtualGeometryError("Bán kính circle phải trong 0.01..100 m")
            self.thickness_m = 0.0
        elif self.kind == "line":
            if len(self.points) < 2:
                raise VirtualGeometryError("Line cần ít nhất 2 điểm")
            self.thickness_m = float(self.thickness_m or DEFAULT_THICKNESS_M)
            if not (0.005 <= self.thickness_m <= 10.0):
                raise VirtualGeometryError("Bán kính dày của line phải trong 0.005..10 m")
            self.radius_m = 0.0
        else:
            if len(self.points) < 3:
                raise VirtualGeometryError("Polygon cần ít nhất 3 điểm")
            self.radius_m = 0.0
            if self.closed:
                self.thickness_m = 0.0
            else:
                self.thickness_m = float(self.thickness_m or DEFAULT_THICKNESS_M)
                if not (0.005 <= self.thickness_m <= 10.0):
                    raise VirtualGeometryError("Bán kính dày của polygon mở phải trong 0.005..10 m")
        if self.id < 0:
            raise VirtualGeometryError("ID phải >= 0")
        if self.duration_s is not None:
            self.duration_s = float(self.duration_s)
            if not (self.duration_s > 0):
                raise VirtualGeometryError("DURATION phải > 0 giây")
        self.visible = bool(self.visible)
        self.enabled = bool(self.enabled)
        self.name = str(self.name)
        self.source = str(self.source)
        self.group_id = str(self.group_id)

    @property
    def area_m2(self) -> float:
        if self.kind == "circle":
            return math.pi * self.radius_m ** 2
        if self.kind == "polygon" and self.closed:
            total = 0.0
            for (x1, y1), (x2, y2) in zip(self.points, self.points[1:] + self.points[:1]):
                total += x1 * y2 - x2 * y1
            return abs(total) / 2.0
        return 0.0

    def form(self) -> str:
        """Chuỗi WKT logic (một shape = một form). Dùng cho editor/preview."""
        if self.kind == "circle":
            x, y = self.points[0]
            base = f"CIRCLE({_fmt(x)} {_fmt(y)} {_fmt(self.radius_m)})"
        elif self.kind == "line":
            body = ", ".join(f"{_fmt(x)} {_fmt(y)}" for x, y in self.points)
            base = f"LINESTRING({body})"
        else:
            points = list(self.points)
            if not self.closed and points and not _point_close(points[0], points[-1]):
                # Plugin C++ chỉ vẽ các đoạn liên tiếp của open polygon, không tự
                # nối điểm cuối về điểm đầu. Lặp điểm đầu để polygon mở vẫn có
                # đủ cạnh cuối (outline kín) mà không dùng cú pháp filled.
                points.append(points[0])
            body = ", ".join(f"{_fmt(x)} {_fmt(y)}" for x, y in points)
            if self.closed:
                base = f"POLYGON((), {body})"   # cú pháp nav2-virtual-layer: "()" đầu = đa giác kín
            else:
                base = f"POLYGON({body})"
        tags = [f"COST:{self.cost}", f"ID:{self.id}"]
        if self.kind == "line" or (self.kind == "polygon" and not self.closed):
            tags.append(f"THICKNESS:{_fmt(self.thickness_m)}")
        if self.duration_s is not None:
            tags.append(f"DURATION:{_fmt(self.duration_s)}")
        return " ".join([base] + [f"[{tag}]" for tag in tags])

    def segments(self) -> list[tuple[tuple[float, float], ...]]:
        """Điểm để ghi ra plugin: LINESTRING chỉ được 2 điểm; các kind khác giữ nguyên."""
        if self.kind == "line" and len(self.points) > 2:
            return [(a, b) for a, b in zip(self.points, self.points[1:])]
        return [tuple(self.points)]

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "kind": self.kind,
            "points": [[x, y] for x, y in self.points],
            "cost": self.cost,
            "thickness_m": self.thickness_m,
            "radius_m": self.radius_m,
            "closed": self.closed,
            "duration_s": self.duration_s,
            "visible": self.visible,
            "enabled": self.enabled,
            "name": self.name,
            "source": self.source,
            "group_id": self.group_id,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "VirtualShape":
        return cls(
            kind=data["kind"],
            points=[tuple(p) for p in data["points"]],
            cost=data.get("cost", DEFAULT_COST),
            id=data.get("id", 0),
            thickness_m=data.get("thickness_m", 0.0),
            radius_m=data.get("radius_m", 0.0),
            closed=data.get("closed", True),
            duration_s=data.get("duration_s"),
            visible=data.get("visible", True),
            enabled=data.get("enabled", True),
            name=data.get("name", ""),
            source=data.get("source", "user"),
            group_id=data.get("group_id", ""),
        )

    @classmethod
    def parse_form(cls, text: str, *, default_id: int = 0) -> "VirtualShape":
        raw = str(text).strip()
        if not raw or raw.startswith("#"):
            raise VirtualGeometryError("Form rỗng")
        tags: dict[str, str] = {}
        for key, value in _TAG_RE.findall(raw):
            tags[key.upper()] = value.strip()
        body = _TAG_RE.sub("", raw).strip()
        body = re.sub(r"\s+", " ", body)
        match = re.match(r"^(CIRCLE|LINESTRING|POLYGON)\s*\((.*)\)\s*$", body, re.IGNORECASE)
        if not match:
            raise VirtualGeometryError(f"Không hiểu form: {raw}")
        kind = match.group(1).upper()
        content = match.group(2).strip()
        cost = int(float(tags.get("COST", DEFAULT_COST)))
        shape_id = int(float(tags.get("ID", default_id)))
        duration = float(tags["DURATION"]) if "DURATION" in tags else None
        thickness = float(tags.get("THICKNESS", DEFAULT_THICKNESS_M))
        if kind == "CIRCLE":
            values = [float(v) for v in content.replace(",", " ").split()]
            if len(values) != 3:
                raise VirtualGeometryError("CIRCLE cần x y r")
            return cls("circle", [(values[0], values[1])], cost=cost, id=shape_id,
                       radius_m=values[2], duration_s=duration)
        if kind == "LINESTRING":
            points = []
            for part in content.split(","):
                values = [float(v) for v in part.split()]
                if len(values) != 2:
                    raise VirtualGeometryError("Mỗi điểm LINESTRING cần x y")
                points.append((values[0], values[1]))
            return cls("line", points, cost=cost, id=shape_id, thickness_m=thickness,
                       duration_s=duration)
        closed = content.startswith("(")
        if not closed:
            # POLYGON(x y, ...) là polygon mở/outline. Plugin C++ cũ bỏ THICKNESS;
            # Phase 2 đã sửa plugin đọc THICKNESS, nên giữ là polygon outline.
            legacy_points = []
            for part in content.split(","):
                values = [float(v) for v in part.split()]
                if len(values) != 2:
                    raise VirtualGeometryError("Mỗi đỉnh POLYGON cần x y")
                legacy_points.append((values[0], values[1]))
            # Form outline do editor xuất lặp điểm đầu ở cuối để plugin vẽ đủ
            # cạnh; khi đọc lại thì bỏ điểm lặp để editor không có handle trùng.
            if len(legacy_points) > 1 and _point_close(legacy_points[0], legacy_points[-1]):
                legacy_points = legacy_points[:-1]
            return cls("polygon", legacy_points, cost=cost, id=shape_id, closed=False,
                       thickness_m=thickness, duration_s=duration,
                       source="legacy_open_polygon")
        if closed and re.match(r"^\(\s*\)\s*,", content):
            # cú pháp gốc nav2-virtual-layer: POLYGON((), x1 y1, x2 y2, ...)
            content = re.sub(r"^\(\s*\)\s*,", "", content).strip()
        elif closed:
            if not content.endswith(")"):
                raise VirtualGeometryError("Polygon đóng thiếu dấu ngoặc")
            content = content[1:-1].strip()
        points = []
        for part in content.split(","):
            values = [float(v) for v in part.split()]
            if len(values) != 2:
                raise VirtualGeometryError("Mỗi đỉnh POLYGON cần x y")
            points.append((values[0], values[1]))
        return cls("polygon", points, cost=cost, id=shape_id, closed=closed,
                   thickness_m=thickness, duration_s=duration)


_Point = tuple[float, float]
_Rect = tuple[float, float, float, float]  # min_x, min_y, max_x, max_y


def observed_map_rect(
    classes: Any, resolution: float, origin: Sequence[float] = (0.0, 0.0, 0.0)
) -> _Rect | None:
    """Hình chữ nhật world của vùng đã quan sát (FREE ∪ OCCUPIED) (ADR-082).

    `classes` là mảng 2D với class 0/1/2; hàng 0 là phía Bắc (y lớn), khớp
    quy ước PGM/occupancy. Trả `None` nếu map trắng — khi đó không cắt gì.
    """
    import numpy as np

    grid = np.asarray(classes)
    if grid.ndim != 2:
        raise ValueError("classes phải là ảnh 2 chiều")
    rows, cols = np.nonzero(grid != 1)
    if rows.size == 0:
        return None
    res = float(resolution)
    height = grid.shape[0]
    ox, oy = float(origin[0]), float(origin[1])
    min_col, max_col = int(cols.min()), int(cols.max())
    min_row, max_row = int(rows.min()), int(rows.max())
    return (
        ox + min_col * res,
        oy + (height - (max_row + 1)) * res,
        ox + (max_col + 1) * res,
        oy + (height - min_row) * res,
    )


def _clip_segment(p0: _Point, p1: _Point, rect: _Rect) -> tuple[_Point, _Point] | None:
    """Liang-Barsky — cắt đoạn thẳng theo hình chữ nhật."""
    min_x, min_y, max_x, max_y = rect
    x0, y0 = p0
    x1, y1 = p1
    dx, dy = x1 - x0, y1 - y0
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x0 - min_x), (dx, max_x - x0),
                 (-dy, y0 - min_y), (dy, max_y - y0)):
        if abs(p) < 1e-12:
            if q < 0.0:
                return None
            continue
        r = q / p
        if p < 0.0:
            t0 = max(t0, r)
        else:
            t1 = min(t1, r)
        if t0 > t1:
            return None
    if t1 - t0 < 1e-9:
        return None
    return ((x0 + t0 * dx, y0 + t0 * dy), (x0 + t1 * dx, y0 + t1 * dy))


def _clip_polygon(points: Sequence[_Point], rect: _Rect) -> list[_Point]:
    """Sutherland-Hodgman — cắt polygon đóng theo hình chữ nhật."""
    min_x, min_y, max_x, max_y = rect
    edges = (
        (lambda p: p[0] >= min_x - 1e-12,
         lambda a, b: (min_x, a[1] + (b[1] - a[1]) * (min_x - a[0]) / (b[0] - a[0]))),
        (lambda p: p[0] <= max_x + 1e-12,
         lambda a, b: (max_x, a[1] + (b[1] - a[1]) * (max_x - a[0]) / (b[0] - a[0]))),
        (lambda p: p[1] >= min_y - 1e-12,
         lambda a, b: (a[0] + (b[0] - a[0]) * (min_y - a[1]) / (b[1] - a[1]), min_y)),
        (lambda p: p[1] <= max_y + 1e-12,
         lambda a, b: (a[0] + (b[0] - a[0]) * (max_y - a[1]) / (b[1] - a[1]), max_y)),
    )
    output = [tuple(p) for p in points]
    for inside, intersect in edges:
        if not output:
            break
        input_list = output
        output = []
        previous = input_list[-1]
        previous_inside = inside(previous)
        for current in input_list:
            current_inside = inside(current)
            if current_inside:
                if not previous_inside:
                    output.append(intersect(previous, current))
                output.append(current)
            elif previous_inside:
                output.append(intersect(previous, current))
            previous, previous_inside = current, current_inside
    return output


def _copy_clipped_shape(shape: VirtualShape, kind: str, points: Sequence[_Point],
                        **overrides: Any) -> VirtualShape:
    return VirtualShape(
        kind=kind,
        points=tuple(tuple(p) for p in points),
        cost=shape.cost,
        id=0,  # store sẽ cấp ID mới
        thickness_m=float(overrides.get("thickness_m", shape.thickness_m)),
        radius_m=float(overrides.get("radius_m", shape.radius_m)),
        closed=bool(overrides.get("closed", shape.closed)),
        duration_s=shape.duration_s,
        visible=shape.visible,
        enabled=shape.enabled,
        name=shape.name,
        source=shape.source,
        group_id=shape.group_id,
    )


def clip_virtual_shapes_to_observed(
    shapes: Iterable[VirtualShape],
    classes: Any,
    resolution: float,
    origin: Sequence[float] = (0.0, 0.0, 0.0),
) -> tuple[list[VirtualShape], dict[str, Any]]:
    """Xoá/cắt hình học ảo nằm ngoài vùng map đã quan sát (ADR-082).

    - ngoài hoàn toàn → bỏ;
    - cắt ranh giới → giữ phần trong (circle chuyển thành polygon 32 cạnh);
    - polyline mở bị cắt → tách thành các `line` 2 điểm (đúng Runtime Compatibility).
    Không đụng file, không đụng costmap runtime — chỉ trả danh sách shape mới.
    """
    rect = observed_map_rect(classes, resolution, origin)
    report: dict[str, Any] = {
        "rect": list(rect) if rect else None,
        "removed": 0,
        "clipped": 0,
        "unchanged": 0,
        "total": 0,
    }
    shapes = list(shapes)
    report["total"] = len(shapes)
    if rect is None:
        report["unchanged"] = len(shapes)
        return shapes, report

    kept: list[VirtualShape] = []
    for shape in shapes:
        original = tuple(shape.points)
        if shape.kind == "circle":
            cx, cy = original[0]
            radius = float(shape.radius_m)
            min_x, min_y, max_x, max_y = rect
            nearest_x = min(max(cx, min_x), max_x)
            nearest_y = min(max(cy, min_y), max_y)
            if math.hypot(cx - nearest_x, cy - nearest_y) > radius:
                report["removed"] += 1
                continue
            if (cx - radius >= min_x and cx + radius <= max_x
                    and cy - radius >= min_y and cy + radius <= max_y):
                kept.append(shape)
                report["unchanged"] += 1
                continue
            ring = [(cx + radius * math.cos(2 * math.pi * i / 32.0),
                     cy + radius * math.sin(2 * math.pi * i / 32.0))
                    for i in range(32)]
            clipped = _clip_polygon(ring, rect)
            if len(clipped) < 3 or abs(_polygon_signed_area(clipped)) < GEOM_AREA_EPS_M2:
                report["removed"] += 1
                continue
            kept.append(_copy_clipped_shape(shape, "polygon", clipped,
                                            thickness_m=0.0, radius_m=0.0, closed=True))
            report["clipped"] += 1
            continue

        if shape.kind == "line":
            segment = _clip_segment(original[0], original[-1], rect)
            if segment is None:
                report["removed"] += 1
                continue
            if segment != original:
                kept.append(_copy_clipped_shape(shape, "line", segment, closed=False))
                report["clipped"] += 1
            else:
                kept.append(shape)
                report["unchanged"] += 1
            continue

        if shape.closed:
            clipped = _clip_polygon(original, rect)
            if len(clipped) < 3 or abs(_polygon_signed_area(clipped)) < GEOM_AREA_EPS_M2:
                report["removed"] += 1
                continue
            if len(clipped) != len(original) or any(a != b for a, b in zip(clipped, original)):
                kept.append(_copy_clipped_shape(shape, "polygon", clipped,
                                                thickness_m=0.0, radius_m=0.0, closed=True))
                report["clipped"] += 1
            else:
                kept.append(shape)
                report["unchanged"] += 1
            continue

        segments: list[_Point] = []
        for a, b in zip(original, original[1:]):
            segment = _clip_segment(a, b, rect)
            if segment is not None:
                segments.extend(segment)
        if len(segments) < 2:
            report["removed"] += 1
            continue
        for a, b in zip(segments[::2], segments[1::2]):
            kept.append(_copy_clipped_shape(shape, "line", (a, b), closed=False))
        report["clipped" if len(segments) != len(original) else "unchanged"] += 1
    return kept, report


class VirtualGeometryStore:
    """Danh sách hình học ảo có undo/redo, ID duy nhất và xuất/nhập YAML."""

    def __init__(self, shapes: Iterable[VirtualShape] | None = None, *, strict: bool = False):
        self._shapes: list[VirtualShape] = []
        self._undo: list[list[VirtualShape]] = []
        self._redo: list[list[VirtualShape]] = []
        if shapes:
            for shape in shapes:
                self._shapes.append(shape if isinstance(shape, VirtualShape) else VirtualShape.from_dict(shape))
            self._renumber_missing()
            self._assert_unique_ids()
            if strict:
                errors = self.validation_errors()
                if errors:
                    raise VirtualGeometryError(errors[0].message)

    # -- đọc -----------------------------------------------------------------
    @property
    def shapes(self) -> list[VirtualShape]:
        return list(self._shapes)

    def get(self, shape_id: int) -> VirtualShape | None:
        return next((s for s in self._shapes if s.id == shape_id), None)

    def visible_shapes(self) -> list[VirtualShape]:
        return [s for s in self._shapes if s.visible]

    def active_shapes(self) -> list[VirtualShape]:
        """Shape được áp dụng (enabled). ``visible`` chỉ điều khiển highlight UI."""
        return [s for s in self._shapes if s.enabled]

    def __len__(self) -> int:
        return len(self._shapes)

    def validate_all(self, *, bounds: Sequence[float] | None = None) -> list[ValidationIssue]:
        issues: list[ValidationIssue] = []
        for shape in self._shapes:
            issues.extend(validate_geometry(shape, bounds=bounds))
        return issues

    def validation_errors(self, *, bounds: Sequence[float] | None = None) -> list[ValidationIssue]:
        return [i for i in self.validate_all(bounds=bounds) if i.severity == "error"]

    def _next_id(self) -> int:
        return max((s.id for s in self._shapes), default=0) + 1

    def _renumber_missing(self) -> None:
        next_id = max((s.id for s in self._shapes), default=0) + 1
        for shape in self._shapes:
            if shape.id <= 0:
                shape.id = next_id
                next_id += 1

    def _assert_unique_ids(self) -> None:
        ids = [s.id for s in self._shapes]
        if len(ids) != len(set(ids)):
            raise VirtualGeometryError(f"ID hình học ảo bị trùng: {ids}")

    # -- ghi -----------------------------------------------------------------
    def _snapshot(self) -> list[VirtualShape]:
        return [replace(s, points=tuple(s.points)) for s in self._shapes]

    def _push_undo(self) -> None:
        self._undo.append(self._snapshot())
        if len(self._undo) > 50:
            self._undo.pop(0)
        self._redo.clear()

    def add(self, kind: str, points: Sequence[Sequence[float]], *, cost: int = DEFAULT_COST,
            thickness_m: float = 0.0, radius_m: float = 0.0, closed: bool = True,
            duration_s: float | None = None, name: str = "", source: str = "user",
            group_id: str = "", enabled: bool = True,
            shape_id: int | None = None) -> VirtualShape:
        if shape_id is None or int(shape_id) <= 0:
            shape_id = self._next_id()
        shape_id = int(shape_id)
        if any(s.id == shape_id for s in self._shapes):
            raise VirtualGeometryError(f"ID {shape_id} đã tồn tại")
        shape = VirtualShape(kind, tuple(tuple(p) for p in points), cost=cost, id=shape_id,
                             thickness_m=thickness_m, radius_m=radius_m, closed=closed,
                             duration_s=duration_s, name=name, source=source,
                             group_id=group_id, enabled=enabled)
        errors = [i for i in validate_geometry(shape) if i.severity == "error"]
        if errors:
            raise VirtualGeometryError(errors[0].message)
        self._push_undo()
        self._shapes.append(shape)
        return shape

    def update(self, shape_id: int, **changes: Any) -> VirtualShape:
        index = next((i for i, s in enumerate(self._shapes) if s.id == shape_id), None)
        if index is None:
            raise VirtualGeometryError(f"Không có hình ID {shape_id}")
        old = self._shapes[index]
        payload = old.to_dict()
        payload.update(changes)
        payload["id"] = shape_id
        updated = VirtualShape.from_dict(payload)
        errors = [i for i in validate_geometry(updated) if i.severity == "error"]
        if errors:
            raise VirtualGeometryError(errors[0].message)
        self._push_undo()
        self._shapes[index] = updated
        return updated

    def remove(self, shape_id: int) -> bool:
        index = next((i for i, s in enumerate(self._shapes) if s.id == shape_id), None)
        if index is None:
            return False
        self._push_undo()
        self._shapes.pop(index)
        return True

    def clear(self) -> None:
        if not self._shapes:
            return
        self._push_undo()
        self._shapes.clear()

    def undo(self) -> bool:
        if not self._undo:
            return False
        self._redo.append(self._snapshot())
        self._shapes = self._undo.pop()
        return True

    def redo(self) -> bool:
        if not self._redo:
            return False
        self._undo.append(self._snapshot())
        self._shapes = self._redo.pop()
        return True

    # -- YAML ----------------------------------------------------------------
    def to_forms(self) -> list[str]:
        """Forms gửi cho plugin: LINESTRING > 2 điểm được tách thành đoạn 2 điểm.

        Plugin C++ chỉ đọc 2 điểm đầu của LINESTRING, nên gửi nguyên polyline
        sẽ làm mất các đoạn sau. ID của các đoạn con được cấp mới, đảm bảo không
        trùng ID của các shape khác. Thông tin nhóm nằm ở khối ``shapes:``.
        """
        errors = self.validation_errors()
        if errors:
            raise VirtualGeometryError(
                "Không thể tạo forms: " + "; ".join(e.message for e in errors[:5])
            )
        used = {s.id for s in self._shapes if s.id > 0}
        next_id = max(used, default=0) + 1
        forms: list[str] = []
        for shape in self.active_shapes():
            segments = shape.segments()
            for index, points in enumerate(segments):
                if len(segments) == 1 or index == 0:
                    seg_id = shape.id   # đoạn đầu giữ ID gốc để dò ngược shape
                else:
                    while next_id in used:
                        next_id += 1
                    seg_id = next_id
                    used.add(seg_id)
                    next_id += 1
                piece = VirtualShape(
                    shape.kind, points, cost=shape.cost, id=seg_id,
                    thickness_m=shape.thickness_m, radius_m=shape.radius_m,
                    closed=shape.closed, duration_s=shape.duration_s,
                    name=shape.name, source=shape.source, group_id=shape.group_id,
                )
                forms.append(piece.form())
        return forms

    def to_yaml_text(self, *, header: str = "") -> str:
        lines = []
        if header:
            lines.extend(f"# {line}" if line and not line.startswith("#") else line
                         for line in header.splitlines())
        lines.append("# Toạ độ mét trong frame map; THICKNESS là BÁN KÍNH (nửa bề rộng).")
        lines.append("# forms: dữ liệu gửi Nav2 (polyline tách đoạn). "
                     "shapes: đối tượng logic cho editor — plugin bỏ qua khối này.")
        forms = self.to_forms()
        if forms:
            lines.append("forms:")
            for form in forms:
                quoted = form.replace("'", "''")
                lines.append(f"  - '{quoted}'")
        else:
            lines.append("forms: []")
        # Khối shapes dùng yaml.safe_dump để giữ kiểu số/boolean và dễ đọc.
        shapes_payload = [s.to_dict() for s in self._shapes]
        shapes_text = yaml.safe_dump(shapes_payload, allow_unicode=True, sort_keys=False,
                                     default_flow_style=False).rstrip()
        lines.append("shapes:")
        lines.extend("  " + line for line in shapes_text.splitlines())
        return "\n".join(lines) + "\n"

    def to_yaml(self, path: str | Path, *, header: str = "") -> Path:
        target = Path(path).expanduser()
        target.parent.mkdir(parents=True, exist_ok=True)
        text = self.to_yaml_text(header=header)
        fd_tmp = target.with_name(f".{target.name}.tmp")
        fd_tmp.write_text(text, encoding="utf-8")
        fd_tmp.replace(target)
        return target

    @classmethod
    def from_yaml(cls, path: str | Path) -> "VirtualGeometryStore":
        source = Path(path).expanduser()
        if not source.is_file():
            return cls()
        text = source.read_text(encoding="utf-8")
        try:
            data = yaml.safe_load(text)
        except yaml.YAMLError as exc:
            raise VirtualGeometryError(f"YAML hình học ảo lỗi: {exc}") from exc
        if isinstance(data, dict) and isinstance(data.get("shapes"), list):
            return cls([VirtualShape.from_dict(item) for item in data["shapes"]], strict=True)
        if isinstance(data, dict):
            forms = data.get("forms", [])
        elif isinstance(data, list):
            forms = data
        else:
            forms = []
        if isinstance(forms, str):
            forms = [forms]
        if not isinstance(forms, list):
            raise VirtualGeometryError("'forms' phải là danh sách chuỗi")
        shapes = []
        used: set[int] = set()
        for item in forms:
            if item is None or str(item).strip() == "":
                continue
            shape = VirtualShape.parse_form(str(item))
            if shape.id <= 0:
                shape.id = max(used, default=0) + 1
            if shape.id in used:
                raise VirtualGeometryError(f"ID {shape.id} bị trùng trong file")
            used.add(shape.id)
            shapes.append(shape)
        return cls(shapes, strict=True)

    @classmethod
    def from_yaml_report(cls, path: str | Path) -> tuple["VirtualGeometryStore", list[dict[str, Any]]]:
        """Đọc YAML nhưng không làm mất dữ liệu hợp lệ khi có shape lỗi.

        Trả về ``(store, report)``. ``report`` chứa các mục không hợp lệ với
        ``index``, ``source``, ``message``, ``code``.
        """
        source = Path(path).expanduser()
        if not source.is_file():
            return cls(), []
        text = source.read_text(encoding="utf-8")
        try:
            data = yaml.safe_load(text)
        except yaml.YAMLError as exc:
            raise VirtualGeometryError(f"YAML hình học ảo lỗi: {exc}") from exc

        report: list[dict[str, Any]] = []
        shapes: list[VirtualShape] = []
        used: set[int] = set()

        def _append_shape(shape: VirtualShape, index: int, raw_source: str) -> None:
            if shape.id <= 0:
                shape.id = max(used, default=0) + 1
            if shape.id in used:
                report.append({"index": index, "source": raw_source, "code": "DUPLICATE_ID",
                               "message": f"ID {shape.id} bị trùng trong file"})
                return
            errs = [i for i in validate_geometry(shape) if i.severity == "error"]
            if errs:
                for err in errs:
                    report.append({"index": index, "source": raw_source, "code": err.code,
                                   "message": err.message, "vertex_indices": err.vertex_indices,
                                   "edge_indices": err.edge_indices})
                return
            used.add(shape.id)
            shapes.append(shape)

        if isinstance(data, dict) and isinstance(data.get("shapes"), list):
            for index, item in enumerate(data["shapes"]):
                raw_source = f"shapes[{index}]"
                try:
                    shape = VirtualShape.from_dict(item)
                    _append_shape(shape, index, raw_source)
                except Exception as exc:
                    report.append({"index": index, "source": raw_source, "code": "INVALID_SHAPE",
                                   "message": str(exc)})
            return cls(shapes), report

        if isinstance(data, dict):
            forms = data.get("forms", [])
        elif isinstance(data, list):
            forms = data
        else:
            forms = []
        if isinstance(forms, str):
            forms = [forms]
        if not isinstance(forms, list):
            raise VirtualGeometryError("'forms' phải là danh sách chuỗi")
        for index, item in enumerate(forms):
            if item is None or str(item).strip() == "":
                continue
            raw_source = str(item)
            try:
                shape = VirtualShape.parse_form(raw_source)
                _append_shape(shape, index, raw_source)
            except Exception as exc:
                report.append({"index": index, "source": raw_source, "code": "INVALID_FORM",
                               "message": str(exc)})
        return cls(shapes), report

    def to_dict(self) -> dict[str, Any]:
        return {"forms": self.to_forms(), "shapes": [s.to_dict() for s in self._shapes]}

    def load_dict(self, data: dict[str, Any]) -> None:
        if "shapes" in data:
            loaded = [VirtualShape.from_dict(item) for item in data["shapes"]]
        else:
            loaded = [VirtualShape.parse_form(str(item)) for item in data.get("forms", [])]
        temp = VirtualGeometryStore(loaded, strict=True)
        self._push_undo()
        self._shapes = temp.shapes
        self._assert_unique_ids()
