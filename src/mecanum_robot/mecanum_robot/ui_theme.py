"""Theme HMI sáng cho dashboard (ADR-020, hiệu năng theo ADR-021) — PyQt5 thuần, KHÔNG stylesheet toàn app.

Tinh thần ISA-101 (HMI công nghiệp): nền xám trung tính, panel trắng, chữ tối độ tương phản cao;
MÀU chỉ dùng cho trạng thái/cảnh báo (xanh = chạy/OK, hổ phách = cảnh báo, đỏ = lỗi/dừng khẩn,
xanh dương = hành động chính).

ADR-021: ``app.setStyleSheet`` toàn app làm MỌI widget đi qua ``QStyleSheetStyle`` (resolve CSS mỗi lần
vẽ / setText / sizeHint) ⇒ dashboard lag. Vì vậy theme chỉ dùng ``QPalette`` trên style Fusion (gần như
0 chi phí); màu nút theo vai trò cũng là palette riêng của nút.

Vai trò nút: ``set_role(button, "estop")`` — estop · danger · success · primary · warning · mode · neutral.

ADR-043 (2026-11-19): giao diện sáng kiểu phần mềm AMR doanh nghiệp — MỘT màu nhấn (xanh than) cho hành động chính; mọi nút khác
là nút phụ trắng viền xám; màu xanh/vàng/đỏ CHỈ để báo trạng thái (ô trạng thái nền nhạt + chấm màu); DỪNG KHẨN giữ đỏ đậm.
Nút có màu dùng stylesheet RIÊNG từng nút (phẳng, không gradient Fusion) — vẫn không có QSS toàn app (ADR-021).
"""
from __future__ import annotations

from PyQt5.QtGui import QColor, QFont, QPalette
from PyQt5.QtWidgets import QApplication, QFrame, QLabel, QWidget

# ---- token màu -------------------------------------------------------------------------------
BG = "#f4f6f8"          # nền cửa sổ
PANEL = "#ffffff"       # nền thẻ / group
SURFACE = "#ffffff"     # ô nhập, bảng
BORDER = "#d9dee4"
BORDER_STRONG = "#b8c0ca"
TEXT = "#1f2933"
MUTED = "#6b7280"
ACCENT = "#1f4e79"      # MỘT màu nhấn: hành động chính / chế độ đang chạy
ACCENT_HOVER = "#2a5f8f"
ACCENT_PRESSED = "#173b5c"
OK = "#1e7b45"
WARN = "#9a6700"
ALARM = "#b42318"
NEUTRAL_DARK = "#4b5563"  # chữ pill trạng thái trung tính (chưa có dữ liệu)
MONO = "DejaVu Sans Mono"

# Trạng thái: (chữ/viền, nền nhạt)
STATUS = {
    "ok": (OK, "#e8f5ee"),
    "warn": (WARN, "#fff6e0"),
    "alarm": (ALARM, "#fdecea"),
    "idle": (NEUTRAL_DARK, "#eef1f4"),
    "info": (ACCENT, "#e8eff7"),
}

# primary = nền nhấn; danger = chữ đỏ trên nền trắng; còn lại là nút phụ (ADR-043)
ROLE_COLORS = {"estop": ALARM, "danger": ALARM, "primary": ACCENT}
SECONDARY_ROLES = ("success", "warning", "mode", "secondary")


def light_palette() -> QPalette:
    """Palette sáng cho Fusion: thay cho QSS toàn app."""
    pal = QPalette()
    for group in (QPalette.Active, QPalette.Inactive):
        pal.setColor(group, QPalette.Window, QColor(BG))
        pal.setColor(group, QPalette.WindowText, QColor(TEXT))
        pal.setColor(group, QPalette.Base, QColor(SURFACE))
        pal.setColor(group, QPalette.AlternateBase, QColor("#f3f5f7"))
        pal.setColor(group, QPalette.Text, QColor(TEXT))
        pal.setColor(group, QPalette.Button, QColor(SURFACE))
        pal.setColor(group, QPalette.ButtonText, QColor(TEXT))
        pal.setColor(group, QPalette.Highlight, QColor(ACCENT))
        pal.setColor(group, QPalette.HighlightedText, QColor("white"))
        pal.setColor(group, QPalette.ToolTipBase, QColor(SURFACE))
        pal.setColor(group, QPalette.ToolTipText, QColor(TEXT))
        pal.setColor(group, QPalette.PlaceholderText, QColor(MUTED))
        pal.setColor(group, QPalette.Link, QColor(ACCENT))
        pal.setColor(group, QPalette.Light, QColor(SURFACE))
        pal.setColor(group, QPalette.Midlight, QColor("#dde1e6"))
        pal.setColor(group, QPalette.Mid, QColor(BORDER))
        pal.setColor(group, QPalette.Dark, QColor(BORDER_STRONG))
        pal.setColor(group, QPalette.Shadow, QColor("#6b7280"))
    for role, color in ((QPalette.WindowText, "#9aa3ae"), (QPalette.Text, "#9aa3ae"),
                        (QPalette.ButtonText, "#9aa3ae"), (QPalette.Button, "#eceff2"),
                        (QPalette.Base, "#eceff2")):
        pal.setColor(QPalette.Disabled, role, QColor(color))
    return pal


PRIMARY_QSS = (f"QPushButton {{ background:{ACCENT}; color:white; border:1px solid {ACCENT}; border-radius:6px; padding:4px 12px; }}"
               f"QPushButton:hover {{ background:{ACCENT_HOVER}; }} QPushButton:pressed {{ background:{ACCENT_PRESSED}; }}"
               "QPushButton:disabled { background:#c3ccd6; border-color:#c3ccd6; color:#f4f6f8; }")
SECONDARY_QSS = (f"QPushButton {{ background:white; color:{TEXT}; border:1px solid {BORDER_STRONG}; border-radius:6px; padding:4px 12px; }}"
                 f"QPushButton:hover {{ background:#f1f4f7; border-color:{ACCENT}; }} QPushButton:pressed {{ background:#e6ebf1; }}"
                 f"QPushButton:disabled {{ color:#9aa3ae; border-color:{BORDER}; }}")
DANGER_QSS = (f"QPushButton {{ background:white; color:{ALARM}; border:1px solid #e3a59f; border-radius:6px; padding:4px 12px; }}"
              f"QPushButton:hover {{ background:#fdecea; border-color:{ALARM}; }} QPushButton:pressed {{ background:#f8d7d3; }}"
              "QPushButton:disabled { color:#d4a19b; }")


def set_role(button: QWidget, role: str) -> None:
    """Gán vai trò cho nút (ADR-043): primary = màu nhấn; danger = chữ đỏ nền trắng; success/warning/mode = nút phụ; estop = đỏ đậm."""
    button.setProperty("role", role)
    color = ROLE_COLORS.get(role)
    font = QFont(button.font())
    pal = QPalette(button.palette())
    if role in SECONDARY_ROLES:
        font.setBold(True)
        button.setFont(font)
        button.setStyleSheet(SECONDARY_QSS)
        return
    if color is None:  # neutral: về palette app
        font.setBold(False)
        button.setFont(font)
        button.setStyleSheet("")
        button.setPalette(QApplication.palette() if QApplication.instance() else pal)
        return
    for group in (QPalette.Active, QPalette.Inactive):
        pal.setColor(group, QPalette.Button, QColor(color if role != "danger" else "white"))
        pal.setColor(group, QPalette.ButtonText, QColor("white" if role != "danger" else ALARM))
    pal.setColor(QPalette.Disabled, QPalette.Button, QColor("#c3ccd6"))
    pal.setColor(QPalette.Disabled, QPalette.ButtonText, QColor("#eef1f4"))
    button.setPalette(pal)
    button.setAutoFillBackground(True)
    font.setBold(True)
    if role in ("primary", "danger"):
        button.setStyleSheet(PRIMARY_QSS if role == "primary" else DANGER_QSS)
    if role == "estop":
        font.setPointSize(13)
        font.setWeight(QFont.Black)
        button.setMinimumHeight(56)
        # Fusion tô gradient làm đỏ nhạt thành hồng; nút an toàn cần đỏ đậm rõ ràng ⇒ stylesheet RIÊNG
        # một widget (không ảnh hưởng hiệu năng các widget khác như QSS toàn app).
        button.setStyleSheet(
            f"QPushButton {{ background: {ALARM}; color: white; border: 3px solid #7f1d1d; border-radius: 8px; }}"
            "QPushButton:pressed { background: #8e1b1b; }"
        )
    button.setFont(font)


def status_kind(color: str) -> str:
    """Màu nền ô trạng thái cũ (dashboard truyền nhiều mã khác nhau) ⇒ loại trạng thái ADR-043."""
    c = str(color).strip().lower()
    if c in ("#1b5e20", "#2e7d32", "#33691e", "#388e3c", "#43a047", "#00695c", "#004d40", OK):
        return "ok"
    if c in ("#e65100", "#ef6c00", "#ff8f00", "#b26a00", "#8a6d00", "#f57c00", "#5c3d00", WARN):
        return "warn"
    if c in ("#8b0000", "#b71c1c", "#c62828", "#d50000", "#ff1744", ALARM):
        return "alarm"
    if c in ("#5d1f1f", "#4b5563", "#455a64", "#546e7a", "#37474f", "#263238", NEUTRAL_DARK):
        return "idle"
    return "info"


def status_qss(kind: str, padding: str = "6px 10px") -> str:
    """Ô trạng thái kiểu doanh nghiệp: nền nhạt, viền + chữ đậm cùng màu trạng thái (không tô kín màu chói)."""
    fg, bg = STATUS.get(kind, STATUS["info"])
    r, g, b = int(fg[1:3], 16), int(fg[3:5], 16), int(fg[5:7], 16)
    return (f"font-weight:600; padding:{padding}; background:{bg}; color:{fg}; "
            f"border:1px solid rgba({r},{g},{b},90); border-radius:6px")


def role_for_color(hex_color: str) -> str:
    """Ánh xạ màu nút cũ (inline) sang vai trò theme."""
    c = hex_color.lower()
    if c in ("#b71c1c", "#c62828", "#d50000", "#8b0000"):
        return "danger"
    if c in ("#2e7d32", "#1b5e20", "#33691e"):
        return "success"
    if c in ("#ef6c00", "#e65100", "#8a6d00", "#b26a00"):
        return "warning"
    if c in ("#6a1b9a", "#37474f"):
        return "mode"
    return "primary"


def hint(label: QWidget) -> None:
    """Nhãn chú thích: chữ xám phụ, cỡ nhỏ (palette + font, không QSS)."""
    label.setProperty("hint", True)
    pal = QPalette(label.palette())
    pal.setColor(QPalette.WindowText, QColor(MUTED))
    label.setPalette(pal)
    font = QFont(label.font())
    font.setPointSize(9)
    label.setFont(font)


def style_top_bar(bar: QFrame, title: QLabel, subtitle: QLabel) -> None:
    """Thanh trên cùng: nền PANEL + viền, tiêu đề đậm — palette/font, không QSS."""
    bar.setFrameShape(QFrame.StyledPanel)
    bar.setAutoFillBackground(True)
    pal = QPalette(bar.palette())
    pal.setColor(QPalette.Window, QColor(PANEL))
    bar.setPalette(pal)
    font = QFont(title.font())
    font.setPointSize(12)
    font.setWeight(QFont.ExtraBold)
    title.setFont(font)
    hint(subtitle)


def apply_theme(app: QApplication) -> None:
    """Gọi một lần sau ``app.setStyle("Fusion")``. KHÔNG đặt stylesheet toàn app (ADR-021)."""
    font = QFont("Noto Sans")
    if not font.exactMatch():
        font = QFont("DejaVu Sans")
    font.setPointSize(10)
    app.setFont(font)
    app.setPalette(light_palette())
