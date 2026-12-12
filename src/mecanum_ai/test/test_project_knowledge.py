"""Robot Mecanum hiểu dự án (ADR-037): chỉ mục tài liệu + module, chỉ tra khi câu hỏi nói về dự án."""
from mecanum_ai.project_knowledge import ProjectKnowledge, is_project_question


def _repo(tmp_path):
    (tmp_path / "docs").mkdir()
    (tmp_path / "README.md").write_text("# Tổng quan\nRobot mecanum 4 bánh.\n## Raspberry Pi\nPi chỉ là gateway, không chạy AI.\n",
                                        encoding="utf-8")
    (tmp_path / "docs" / "DECISIONS.md").write_text("## ADR-035 — Tốc độ AI\nTốc độ theo thanh kéo PWM.\n"
                                                     "## ADR-036 — Giọng\nVieNeu-TTS giọng Thùy Dung.\n", encoding="utf-8")
    pkg = tmp_path / "src" / "pkg" / "pkg"
    pkg.mkdir(parents=True)
    (pkg / "__init__.py").write_text("", encoding="utf-8")
    (pkg / "motor.py").write_text('"""Điều khiển motor qua STM32."""\n', encoding="utf-8")
    return tmp_path


def test_search_finds_right_section_and_modules(tmp_path):
    pk = ProjectKnowledge(_repo(tmp_path))
    ctx = pk.context("Raspberry Pi làm gì trong dự án?")
    assert "gateway" in ctx and "Raspberry Pi" in ctx
    assert "ADR-036" in pk.context("ADR-036 là gì") and "Thùy Dung" in pk.context("ADR-036 là gì")
    assert "src/pkg/pkg/motor.py" in pk.context("module nào điều khiển motor")
    assert len(pk.context("Raspberry Pi gateway ADR-035 motor dự án")) < 1700


def test_small_talk_and_motion_do_not_pull_docs(tmp_path):
    pk = ProjectKnowledge(_repo(tmp_path))
    for q in ("hôm nay trời đẹp không", "tiến lên 2 mét", "phía trước có gì", "bạn tên gì"):
        assert not is_project_question(q) and pk.context(q) == ""
    assert is_project_question("ESP32 của bạn làm gì") and is_project_question("cấu tạo của bạn")
