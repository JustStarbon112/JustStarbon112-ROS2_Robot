"""ADR-141: AI chỉ tập trung việc robot — khớp lệnh theo từ trọn vẹn, câu ngoài lề trả lời ngắn không gọi LLM."""
import pytest

from mecanum_ai.ai_intent import ROBOT_FOCUS_REPLY, is_robot_related, needs_action, parse_search_command, robot_focus_reply


@pytest.mark.parametrize("text", ["tiếng việt hay quá", "tiến độ dự án sao rồi", "tìm hiểu lịch sử", "quay phim cho mình",
                                  "kiếm tiền thế nào", "lùi lịch họp sang mai"])
def test_everyday_sentences_are_not_motion_commands(text):
    assert not needs_action(text)
    assert parse_search_command(text) is None


@pytest.mark.parametrize("text", ["robot tiến 20 cm", "quay trái", "tìm cái ghế", "đi tới trạm A", "dừng lại", "lùi 10 cm"])
def test_real_commands_still_detected(text):
    assert needs_action(text) and is_robot_related(text)


@pytest.mark.parametrize("text", ["hôm nay trời mưa không", "kể chuyện cười đi", "tiếng việt hay quá"])
def test_off_topic_gets_short_fixed_reply(text):
    assert robot_focus_reply(text) == ROBOT_FOCUS_REPLY


@pytest.mark.parametrize("text", ["robot đang ở đâu", "robot ơi phía trước có gì", "pin còn bao nhiêu", "bản đồ đang dùng là gì",
                                  "xin chào"])
def test_robot_questions_not_deflected(text):
    assert robot_focus_reply(text) == ""


def test_handle_request_off_topic_skips_llm(monkeypatch):
    from mecanum_ai.ai_assistant_node import AiAssistantNode as AiAssistant

    monkeypatch.setenv("MECANUM_AI_ROBOT_FOCUS", "1")

    class _D:
        def __init__(self):
            self.replies, self.chats = [], 0

        def reply(self, text, **kw):
            self.replies.append((text, kw.get("intent")))

        def handle_chat(self, text):
            self.chats += 1

    d = _D()
    AiAssistant.handle_request(d, "kể chuyện cười đi")
    assert d.replies == [(ROBOT_FOCUS_REPLY, "off_topic")] and d.chats == 0
    monkeypatch.setenv("MECANUM_AI_ROBOT_FOCUS", "0")
    AiAssistant.handle_request(d, "kể chuyện cười đi")
    assert d.chats == 1                                     # tắt công tắc ⇒ trò chuyện tự do như cũ
