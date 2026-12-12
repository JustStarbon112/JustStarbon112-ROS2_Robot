"""ADR-136: tên đồ vật tiếng Việt ⇒ nhãn YOLO; không bịa vật ngoài vocabulary."""
from mecanum_ai.search_targets import resolve_target, supported_targets


def test_common_vietnamese_targets_resolve_to_coco_labels():
    assert resolve_target("quả bóng") == ("sports_ball", "quả bóng")
    assert resolve_target("tìm trái bóng trong phòng") == ("sports_ball", "quả bóng")
    assert resolve_target("chai nước")[0] == "bottle"
    assert resolve_target("cái ghế")[0] == "chair"
    assert resolve_target("điện thoại")[0] == "cell_phone"
    assert resolve_target("ba lô")[0] == "backpack"
    assert resolve_target("quyển sách")[0] == "book"


def test_unsupported_target_returns_none_not_a_guess():
    assert resolve_target("chìa khóa") is None
    assert resolve_target("cái ví da") is None


def test_supported_targets_is_human_readable():
    names = supported_targets(100)
    assert "quả bóng" in names
    assert len(names) <= 100
