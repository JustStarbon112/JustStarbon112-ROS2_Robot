import pytest

from mecanum_robot.protocol import ProtocolError, csv_command, parse_json_line, require_vector


def test_parse_telemetry():
    data = parse_json_line(b'{"src":"esp32","rpm":[1,2,3,4]}\r', "esp32")
    assert require_vector(data, "rpm", 4) == [1, 2, 3, 4]


def test_reject_wrong_source():
    with pytest.raises(ProtocolError):
        parse_json_line(b'{"src":"stm32"}', "esp32")


def test_csv_command_is_line_terminated():
    assert csv_command("VEH", [80, 237.958, 300]) == "VEH,80,237.958,300\n"

