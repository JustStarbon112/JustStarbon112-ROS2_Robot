"""Parse thuần của tools/measure_resources.py (không cần Pi / ROS)."""

import importlib.util
import math
from pathlib import Path

_SPEC = importlib.util.spec_from_file_location(
    "measure_resources", Path(__file__).resolve().parents[3] / "tools" / "measure_resources.py")
mr = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(mr)

NET_DEV = """Inter-|   Receive                                                |  Transmit
 face |bytes    packets errs drop fifo frame compressed multicast|bytes    packets errs drop fifo colls carrier compressed
    lo:  1000      10    0    0    0     0          0         0     1000      10    0    0    0     0       0          0
 wlan0: 123456    100    0    0    0     0          0         0   654321     200    0    0    0     0       0          0
  tun0:    500      5    0    0    0     0          0         0      700       7    0    0    0     0       0          0
"""


def test_split_sections():
    s = mr.split_sections("##MEM\na\nb\n##STAT\ncpu 1 2\n")
    assert s == {"MEM": "a\nb", "STAT": "cpu 1 2"}


def test_parse_net_dev():
    d = mr.parse_net_dev(NET_DEV)
    assert d["wlan0"] == (123456, 654321)
    assert d["tun0"] == (500, 700)


def test_parse_meminfo():
    m = mr.parse_meminfo("MemTotal:  8007680 kB\nMemFree: 100 kB\nMemAvailable:  7552000 kB\n")
    assert round(m["total_mb"]) == 7820
    assert round(m["available_mb"]) == 7375


def test_cpu_percent():
    a = mr.parse_proc_stat("cpu 100 0 100 800 0 0 0 0 0 0")
    b = mr.parse_proc_stat("cpu 150 0 150 900 0 0 0 0 0 0")
    assert mr.cpu_percent(a, b) == 50.0


def test_parse_times_formats():
    assert mr.parse_times("42") == 42
    assert mr.parse_times("01:02") == 62
    assert mr.parse_times("1-00:00:01") == 86401


def test_parse_ps_and_group():
    rows = mr.parse_ps(" 1101 54796 80 /usr/bin/python3 /robot_ws/install/lib/mecanum_robot/hardware_bridge --ros-args\n"
                       "  736 23012  2 /usr/bin/ustreamer --device=/dev/video0\n")
    assert rows[0][0] == 1101 and rows[0][2] == 80
    g = mr.group_ps(rows, mr.PI_GROUPS)
    assert set(g) == {"hardware_bridge", "ustreamer"}
    assert math.isclose(g["ustreamer"]["rss_mb"], 23012 / 1024)


def test_temp_and_throttled():
    temp, thr = mr.parse_temp("temp=40.4'C\nthrottled=0x50000\n")
    assert temp == 40.4 and thr == "0x50000"
    msgs = mr.decode_throttled(thr)
    assert "ĐÃ TỪNG sụt áp" in msgs and "ĐÃ TỪNG hạ xung" in msgs
    assert mr.decode_throttled("0x0") == []


def test_cam_state():
    fps, clients = mr.parse_cam_state('{"ok": true, "result": {"source": {"captured_fps": 9}, '
                                      '"stream": {"clients": 1}}}')
    assert fps == 9.0 and clients == 1
    assert math.isnan(mr.parse_cam_state("")[0])


def test_ping_and_stats():
    assert mr.parse_ping_line("64 bytes from 10.200.0.2: icmp_seq=1 ttl=64 time=25.3 ms") == 25.3
    assert mr.parse_ping_line("Request timeout") is None
    st = mr.stats([1.0, 2.0, 3.0, float("nan")])
    assert st["avg"] == 2.0 and st["max"] == 3.0 and st["min"] == 1.0
    assert mr.check(2.0, "<", 3.0) is True and mr.check(float("nan"), "<", 3.0) is None
