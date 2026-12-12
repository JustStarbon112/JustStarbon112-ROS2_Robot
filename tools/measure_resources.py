#!/usr/bin/env python3
"""Đo RAM / CPU / băng thông của Pi và laptop trong một kịch bản chạy thật.

Chỉ ĐỌC: không gửi lệnh ROS, không đụng serial, không restart gì. Mỗi ``--interval``
giây lấy một mẫu:

* Pi (qua một kết nối SSH dùng lại ControlMaster): /proc/meminfo, /proc/stat,
  /proc/net/dev (wlan0, tun0), RSS + CPU tích luỹ từng process, PID của container
  gateway, nhiệt độ + get_throttled, fps camera từ ustreamer ``/state``.
* Laptop (WSL): giống trên + ``nvidia-smi`` (VRAM, GPU %).
* RTT tunnel: một tiến trình ``ping`` chạy nền tới 10.200.0.2 suốt kịch bản.

Kết quả: ``logs/resources/<YYYYmmdd_HHMM>_<kịch bản>/{samples.csv,summary.json,summary.md}``
và in bảng ĐẠT/KHÔNG ĐẠT so với ngưỡng PLAN_CAMERA_LIDAR_AI.md §5.6.

Ví dụ::

    python3 tools/measure_resources.py --scenario S0_gateway --duration 180
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
PI_HOST = os.environ.get("MECANUM_PI_SSH", "quan@10.200.0.2")
TUNNEL_PEER = "10.200.0.2"
CONTAINER = "mecanum_hardware_gateway"

# Ngưỡng nghiệm thu (PLAN §5.6 + bổ sung RAM/nhiệt).
THRESHOLDS = {
    "pi_wlan0_tx_mbps_p95": ("<", 3.0, "Pi TX Wi-Fi (video + DDS)"),
    "pi_tun0_total_kBps_p95": ("<", 100.0, "DDS qua tunnel (tun0 RX+TX)"),
    "pi_cam_fps_min": (">=", 8.0, "Camera fps thấp nhất"),
    "tun_rtt_ms_p95": ("<", 60.0, "RTT tunnel p95"),
    "pi_mem_available_mb_min": (">", 2048.0, "RAM Pi còn trống thấp nhất"),
    "pi_temp_c_max": ("<", 75.0, "Nhiệt độ Pi cao nhất"),
    "laptop_mem_available_mb_min": (">", 1500.0, "RAM WSL còn trống thấp nhất"),
}

# Nhóm process để cộng RSS / CPU. Khớp theo chuỗi con của dòng lệnh (theo thứ tự).
PI_GROUPS = [
    ("hardware_bridge", "hardware_bridge"),
    ("sllidar_node", "lidar"),
    ("scan_throttle", "scan_throttle"),
    ("icm20948", "imu"),
    ("mit_control_server", "mit_server"),
    ("joy_node", "joy"),
    ("ros2 launch", "ros2_launch"),
    ("ustreamer", "ustreamer"),
    ("dockerd", "docker"),
    ("containerd", "docker"),
    ("sshd", "ssh_tunnel"),
]
LAPTOP_GROUPS = [
    ("mecanum_ai.depth_3d_node", "camera3d_depth"),
    ("mecanum_ai.camera_hub", "camera3d_hub"),
    ("octomap_server", "camera3d_octomap"),
    ("mecanum_robot/dashboard", "dashboard"),
    ("rviz2", "rviz2"),
    ("slam_toolbox", "slam"),
    ("amcl", "amcl"),
    ("map_server", "nav2"),
    ("controller_server", "nav2"),
    ("planner_server", "nav2"),
    ("bt_navigator", "nav2"),
    ("behavior_server", "nav2"),
    ("smoother_server", "nav2"),
    ("velocity_smoother", "nav2"),
    ("waypoint_follower", "nav2"),
    ("collision_monitor", "nav2"),
    ("lifecycle_manager", "nav2"),
    ("ekf_node", "ekf"),
    ("imu_filter_madgwick", "madgwick"),
    ("robot_state_publisher", "robot_state_pub"),
    ("mecanum_robot/controller", "laptop_controller"),
    ("mecanum_robot/", "other_mecanum_nodes"),
    ("fast-discovery-server", "dds_discovery"),
    ("fastdds", "dds_discovery"),
    ("ros2 launch", "ros2_launch"),
    ("ros2-daemon", "ros2_daemon"),
    ("_ros2_daemon", "ros2_daemon"),
    ("app.py", "app_launcher"),
    ("ollama", "ai_llm"),
    ("claude", "claude_code"),
    ("ssh", "ssh_tunnel"),
]

PI_CMD = (
    "echo '##MEM'; head -3 /proc/meminfo; "
    "echo '##STAT'; head -1 /proc/stat; "
    "echo '##NET'; cat /proc/net/dev; "
    "echo '##LOAD'; cat /proc/loadavg; "
    "echo '##TEMP'; vcgencmd measure_temp 2>/dev/null; vcgencmd get_throttled 2>/dev/null; "
    f"echo '##CPIDS'; docker top {CONTAINER} -eo pid 2>/dev/null | tail -n +2; "
    "echo '##PS'; ps -eo pid=,rss=,times=,args= ; "
    "echo '##CAM'; curl -s -m 1 http://127.0.0.1:8080/state; echo"
)


# ---------------------------------------------------------------- parse (thuần)
def split_sections(text: str) -> dict[str, str]:
    """Tách output có các dòng '##NAME' thành dict NAME -> nội dung."""
    out: dict[str, list[str]] = {}
    cur = None
    for line in text.splitlines():
        if line.startswith("##") and line[2:].isupper():
            cur = line[2:]
            out[cur] = []
        elif cur is not None:
            out[cur].append(line)
    return {k: "\n".join(v) for k, v in out.items()}


def parse_meminfo(text: str) -> dict[str, float]:
    vals = {}
    for line in text.splitlines():
        m = re.match(r"(\w+):\s+(\d+)\s*kB", line)
        if m:
            vals[m.group(1)] = int(m.group(2)) / 1024.0
    return {"total_mb": vals.get("MemTotal", math.nan),
            "available_mb": vals.get("MemAvailable", math.nan)}


def parse_proc_stat(line: str) -> tuple[int, int]:
    """Dòng 'cpu ...' → (busy_jiffies, total_jiffies)."""
    parts = line.split()
    if not parts or parts[0] != "cpu":
        raise ValueError(f"không phải dòng cpu: {line!r}")
    nums = [int(x) for x in parts[1:]]
    idle = nums[3] + (nums[4] if len(nums) > 4 else 0)
    total = sum(nums[:8])
    return total - idle, total


def cpu_percent(prev: tuple[int, int], cur: tuple[int, int]) -> float:
    dbusy, dtotal = cur[0] - prev[0], cur[1] - prev[1]
    return 100.0 * dbusy / dtotal if dtotal > 0 else math.nan


def parse_net_dev(text: str) -> dict[str, tuple[int, int]]:
    """/proc/net/dev → {iface: (rx_bytes, tx_bytes)}."""
    out = {}
    for line in text.splitlines():
        if ":" not in line:
            continue
        name, rest = line.split(":", 1)
        fields = rest.split()
        if len(fields) >= 9:
            out[name.strip()] = (int(fields[0]), int(fields[8]))
    return out


def parse_times(s: str) -> int:
    """ps 'times' (giây, số nguyên) — có thể dạng [[dd-]hh:]mm:ss trên procps cũ."""
    s = s.strip()
    if s.isdigit():
        return int(s)
    days = 0
    if "-" in s:
        d, s = s.split("-", 1)
        days = int(d)
    secs = 0
    for p in s.split(":"):
        secs = secs * 60 + int(p)
    return days * 86400 + secs


def parse_ps(text: str) -> list[tuple[int, float, int, str]]:
    """'pid rss times args' → [(pid, rss_mb, cpu_s, args)]."""
    rows = []
    for line in text.splitlines():
        parts = line.split(None, 3)
        if len(parts) < 4 or not parts[0].isdigit():
            continue
        try:
            rows.append((int(parts[0]), int(parts[1]) / 1024.0, parse_times(parts[2]), parts[3]))
        except ValueError:
            continue
    return rows


def classify(args: str, groups) -> str | None:
    for needle, name in groups:
        if needle in args:
            return name
    return None


def group_ps(rows, groups) -> dict[str, dict[str, float]]:
    out: dict[str, dict[str, float]] = {}
    for _pid, rss, cpu_s, args in rows:
        g = classify(args, groups)
        if g is None:
            continue
        d = out.setdefault(g, {"rss_mb": 0.0, "cpu_s": 0.0})
        d["rss_mb"] += rss
        d["cpu_s"] += cpu_s
    return out


def parse_temp(text: str) -> tuple[float, str]:
    temp = math.nan
    throttled = ""
    for line in text.splitlines():
        m = re.search(r"temp=([\d.]+)", line)
        if m:
            temp = float(m.group(1))
        m = re.search(r"throttled=(0x[0-9a-fA-F]+)", line)
        if m:
            throttled = m.group(1)
    return temp, throttled


def decode_throttled(value: str) -> list[str]:
    """Giải mã get_throttled của Raspberry Pi."""
    if not value:
        return []
    v = int(value, 16)
    bits = {0: "ĐANG sụt áp", 1: "ĐANG giới hạn xung (ARM freq capped)", 2: "ĐANG hạ xung (throttled)",
            3: "ĐANG chạm giới hạn nhiệt mềm", 16: "ĐÃ TỪNG sụt áp", 17: "ĐÃ TỪNG giới hạn xung",
            18: "ĐÃ TỪNG hạ xung", 19: "ĐÃ TỪNG chạm giới hạn nhiệt mềm"}
    return [msg for bit, msg in bits.items() if v & (1 << bit)]


def parse_cam_state(text: str) -> tuple[float, int]:
    try:
        res = json.loads(text.strip())["result"]
        return float(res["source"]["captured_fps"]), int(res["stream"]["clients"])
    except (ValueError, KeyError, TypeError):
        return math.nan, -1


def parse_ping_line(line: str) -> float | None:
    m = re.search(r"time[=<]([\d.]+)\s*ms", line)
    return float(m.group(1)) if m else None


def percentile(values, q: float) -> float:
    vals = sorted(v for v in values if v is not None and not math.isnan(v))
    if not vals:
        return math.nan
    k = (len(vals) - 1) * q / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return vals[lo] + (vals[hi] - vals[lo]) * (k - lo)


def stats(values) -> dict[str, float]:
    vals = [v for v in values if v is not None and not math.isnan(v)]
    if not vals:
        return {"avg": math.nan, "p95": math.nan, "max": math.nan, "min": math.nan}
    return {"avg": sum(vals) / len(vals), "p95": percentile(vals, 95),
            "max": max(vals), "min": min(vals)}


def check(value: float, op: str, limit: float) -> bool | None:
    if value is None or math.isnan(value):
        return None
    return {"<": value < limit, "<=": value <= limit, ">": value > limit, ">=": value >= limit}[op]


# ---------------------------------------------------------------- thu mẫu
class PingThread(threading.Thread):
    def __init__(self, host: str, interval: float = 0.2):
        super().__init__(daemon=True)
        self.rtts: list[float] = []
        self.sent = 0
        self.proc = subprocess.Popen(["ping", "-n", "-i", str(interval), "-W", "1", host],
                                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)

    def run(self):
        for line in self.proc.stdout:
            if "icmp_seq" in line:
                self.sent += 1
            rtt = parse_ping_line(line)
            if rtt is not None:
                self.rtts.append(rtt)

    def stop(self):
        self.proc.terminate()


def ssh_base(ctl_dir: Path) -> list[str]:
    return ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
            "-o", "ControlMaster=auto", "-o", f"ControlPath={ctl_dir}/%r@%h",
            "-o", "ControlPersist=120", PI_HOST]


def sample_pi(ctl_dir: Path) -> str:
    r = subprocess.run(ssh_base(ctl_dir) + [PI_CMD], capture_output=True, text=True, timeout=10)
    return r.stdout


def sample_laptop() -> str:
    mem = "\n".join(Path("/proc/meminfo").read_text().splitlines()[:3])
    stat = Path("/proc/stat").read_text().splitlines()[0]
    net = Path("/proc/net/dev").read_text()
    ps = subprocess.run(["ps", "-eo", "pid=,rss=,times=,args="], capture_output=True, text=True).stdout
    gpu = ""
    if shutil.which("nvidia-smi"):
        gpu = subprocess.run(["nvidia-smi", "--query-gpu=memory.used,memory.total,utilization.gpu",
                              "--format=csv,noheader,nounits"], capture_output=True, text=True,
                             timeout=5).stdout
    return f"##MEM\n{mem}\n##STAT\n{stat}\n##NET\n{net}\n##PS\n{ps}\n##GPU\n{gpu}"


def parse_gpu(text: str) -> tuple[float, float, float]:
    try:
        used, total, util = (float(x) for x in text.strip().splitlines()[0].split(","))
        return used, total, util
    except (ValueError, IndexError):
        return math.nan, math.nan, math.nan


def run(args) -> int:
    stamp = datetime.now().strftime("%Y%m%d_%H%M")
    out_dir = REPO / "logs" / "resources" / f"{stamp}_{args.scenario}"
    out_dir.mkdir(parents=True, exist_ok=True)
    ctl_dir = Path(os.environ.get("CLAUDE_JOB_DIR", "/tmp")) / "mr_ssh"
    ctl_dir.mkdir(parents=True, exist_ok=True)

    ping = PingThread(TUNNEL_PEER)
    ping.start()

    rows = []
    prev = None
    first_ps = {"pi": None, "laptop": None}
    last_ps = {"pi": None, "laptop": None}
    throttled_seen = set()
    t0 = time.monotonic()
    n = 0
    print(f"[measure] kịch bản {args.scenario}: {args.duration:.0f} s, mỗi {args.interval:.1f} s → {out_dir}")
    while time.monotonic() - t0 < args.duration:
        tick = time.monotonic()
        try:
            pi = split_sections(sample_pi(ctl_dir))
        except subprocess.TimeoutExpired:
            pi = {}
        lap = split_sections(sample_laptop())
        now = time.monotonic()

        pi_mem = parse_meminfo(pi.get("MEM", ""))
        lap_mem = parse_meminfo(lap.get("MEM", ""))
        pi_net = parse_net_dev(pi.get("NET", ""))
        lap_net = parse_net_dev(lap.get("NET", ""))
        try:
            pi_cpu = parse_proc_stat(pi.get("STAT", "").strip())
        except (ValueError, IndexError):
            pi_cpu = None
        lap_cpu = parse_proc_stat(lap["STAT"].strip())
        temp, thr = parse_temp(pi.get("TEMP", ""))
        if thr:
            throttled_seen.add(thr)
        fps, clients = parse_cam_state(pi.get("CAM", ""))
        gpu_used, gpu_total, gpu_util = parse_gpu(lap.get("GPU", ""))

        pi_rows = parse_ps(pi.get("PS", ""))
        lap_rows = parse_ps(lap.get("PS", ""))
        cpids = {int(x) for x in pi.get("CPIDS", "").split() if x.isdigit()}
        container_rss = sum(r for pid, r, _c, _a in pi_rows if pid in cpids)
        pi_groups = group_ps(pi_rows, PI_GROUPS)
        lap_groups = group_ps(lap_rows, LAPTOP_GROUPS)
        if pi_rows:
            first_ps["pi"] = first_ps["pi"] or pi_groups
            last_ps["pi"] = pi_groups
        first_ps["laptop"] = first_ps["laptop"] or lap_groups
        last_ps["laptop"] = lap_groups

        row = {
            "t_s": round(now - t0, 2),
            "pi_mem_available_mb": pi_mem["available_mb"],
            "pi_mem_used_mb": pi_mem["total_mb"] - pi_mem["available_mb"],
            "pi_container_rss_mb": container_rss if cpids else math.nan,
            "pi_temp_c": temp,
            "pi_throttled": thr,
            "pi_cam_fps": fps,
            "pi_cam_clients": clients,
            "laptop_mem_available_mb": lap_mem["available_mb"],
            "laptop_mem_used_mb": lap_mem["total_mb"] - lap_mem["available_mb"],
            "gpu_mem_used_mb": gpu_used,
            "gpu_util_pct": gpu_util,
        }
        for g, d in pi_groups.items():
            row[f"pi_rss_{g}_mb"] = round(d["rss_mb"], 1)
        for g, d in lap_groups.items():
            row[f"laptop_rss_{g}_mb"] = round(d["rss_mb"], 1)

        if prev is not None:
            dt = now - prev["t"]
            if pi_cpu and prev["pi_cpu"]:
                row["pi_cpu_pct"] = cpu_percent(prev["pi_cpu"], pi_cpu)
            row["laptop_cpu_pct"] = cpu_percent(prev["lap_cpu"], lap_cpu)
            for side, net, pnet, ifaces in (("pi", pi_net, prev["pi_net"], ("wlan0", "tun0")),
                                            ("laptop", lap_net, prev["lap_net"], ("tun0", "eth0"))):
                for ifc in ifaces:
                    if ifc in net and ifc in pnet:
                        rx = (net[ifc][0] - pnet[ifc][0]) / dt
                        tx = (net[ifc][1] - pnet[ifc][1]) / dt
                        row[f"{side}_{ifc}_rx_mbps"] = rx * 8 / 1e6
                        row[f"{side}_{ifc}_tx_mbps"] = tx * 8 / 1e6
                        row[f"{side}_{ifc}_total_kBps"] = (rx + tx) / 1000.0
            rows.append(row)
        prev = {"t": now, "pi_cpu": pi_cpu, "lap_cpu": lap_cpu, "pi_net": pi_net, "lap_net": lap_net}
        n += 1
        if n % 10 == 0:
            print(f"[measure] {now - t0:5.0f}s  Pi RAM trống {pi_mem['available_mb']:.0f} MB, "
                  f"WSL RAM trống {lap_mem['available_mb']:.0f} MB, cam {fps} fps")
        time.sleep(max(0.0, args.interval - (time.monotonic() - tick)))

    ping.stop()
    elapsed = time.monotonic() - t0

    # ----- ghi CSV
    keys = sorted({k for r in rows for k in r}, key=lambda k: (k != "t_s", k))
    with open(out_dir / "samples.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow(r)

    # ----- tóm tắt
    numeric = {k: stats([r.get(k) for r in rows if isinstance(r.get(k), (int, float))])
               for k in keys if k not in ("t_s", "pi_throttled")}
    rtt = stats(ping.rtts)
    rtt["loss_pct"] = 100.0 * (1 - len(ping.rtts) / ping.sent) if ping.sent else math.nan
    proc_cpu = {}
    for side in ("pi", "laptop"):
        a, b = first_ps[side] or {}, last_ps[side] or {}
        proc_cpu[side] = {g: {"rss_mb": round(b[g]["rss_mb"], 1),
                              "cpu_pct_1core": round(100.0 * (b[g]["cpu_s"] - a.get(g, {"cpu_s": b[g]["cpu_s"]})["cpu_s"]) / elapsed, 1)}
                          for g in sorted(b, key=lambda g: -b[g]["rss_mb"])}

    flat = {
        "pi_wlan0_tx_mbps_p95": numeric.get("pi_wlan0_tx_mbps", {}).get("p95", math.nan),
        "pi_tun0_total_kBps_p95": numeric.get("pi_tun0_total_kBps", {}).get("p95", math.nan),
        "pi_cam_fps_min": numeric.get("pi_cam_fps", {}).get("min", math.nan),
        "tun_rtt_ms_p95": rtt["p95"],
        "pi_mem_available_mb_min": numeric.get("pi_mem_available_mb", {}).get("min", math.nan),
        "pi_temp_c_max": numeric.get("pi_temp_c", {}).get("max", math.nan),
        "laptop_mem_available_mb_min": numeric.get("laptop_mem_available_mb", {}).get("min", math.nan),
    }
    checks = {k: {"value": flat[k], "op": op, "limit": lim, "label": label, "pass": check(flat[k], op, lim)}
              for k, (op, lim, label) in THRESHOLDS.items()}
    throttle_msgs = sorted({m for t in throttled_seen for m in decode_throttled(t)})
    summary = {"scenario": args.scenario, "started": stamp, "duration_s": round(elapsed, 1),
               "samples": len(rows), "metrics": numeric, "tunnel_rtt_ms": rtt,
               "processes": proc_cpu, "checks": checks,
               "pi_throttled_values": sorted(throttled_seen), "pi_throttled_decoded": throttle_msgs,
               "note": args.note}
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False, default=str))
    md = render_md(summary)
    (out_dir / "summary.md").write_text(md)
    print(md)
    return 0


def _f(v, nd=1):
    return "—" if v is None or (isinstance(v, float) and math.isnan(v)) else f"{v:.{nd}f}"


def render_md(s: dict) -> str:
    m = s["metrics"]

    def line(label, key, unit, nd=1):
        st = m.get(key)
        if not st:
            return None
        return f"| {label} | {_f(st['avg'], nd)} | {_f(st['p95'], nd)} | {_f(st['max'], nd)} | {_f(st['min'], nd)} | {unit} |"

    out = [f"## Kịch bản `{s['scenario']}` — {s['duration_s']} s, {s['samples']} mẫu",
           "" if not s.get("note") else f"_{s['note']}_", "",
           "| Chỉ số | TB | p95 | max | min | đơn vị |", "|---|---|---|---|---|---|"]
    for args in [("Pi RAM đã dùng", "pi_mem_used_mb", "MB", 0), ("Pi RAM còn trống", "pi_mem_available_mb", "MB", 0),
                 ("Pi RSS container gateway", "pi_container_rss_mb", "MB", 0), ("Pi CPU", "pi_cpu_pct", "%"),
                 ("Pi nhiệt độ", "pi_temp_c", "°C"), ("Pi Wi-Fi TX", "pi_wlan0_tx_mbps", "Mbps", 2),
                 ("Pi Wi-Fi RX", "pi_wlan0_rx_mbps", "Mbps", 2), ("Pi tun0 (DDS) RX+TX", "pi_tun0_total_kBps", "KB/s"),
                 ("Camera fps", "pi_cam_fps", "fps"), ("WSL RAM đã dùng", "laptop_mem_used_mb", "MB", 0),
                 ("WSL RAM còn trống", "laptop_mem_available_mb", "MB", 0), ("WSL CPU (20 luồng)", "laptop_cpu_pct", "%"),
                 ("GPU VRAM đã dùng", "gpu_mem_used_mb", "MB", 0), ("GPU tải", "gpu_util_pct", "%", 0)]:
        ln = line(*args)
        if ln:
            out.append(ln)
    r = s["tunnel_rtt_ms"]
    out.append(f"| RTT tunnel (ping 0.2 s) | {_f(r['avg'])} | {_f(r['p95'])} | {_f(r['max'])} | {_f(r['min'])} | ms, mất {_f(r['loss_pct'])} % |")
    out += ["", "| Kiểm tra | Giá trị | Ngưỡng | Kết quả |", "|---|---|---|---|"]
    for c in s["checks"].values():
        res = {True: "ĐẠT", False: "**KHÔNG ĐẠT**", None: "không đo được"}[c["pass"]]
        out.append(f"| {c['label']} | {_f(c['value'])} | {c['op']} {c['limit']:g} | {res} |")
    if s["pi_throttled_values"]:
        out.append("")
        out.append(f"Pi get_throttled: {', '.join(s['pi_throttled_values'])} → "
                   f"{'; '.join(s['pi_throttled_decoded']) or 'bình thường'}")
    for side, title in (("pi", "Process trên Pi"), ("laptop", "Process trên laptop (WSL)")):
        procs = s["processes"].get(side) or {}
        if not procs:
            continue
        out += ["", f"| {title} | RSS MB | CPU % (1 nhân) |", "|---|---|---|"]
        for g, d in procs.items():
            out.append(f"| {g} | {d['rss_mb']:.0f} | {d['cpu_pct_1core']:.1f} |")
    return "\n".join(out) + "\n"


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--scenario", required=True, help="tên kịch bản, vd S0_gateway")
    p.add_argument("--duration", type=float, default=180.0, help="giây (mặc định 180)")
    p.add_argument("--interval", type=float, default=2.0, help="giây giữa 2 mẫu (mặc định 2)")
    p.add_argument("--note", default="", help="ghi chú đưa vào báo cáo")
    return run(p.parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
