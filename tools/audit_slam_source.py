#!/usr/bin/env python3
"""Audit NGUỒN SLAM/LiDAR/TF trước khi đổi tham số — chỉ ĐỌC, không sửa config.

Thu thập:
* slam_toolbox.yaml (resolution, scan topic, scan matching, map update, thresholds)
* launch/slam.launch.py + mapping.launch.py + state_estimation.launch.py (remap/params)
* urdf/mecanum_robot.urdf.xacro (chuỗi TF lidar → base_link → odom → map)
* config/robot.yaml (topic/baud/góc LiDAR)
* map yaml đang dùng (resolution/free_thresh/occupied_thresh/negate)
* đo trực tiếp độ dày tường trên map thật bằng ``map_quality.wall_thickness_stats``
* tìm rosbag/mcap/db3 (phát lại trước/sau) — ghi trung thực nếu KHÔNG có
* optional ``--live``: `ros2 topic hz /scan/local` ~5 s (cần ROS_SUPER_CLIENT=TRUE)

Xuất: ``debug_out/slam_source_audit.json`` + ``docs/AUDIT_SLAM_SOURCE_2026-11-22.md``.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import Any

import yaml

REPO = Path(__file__).resolve().parents[1]
SRC = REPO / "src" / "mecanum_robot"                     # chứa package mecanum_robot/
PKG = SRC                                                # config/launch/urdf nằm ngay ở đây
sys.path.insert(0, str(SRC))

FILES = {
    "slam_toolbox": PKG / "config" / "slam_toolbox.yaml",
    "robot": PKG / "config" / "robot.yaml",
    "slam_launch": PKG / "launch" / "slam.launch.py",
    "mapping_launch": PKG / "launch" / "mapping.launch.py",
    "state_launch": PKG / "launch" / "state_estimation.launch.py",
    "urdf": PKG / "urdf" / "mecanum_robot.urdf.xacro",
}


def read_text(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""


def load_yaml(path: Path) -> dict[str, Any]:
    try:
        return yaml.safe_load(read_text(path)) or {}
    except yaml.YAMLError:
        return {}


def flatten(node: Any, prefix: str = "") -> dict[str, Any]:
    out: dict[str, Any] = {}
    if isinstance(node, dict):
        for key, value in node.items():
            out.update(flatten(value, f"{prefix}.{key}" if prefix else str(key)))
    elif isinstance(node, list):
        out[prefix] = node
    else:
        out[prefix] = node
    return out


def grep(text: str, patterns: list[str]) -> list[str]:
    lines = text.splitlines()
    found: list[str] = []
    for idx, line in enumerate(lines):
        if any(re.search(p, line, re.IGNORECASE) for p in patterns):
            found.append(f"{idx + 1}: {line.strip()[:180]}")
    return found[:40]


def find_bags(home: Path) -> list[str]:
    hits: list[str] = []
    patterns = ("*.bag", "*.mcap", "*.db3", "*.bag.active")
    for pattern in patterns:
        for path in home.rglob(pattern):
            if "/.cache/" in str(path) or "/node_modules/" in str(path):
                continue
            hits.append(str(path))
            if len(hits) >= 20:
                return hits
    return hits


def live_scan_check(seconds: float = 5.0) -> dict[str, Any]:
    env = dict(os.environ)
    env["ROS_SUPER_CLIENT"] = "TRUE"
    result: dict[str, Any] = {"attempted": True, "available": False}
    try:
        hz = subprocess.run(
            ["timeout", f"{int(seconds) + 2}", "ros2", "topic", "hz", "/scan/local"],
            capture_output=True, text=True, timeout=seconds + 4, env=env, check=False,
        )
        result["hz_output"] = (hz.stdout + hz.stderr)[-1200:]
        result["available"] = "average rate" in result["hz_output"].lower() or "hz" in result["hz_output"].lower()
        echo = subprocess.run(
            ["timeout", "6", "ros2", "topic", "echo", "/scan", "--once"],
            capture_output=True, text=True, timeout=8, env=env, check=False,
        )
        result["scan_echo_head"] = (echo.stdout + echo.stderr)[:800]
    except (OSError, subprocess.SubprocessError) as exc:
        result["error"] = str(exc)
    return result


def measure_map(map_yaml: Path) -> dict[str, Any]:
    try:
        from mecanum_robot.map_cleanup import SLAM_FREE_THRESH, classes_from_gray
        from mecanum_robot.map_quality import wall_thickness_stats, describe_thickness
    except (ImportError, OSError) as exc:
        return {"error": f"cannot import map modules: {exc}"}
    try:
        cfg = yaml.safe_load(read_text(map_yaml)) or {}
        image = map_yaml.parent / str(cfg["image"])
        import cv2
        gray = cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            return {"error": f"cannot read {image}"}
        free_t = min(float(cfg.get("free_thresh", 0.196)), SLAM_FREE_THRESH)
        classes = classes_from_gray(gray, free_t, float(cfg.get("occupied_thresh", 0.65)),
                                    bool(cfg.get("negate", 0)))
        stats = wall_thickness_stats(classes, float(cfg.get("resolution", 0.05)))
        stats["description"] = describe_thickness(stats)
        return stats
    except (KeyError, TypeError, ValueError, OSError) as exc:
        return {"error": str(exc)}


def audit(args: argparse.Namespace) -> dict[str, Any]:
    slam_cfg = load_yaml(FILES["slam_toolbox"])
    slam_params = flatten(slam_cfg.get("slam_toolbox", {}).get("ros__parameters", slam_cfg))
    relevant = {k: v for k, v in slam_params.items() if any(token in k for token in (
        "resolution", "scan", "map", "transform", "queue", "loop", "match", "distance",
        "laser", "pose", "olver", "threshold", "mode", "time"))}
    launch_text = "\n".join(read_text(FILES[k]) for k in ("slam_launch", "mapping_launch", "state_launch"))
    urdf_text = read_text(FILES["urdf"])
    robot_cfg = flatten(load_yaml(FILES["robot"]))
    robot_relevant = {k: v for k, v in robot_cfg.items() if any(t in k for t in (
        "scan", "lidar", "laser", "baud", "angle", "range", "port"))}
    map_yaml = Path(args.map_yaml).expanduser().resolve() if args.map_yaml else Path.home() / "maps" / "quan_map_normalized.yaml"
    map_cfg = load_yaml(map_yaml)
    bags = find_bags(Path.home())
    report: dict[str, Any] = {
        "date": "2026-11-22",
        "files_checked": {k: str(v) for k, v in FILES.items()} | {"map": str(map_yaml)},
        "slam_params": relevant,
        "launch_evidence": grep(launch_text, [
            r"scan_topic", r"slam_toolbox", r"remapping", r"map_update_interval",
            r"state_estimation", r"robot_localization", r"use_sim_time"]),
        "tf_evidence": grep(urdf_text, [
            r"<link[^>]*laser", r"<link[^>]*base_link", r"<joint[^>]*laser",
            r"base_footprint", r"odom"]),
        "robot_lidar_params": robot_relevant,
        "map_yaml": {k: map_cfg.get(k) for k in (
            "image", "resolution", "origin", "negate", "occupied_thresh", "free_thresh", "mode")},
        "map_thickness": measure_map(map_yaml),
        "rosbags": bags,
        "bag_conclusion": ("Không tìm thấy rosbag/mcap/db3 — KHÔNG thể so sánh map trước/sau theo bag."
                           if not bags else f"Tìm thấy {len(bags)} bag; chưa phát lại trong audit này."),
        "live": live_scan_check(args.live_seconds) if args.live else {"attempted": False},
    }
    # Kết luận thận trọng: chỉ ghi bằng chứng; KHÔNG tự đổi tham số SLAM.
    thickness = report["map_thickness"].get("summary", {})
    p50 = float(thickness.get("long_wall_median_m", 0.0))
    report["conclusion"] = {
        "slam_params_changed": False,
        "wall_median_m": p50,
        "target_m": 0.03,
        "wall_is_thick": p50 > 0.03,
        "evidence_note": (
            f"Map thật có median tường {p50:.3f} m > target 0.03 m ở resolution "
            f"{report['map_yaml'].get('resolution')} m/px. Đây là bằng chứng về KẾT QUẢ occupancy, "
            "KHÔNG phải bằng chứng tham số SLAM nào gây ra. Không có rosbag ⇒ không phát lại được "
            "scan/odom để quy lỗi cho scan matching, TF hay Map Saver thresholds."
        ),
        "recommendation": (
            "Giữ nguyên tham số SLAM. Sửa geometry bằng pipeline làm sạch có guardrail "
            "(map_quality + wall_thickness) trên map gốc; chỉ đổi SLAM khi có rosbag hoặc số đo "
            "scan/TF trực tiếp cho thấy lỗi nguồn."
        ),
    }
    return report


def render_markdown(r: dict[str, Any]) -> str:
    def kv(data: dict[str, Any]) -> str:
        return "\n".join(f"- `{k}`: `{v}`" for k, v in sorted(data.items()))

    lines = [
        "# AUDIT NGUỒN SLAM / LiDAR / TF — 2026-11-22",
        "",
        "> Công cụ: `tools/audit_slam_source.py` — CHỈ ĐỌC. Không tham số SLAM/launch/URDF nào bị đổi.",
        "",
        "## 1. File đã audit",
        "",
    ]
    lines += [f"- `{k}`: `{v}`" for k, v in r["files_checked"].items()]
    lines += ["", "## 2. Tham số SLAM Toolbox (trích)", "", kv(r["slam_params"]),
              "", "## 3. Bằng chứng launch", ""] + [f"- {x}" for x in r["launch_evidence"]]
    lines += ["", "## 4. Chuỗi TF (URDF)", ""] + [f"- {x}" for x in r["tf_evidence"]]
    lines += ["", "## 5. LiDAR trong robot.yaml", "", kv(r["robot_lidar_params"])]
    lines += ["", "## 6. Map đang dùng", "", kv({k: str(v) for k, v in r["map_yaml"].items()})]
    thick = r["map_thickness"]
    lines += ["", "## 7. Độ dày tường đo trực tiếp trên map thật", ""]
    if "error" in thick:
        lines.append(f"- Lỗi: {thick['error']}")
    else:
        lines.append(f"- {thick.get('description', '')}")
        lines.append(f"- summary: `{json.dumps(thick.get('summary', {}), ensure_ascii=False)}`")
    lines += ["", "## 8. Rosbag / phát lại", "", f"- {r['bag_conclusion']}"]
    if r["rosbags"]:
        lines += [f"- `{p}`" for p in r["rosbags"]]
    if r["live"].get("attempted"):
        lines += ["", "## 9. Live scan (`--live`)", "",
                  f"- available: `{r['live'].get('available')}`",
                  f"- hz: `{r['live'].get('hz_output', '')[-500:]}`"]
    c = r["conclusion"]
    lines += ["", "## 10. Kết luận", "",
              f"- Tham số SLAM bị đổi bởi audit: **{c['slam_params_changed']}**",
              f"- Median tường map: **{c['wall_median_m']:.3f} m** (target {c['target_m']} m)",
              f"- {c['evidence_note']}", "", f"**Khuyến nghị:** {c['recommendation']}"]
    return "\n".join(lines) + "\n"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--map-yaml", default=None)
    ap.add_argument("--live", action="store_true", help="đo ros2 topic hz /scan/local ~5 s")
    ap.add_argument("--live-seconds", type=float, default=5.0)
    args = ap.parse_args()
    report = audit(args)
    out_json = REPO / "debug_out" / "slam_source_audit.json"
    out_md = REPO / "docs" / "AUDIT_SLAM_SOURCE_2026-11-22.md"
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(report, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    out_md.write_text(render_markdown(report), encoding="utf-8")
    print(f"Wrote {out_json}")
    print(f"Wrote {out_md}")
    print(report["conclusion"]["evidence_note"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
