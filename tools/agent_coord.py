#!/usr/bin/env python3
"""Công cụ phối hợp giữa các agent làm việc trên cùng dự án robot.

MiMo-V2.6-Flash và OpenCode (tôi) cùng đụng vào:
  - Raspberry Pi (container gateway, cổng serial ESP32/STM32)
  - workspace ROS 2 trên laptop WSL2
  - tunnel SSH WSL <-> Pi

Công cụ này dùng một file trạng thái dùng chung làm "hợp đồng" nhỏ:
  * `lock`  - ai đang giữ Pi (mở serial / restart container) thì ghi tên mình vào
  * `note`  - ghi chú ngắn cho agent còn lại đọc
  * `status`- in trạng thái hiện tại

Cách dùng:
    python3 tools/agent_coord.py status
    python3 tools/agent_coord.py lock <tên> "<mô tả việc đang làm>"
    python3 tools/agent_coord.py unlock <tên>
    python3 tools/agent_coord.py note <tên> "<ghi chú>"
"""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

STATE = Path("/home/minhquan/.agent-coordination.json")
LOCK_TTL_S = 900.0  # 15 phút: sau đó lock tự hết hạn để không kẹt agent khác


def load() -> dict:
    try:
        return json.loads(STATE.read_text(encoding="utf-8"))
    except Exception:
        return {"locks": {}, "notes": []}


def save(state: dict) -> None:
    STATE.parent.mkdir(parents=True, exist_ok=True)
    STATE.write_text(json.dumps(state, indent=2, ensure_ascii=False), encoding="utf-8")


def prune(state: dict) -> dict:
    now = time.time()
    state["locks"] = {
        k: v for k, v in state.get("locks", {}).items()
        if now - float(v.get("at", 0)) < LOCK_TTL_S
    }
    state["notes"] = [n for n in state.get("notes", []) if now - float(n.get("at", 0)) < 86400]
    return state


def main(argv: list[str]) -> int:
    if not argv:
        print(__doc__)
        return 1
    cmd = argv[0]
    state = prune(load())

    if cmd == "status":
        print("=== LOCK (ai dang giu Pi) ===")
        if not state["locks"]:
            print("  (khong co ai giu - free)")
        for who, info in state["locks"].items():
            age = time.time() - float(info.get("at", 0))
            print(f"  {who}: {info.get('what', '')}  ({age:.0f}s truoc)")
        print("=== NOTE gan nhat ===")
        for note in state["notes"][-5:]:
            print(f"  [{note.get('who')}] {note.get('text')}")
        return 0

    if cmd == "lock":
        if len(argv) < 3:
            print("dung: agent_coord.py lock <ten> \"<mo ta>\"")
            return 1
        who, what = argv[1], argv[2]
        state["locks"][who] = {"what": what, "at": time.time()}
        save(state)
        print(f"[coord] {who} da giu Pi: {what}")
        return 0

    if cmd == "unlock":
        who = argv[1] if len(argv) > 1 else ""
        state["locks"].pop(who, None)
        save(state)
        print(f"[coord] {who} da tra lai Pi.")
        return 0

    if cmd == "note":
        if len(argv) < 3:
            print('dung: agent_coord.py note <ten> "<ghi chu>"')
            return 1
        who, text = argv[1], argv[2]
        state["notes"].append({"who": who, "text": text, "at": time.time()})
        save(state)
        print(f"[coord] ghi chu cua {who}: {text}")
        return 0

    print(f"lenh khong hop le: {cmd}")
    return 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
