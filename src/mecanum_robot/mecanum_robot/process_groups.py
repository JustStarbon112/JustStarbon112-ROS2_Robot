"""Sổ ghi các nhóm tiến trình con của app (launch ROS, AI, giọng nói) để Ctrl+C luôn dọn hết.

Mỗi launch chạy ``start_new_session=True`` (Ctrl+C của terminal không tới thẳng) nên nếu bước dọn dẹp của dashboard
lỗi/treo hoặc dashboard bị giết, các nhóm thành mồ côi và chạy tiếp (gặp 2026-11-18: controller, EKF, depth, YOLO, AI còn
chạy sau Ctrl+C). Sổ này cho phép launcher gốc ``app.py`` và ``run_robot.sh --stop`` dừng chúng sau cùng.
Chỉ dùng thư viện chuẩn để launcher gốc import được trước khi source ROS.
"""
from __future__ import annotations

import os
import signal
import time
from pathlib import Path

REGISTRY = Path(os.environ.get("MECANUM_CHILD_GROUPS_FILE", "~/.cache/mecanum_robot/child_groups")).expanduser()


def group_alive(pgid: int) -> bool:
    """Nhóm còn tiến trình THẬT (bỏ qua zombie chờ cha thu hồi — ``killpg(0)`` vẫn báo sống với zombie)."""
    try:
        os.killpg(int(pgid), 0)
    except (ProcessLookupError, PermissionError):
        return False
    try:
        pids = [p for p in os.listdir("/proc") if p.isdigit()]
    except OSError:
        return True
    for pid in pids:
        try:
            with open(f"/proc/{pid}/stat", "rb") as handle:
                fields = handle.read().rsplit(b")", 1)[1].split()
        except OSError:
            continue
        # sau "(comm)": state, ppid, pgrp, …
        if len(fields) > 2 and int(fields[2]) == int(pgid) and fields[0] != b"Z":
            return True
    return False


def register(pgid: int, name: str, path: Path | None = None) -> None:
    """Ghi thêm một nhóm (pgid = pid của tiến trình khởi tạo với start_new_session)."""
    path = Path(path or REGISTRY)
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("a", encoding="utf-8") as handle:
            handle.write(f"{int(pgid)} {name.replace(' ', '_')}\n")
    except OSError:
        pass


def registered(path: Path | None = None) -> list[tuple[int, str]]:
    path = Path(path or REGISTRY)
    out = []
    try:
        for line in path.read_text(encoding="utf-8").splitlines():
            parts = line.split(maxsplit=1)
            if parts and parts[0].isdigit():
                out.append((int(parts[0]), parts[1] if len(parts) > 1 else ""))
    except OSError:
        pass
    return out


def stop_named(name: str, path: Path | None = None, **kwargs) -> list[int]:
    """Stop every registered group with an exact name and remove its entries.

    A launch leader can exit while its child nodes keep the process group
    alive.  The dashboard uses this helper before starting a new Nav2 launch
    so stale ``lifecycle_manager_*`` processes cannot race the new manager.
    """
    path = Path(path or REGISTRY)
    entries = registered(path)
    targets = [pgid for pgid, entry_name in entries if entry_name == name]
    stopped = stop_groups(targets, **kwargs)
    remaining = [(pgid, entry_name) for pgid, entry_name in entries if entry_name != name]
    if remaining:
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(
                "".join(f"{pgid} {entry_name}\n" for pgid, entry_name in remaining),
                encoding="utf-8",
            )
        except OSError:
            pass
    else:
        try:
            path.unlink()
        except OSError:
            pass
    return stopped


def stop_groups(pgids, sigint_s: float = 4.0, sigterm_s: float = 1.5) -> list[int]:
    """SIGINT (launch tự tắt sạch) → SIGTERM → SIGKILL cho mọi nhóm còn sống; trả về nhóm đã phải dừng."""
    live = [int(g) for g in dict.fromkeys(pgids) if int(g) > 1 and int(g) != os.getpgrp() and group_alive(g)]
    stopped = list(live)
    for sig, wait_s in ((signal.SIGINT, sigint_s), (signal.SIGTERM, sigterm_s), (signal.SIGKILL, 1.0)):
        live = [g for g in live if group_alive(g)]
        if not live:
            break
        for g in live:
            try:
                os.killpg(g, sig)
            except (ProcessLookupError, PermissionError):
                pass
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline and any(group_alive(g) for g in live):
            time.sleep(0.1)
    return stopped


def stop_registered(path: Path | None = None, **kwargs) -> list[tuple[int, str]]:
    """Dừng mọi nhóm trong sổ còn sống rồi xoá sổ."""
    path = Path(path or REGISTRY)
    entries = registered(path)
    names = dict(entries)
    stopped = stop_groups([g for g, _ in entries], **kwargs)
    try:
        path.unlink()
    except OSError:
        pass
    return [(g, names.get(g, "")) for g in stopped]


def reset(path: Path | None = None) -> None:
    try:
        Path(path or REGISTRY).unlink()
    except OSError:
        pass
