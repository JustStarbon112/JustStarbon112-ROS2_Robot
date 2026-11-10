"""Helpers for using a Windows game controller inside WSL2.

WSL2 has no Bluetooth stack and no ``/dev/input/js*``, so a controller paired to
Windows can never be read directly from Ubuntu.  The supported path is a small
user-space bridge: ``tools/windows/joy_win_sender.py`` (run on Windows) streams
the pad over UDP and ``mecanum_robot.joy_udp_bridge`` republishes ``/joy``.

These helpers locate the sender, translate paths for the Windows side and build
the command line.  They are kept free of Qt/ROS imports so they stay testable.
"""

import os
import shutil
import socket
import subprocess
from pathlib import Path
from typing import Iterable, List, Optional

#: UDP port shared by ``joy_win_sender.py`` and ``joy_udp_bridge``.
DEFAULT_UDP_PORT = 9978

#: Repository-relative location of the Windows sender.
SENDER_RELATIVE = Path("tools") / "windows" / "joy_win_sender.py"


def is_wsl(release: Optional[str] = None) -> bool:
    """Return ``True`` when running inside WSL (any version).

    Passing ``release`` inspects only that kernel string (used by tests); with
    no argument the live host is probed, falling back to the WSL marker dir.
    """
    if release is not None:
        return "microsoft" in release.lower()
    live = os.uname().release if hasattr(os, "uname") else ""
    if "microsoft" in live.lower():
        return True
    return Path("/usr/lib/wsl").exists()


def find_sender_path(*search_roots: Path) -> Optional[Path]:
    """Locate ``joy_win_sender.py`` from candidate roots (cwd, module, extra)."""
    roots: List[Path] = [Path(root) for root in search_roots if root]
    roots.append(Path.cwd())
    here = Path(__file__).resolve()
    roots.extend(here.parents[:6])
    seen = set()
    for root in roots:
        if root in seen:
            continue
        seen.add(root)
        candidate = root / SENDER_RELATIVE
        if candidate.is_file():
            return candidate
    return None


def to_windows_path(path: Path) -> Optional[str]:
    """Translate a WSL path to a Windows path via ``wslpath`` (``None`` on error)."""
    try:
        result = subprocess.run(
            ["wslpath", "-w", str(path)], capture_output=True, text=True, timeout=10
        )
    except (OSError, subprocess.SubprocessError):
        return None
    translated = (result.stdout or "").strip()
    return translated or None


def windows_python() -> Optional[str]:
    """Return the Windows Python launcher reachable through WSL interop."""
    for name in ("python.exe", "py.exe", "python3.exe"):
        found = shutil.which(name)
        if found:
            return found
    return None


def local_ipv4_addresses() -> List[str]:
    """Best-effort list of this host's non-loopback IPv4 addresses."""
    addresses = set()
    try:
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.connect(("8.8.8.8", 80))
        addresses.add(probe.getsockname()[0])
        probe.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            addresses.add(info[4][0])
    except OSError:
        pass
    addresses.discard("127.0.0.1")
    return sorted(addr for addr in addresses if not addr.startswith("127."))


def sender_hosts() -> List[str]:
    """Send targets: loopback first (mirrored WSL) then every local IPv4."""
    hosts = ["127.0.0.1"]
    for address in local_ipv4_addresses():
        if address not in hosts:
            hosts.append(address)
    return hosts


def sender_command(exe: str, script_windows_path: str, hosts: Iterable[str],
                   port: int = DEFAULT_UDP_PORT) -> List[str]:
    """Build the argv used to launch the Windows sender through interop."""
    host_arg = ",".join(host for host in hosts if host) or "127.0.0.1"
    return [exe, script_windows_path, "--host", host_arg, "--port", str(port)]
