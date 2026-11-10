"""Bluetooth pairing helpers for the Sony DualShock 4 gamepad.

The controller advertises itself as ``Wireless Controller``. Pairing can be
driven on the laptop running this process or on the Raspberry Pi over SSH; both
paths run the same BlueZ ``bluetoothctl`` sequence and print a machine-readable
result line (``CONNECTED:<mac>`` or ``NO_DEVICE``).
"""

import os
import re
import shlex

GAMEPAD_BLUETOOTH_NAME = "Wireless Controller"
DEFAULT_PI_HOST = os.environ.get("MECANUM_PI_HOST", "quan@192.168.137.67")

# A BlueZ line: an optional "Device " prefix, the MAC, then the name.
_DEVICE_LINE_RE = re.compile(
    r"^(?:Device\s+)?([0-9A-Fa-f]{2}(?::[0-9A-Fa-f]{2}){5})\s+(.*)$"
)

# Substrings that make a BlueZ device name look like the DualShock 4 controller.
GAMEPAD_NAME_HINTS = (
    "wireless controller",
    "dualshock",
    "dual shock",
    "sony",
    "cuh-",
    "ps4",
)


def pairing_script(name: str = GAMEPAD_BLUETOOTH_NAME, scan_seconds: int = 8) -> str:
    """Bash snippet that scans for, pairs, trusts and connects the gamepad."""
    quoted = shlex.quote(name)
    return (
        "bluetoothctl power on >/dev/null 2>&1 || true; "
        "bluetoothctl agent on >/dev/null 2>&1 || true; "
        "bluetoothctl default-agent >/dev/null 2>&1 || true; "
        f"timeout {scan_seconds + 4} bluetoothctl --timeout {scan_seconds} scan on >/dev/null 2>&1 || true; "
        f"MAC=$(bluetoothctl devices | grep -i {quoted} | head -1 | awk '{{print $2}}'); "
        'if [ -z "$MAC" ]; then echo NO_DEVICE; exit 4; fi; '
        'bluetoothctl pair "$MAC" >/dev/null 2>&1 || true; '
        'bluetoothctl trust "$MAC" >/dev/null 2>&1 || true; '
        'bluetoothctl connect "$MAC" >/dev/null 2>&1 || true; '
        'echo "CONNECTED:$MAC"'
    )


def disconnect_script(name: str = GAMEPAD_BLUETOOTH_NAME) -> str:
    quoted = shlex.quote(name)
    return (
        f"MAC=$(bluetoothctl devices | grep -i {quoted} | head -1 | awk '{{print $2}}'); "
        'if [ -n "$MAC" ]; then bluetoothctl disconnect "$MAC" >/dev/null 2>&1 || true; fi; '
        "echo DONE"
    )


def local_pair_command(name: str = GAMEPAD_BLUETOOTH_NAME) -> list:
    return ["bash", "-lc", pairing_script(name)]


def remote_pair_command(pi_host: str = DEFAULT_PI_HOST, name: str = GAMEPAD_BLUETOOTH_NAME) -> list:
    return [
        "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "-T", pi_host,
        f"bash -lc {shlex.quote(pairing_script(name))}",
    ]


def local_disconnect_command(name: str = GAMEPAD_BLUETOOTH_NAME) -> list:
    return ["bash", "-lc", disconnect_script(name)]


def remote_disconnect_command(pi_host: str = DEFAULT_PI_HOST, name: str = GAMEPAD_BLUETOOTH_NAME) -> list:
    return [
        "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "-T", pi_host,
        f"bash -lc {shlex.quote(disconnect_script(name))}",
    ]


def looks_like_gamepad(name: str) -> bool:
    """Heuristic: does a BlueZ device name look like the DualShock 4?"""
    low = (name or "").lower()
    return any(hint in low for hint in GAMEPAD_NAME_HINTS)


def list_devices_script(scan_seconds: int = 8) -> str:
    """Scan and print one ``MAC<TAB>Name`` line per known Bluetooth device."""
    return (
        "bluetoothctl power on >/dev/null 2>&1 || true; "
        "bluetoothctl agent on >/dev/null 2>&1 || true; "
        "bluetoothctl default-agent >/dev/null 2>&1 || true; "
        f"timeout {scan_seconds + 4} bluetoothctl --timeout {scan_seconds} scan on >/dev/null 2>&1 || true; "
        "bluetoothctl devices | awk '/^Device /{mac=toupper($2); name=$3; "
        'for(i=4;i<=NF;i++) name=name" "$i; print mac "\\t" name}\''
    )


def parse_device_lines(output: str) -> list:
    """Parse MAC-prefixed device lines into ``(mac, name)`` tuples.

    Accepts the ``MAC<TAB>Name`` output produced by :func:`list_devices_script`
    as well as the raw ``Device MAC Name`` form.  Likely controllers are sorted
    first so the GUI combo defaults to the pad.
    """
    devices = []
    seen = set()
    for raw in (output or "").splitlines():
        match = _DEVICE_LINE_RE.match(raw.strip())
        if not match:
            continue
        mac = match.group(1).upper()
        if mac in seen:
            continue
        seen.add(mac)
        devices.append((mac, (match.group(2) or "").strip() or mac))
    devices.sort(key=lambda item: (not looks_like_gamepad(item[1]), item[1].lower()))
    return devices


def pair_mac_script(mac: str) -> str:
    """Pair/trust/connect an explicit MAC and verify the connection."""
    quoted = shlex.quote(mac)
    return (
        "bluetoothctl power on >/dev/null 2>&1 || true; "
        "bluetoothctl agent on >/dev/null 2>&1 || true; "
        "bluetoothctl default-agent >/dev/null 2>&1 || true; "
        f"bluetoothctl pair {quoted} >/dev/null 2>&1 || true; "
        f"bluetoothctl trust {quoted} >/dev/null 2>&1 || true; "
        f"for _ in 1 2 3; do bluetoothctl connect {quoted} >/dev/null 2>&1; "
        f"if bluetoothctl info {quoted} 2>/dev/null | grep -qi 'Connected: yes'; then break; fi; sleep 1; done; "
        f"if bluetoothctl info {quoted} 2>/dev/null | grep -qi 'Connected: yes'; "
        f'then echo "CONNECTED:{mac}"; else echo "FAILED:{mac}"; fi'
    )


def local_list_command(scan_seconds: int = 8) -> list:
    return ["bash", "-lc", list_devices_script(scan_seconds)]


def remote_list_command(pi_host: str = DEFAULT_PI_HOST, scan_seconds: int = 8) -> list:
    return [
        "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "-T", pi_host,
        f"bash -lc {shlex.quote(list_devices_script(scan_seconds))}",
    ]


def local_pair_mac_command(mac: str) -> list:
    return ["bash", "-lc", pair_mac_script(mac)]


def remote_pair_mac_command(pi_host: str = DEFAULT_PI_HOST, mac: str = "") -> list:
    return [
        "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "-T", pi_host,
        f"bash -lc {shlex.quote(pair_mac_script(mac))}",
    ]
