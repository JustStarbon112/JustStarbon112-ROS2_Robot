#!/usr/bin/env python3
"""Stream a Windows game controller to WSL2 over UDP (no extra packages).

WSL2 cannot read the Windows Bluetooth stack, so a controller paired to Windows
never appears in Ubuntu/WSL.  This script runs on **Windows** with the system
Python (``py`` / ``python``), reads the pad through the legacy ``winmm``
joystick API (DirectInput, works for a Bluetooth DualShock 4) and sends a small
JSON packet to the ``joy_udp_bridge`` ROS 2 node which republishes ``/joy``.

Typical use (Windows terminal, or double-click ``run_joy_sender.bat``)::

    py joy_win_sender.py                 # auto-pick a gamepad -> 127.0.0.1:9978
    py joy_win_sender.py --list          # enumerate controllers
    py joy_win_sender.py --monitor       # print live axes/buttons (calibration)
    py joy_win_sender.py --host 192.168.1.105 --port 9978

Payload contract consumed by ``mecanum_robot/joy_udp_bridge.py``::

    {"t": <ms>, "axes": [X, Y, Z, R, U, V], "buttons": [0/1, ...], "pov": <deg|65535>}

Console output is kept ASCII-only so it works in a default cp1252 cmd.exe.
"""

import argparse
import ctypes
import json
import socket
import sys
import time
from ctypes import wintypes

for _stream in (sys.stdout, sys.stderr):
    try:
        _stream.reconfigure(encoding="utf-8", errors="replace")
    except (AttributeError, ValueError):
        pass

winmm = ctypes.WinDLL("winmm")

JOY_RETURNALL = 0xFF
JOYERR_NOERROR = 0
POV_CENTERED = 0xFFFF
NUM_BUTTONS = 14


class JOYCAPS(ctypes.Structure):
    _fields_ = [
        ("wMid", wintypes.WORD),
        ("wPid", wintypes.WORD),
        ("szPname", ctypes.c_wchar * 32),
        ("wXmin", wintypes.UINT), ("wXmax", wintypes.UINT),
        ("wYmin", wintypes.UINT), ("wYmax", wintypes.UINT),
        ("wZmin", wintypes.UINT), ("wZmax", wintypes.UINT),
        ("wNumButtons", wintypes.UINT),
        ("wPeriodMin", wintypes.UINT), ("wPeriodMax", wintypes.UINT),
        ("wRmin", wintypes.UINT), ("wRmax", wintypes.UINT),
        ("wUmin", wintypes.UINT), ("wUmax", wintypes.UINT),
        ("wVmin", wintypes.UINT), ("wVmax", wintypes.UINT),
        ("wCaps", wintypes.UINT),
        ("wMaxAxes", wintypes.UINT), ("wNumAxes", wintypes.UINT),
        ("wMaxButtons", wintypes.UINT),
        ("szRegKey", ctypes.c_wchar * 32),
        ("szOEMVxD", ctypes.c_wchar * 260),
    ]


class JOYINFOEX(ctypes.Structure):
    _fields_ = [
        ("dwSize", wintypes.DWORD),
        ("dwFlags", wintypes.DWORD),
        ("dwXpos", wintypes.DWORD), ("dwYpos", wintypes.DWORD),
        ("dwZpos", wintypes.DWORD), ("dwRpos", wintypes.DWORD),
        ("dwUpos", wintypes.DWORD), ("dwVpos", wintypes.DWORD),
        ("dwButtons", wintypes.DWORD),
        ("dwButtonNumber", wintypes.DWORD),
        ("dwPOV", wintypes.DWORD),
        ("dwReserved1", wintypes.DWORD),
        ("dwReserved2", wintypes.DWORD),
    ]


def enumerate_devices():
    """Return ``[(id, JOYCAPS), ...]`` for every present controller."""
    devices = []
    winmm.joyGetNumDevs.restype = wintypes.UINT
    for jid in range(winmm.joyGetNumDevs()):
        caps = JOYCAPS()
        if winmm.joyGetDevCapsW(ctypes.c_uint(jid), ctypes.byref(caps),
                                ctypes.sizeof(caps)) == JOYERR_NOERROR:
            devices.append((jid, caps))
    return devices


def read_device(jid):
    """Return the current ``JOYINFOEX`` or ``None`` when the pad is gone."""
    info = JOYINFOEX()
    info.dwSize = ctypes.sizeof(info)
    info.dwFlags = JOY_RETURNALL
    if winmm.joyGetPosEx(ctypes.c_uint(jid), ctypes.byref(info)) != JOYERR_NOERROR:
        return None
    return info


def normalize(value, vmin, vmax):
    """Map a raw ``winmm`` axis value onto ``-1.0..+1.0`` (up/left = -1)."""
    if vmax <= vmin:
        return 0.0
    scaled = 2.0 * (value - vmin) / (vmax - vmin) - 1.0
    return max(-1.0, min(1.0, scaled))


def payload_from(info, caps):
    axes = [
        round(normalize(info.dwXpos, caps.wXmin, caps.wXmax), 4),
        round(normalize(info.dwYpos, caps.wYmin, caps.wYmax), 4),
        round(normalize(info.dwZpos, caps.wZmin, caps.wZmax), 4),
        round(normalize(info.dwRpos, caps.wRmin, caps.wRmax), 4),
        round(normalize(info.dwUpos, caps.wUmin, caps.wUmax), 4),
        round(normalize(info.dwVpos, caps.wVmin, caps.wVmax), 4),
    ]
    buttons = [int((info.dwButtons >> bit) & 1) for bit in range(NUM_BUTTONS)]
    return {"t": int(time.time() * 1000), "axes": axes,
            "buttons": buttons, "pov": int(info.dwPOV)}


def pick_device(devices, wanted):
    """Return ``(id, caps)``: explicit id, else the first gamepad-like device."""
    if wanted is not None:
        for jid, caps in devices:
            if jid == wanted:
                return jid, caps
        return None, None
    for jid, caps in devices:
        if caps.wNumAxes >= 4 and caps.wNumButtons >= 8:
            return jid, caps
    return (devices[0] if devices else (None, None))


def cmd_list():
    devices = enumerate_devices()
    if not devices:
        print("[!] No controller found (winmm). Is it on and paired on Windows?")
        return 1
    for jid, caps in devices:
        print(f"id={jid}  name={caps.szPname!r}  axes={caps.wNumAxes}  "
              f"buttons={caps.wNumButtons}  "
              f"X[{caps.wXmin}..{caps.wXmax}] Y[{caps.wYmin}..{caps.wYmax}]")
    return 0


def cmd_monitor(jid, caps, count, interval):
    print(f"Reading controller id={jid} ({caps.szPname!r}); Ctrl+C to stop.")
    print("Move the sticks / press buttons to watch the values change.")
    last = None
    shown = 0
    try:
        while count is None or shown < count:
            info = read_device(jid)
            if info is None:
                print("!! lost connection to the controller")
                return 1
            payload = payload_from(info, caps)
            state = (tuple(payload["axes"]), tuple(payload["buttons"]), payload["pov"])
            if state != last:
                pressed = [i for i, on in enumerate(payload["buttons"]) if on]
                print("axes={}  buttons={}  pov={}".format(
                    ["{:+.2f}".format(a) for a in payload["axes"]], pressed, payload["pov"]))
                last = state
            shown += 1
            time.sleep(interval)
    except KeyboardInterrupt:
        print("\n(stopped)")
    return 0


def cmd_send(jid, caps, hosts, port, rate):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    interval = 1.0 / max(1.0, rate)
    targets = [(host.strip(), port) for host in hosts if host.strip()]
    print(f"Sending controller id={jid} ({caps.szPname!r}) to "
          f"{', '.join(f'{h}:{p}' for h, p in targets)} @ {rate:.0f} Hz")
    print("joy_udp_bridge must be running in WSL2. Ctrl+C to stop.")
    sent = 0
    try:
        while True:
            start = time.time()
            info = read_device(jid)
            if info is None:
                print("!! controller disconnected, waiting for reconnect ...")
                time.sleep(1.0)
                continue
            packet = json.dumps(payload_from(info, caps)).encode("utf-8")
            for target in targets:
                sock.sendto(packet, target)
            sent += 1
            if sent % max(1, int(rate) * 5) == 0:
                print(f"... sent {sent} packets to {len(targets)} host(s)")
            delay = interval - (time.time() - start)
            if delay > 0:
                time.sleep(delay)
    except KeyboardInterrupt:
        print(f"\n(stopped, {sent} packets total)")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description="Stream a Windows pad to WSL2 over UDP.")
    parser.add_argument("--list", action="store_true", help="list controllers then exit")
    parser.add_argument("--monitor", action="store_true", help="print live state (no sending)")
    parser.add_argument("--device", type=int, default=None, help="controller id (default auto)")
    parser.add_argument("--host", default="127.0.0.1",
                        help="WSL2 address(es), comma separated (default 127.0.0.1)")
    parser.add_argument("--port", type=int, default=9978, help="UDP port (default 9978)")
    parser.add_argument("--rate", type=float, default=250.0, help="send rate in Hz (default 250; winmm is polled so higher = lower lag)")
    parser.add_argument("--count", type=int, default=None, help="samples for --monitor")
    parser.add_argument("--interval", type=float, default=0.1, help="delay for --monitor")
    args = parser.parse_args(argv)

    if args.list:
        return cmd_list()

    devices = enumerate_devices()
    if not devices:
        print("[!] No controller found. Is it powered on and paired on Windows?")
        return 1
    jid, caps = pick_device(devices, args.device)
    if jid is None:
        print(f"[!] Controller id={args.device} not found.")
        return 1

    if args.monitor:
        return cmd_monitor(jid, caps, args.count, args.interval)
    return cmd_send(jid, caps, args.host.split(","), args.port, args.rate)


if __name__ == "__main__":
    sys.exit(main())
