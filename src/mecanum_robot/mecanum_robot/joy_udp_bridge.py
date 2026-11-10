"""Bridge a gamepad read on Windows into ``/joy`` inside WSL2.

WSL2 is a virtual machine: it cannot see the Bluetooth adapter of the Windows
host, has no ``bluez`` and no ``/dev/input/js*``.  So a DualShock 4 paired to
Windows is invisible to ROS running in WSL.  The practical "tunnel" is a small
user-space bridge:

    Windows (winmm/DirectInput)  --UDP/JSON-->  joy_udp_bridge  --/joy-->  driver

``tools/windows/joy_win_sender.py`` runs on Windows and streams the controller
state over UDP.  This node re-orders the payload into the same axis/button
layout the Linux kernel (``hid-playstation``) exposes, so ``config/gamepad.yaml``
keeps working whether the pad is read on Windows, on the Pi, or natively.

The node stops publishing when the stream goes stale, so ``gamepad_driver``
falls back to its own deadman/stop logic instead of holding the last command.
"""

import json
import math
import socket
import threading
import time
from typing import List, Optional, Sequence, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

from .qos import SENSOR_QOS

#: Button order advertised by the Linux kernel (``ps_gamepad_buttons``).
#: ``config/gamepad.yaml`` assumes exactly this layout.
LINUX_BUTTON_ORDER = (
    "cross", "circle", "triangle", "square",        # 0..3
    "l1", "r1", "l2", "r2",                          # 4..7
    "share", "options", "l3", "r3", "ps",            # 8..12
)

#: The Windows ``winmm``/DirectInput bitmask is enumerated starting at the
#: Square button, so the four face buttons need a small permutation to match
#: the Linux order above.  Indices >= 4 (shoulders, sticks, PS) are identical.
#: Index = Linux button index, value = ``winmm`` bit index.
WINDOWS_BUTTON_BITS = (1, 2, 3, 0, 4, 5, 6, 7, 8, 9, 10, 11, 12)

#: Fallback (centered) value reported by ``winmm`` when a POV hat is neutral.
WINDOWS_POV_CENTERED = 0xFFFF


def pov_to_axes(pov: int) -> Tuple[float, float]:
    """Convert a ``winmm`` POV hat value (hundredths of a degree) to x/y.

    ``winmm`` uses 0 = up, 9000 = right, 18000 = down, 27000 = left.  The
    returned pair matches the kernel hat convention (up = -1 on y).
    """
    if pov < 0 or pov == WINDOWS_POV_CENTERED:
        return 0.0, 0.0
    angle = math.radians((pov / 100.0) % 360.0)
    return round(math.sin(angle)), round(-math.cos(angle))


def host_payload_to_joy(
    payload: dict, *, windows_l1_bit: int = 4
) -> Tuple[List[float], List[int]]:
    """Map a Windows sender payload onto ``(axes, buttons)`` in Linux order.

    Payload contract (see ``tools/windows/joy_win_sender.py``)::

        {"axes": [X, Y, Z, R, U, V], "buttons": [0/1, ...], "pov": <degrees|-1>}

    Raw Windows axes are ``X``/``Y`` = left stick, ``Z``/``R`` = right stick.
    The result mirrors the kernel layout::

        axes:    0 LX, 1 LY, 2 L2, 3 RX, 4 RY, 5 R2, 6 DX, 7 DY
        buttons: 0 Cross,1 Circle,2 Triangle,3 Square,4 L1,5 R1,6 L2,7 R2,
                 8 Share,9 Options,10 L3,11 R3,12 PS
    """
    raw_axes = list(payload.get("axes") or [])

    def axis(index: int) -> float:
        if index >= len(raw_axes):
            return 0.0
        try:
            value = float(raw_axes[index])
        except (TypeError, ValueError):
            return 0.0
        return max(-1.0, min(1.0, value))

    left_x = axis(0)
    left_y = axis(1)
    right_x = axis(2)
    right_y = axis(3)
    pov_x, pov_y = pov_to_axes(int(payload.get("pov", -1)))
    axes = [left_x, left_y, 0.0, right_x, right_y, 0.0, float(pov_x), float(pov_y)]

    raw_buttons: Sequence = payload.get("buttons") or []
    try:
        l1_bit = max(0, min(13, int(windows_l1_bit)))
    except (TypeError, ValueError):
        l1_bit = 4
    buttons = []
    for linux_index, default_bit in enumerate(WINDOWS_BUTTON_BITS):
        # WinMM does not guarantee that a controller's physical L1 is bit 4.
        # Let the operator calibrate that source bit while keeping the ROS
        # deadman at Linux button index 4, where gamepad.yaml expects it.
        bit = l1_bit if linux_index == 4 else default_bit
        if linux_index != 4 and bit == l1_bit:
            pressed = False  # Never alias the selected deadman to another action.
        else:
            pressed = bit < len(raw_buttons) and bool(raw_buttons[bit])
        buttons.append(1 if pressed else 0)
    return axes, buttons


class JoyUdpBridge(Node):
    """Receive the Windows UDP stream and republish it as ``sensor_msgs/Joy``."""

    def __init__(self) -> None:
        super().__init__("joy_udp_bridge")
        self.declare_parameter("bind_host", "0.0.0.0")
        self.declare_parameter("port", 9978)
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("stale_timeout_s", 0.5)
        self.declare_parameter("windows_l1_bit", 4)

        self._lock = threading.Lock()
        self._axes: List[float] = [0.0] * 8
        self._buttons: List[int] = [0] * len(LINUX_BUTTON_ORDER)
        self._last_packet = 0.0
        self._packets = 0
        self._last_packets = 0
        self._last_report = time.monotonic()
        self._warned_stale = False
        self._closed = threading.Event()

        host = str(self.get_parameter("bind_host").value)
        port = int(self.get_parameter("port").value)
        self._stale_timeout = float(self.get_parameter("stale_timeout_s").value)
        self._windows_l1_bit = max(
            0, min(13, int(self.get_parameter("windows_l1_bit").value))
        )
        self._last_pressed_windows_buttons: Tuple[int, ...] = ()
        rate = max(5.0, float(self.get_parameter("publish_rate_hz").value))

        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._socket.bind((host, port))
        self._socket.settimeout(0.25)

        self._publisher = self.create_publisher(Joy, "/joy", SENSOR_QOS)
        self.create_timer(1.0 / rate, self._tick)
        self._reader = threading.Thread(target=self._receive_loop, daemon=True)
        self._reader.start()
        self.get_logger().info(
            f"joy_udp_bridge nghe UDP {host}:{port} → phát /joy; "
            "chờ dữ liệu từ joy_win_sender.py trên Windows; "
            f"WinMM L1 bit={self._windows_l1_bit}"
        )

    # ------------------------------------------------------------------ #
    # UDP receiver
    # ------------------------------------------------------------------ #
    def _receive_loop(self) -> None:
        while not self._closed.is_set():
            try:
                data, _addr = self._socket.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                payload = json.loads(data.decode("utf-8", "ignore"))
            except (ValueError, UnicodeDecodeError):
                continue
            if not isinstance(payload, dict):
                continue
            raw_buttons = payload.get("buttons") or []
            try:
                pressed_windows = tuple(
                    index for index, value in enumerate(raw_buttons[:14]) if bool(value)
                )
            except TypeError:
                pressed_windows = ()
            axes, buttons = host_payload_to_joy(
                payload, windows_l1_bit=self._windows_l1_bit
            )
            now = time.monotonic()
            with self._lock:
                self._axes = axes
                self._buttons = buttons
                self._last_pressed_windows_buttons = pressed_windows
                self._last_packet = now
                self._packets += 1
            # Only cache the latest input here. The sender can burst hundreds
            # of UDP packets per second; publishing every packet floods /joy,
            # the controller callback, and the motor UART command path.

    # ------------------------------------------------------------------ #
    # ROS publishing
    # ------------------------------------------------------------------ #
    def _tick(self) -> None:
        """Forward the newest joystick state at a bounded rate and report health."""
        now = time.monotonic()
        with self._lock:
            fresh = bool(self._last_packet) and (now - self._last_packet) <= self._stale_timeout
            packets = self._packets
            axes = list(self._axes)
            buttons = list(self._buttons)
            pressed_windows = self._last_pressed_windows_buttons

        if fresh:
            self._warned_stale = False
            message = Joy()
            message.header.stamp = self.get_clock().now().to_msg()
            message.axes = axes
            message.buttons = buttons
            self._publisher.publish(message)
        elif not self._warned_stale:
            self._warned_stale = True
            self.get_logger().warn(
                "Chưa nhận dữ liệu tay cầm từ Windows — chạy "
                "tools/windows/joy_win_sender.py (hoặc run_joy_sender.bat)."
            )

        if now - self._last_report >= 5.0:
            rate = (packets - self._last_packets) / (now - self._last_report)
            self._last_packets = packets
            self._last_report = now
            if fresh:
                self.get_logger().info(
                    f"Tay cầm UDP: ~{rate:.0f} gói/s; "
                    f"WinMM buttons={list(pressed_windows)}; "
                    f"L1 bit={self._windows_l1_bit}; "
                    f"L1 nhận={'có' if buttons[4] else 'không'}"
                )

    def destroy_node(self) -> bool:
        self._closed.set()
        try:
            self._socket.close()
        except OSError:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JoyUdpBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
