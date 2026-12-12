"""Raspberry Pi device bridge.

This node deliberately contains no navigation, kinematics or avoidance logic.  It
only moves newline-delimited serial frames between physical ports and ROS topics.
"""

import json
import math
import threading
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .control_logic import (
    direction_sensor_indices,
    laser_sector_clearances_cm,
    rpm4_command,
)
from .qos import COMMAND_QOS, ENCODER_QOS, HARDWARE_LINK_QOS, SENSOR_QOS

try:
    import serial
except ImportError as exc:  # pragma: no cover
    raise RuntimeError("Thiếu pyserial: apt install python3-serial") from exc


class SerialEndpoint:
    # ESP32 V4 asserts the USB-UART reset circuit when its serial port opens
    # and spends 600 ms in setup(). Commands written during that interval are
    # silently lost because the firmware has not started reading Serial yet.
    BOOT_SETTLE_S = 0.75

    def __init__(self, path: str, baud: int, label: str):
        self.path = path
        self.baud = baud
        self.label = label
        self.port: Optional[serial.Serial] = None
        self.buffer = bytearray()
        self.last_attempt = 0.0
        self.connected_since = 0.0
        self.last_rx = 0.0
        # UART bytes (including boot text) do not prove that the MCU is
        # publishing usable telemetry. Track valid JSON frames separately.
        self.last_telemetry_rx = 0.0
        self.last_telemetry_fw = ""
        self.error = "chưa kết nối"

    @property
    def connected(self) -> bool:
        return self.port is not None and self.port.is_open

    def connect_if_due(self) -> None:
        if self.connected or time.monotonic() - self.last_attempt < 2.0:
            return
        self.last_attempt = time.monotonic()
        try:
            self.port = serial.Serial(self.path, self.baud, timeout=0, write_timeout=0.1)
            # pyserial asserts DTR and RTS on open.  On ESP32 dev boards the
            # auto-reset circuit maps DTR=1/RTS=1 to "hold EN low", i.e. the MCU
            # stays in reset and never emits telemetry even though the USB-UART
            # bridge is present.  De-assert both so the chip runs normally.
            try:
                self.port.dtr = False
                self.port.rts = False
            except (OSError, serial.SerialException):
                pass
            self.port.reset_input_buffer()
            self.connected_since = time.monotonic()
            self.error = ""
        except (OSError, serial.SerialException) as exc:
            self.port = None
            self.connected_since = 0.0
            self.error = str(exc)

    def close_with_error(self, exc: Exception) -> None:
        self.error = str(exc)
        self.last_telemetry_rx = 0.0
        if self.port is not None:
            try:
                self.port.close()
            except Exception:
                pass
        self.port = None
        self.connected_since = 0.0
        self.buffer.clear()

    def boot_settled(self) -> bool:
        """True once a newly opened MCU UART has had time to boot."""
        return (
            self.connected
            and self.connected_since > 0.0
            and time.monotonic() - self.connected_since >= self.BOOT_SETTLE_S
        )

    def set_baud(self, baud: int) -> bool:
        """Change the live UART rate without reopening/resetting the ESP32."""
        if not self.connected or baud <= 0:
            return False
        if self.baud == baud:
            return True
        try:
            self.port.baudrate = baud
            self.port.reset_input_buffer()
            self.buffer.clear()
            self.baud = baud
            return True
        except (OSError, serial.SerialException, ValueError) as exc:
            self.error = str(exc)
            return False

    def read_lines(self):
        self.connect_if_due()
        if not self.connected:
            return []
        try:
            waiting = self.port.in_waiting
            if waiting:
                self.buffer.extend(self.port.read(min(waiting, 4096)))
            if len(self.buffer) > 32768:
                raise RuntimeError(f"Bộ đệm {self.label} vượt giới hạn")
            lines = []
            while b"\n" in self.buffer:
                line, _, remaining = self.buffer.partition(b"\n")
                self.buffer = bytearray(remaining)
                if line.strip():
                    lines.append(line.decode("utf-8", errors="replace").strip())
            if lines:
                self.last_rx = time.monotonic()
            return lines
        except (OSError, serial.SerialException, RuntimeError) as exc:
            self.close_with_error(exc)
            return []

    def write_line(self, value: str) -> bool:
        self.connect_if_due()
        if not self.connected or "\n" in value or "\r" in value:
            return False
        try:
            self.port.write((value + "\n").encode("ascii"))
            return True
        except (OSError, serial.SerialException, UnicodeEncodeError) as exc:
            self.close_with_error(exc)
            return False


def telemetry_frames(line: str):
    """Split concatenated JSON telemetry packets from a UART line."""
    decoder = json.JSONDecoder()
    frames = []
    cursor = 0
    while cursor < len(line):
        start = line.find("{", cursor)
        if start < 0:
            break
        try:
            value, end = decoder.raw_decode(line, start)
        except json.JSONDecodeError:
            cursor = start + 1
            continue
        cursor = end
        if isinstance(value, dict) and "src" in value:
            frames.append(json.dumps(value, separators=(",", ":")))
    # UART boot messages, truncated packets and noise are not telemetry.  Do
    # not forward them to the controller's strict JSON parser.
    return frames


class HardwareBridge(Node):
    """Transparent Pi bridge; decisions are made by the laptop controller."""

    def __init__(self):
        super().__init__("hardware_bridge")
        self.declare_parameter("esp32_port", "/dev/robot_esp32")
        self.declare_parameter("stm32_port", "/dev/serial0")
        # Separate baud rates: the ESP32 sits behind a CP2102 USB-UART that is
        # rock-solid at 921600, while the STM32 rides the Pi mini-UART (ttyS0)
        # whose current firmware/config runs at 115200. At 115200 a 520-byte ESP32 frame
        # blocked the port ~45 ms (90%% of its 50 ms period), starving command
        # RX.  At 921600 that frame is ~5.7 ms (~11%%).
        self.declare_parameter("esp32_baud", 921600)
        self.declare_parameter("stm32_baud", 115200)
        # Fallback single baud (kept for old config files); if set it overrides
        # the two per-board rates so a stale launch file cannot desync.
        self.declare_parameter("baud", 0)
        # ENCDIR fixes encoder quadrature direction of all four wheels at
        # every boot.  "-1,1,-1,1" flips FL and RL so every wheel counts
        # the same sign for a forward move, validated on 2026-10-06.
        self.declare_parameter("esp32_encdir", "-1,1,-1,1")
        self.declare_parameter("lidar_yaw_offset_deg", 180.0)
        # ADR-153: deadman — không nhận lệnh/HB laptop quá ngưỡng ⇒ SAFETY,1.
        self.declare_parameter("laptop_link_timeout_s", 0.45)
        self.lidar_yaw_offset = math.radians(float(self.get_parameter("lidar_yaw_offset_deg").value))
        legacy_baud = int(self.get_parameter("baud").value)
        esp_baud = int(self.get_parameter("esp32_baud").value)
        stm_baud = int(self.get_parameter("stm32_baud").value)
        if legacy_baud > 0:
            # An old config forced one baud for both ports; honour it verbatim so
            # a launch file that still says baud:=115200 keeps working.
            esp_baud = stm_baud = legacy_baud
        self.esp = SerialEndpoint(str(self.get_parameter("esp32_port").value), esp_baud, "ESP32")
        self.stm = SerialEndpoint(str(self.get_parameter("stm32_port").value), stm_baud, "STM32")
        # ESP32 firmware has existed in the field at both 115200 and 921600
        # baud. Source code alone cannot prove which binary is flashed. Start
        # with the configured rate, then scan known rates if the UART is active
        # but no valid ESP32 JSON telemetry is decoded.
        self.esp_baud_candidates = tuple(dict.fromkeys(
            [esp_baud, 115200, 460800, 230400]
        ))
        self.esp_baud_index = 0
        self.esp_baud_changed = False
        self.last_esp_baud_change = time.monotonic()
        self.esp_initialized = False
        self.stm_initialized = False
        self.last_safety_value = None
        self.last_safety_write = 0.0
        # ESP32 applies ENCDIR before publishing RPM. Relay those normalized
        # values unchanged; laptop ENCPOL4 is identity for the same reason.
        self.encoder_polarity = [1, 1, 1, 1]
        # Low-pass EMA state for RPM4 relay — smooths encoder noise so the
        # STM32 PID doesn't chase high-frequency jitter.  alpha=0.8 → ~1.25-
        # sample memory (~25ms at 20Hz).  The ESP32 side already delivers
        # median+LPF-filtered rpm (measured open-loop std 0.1-0.35), so a
        # heavier EMA only adds group delay: alpha=0.4 (~125ms extra lag)
        # pushed the closed-loop phase margin negative and made the speed
        # loop ring at its crossover (~0.7s period, kp=1.0 unstable).
        self.rpm_filtered = [0.0, 0.0, 0.0, 0.0]
        self.rpm_filter_alpha = 0.8
        self.last_esp_data = {}
        self.last_esp_frame_time = 0.0
        self.esp_frame_sequence = 0
        self.lidar_cm = (None, None, None, None)
        self.last_scan_time = 0.0
        # Encoder counts are safety-relevant input to the laptop's odometry.
        # Use reliable delivery with a one-frame history so short UDP losses
        # across the tunnel are repaired without building a stale backlog.
        self.esp_rx = self.create_publisher(String, "/robot/bridge/esp32/rx", ENCODER_QOS)
        self.stm_rx = self.create_publisher(String, "/robot/bridge/stm32/rx", HARDWARE_LINK_QOS)
        self.status_pub = self.create_publisher(String, "/robot/hardware/status", HARDWARE_LINK_QOS)
        self.create_subscription(String, "/robot/bridge/esp32/tx", lambda m: self.esp.write_line(m.data), COMMAND_QOS)
        # ADR-153: laptop gửi HB 10 Hz + WHEELRPM qua topic này; mốc thời gian dùng cho deadman.
        self.laptop_link_timeout_s = max(0.2, float(self.get_parameter("laptop_link_timeout_s").value))
        self.last_laptop_cmd_time = 0.0
        self.laptop_link_lost = False
        self.create_subscription(String, "/robot/bridge/stm32/tx", self.on_stm_tx, COMMAND_QOS)
        self.create_subscription(String, "/robot/bridge/pi/tx", self.on_pi_command, COMMAND_QOS)
        # ADR-118: safety must never depend on the filtered/decimated stream
        # that the laptop receives.  /scan_full is the raw 360-ray Pi-local
        # scan; scan_throttle only cleans the copy sent over the tunnel.
        self.create_subscription(LaserScan, "/scan_full", self.on_scan, SENSOR_QOS)
        self.lock = threading.Lock()
        self.started = time.monotonic()
        self.last_silent_warn = 0.0
        # Theo dõi STM32 reset/treo: áp lại TEL,500 + WATCHDOG khi telemetry dày (vừa reset) hoặc có lại sau im lặng.
        from .stm32_health import Stm32Health
        self.stm_health = Stm32Health()
        self.last_esp_probe = 0.0
        # Let the first boot/telemetry window elapse before a recovery is
        # eligible; a zero timestamp would look like an expired cooldown.
        self.last_esp_recovery = time.monotonic() - 30.0
        self.esp_recovery_count = 0
        # 50 Hz is plenty for the 921600-baud ESP32 / 115200-baud STM32 links (20 Hz/2 Hz
        # telemetry) and cuts a full Pi core of idle polling at 500 Hz, which
        # was tripping the Pi's under-voltage/throttling protection.
        self.create_timer(0.02, self.poll)
        self.create_timer(0.20, self.publish_status)
        self.get_logger().info(
            f"Pi I/O bridge only: ESP32={self.esp.path}@{esp_baud}, STM32={self.stm.path}@{stm_baud}"
        )

    def poll(self) -> None:
        with self.lock:
            for line in self.esp.read_lines():
                for frame in telemetry_frames(line):
                    # Add an ordered Pi-side sequence to old firmware frames.
                    # The laptop can account for cumulative encoder deltas
                    # spanning packets lost on the DDS/tunnel hop.
                    try:
                        payload = json.loads(frame)
                    except json.JSONDecodeError:
                        payload = None
                    if isinstance(payload, dict) and payload.get("src") == "esp32":
                        self.esp.last_telemetry_rx = time.monotonic()
                        self.esp.last_telemetry_fw = str(payload.get("fw", "unknown"))
                        if self.esp_baud_changed:
                            self.esp_initialized = False
                            self.esp_baud_changed = False
                            self.get_logger().info(
                                f"ESP32 telemetry hợp lệ ở {self.esp.baud} baud; "
                                "đã khóa tốc độ UART này."
                            )
                        self.esp_frame_sequence = (self.esp_frame_sequence + 1) & 0xFFFFFFFF
                        payload["bridge_seq"] = self.esp_frame_sequence
                        frame = json.dumps(payload, separators=(",", ":"))
                    self.relay_safety_interlock(frame)
                    self.esp_rx.publish(String(data=frame))
            # A serial port can remain open after the ESP32 has reset, lost
            # firmware, or stopped transmitting. GETCFG is a read-only
            # telemetry request supported by the installed bridge firmware;
            # use it sparingly to recover a missed startup frame and to make
            # the failure visible without restarting the hardware gateway.
            now = time.monotonic()
            esp_age = (
                float("inf") if not self.esp.last_telemetry_rx
                else now - self.esp.last_telemetry_rx
            )
            esp_silent_age = (
                (now - self.esp.connected_since)
                if self.esp.connected and not self.esp.last_telemetry_rx
                else esp_age
            )
            # If baud scanning and GETCFG cannot restore valid telemetry,
            # recover the ESP32 USB-UART session itself. Opening this CP2102
            # port toggles the ESP32 reset circuit; send STOP to the motor
            # controller first and rate-limit recovery to avoid reset loops.
            if (
                self.esp.connected
                and self.esp.boot_settled()
                and esp_silent_age > 8.0
                and now - self.last_esp_recovery >= 30.0
            ):
                self.stm.write_line("STOP")
                self.esp.set_baud(self.esp_baud_candidates[0])
                self.esp_baud_index = 0
                self.esp_baud_changed = False
                self.esp.close_with_error(
                    RuntimeError("ESP32 telemetry mất quá 8 giây; đang khôi phục UART an toàn")
                )
                self.esp_initialized = False
                self.last_esp_recovery = now
                self.last_esp_baud_change = now
                self.last_esp_probe = 0.0
                self.esp_recovery_count += 1
                self.last_safety_value = None
                self.get_logger().error(
                    "ESP32 không có telemetry hợp lệ sau khi dò baud; đã gửi STOP "
                    "cho STM32 và sẽ mở lại riêng UART ESP32 để phục hồi."
                )
                esp_age = float("inf")
            if (
                self.esp.boot_settled()
                and esp_age > 2.0
                and now - self.last_esp_baud_change >= 1.5
            ):
                self.esp_baud_index = (self.esp_baud_index + 1) % len(self.esp_baud_candidates)
                candidate_baud = self.esp_baud_candidates[self.esp_baud_index]
                if self.esp.set_baud(candidate_baud):
                    self.esp_baud_changed = True
                    self.last_esp_baud_change = now
                    self.last_esp_probe = 0.0
                    self.get_logger().warning(
                        f"ESP32 telemetry chưa hợp lệ; thử UART {candidate_baud} baud "
                        f"(đang dò {len(self.esp_baud_candidates)} cấu hình an toàn)."
                    )
                else:
                    self.last_esp_baud_change = now
            if (
                self.esp.boot_settled()
                and esp_age > 2.0
                and now - self.last_esp_probe >= 2.0
            ):
                self.esp.write_line("GETCFG")
                self.last_esp_probe = now
            for line in self.stm.read_lines():
                for frame in telemetry_frames(line):
                    if '"src":"stm32"' in frame.replace(" ", ""):
                        self.stm_health.frame(time.monotonic())
                    self.stm_rx.publish(String(data=frame))
            reason = self.stm_health.should_reconfigure(time.monotonic()) if self.stm_initialized else ""
            if reason:
                # Chỉ cấu hình (không STOP/PIDEN) ⇒ không phá phiên đang chạy; telemetry dày làm STM32 mất byte WHEELRPM.
                self.stm.write_line("WATCHDOG,1,300")
                self.stm.write_line("TEL,500")
                self.get_logger().warning(f"{reason} — đã đặt lại STM32: watchdog 300 ms, telemetry 2 Hz (TEL,500).")
            self.initialize_safe_defaults()

    def relay_safety_interlock(self, line: str) -> None:
        """Fuse ESP32 and LiDAR locally instead of round-tripping over Wi-Fi."""
        try:
            data = json.loads(line)
        except json.JSONDecodeError:
            return
        # UART input can contain a valid JSON scalar (for example a stray
        # boot/status byte sequence such as ``1``).  It is not an ESP32
        # telemetry object; ignore it instead of letting the timer callback
        # crash the entire hardware bridge on ``data.get(...)``.
        if not isinstance(data, dict):
            return
        if data.get("src") != "esp32":
            return
        if "safety_stop" in data:
            self.last_esp_data = data
            self.last_esp_frame_time = time.monotonic()
            self.apply_safety_interlock()
        self.relay_rpm_feedback(data.get("rpm"))

    def relay_rpm_feedback(self, rpm) -> None:
        """Feed the STM32 wheel-speed loop straight from the ESP32 encoder frame.

        The STM32's PID/CCC runs at 50 Hz on measuredRPM; before this relay
        the feedback made a Wi-Fi round trip through the laptop (~50-100 ms
        plus jitter), so the loop chased stale data and the wheels tracked at
        visibly different speeds.  Relaying it here keeps the loop local
        (USB -> Pi -> UART, ~2 ms) exactly like the safety interlock above.

        A 1st-order EMA low-pass (alpha=0.4) smooths the encoder noise that
        FR/RL/RR exhibit (open-loop fb_std 16-26 vs FL 0.4).  Without it the
        STM32 PID chases every jitter spike → visible stutter, especially FR.
        """
        if rpm is None:
            return
        a = self.rpm_filter_alpha
        try:
            parsed = [float(rpm[i]) for i in range(4)]
        except (TypeError, ValueError, IndexError):
            # malformed frame — relay raw so the loop never goes blind
            command = rpm4_command(rpm, self.encoder_polarity)
            if command is not None:
                self.stm.write_line(command)
            return
        # commit only after the whole frame parses (no partial state)
        for i in range(4):
            self.rpm_filtered[i] = a * parsed[i] + (1.0 - a) * self.rpm_filtered[i]
        command = rpm4_command(self.rpm_filtered, self.encoder_polarity)
        if command is not None:
            self.stm.write_line(command)

    def on_pi_command(self, msg: String) -> None:
        """Pi-local configuration pushed by the laptop controller."""
        parts = msg.data.strip().split(",")
        if not parts or parts[0].upper() != "ENCPOL4" or len(parts) != 5:
            return
        try:
            signs = [int(float(value)) for value in parts[1:5]]
        except ValueError:
            return
        if any(sign not in (-1, 1) for sign in signs):
            return
        if signs != self.encoder_polarity:
            self.encoder_polarity = signs
            self.get_logger().info(
                f"Đã nhận cực tính encoder cho relay RPM4: {self.encoder_polarity}"
            )

    def on_scan(self, msg: LaserScan) -> None:
        self.lidar_cm = laser_sector_clearances_cm(
            msg.ranges, msg.angle_min, msg.angle_increment,
            msg.range_min, msg.range_max, angle_offset_rad=self.lidar_yaw_offset,
        )
        self.last_scan_time = time.monotonic()
        self.apply_safety_interlock()

    def on_stm_tx(self, msg: String) -> None:
        self.last_laptop_cmd_time = time.monotonic()
        self.stm.write_line(msg.data)
        if self.laptop_link_lost:
            # Lệnh mới đã tới: gỡ deadman ngay, không chờ khung ESP32/scan kế tiếp.
            self.apply_safety_interlock()

    def laptop_link_stale(self, now: float) -> bool:
        """ADR-153: tunnel đứng ⇒ STM32 vẫn chạy lệnh bánh cuối (RPM4/SAFETY của Pi làm mới watchdog)."""
        stale = now - self.last_laptop_cmd_time > self.laptop_link_timeout_s
        if stale != self.laptop_link_lost:
            self.laptop_link_lost = stale
            if stale and self.last_laptop_cmd_time > 0.0:
                self.get_logger().warning(
                    f"Mất lệnh laptop {now - self.last_laptop_cmd_time:.2f}s (tunnel đứng) — SAFETY,1 dừng bánh [ADR-153].")
            elif not stale:
                self.get_logger().info("Lệnh laptop có lại — gỡ deadman [ADR-153].")
        return stale

    def local_safety_stop(self, now: float) -> bool:
        data = self.last_esp_data
        if not data or now - self.last_esp_frame_time > 0.30:
            return True
        # ADR-153: kiểm tra TRƯỚC nhánh MANUAL — Nav2 cũng gửi WHEELRPM,MANUAL.
        if self.laptop_link_stale(now):
            return True
        # Manual mode gives the operator full authority. The STM32 command
        # watchdog still stops the motors if the control link disappears.
        if int(data.get("mode", 0)) == 1:
            return False
        if bool(data.get("safety_stop", True)):
            return True
        pwm = int(data.get("motion_pwm", 0))
        if int(data.get("mode", 0)) == 0 or pwm <= 0:
            return True
        angle = float(data.get("motion_angle", 0.0))
        omega = abs(float(data.get("motion_omega", 0.0)))
        indices = range(4) if omega > 0.05 else direction_sensor_indices(angle)
        values = data.get("sensor_cm", [])
        valid = data.get("sensor_ok", [])
        stops = data.get("stop_cm", [25.0, 18.0, 18.0, 20.0])
        lidar_fresh = now - self.last_scan_time <= 0.35
        for index in indices:
            ultrasonic = None
            if index < len(values) and index < len(valid) and bool(valid[index]) and values[index] is not None:
                ultrasonic = float(values[index])
            lidar = self.lidar_cm[index] if lidar_fresh else None
            threshold = float(stops[index])
            if ultrasonic is not None and ultrasonic <= threshold:
                return True
            if lidar is not None and lidar <= threshold:
                return True
            if ultrasonic is None and lidar is None:
                return True
        return False

    def apply_safety_interlock(self) -> None:
        now = time.monotonic()
        value = self.local_safety_stop(now)
        if value != self.last_safety_value or now - self.last_safety_write >= 0.20:
            if self.stm.write_line(f"SAFETY,{1 if value else 0}"):
                self.last_safety_value = value
                self.last_safety_write = now

    def initialize_safe_defaults(self) -> None:
        """Apply deterministic safe settings once after each serial reconnect."""
        if not self.esp.connected:
            self.esp_initialized = False
        elif not self.esp_initialized and self.esp.boot_settled():
            self.esp.write_line("STOP")
            encdir = str(self.get_parameter("esp32_encdir").value).strip()
            if encdir:
                self.esp.write_line(f"ENCDIR,{encdir}")
            self.esp.write_line("TEL,50")
            self.esp.write_line("SERVO,170,90,10")
            self.esp.write_line("SERVO_POS,90")
            self.esp_initialized = True
            self.get_logger().info(f"ESP32 initialized: STOP, ENCDIR,{encdir}, telemetry 20 Hz, servo center")

        if not self.stm.connected:
            self.stm_initialized = False
            self.last_safety_value = None
        elif not self.stm_initialized:
            self.stm.write_line("STOP")
            self.stm.write_line("PIDEN,0")
            self.stm.write_line("WATCHDOG,1,300")
            # TEL,500 (2 Hz) là chống lỗi WHEELRPM-corruption: sendTelemetry()
            # blocking khiến STM32 không đọc RX trong ~20-30 ms → overrun mất
            # byte → dòng WHEELRPM bị cắt ghép với RPM4 → target rác (-6/0/
            # giá trị RPM4) → bánh giật. Stress 100 lệnh: TEL,100 → 12 episode
            # hỏng (std RL ±12), TEL,500 → 0 episode (std ±0.3). Telemetry chỉ
            # là chẩn đoán — PID dùng RPM4 relay từ ESP32 (20 Hz, độc lập).
            self.stm.write_line("TEL,500")
            self.stm_initialized = True
            self.get_logger().info("STM32 initialized: STOP, PID off, watchdog 300 ms, telemetry 2 Hz (TEL,500 — chống mất byte RX)")

    def publish_status(self) -> None:
        now = time.monotonic()
        data = {
            "src": "pi_hardware_bridge",
            "role": "io_only",
            "safety_relay": "esp32_to_stm32_local",
            "rpm_relay": "esp32_to_stm32_local",
            "encoder_polarity": list(self.encoder_polarity),
            "safety_stop": self.last_safety_value,
            "lidar_age_s": None if not self.last_scan_time else round(now - self.last_scan_time, 3),
            "lidar_cm": self.lidar_cm,
            # ONLINE means a valid ESP32 telemetry frame was received
            # recently, not merely that Linux opened the USB serial device.
            "esp32_connected": (
                self.esp.connected
                and self.esp.last_telemetry_rx > 0.0
                and now - self.esp.last_telemetry_rx < 3.0
            ),
            "esp32_port_open": self.esp.connected,
            "esp32_baud": self.esp.baud,
            "esp32_baud_candidates": list(self.esp_baud_candidates),
            "esp32_uart_recovery_count": self.esp_recovery_count,
            "stm32_connected": self.stm.connected,
            "esp32_age_s": (
                None if not self.esp.last_telemetry_rx
                else round(now - self.esp.last_telemetry_rx, 3)
            ),
            "esp32_uart_age_s": None if not self.esp.last_rx else round(now - self.esp.last_rx, 3),
            "esp32_fw": self.esp.last_telemetry_fw or None,
            "stm32_age_s": None if not self.stm.last_rx else round(now - self.stm.last_rx, 3),
            "stm32_silent_s": (None if self.stm_health.silent_s(now) is None
                               else round(self.stm_health.silent_s(now), 2)),
            "stm32_telemetry_hz": round(self.stm_health.rate_hz(now), 1),
            "esp32_error": self.esp.error,
            "stm32_error": self.stm.error,
        }
        self.status_pub.publish(String(data=json.dumps(data, separators=(",", ":"))))
        # A connected USB-UART bridge proves the cable, not the MCU.  Surface a
        # silent board once so the operator checks power/firmware/TX wiring
        # instead of hunting the ROS graph.
        if now - self.started > 8.0 and now - self.last_silent_warn > 10.0:
            esp_silent = (
                self.esp.connected
                and (
                    not self.esp.last_telemetry_rx
                    or now - self.esp.last_telemetry_rx >= 3.0
                )
            )
            stm_silent = self.stm.connected and not self.stm.last_rx
            silent = (["ESP32 telemetry"] if esp_silent else [])
            if stm_silent:
                silent.append("STM32")
            stm_gap = self.stm_health.silent_s(now)
            if self.stm.connected and stm_gap is not None and stm_gap > 3.0:
                # STM32 đã từng gửi rồi im lặng (treo/brown-out) — trước đây không có cảnh báo nào.
                self.get_logger().warning(
                    f"STM32 im lặng {stm_gap:.0f} s (từng có telemetry) — bấm RESET STM32, kiểm tra nguồn/pin và dây TX/RX."
                )
                self.last_silent_warn = now
            if silent:
                self.get_logger().warning(
                    "Cổng serial đã mở nhưng không nhận telemetry hợp lệ từ: "
                    + ", ".join(silent)
                    + " — đã gửi GETCFG cho ESP32; kiểm tra nguồn, firmware/baud và dây TX/RX."
                )
                self.last_silent_warn = now

    def destroy_node(self):
        if rclpy.ok():
            self.stm.write_line("STOP")
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HardwareBridge()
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
