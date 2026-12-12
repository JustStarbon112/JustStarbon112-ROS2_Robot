#!/usr/bin/env python3
"""Chẩn đoán quay tại chỗ L1+R2 / L1+L2 — CHỈ ĐỌC, không phát lệnh motor.

Robot KÊ BÁNH, app đang chạy ở chế độ ĐIỀU KHIỂN (MANUAL). Chạy:
    python3 scripts/diagnose_rotation.py            # ghi 25 s
Trong lúc ghi: giữ L1+R2 khoảng 3 s, thả, rồi giữ L1+L2 khoảng 3 s.
Script tách hai đoạn quay theo lệnh tay cầm và in cho từng bánh: RPM đích (controller), PWM (STM32), RPM thật (encoder),
xung encoder — để biết bánh "đứng" mất ở tầng nào.
"""
import json
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
os.environ.setdefault("ROS_DOMAIN_ID", "17")
os.environ.setdefault("ROS_LOCALHOST_ONLY", "0")
os.environ.setdefault("ROS_DISCOVERY_SERVER", "10.200.0.1:11812")
os.environ.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", str(REPO / "tools/fastdds/laptop.xml"))
os.environ.pop("ROS_SUPER_CLIENT", None)

import rclpy  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from std_msgs.msg import String  # noqa: E402

WHEELS = ("FL", "FR", "RL", "RR")
TOPICS = ("/robot/gamepad/status", "/robot/gateway/status", "/robot/stm32/telemetry", "/robot/esp32/telemetry")


def main(seconds: float = 25.0) -> int:
    rclpy.init()
    node = rclpy.create_node("diagnose_rotation")
    log = []
    for topic in TOPICS:
        node.create_subscription(String, topic, lambda m, t=topic: log.append((time.monotonic(), t, m.data)), qos_profile_sensor_data)
    print(f"Ghi {seconds:.0f} s — giữ L1+R2 ~3 s, thả, rồi giữ L1+L2 ~3 s …", flush=True)
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        rclpy.spin_once(node, timeout_sec=0.02)
    node.destroy_node()
    rclpy.shutdown()

    last = {}
    rows = []                    # (t, wz lệnh, target, pwm, rpm_stm, rpm_esp, enc)
    for t, topic, data in sorted(log):
        try:
            last[topic] = json.loads(data)
        except json.JSONDecodeError:
            continue
        gp = last.get("/robot/gamepad/status", {})
        tw = gp.get("twist") or [0, 0, 0]
        gw = last.get("/robot/gateway/status", {})
        st = last.get("/robot/stm32/telemetry", {})
        es = last.get("/robot/esp32/telemetry", {})
        rows.append((t - t0, float(tw[2]) if len(tw) > 2 else 0.0, gp.get("pressed_buttons", []), gw.get("target_wheel_rpm"),
                     st.get("pwm"), st.get("rpm"), es.get("rpm"), es.get("encoder_count"), st.get("trim"), st.get("pid_enabled"),
                     gw.get("mode")))
    if not rows:
        print("Không nhận được dữ liệu — app có đang chạy không?")
        return 1
    print(f"\nNhận: " + ", ".join(f"{t.split('/')[-1] if 'status' not in t else t.split('/')[-2]+'/status'}={sum(1 for _, x, _ in log if x == t)}"
                               for t in TOPICS))
    print(f"Chế độ controller: {rows[-1][10]} · PID STM32: {rows[-1][9]} · trim: {rows[-1][8]}")
    for label, sign in (("L1+R2 (quay PHẢI, wz<0)", -1), ("L1+L2 (quay TRÁI, wz>0)", 1)):
        seg = [r for r in rows if r[1] * sign > 0.1]
        print(f"\n== {label}: {len(seg)} mẫu, {seg[-1][0] - seg[0][0]:.1f} s" if seg else f"\n== {label}: KHÔNG thấy lệnh này (nút tay cầm?)")
        if not seg:
            continue
        mid = seg[len(seg) // 3: max(len(seg) // 3 + 1, 2 * len(seg) // 3)]

        def avg(idx, w):
            vals = [r[idx][w] for r in mid if isinstance(r[idx], list) and len(r[idx]) == 4 and r[idx][w] is not None]
            return sum(vals) / len(vals) if vals else None
        enc0 = next((r[7] for r in seg if isinstance(r[7], list)), None)
        enc1 = next((r[7] for r in reversed(seg) if isinstance(r[7], list)), None)
        print(f"   nút: {mid[0][2]} · wz lệnh {mid[len(mid)//2][1]:+.2f} rad/s")
        print("   bánh   RPM đích  PWM STM32  RPM STM32  RPM encoder  Δxung    kết luận")
        for w, name in enumerate(WHEELS):
            tgt, pwm, rs, re = avg(3, w), avg(4, w), avg(5, w), avg(6, w)
            d = (enc1[w] - enc0[w]) if enc0 and enc1 else None
            if tgt is None or abs(tgt) < 1:
                verdict = "controller KHÔNG ra lệnh bánh này"
            elif pwm is not None and abs(pwm) < 5:
                verdict = "STM32 xuất PWM 0 (firmware: trim/PID/sàn)"
            elif re is not None and abs(re) < 3:
                verdict = "có PWM nhưng bánh đứng ⇒ driver/dây motor/cơ khí"
            elif re is not None and tgt * re < 0:
                verdict = "quay NGƯỢC chiều ⇒ cực tính motor/encoder"
            else:
                verdict = "OK"
            f = lambda v, p=1: "  —  " if v is None else f"{v:+.{p}f}"
            print(f"   {name}    {f(tgt):>7}   {f(pwm, 0):>8}   {f(rs):>8}   {f(re):>9}   {'—' if d is None else d:>6}   {verdict}")
    return 0


if __name__ == "__main__":
    sys.exit(main(float(sys.argv[1]) if len(sys.argv) > 1 else 25.0))
