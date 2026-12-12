#!/usr/bin/env python3
"""Test đa hướng + chuẩn hóa encoder cho robat Mecanum.

Mỗi lần chạy chương trình, robot lần lượt đi:
  1) Tiến thẳng (forward)        2) Lùi thẳng (backward)
  3) Sang trái (left)             4) Sang phải (right)
cho mỗi hướng ta ghi nhận Δcount và Δwheel_m của từng bánh từ
/robot/esp32/telemetry.

Chuẩn hóa (theo phương pháp được chọn):
  B1. Phân loại hướng: dùng quy tắc vật lý Mecanum để suy ra dấu đếm
      KỲ VỌNG của từng bánh cho mỗi hướng di chuyển.
  B2. So dấu thực tế với kỳ vọng → ra ENCDIR: bánh nào ngược dấu thì
      flip pole cho bánh đó, làm tất cả có cùng hướng tham chiếu "+".
  B3. Tính tỷ lệ hằng số per-wheel:  r_i = |Δcount_i| / |Δwheel_m_i|.
      Lý tưởng thì r_i phải bằng nhau giữa các hướng. Lấy median(r_i)
      làm chuẩn; hệ số chuẩn hóa scale_i = 1 / (r_i / median(r_all)).
  B4. Sau đó thay count thủ công bằng count đã nhân dấu & scale → mỗi
      bánh đều kể cùng một câu chuyện (cùng kỳ vọng, cùng độ dài).

   python3 scripts/encoder_direction_normalize.py --online   # chạy thật
   python3 scripts/encoder_direction_normalize.py            # chỉ hiện cách làm (screenshot)
"""

import json
import math
import statistics
import sys
import time
from collections import defaultdict

WHEEL_NAMES = ("FL", "FR", "RL", "RR")
DIRECTIONS = ("forward", "backward", "left", "right",
              "forward_left", "forward_right", "backward_left", "backward_right")

# Kỳ vọng dấu của từng bánh theo hướng chuyển động thật (luật mecanum).
EXPECTED = {
    "forward":        {"FL": +1, "FR": +1, "RL": +1, "RR": +1},
    "backward":       {"FL": -1, "FR": -1, "RL": -1, "RR": -1},
    "left":           {"FL": -1, "FR": +1, "RL": +1, "RR": -1},
    "right":          {"FL": +1, "FR": -1, "RL": -1, "RR": +1},
    "forward_left":   {"FL":  0, "FR": +1, "RL": +1, "RR":  0},
    "forward_right":  {"FL": +1, "FR":  0, "RL":  0, "RR": +1},
    "backward_left":  {"FL": -1, "FR":  0, "RL":  0, "RR": -1},
    "backward_right": {"FL":  0, "FR": -1, "RL": -1, "RR":  0},
}


def try_online_run():
    import rclpy
    from rclpy.node import Node
    from rclpy.task import Future
    from std_msgs.msg import String
    import threading

    samples = []

    class Col(Node):
        def __init__(self):
            super().__init__("enc_dir_test")
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            sensor = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.pub = self.create_publisher(String, "/robot/command", 10)
            self.sub = self.create_subscription(String, "/robot/esp32/telemetry", self.on, sensor)

        def on(self, msg):
            try:
                d = json.loads(msg.data)
            except json.JSONDecodeError:
                return
            if "encoder_count" in d and "wheel_m" in d:
                samples.append((d["encoder_count"], d["wheel_m"]))

        def send(self, text):
            m = String()
            m.data = json.dumps({"target": "both", "command": text})
            self.pub.publish(m)

    rclpy.init()
    node = Col()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    # quay về số 0 cho đỡ nhiễu
    node.send("RESETENC"); time.sleep(0.5)
    node.send("MODE,MANUAL"); time.sleep(0.5)

    moves = {
        "forward":        ["WHEELRPM,MANUAL,30,30,30,30"] * 4,
        "backward":       ["WHEELRPM,MANUAL,-30,-30,-30,-30"] * 4,
        "left":           ["WHEELRPM,MANUAL,-30,30,30,-30"] * 4,
        "right":          ["WHEELRPM,MANUAL,30,-30,-30,30"] * 4,
        "forward_left":   ["WHEELRPM,MANUAL,0,30,30,0"] * 4,
        "forward_right":  ["WHEELRPM,MANUAL,30,0,0,30"] * 4,
        "backward_left":  ["WHEELRPM,MANUAL,-30,0,0,-30"] * 4,
        "backward_right": ["WHEELRPM,MANUAL,0,-30,-30,0"] * 4,
    }
    results = {}
    for direction, raws in moves.items():
        node.send("MODE,MANUAL"); time.sleep(0.1)
        node.send("RESETENC"); time.sleep(0.3)
        samples.clear()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 10.0:
            for raw in raws:
                node.send(raw)
            time.sleep(0.2)
        node.send("STOP")
        time.sleep(1.0)
        if not samples:
            continue
        c0, m0 = samples[0]
        c1, m1 = samples[-1]
        results[direction] = (
            [c1[i] - c0[i] for i in range(4)],
            [m1[i] - m0[i] for i in range(4)],
        )
        print(f"[{direction}] Δcount={results[direction][0]}  Δm={[round(x,4) for x in results[direction][1]]}")
    node.send("STOP")
    time.sleep(0.5)
    rclpy.shutdown()
    if not results:
        print("Không thu được dữ liệu; kiểm tra launch P.")
    return results


def normalize_results(results):
    print("\n===== CHUẨN HÓA DỮ LIỆU THEO PHƯƠNG PHÁP =====")

    # --- B1/B2: dấu chiều cần flip ---
    flip = [False] * 4
    for direction, (counts, _m) in results.items():
        for i, w in enumerate(WHEEL_NAMES):
            expected = EXPECTED[direction][w]
            if counts[i] == 0 or expected == 0:
                continue  # bánh không quay hoặc expected 0 → không quyết định flip
            actual_sign = 1 if counts[i] >= 0 else -1
            if actual_sign != expected:
                flip[i] = True   # phải flip pole cho bánh này

    enclink_corrected = [1 if not flip[i] else -1 for i in range(4)]
    print("Bước 1–2: Lệnh ENCDIR sau căn chỉnh chiều: "
          + "ENCDIR," + ",".join(map(str, enclink_corrected)))

    # --- B3: per-wheel counts/meter ratio ---
    ratios = defaultdict(list)
    for direction, (counts, meters) in results.items():
        for i, w in enumerate(WHEEL_NAMES):
            if abs(meters[i]) > 1e-6:
                ratios[w].append(abs(counts[i]) / abs(meters[i]))
    global_ratios = {w: statistics.median(v) for w, v in ratios.items() if v}
    ref_ratio = statistics.median(global_ratios.values())
    print(f"\nBước 3: counts per meter (median mỗi bánh): {({w: round(r,1) for w, r in global_ratios.items()})}")
    print(f"  Mốc tham chiếu chung = median tất cả = {ref_ratio:.1f} count/m")

    print("\nBước 3 (tiếp): hệ số chuẩn hóa scale_i = ref_ratio / per-wheel ratio_i")
    scales = {}
    for i, w in enumerate(WHEEL_NAMES):
        scales[w] = ref_ratio / global_ratios[w] if global_ratios[w] else 1.0
        print(f"  {w}: scale = {scales[w]:.6f}")

    # --- B4: show example normalized result for forward run ---
    if "forward" in results and results["forward"][0] is not None:
        print("\nBước 4: Sai số đã được chuẩn hóa (ví dụ cho forward):")
        counts, meters = results["forward"]
        for i, w in enumerate(WHEEL_NAMES):
            aligned = counts[i] * enclink_corrected[i]
            scaled_m = meters[i] * scales[w]
            print(f"  {w}: count= {aligned:>6.0f}  dist_norm={scaled_m:>8.4f} m")
    print("\n=> Sau chuẩn hóa: cùng tiến đều (+) thì mọi bánh có count~bằng, distance~bằng, là bằng nhau.")


def offline_demo():
    """Hiển thị quy cách chuẩn hóa lên số liệu screenshot của bạn."""
    straight_counts = [-8643, 8635, -8398, 8683]
    straight_m = [-3.9495, 3.9458, -3.8375, 3.9678]
    results = {"forward": (straight_counts, straight_m)}
    # forward gọi mỗi bánh là + kỳ vọng, nhưng thư  run trả ngược → flip
    print(f"[forward] Δcount={straight_counts}  Δm={straight_m}")
    print("\n(Chào, tôi sẽ phân loại hướng forward, kỳ vọng + vì đi thẳng tiến.)")
    normalize_results(results)
    print("\nLưu ý: vì chỉ có một hướng (forward) nên B1–B2 cho ENCDIR chính xác, "
          "scale median từ một hướng là tốt tuy không tối ưu. Có dữ liệu nhiều hướng")
    print("thì chạy `python3 scripts/encoder_direction_normalize.py --online` để thu thập đủ.")


if __name__ == "__main__":
    if "--online" in sys.argv:
        results = try_online_run()
        if results:
            normalize_results(results)
        else:
            print("Không thu được dữ liệu — kiểm tra gateway + robot có chạy.")
    else:
        offline_demo()
