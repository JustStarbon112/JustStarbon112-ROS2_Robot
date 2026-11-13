#!/usr/bin/env python3
"""labview.py - máy chủ nhận dữ liệu AI ảo và điều khiển xe vận chuyển hàng (Raspberry Pi).

Giao thức (giống demo.vi): mỗi tin là 1 dòng JSON kết thúc bằng \r\n, ví dụ
    {"id": 7, "class": "RED", "confidence": 0.93}
Phản hồi: 1 dòng JSON ngay lập tức, ví dụ
    {"id":7,"status":"QUEUED","cmd":"BIN_1","queue":1}
status: QUEUED | BUSY (hàng đợi đầy) | LOW_CONF | ERROR (JSON hỏng / class lạ)

Chạy thử (KHÔNG điều khiển động cơ):   python3 labview.py
Chạy xe thật:                          python3 labview.py --real
Chạy nhanh để thử luồng:               python3 labview.py --scale 0.05
Ctrl+C = dừng khẩn cấp (tắt động cơ, xóa hàng đợi).
"""
import argparse, csv, json, os, queue, socket, threading, time
from datetime import datetime

# ============ CẤU HÌNH - CẦN CHỈNH THEO XE VÀ SA BÀN THẬT ============
PORT = 5001
MIN_CONF = 0.5          # confidence thấp hơn -> xe không chạy
QUEUE_MAX = 5           # tối đa 5 lệnh chờ, đầy thì trả BUSY
SPEED = 0.6             # tốc độ động cơ 0..1 (giữ thấp khi thử lần đầu)
MAX_STEP_S = 5.0        # một bước di chuyển không được dài quá số giây này
CMD = {"RED": "BIN_1", "GREEN": "BIN_2", "DEFECT": "REJECT"}

# Chân GPIO (BCM) - ĐÂY LÀ SỐ TẠM, đổi theo mạch điều khiển động cơ của bạn
MOTOR_PINS = {"left": (17, 18), "right": (22, 23)}   # (tiến, lùi) mỗi bên

# Đường đi từ vị trí xuất phát tới từng ô chứa (đơn vị: giây). SỐ TẠM, phải đo/chỉnh trên sa bàn thật.
# Bước: forward/backward (đi thẳng/lùi), left/right (quay tại chỗ), pick (lấy hàng), drop (thả hàng)
ROUTES_OUT = {
    "BIN_1":  [("pick", 1.0), ("forward", 1.5), ("left", 0.6),  ("forward", 1.0), ("drop", 1.0)],
    "BIN_2":  [("pick", 1.0), ("forward", 2.5),                                   ("drop", 1.0)],
    "REJECT": [("pick", 1.0), ("forward", 1.5), ("right", 0.6), ("forward", 1.0), ("drop", 1.0)],
}
# Đường về được tự sinh: đảo thứ tự các bước đi và đổi chiều (tiến<->lùi, trái<->phải).
INVERSE = {"forward": "backward", "backward": "forward", "left": "right", "right": "left"}
MOVES = set(INVERSE)

def build_route(cmd):
    out = ROUTES_OUT[cmd]
    back = [(INVERSE[a], t) for a, t in reversed(out) if a in MOVES]
    return out + back

# ============ LỚP ĐỘNG CƠ ============
class MockMotors:
    """Chế độ mô phỏng: chỉ in ra màn hình, KHÔNG làm quay động cơ."""
    def drive(self, left, right): print(f"      [motor-mô-phỏng] trái={left:+.2f} phải={right:+.2f}")
    def stop(self): print("      [motor-mô-phỏng] DỪNG")
    def close(self): pass

class RealMotors:
    def __init__(self):
        from gpiozero import Motor          # cài: sudo apt install python3-gpiozero
        self.l = Motor(forward=MOTOR_PINS["left"][0],  backward=MOTOR_PINS["left"][1],  pwm=True)
        self.r = Motor(forward=MOTOR_PINS["right"][0], backward=MOTOR_PINS["right"][1], pwm=True)
    def _set(self, m, v):
        (m.forward if v >= 0 else m.backward)(abs(v)) if v else m.stop()
    def drive(self, left, right): self._set(self.l, left); self._set(self.r, right)
    def stop(self): self.l.stop(); self.r.stop()
    def close(self): self.stop(); self.l.close(); self.r.close()

# ============ XE ============
class Car:
    def __init__(self, motors, scale, logger):
        self.m, self.scale, self.log = motors, scale, logger
        self.q = queue.Queue(maxsize=QUEUE_MAX)
        self.estop = threading.Event()
        self.busy = False
        threading.Thread(target=self._worker, daemon=True).start()

    def submit(self, job):
        try: self.q.put_nowait(job); return True
        except queue.Full: return False

    def emergency_stop(self):
        self.estop.set()
        while not self.q.empty():
            try: self.q.get_nowait()
            except queue.Empty: break
        self.m.stop()

    def _wait(self, seconds):
        return not self.estop.wait(seconds * self.scale)   # False nếu bị dừng khẩn cấp

    def _do(self, action, t):
        t = min(t, MAX_STEP_S)
        if action == "forward":   self.m.drive(SPEED, SPEED)
        elif action == "backward": self.m.drive(-SPEED, -SPEED)
        elif action == "left":    self.m.drive(-SPEED, SPEED)
        elif action == "right":   self.m.drive(SPEED, -SPEED)
        else:                     self.m.stop()      # pick / drop / wait: đứng yên, chờ cơ cấu
        ok = self._wait(t)
        self.m.stop()
        return ok

    def _worker(self):
        while True:
            job = self.q.get()
            self.busy = True
            self.log("START", job)
            ok = True
            for action, t in build_route(job["cmd"]):
                print(f"   xe: {action:<8} {t:.1f}s")
                if not self._do(action, t): ok = False; break
            self.m.stop()
            self.busy = False
            self.log("DONE" if ok else "ABORTED", job)
            print(f"   xe: {'XONG' if ok else 'BỊ DỪNG'} id={job['id']} -> {job['cmd']}")

# ============ MÁY CHỦ TCP ============
def xu_ly(line, car, logger):
    try:
        d = json.loads(line)
        cls, conf, id_ = d["class"], float(d["confidence"]), d.get("id", 0)
    except Exception:
        logger("ERROR_JSON", {"id": "", "cmd": "DECODE_ERROR", "raw": line})
        return {"id": 0, "status": "ERROR", "cmd": "DECODE_ERROR"}
    cmd = CMD.get(cls, "UNKNOWN")
    job = {"id": id_, "class": cls, "confidence": conf, "cmd": cmd, "raw": line}
    if cmd == "UNKNOWN":
        logger("ERROR_CLASS", job); return {"id": id_, "status": "ERROR", "cmd": cmd}
    if conf < MIN_CONF:
        logger("LOW_CONF", job); return {"id": id_, "status": "LOW_CONF", "cmd": cmd}
    if not car.submit(job):
        logger("BUSY", job); return {"id": id_, "status": "BUSY", "cmd": cmd}
    logger("QUEUED", job)
    return {"id": id_, "status": "QUEUED", "cmd": cmd, "queue": car.q.qsize()}

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--real", action="store_true", help="điều khiển động cơ thật qua GPIO")
    ap.add_argument("--scale", type=float, default=1.0, help="nhân thời gian (0.05 = chạy nhanh để thử)")
    ap.add_argument("--port", type=int, default=PORT)
    a = ap.parse_args()

    logdir = os.path.join(os.path.expanduser("~"), "log_xe"); os.makedirs(logdir, exist_ok=True)
    lf = open(os.path.join(logdir, "log_xe.csv"), "w", newline="", encoding="utf-8-sig")
    lw = csv.writer(lf); lw.writerow(["time", "event", "id", "class", "confidence", "cmd", "raw"])
    def logger(ev, job):
        lw.writerow([datetime.now().strftime("%H:%M:%S"), ev, job.get("id", ""), job.get("class", ""),
                     job.get("confidence", ""), job.get("cmd", ""), job.get("raw", "")]); lf.flush()

    motors = RealMotors() if a.real else MockMotors()
    car = Car(motors, a.scale, logger)
    print(f"[*] {'XE THẬT' if a.real else 'MÔ PHỎNG (không quay động cơ)'} - lắng nghe cổng {a.port} - log: {lf.name}")

    srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", a.port)); srv.listen(5)
    try:
        while True:
            conn, addr = srv.accept()
            print(f"[+] Kết nối từ {addr}")
            buf = b""
            try:
                with conn:
                    while True:
                        data = conn.recv(1024)
                        if not data: break
                        buf += data
                        while b"\n" in buf:
                            raw, buf = buf.split(b"\n", 1)
                            line = raw.decode("utf-8", "replace").strip()
                            if not line: continue
                            rep = xu_ly(line, car, logger)
                            print(f"[<-] {line}\n[->] {rep}")
                            conn.sendall((json.dumps(rep, separators=(",", ":")) + "\r\n").encode())
            except OSError as e:
                print(f"[-] Lỗi kết nối: {e}")
            print("[-] Bên gửi đã ngắt kết nối. Xe hoàn tất các lệnh đã nhận.")
    except KeyboardInterrupt:
        print("\n[!] DỪNG KHẨN CẤP")
    finally:
        car.emergency_stop(); motors.close(); lf.close(); srv.close()

if __name__ == "__main__":
    main()
