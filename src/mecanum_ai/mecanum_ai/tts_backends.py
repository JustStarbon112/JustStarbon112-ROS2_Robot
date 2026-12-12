"""Giọng đọc DUY NHẤT của Robot Mecanum cho ``voice_node`` (ADR-038): Microsoft HoaiMy Neural qua ``tts_server`` (venv riêng).

Không còn giọng dự phòng (VieNeu/Piper đã gỡ 2026-11-19): mạng lỗi ⇒ bỏ đọc câu đó, không bao giờ nói bằng giọng khác.
  MECANUM_TTS_VOICE   = "vi-VN-HoaiMyNeural" (mặc định) | "vi-VN-NamMinhNeural"
  MECANUM_TTS_PLAYER  = windows | wsl  (mặc định windows: phát qua trình phát gốc Windows — loa ảo WSLg làm giọng bị rè)
"""
from __future__ import annotations

import json
import os
import struct
import subprocess
import threading
from pathlib import Path

import numpy as np

TTS_VENV_PYTHON = Path(os.environ.get("MECANUM_TTS_PYTHON", "~/.venvs/mecanum_tts/bin/python")).expanduser()
DEFAULT_VOICE = os.environ.get("MECANUM_TTS_VOICE", "vi-VN-HoaiMyNeural")


def is_cloud_voice(name: str) -> bool:
    """Giọng Microsoft Neural (edge-tts) — đã sạch, không cần chỉnh âm sắc."""
    key = str(name or "").strip().lower()
    return (key.startswith("vi-vn-") and key.endswith("neural")) or key.replace(" ", "") in ("hoaimy", "namminh")
SERVER = Path(__file__).with_name("tts_server.py")


def _read_exact(stream, n: int) -> bytes:
    buf = b""
    while len(buf) < n:
        chunk = stream.read(n - len(buf))
        if not chunk:
            raise EOFError("tts_server đã dừng")
        buf += chunk
    return buf


class TtsClient:
    """Giữ một tiến trình ``tts_server.py`` thường trú; ``synth`` trả (mẫu float32, tần số) hoặc None nếu lỗi."""

    name = "hoaimy"

    def __init__(self, voice: str = DEFAULT_VOICE, python: Path = TTS_VENV_PYTHON, command: list | None = None):
        self.voice = voice
        self.command = command or [str(python), str(SERVER)]
        self.proc: subprocess.Popen | None = None
        self.lock = threading.Lock()

    def start(self) -> None:
        if self.proc is not None and self.proc.poll() is None:
            return
        env = dict(os.environ, HF_HOME=os.environ.get("HF_HOME", str(Path("~/.local/share/mecanum_ai/models/hf").expanduser())),
                   PYTHONNOUSERSITE="1")
        self.proc = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env)
        n, _sr = struct.unpack("<II", _read_exact(self.proc.stdout, 8))     # khối "sẵn sàng" (0 mẫu)
        if n:
            raise RuntimeError("tts_server trả dữ liệu lạ lúc khởi động")

    def synth(self, text: str):
        with self.lock:
            try:
                self.start()
                self.proc.stdin.write((json.dumps({"text": text, "voice": self.voice}, ensure_ascii=False) + "\n").encode())
                self.proc.stdin.flush()
                n, rate = struct.unpack("<II", _read_exact(self.proc.stdout, 8))
                if n == 0:
                    return None
                return np.frombuffer(_read_exact(self.proc.stdout, 4 * n), dtype=np.float32).copy(), int(rate)
            except (OSError, EOFError, RuntimeError, struct.error, ValueError):
                self.close()
                return None

    def close(self) -> None:
        proc, self.proc = self.proc, None
        if proc is None:
            return
        try:
            proc.stdin.close()
            proc.wait(timeout=3)
        except Exception:  # noqa: BLE001
            proc.kill()


VieneuClient = TtsClient       # tên cũ (tương thích)


class WindowsPlayer:
    """Phát WAV bằng ``System.Media.SoundPlayer`` của Windows qua một PowerShell thường trú (không khởi động lại mỗi câu).

    Đo/nghe 2026-11-18: cùng một file, phát qua loa ảo WSLg (RDP) bị rè; phát bằng trình phát Windows hết rè.
    Giao thức: ghi đường dẫn Windows của file WAV vào stdin ⇒ PowerShell phát xong (PlaySync) in "done".
    """

    SCRIPT = ("$ErrorActionPreference='Continue'; while ($true) { $p = [Console]::In.ReadLine(); if ($p -eq $null -or $p -eq '') "
              "{ break }; try { (New-Object System.Media.SoundPlayer $p).PlaySync() } catch { }; [Console]::Out.WriteLine('done'); "
              "[Console]::Out.Flush() }")

    def __init__(self):
        self.proc: subprocess.Popen | None = None
        self.tmp_dir: Path | None = None
        self.lock = threading.Lock()
        self.counter = 0

    @staticmethod
    def available() -> bool:
        import shutil
        return bool(shutil.which("powershell.exe")) and Path("/mnt/c").is_dir()

    def start(self) -> None:
        if self.proc is not None and self.proc.poll() is None:
            return
        win_tmp = subprocess.run(["powershell.exe", "-NoProfile", "-Command", "[IO.Path]::GetTempPath()"],
                                 capture_output=True, text=True, timeout=15).stdout.strip()
        self.tmp_dir = Path(subprocess.run(["wslpath", "-u", win_tmp], capture_output=True, text=True,
                                           timeout=5).stdout.strip()) / "mecanum_tts"
        self.tmp_dir.mkdir(parents=True, exist_ok=True)
        self.proc = subprocess.Popen(["powershell.exe", "-NoProfile", "-NonInteractive", "-Command", self.SCRIPT],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    def play(self, stereo_float, rate: int) -> bool:
        """Phát (chặn tới khi xong). False ⇒ không phát được (người gọi tự dùng loa WSLg)."""
        import wave
        with self.lock:
            try:
                self.start()
                self.counter = (self.counter + 1) % 8
                path = self.tmp_dir / f"say_{self.counter}.wav"
                pcm = (np.clip(np.asarray(stereo_float, dtype=np.float32), -1.0, 1.0) * 32767).astype(np.int16)
                with wave.open(str(path), "wb") as w:
                    w.setnchannels(pcm.shape[1] if pcm.ndim == 2 else 1)
                    w.setsampwidth(2)
                    w.setframerate(int(rate))
                    w.writeframes(pcm.tobytes())
                win_path = subprocess.run(["wslpath", "-w", str(path)], capture_output=True, text=True,
                                          timeout=5).stdout.strip()
                self.proc.stdin.write(win_path + "\n")
                self.proc.stdin.flush()
                return self.proc.stdout.readline().strip() == "done"
            except (OSError, subprocess.SubprocessError, ValueError):
                self.close()
                return False

    def close(self) -> None:
        proc, self.proc = self.proc, None
        if proc is not None:
            try:
                proc.stdin.write("\n")
                proc.stdin.flush()
                proc.wait(timeout=3)
            except Exception:  # noqa: BLE001
                proc.kill()


def preferred_player() -> str:
    choice = os.environ.get("MECANUM_TTS_PLAYER", "").strip().lower()
    if choice in ("windows", "wsl"):
        return choice
    return "windows" if WindowsPlayer.available() else "wsl"
