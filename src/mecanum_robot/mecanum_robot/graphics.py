"""Ép OpenGL phần mềm (llvmpipe) cho RViz/Qt khi chạy trong WSLg.

WSLg đẩy OpenGL qua driver Mesa ``d3d12`` (``/usr/lib/wsl/lib/libd3d12core.so``
+ ``/dev/dxg``).  Driver này rất dễ làm TREO cả phiên WSLg sau một lúc chạy:
RViz ngừng vẽ và màn hình đứng đơ.  Renderer phần mềm ``llvmpipe`` chậm hơn
nhưng ổn định, nên hai cửa sổ RViz có thể mở hàng giờ.

Các launch file dùng ``stable_graphics_actions()`` để đặt biến môi trường này
cho tiến trình RViz mà không cần đặt toàn cục.  Trên Linux native (ví dụ máy 2)
hàm trả về rỗng nên vẫn giữ tăng tốc GPU.

Điều khiển thủ công bằng biến ``MECANUM_SOFTWARE_GL``:
    - ``0``: tắt hẳn (dùng GPU)
    - ``1``: bật cưỡng bức kể cả trên máy native
    - (không đặt): tự bật khi phát hiện đang chạy trong WSL
"""

import os
from pathlib import Path


def _running_in_wsl() -> bool:
    try:
        version = Path("/proc/version").read_text(encoding="utf-8", errors="ignore").lower()
    except OSError:
        return False
    return "microsoft" in version


def stable_graphics_env() -> dict:
    """Trả về các biến môi trường GL cần đặt (rỗng nếu không cần)."""
    mode = os.environ.get("MECANUM_SOFTWARE_GL")
    if mode == "0":
        return {}
    if mode is None and not _running_in_wsl():
        return {}
    return {
        "GALLIUM_DRIVER": "llvmpipe",
        "LIBGL_ALWAYS_SOFTWARE": "1",
        # Không chờ vblank: swapBuffers bị block là một kiểu "treo" của WSLg.
        "vblank_mode": "0",
        "__GL_SYNC_TO_VBLANK": "0",
        # Giới hạn luồng llvmpipe để chừa CPU cho các node ROS.
        "LP_NUM_THREADS": str(min(4, max(2, (os.cpu_count() or 4) // 4))),
    }


def stable_graphics_actions() -> list:
    """Các action đặt biến GL cho LaunchDescription (rỗng trên máy native)."""
    from launch.actions import SetEnvironmentVariable

    return [SetEnvironmentVariable(key, value) for key, value in stable_graphics_env().items()]
