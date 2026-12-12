"""Nav2 Costmap Studio — công cụ offline để sửa map, vẽ vùng chi phí ảo và xem trước costmap.

Không gửi goal, không publish ``cmd_vel``, không restart AMCL/Nav2. Mọi file lưu ra
đều là bản mới; runtime chỉ đọc các file đó ở lần bật Nav2 sau.
"""
