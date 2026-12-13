#!/bin/bash
# Dọn sạch toàn bộ node ROS 2 cũ trên laptop rồi khởi động MỘT stack
# sạch (robot_controller + Madgwick + EKF + robot_state_publisher).
#
# Nhiều phiên cũ (app.py / core.launch.py) có thể còn sống và publish trùng
# /odom_raw, /imu/data, /odom -> EKF bị nhiễu, yaw nhảy, pose sai.
WS=/home/minhquan/DoAn_XeTuHanh_ROS2
set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash" 2>/dev/null
set -u
export ROS_DOMAIN_ID=17 ROS_LOCALHOST_ONLY=0

echo "=== 1. Dung moi process ROS 2 tren laptop ==="
ps -eo pid,ppid,pgid,cmd --no-headers \
  | grep -E "ekf_node|imu_filter_madgwick_node|ros2 launch|mecanum_robot/lib|ros2 daemon" \
  | grep -v grep | awk '{print $1}' > /tmp/_ros_pids.txt
if [ -s /tmp/_ros_pids.txt ]; then
  while read -r p; do kill -9 "$p" 2>/dev/null; done < /tmp/_ros_pids.txt
  echo "  da dung $(wc -l < /tmp/_ros_pids.txt) process"
fi
sleep 4

echo "=== 2. Cho DDS het phat hien node da chet ==="
sleep 12

echo "=== 3. Khoi dong 1 stack sach ==="
cd "$WS"
setsid nohup ros2 launch mecanum_robot core.launch.py > /tmp/core_clean.log 2>&1 &
sleep 28

echo "=== 4. Kiem tra ==="
for t in /odom_raw /odom /imu/data; do
  printf "  %-12s " "$t"
  timeout 8 ros2 topic info "$t" 2>&1 | grep "Publisher count" || echo "?"
done
echo "  nodes:"
timeout 10 ros2 node list 2>&1 | grep -E "robot_controller|ekf_filter|imu_filter" | sed 's/^/    /'
