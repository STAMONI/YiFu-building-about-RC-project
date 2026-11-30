#!/usr/bin/env bash
set -e
echo "=== Network ==="
ip -br addr | grep -E "enP|wlP" || true
echo "=== Serial / LiDAR ==="
ls -l /dev/ttyUSB* /dev/serial/by-id/* 2>/dev/null || echo "[WARN] 未检测到 /dev/ttyUSB*，请检查雷达连接或 brltty 服务"
echo "=== Video / Camera ==="
ls -l /dev/video* 2>/dev/null || echo "[WARN] 未检测到 /dev/video*"
echo "=== Audio ==="
arecord -l 2>/dev/null | grep "^card" || true
echo "=== ROS 2 & SLAM Packages ==="
source /opt/ros/humble/setup.bash
if [ -f "$HOME/jetson_robot_ws/slam_mapping/ws/install/local_setup.bash" ]; then
  source "$HOME/jetson_robot_ws/slam_mapping/ws/install/local_setup.bash"
fi
for pkg in slam_toolbox rf2o_laser_odometry indoor_tf_audit; do
  ros2 pkg prefix "$pkg" >/dev/null 2>&1 && echo "[OK] $pkg" || echo "[MISSING] $pkg"
done
