#!/usr/bin/env bash
set -e
ROOT="/home/nvidia/jetson_robot_ws"
mkdir -p "$ROOT/logs"

echo "[start_fusion_slam] Freeing /dev/ttyACM0 from web_viz monitor & stopping old SLAM/Astra nodes..."
curl -s --max-time 2 -X POST http://127.0.0.1:8080/api/uart/port \
  -H 'Content-Type: application/json' -d '{"port":"/dev/ttyGS0","baud":115200}' >/dev/null 2>&1 || true
pkill -f "fusion_slam.launch.py|sensors_and_tf.launch.py|ros_scan_node.py|astra_camera_node|c63a_imu_node.py|rf2o_laser_odometry|rgbd_odometry|ekf_node|async_slam_toolbox_node|foxglove_bridge|--role orbbec_yolo" 2>/dev/null || true
sleep 0.8

source /opt/ros/humble/setup.bash
source "$ROOT/slam_mapping/ws/install/setup.bash"
source "$ROOT/install/setup.bash"

echo "[start_fusion_slam] Launching 2D LiDAR + RGB-D + C63A IMU + EKF + SLAM Toolbox + Foxglove (8765)..."
if [ "$1" = "--fg" ]; then
  exec ros2 launch robot_fusion_bringup fusion_slam.launch.py
else
  nohup ros2 launch robot_fusion_bringup fusion_slam.launch.py </dev/null >"$ROOT/logs/fusion_slam.log" 2>&1 &
  echo "[start_fusion_slam] Started! Log: $ROOT/logs/fusion_slam.log"
  echo "[start_fusion_slam] Foxglove Studio WebSocket: ws://10.162.229.156:8765"
fi
