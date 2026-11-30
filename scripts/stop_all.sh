#!/usr/bin/env bash
pkill -f "slam_mapping/scripts/start_mapping.sh" 2>/dev/null || true
pkill -f "sensors/ld06/scripts/ros_scan_node.py" 2>/dev/null || true
pkill -f "slam_mapping/scripts/scan_adapter.py" 2>/dev/null || true
pkill -f "rf2o_laser_odometry_node" 2>/dev/null || true
pkill -f "async_slam_toolbox_node" 2>/dev/null || true
pkill -f "vision_lane/lane_node.py" 2>/dev/null || true
pkill -f "chassis_ctrl/autonomy_node.py" 2>/dev/null || true
pkill -f "voice_ai/voice_node.py" 2>/dev/null || true
pkill -f "web_viz/server.py" 2>/dev/null || true
fuser -k 8080/tcp 2>/dev/null || true
sleep 2
echo "[stop_all] All jetson_robot_ws services stopped."
