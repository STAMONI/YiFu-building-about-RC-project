# Jetson Orin Nano 功能使用手册

总目录：`~/jetson_robot_ws`（访问地址：`http://192.168.50.2:8080` 或 `http://10.162.229.156:8080`）

## 1. 一键启停全部功能（SLAM + 车道线/YOLO + FSM/UART + Web 中控台）
```bash
cd ~/jetson_robot_ws
./scripts/start_all.sh   # 一键后台启动
./scripts/stop_all.sh    # 一键全部停止
```

## 2. 按模块用法

| 功能 | 命令 | 说明 / 验证 |
| --- | --- | --- |
| **Web 自动驾驶中控台** | 浏览器打开 `http://10.162.229.156:8080` | 支持地图/点云/25cm防撞扇区、FSM状态机、手动/自动切换、WASD虚拟方向盘、Space一键急停、在线调参保存 |
| **底盘 UART 真实串口** | `./chassis_ctrl/start_autonomy.sh --real-uart --uart-port /dev/ttyTHS1` | 默认 Mock 模式；协议见 `chassis_ctrl/UART_PROTOCOL.md` |
| **录制赛道数据包** | `./scripts/record_bag.sh track1` | 录制雷达/视觉/控制话题到 `bags/track1` |
| **循环回放离线调参** | `./scripts/replay_bag.sh track1` | 进场地前离线循环回放验证 |
| **2D 雷达建图 / 定位** | `cd slam_mapping && ./scripts/start_mapping.sh mapping` | 保存地图：`./scripts/save_map.sh my_map`；RViz2：`rviz2 -d config/slam.rviz` |
| **纯视觉车道线 + YOLO** | `./vision_lane/start_lane.sh --source usb --backend auto` | 接 CSI 后改 `--source csi`；关闭 YOLO 加 `--no-yolo` |
| **环境与外设自检** | `./scripts/check_env.sh` | 一键检查网卡、串口、相机、ROS 2 包 |
