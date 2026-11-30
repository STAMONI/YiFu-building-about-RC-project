# Web 可视化控制台 (`web_viz`)

轻量级零额外依赖 Web 控制台，在 Windows 浏览器中即可实时查看 2D SLAM 地图、激光雷达点云与纯视觉车道线识别画面。

## 启动命令

```bash
cd ~/jetson_robot_ws
./web_viz/start_web_viz.sh --port 8080
```

在 Windows 浏览器访问：`http://192.168.50.2:8080`

## RViz2 备选方案

```bash
cd ~/jetson_robot_ws/slam_mapping
source scripts/env.sh
rviz2 -d config/slam.rviz
```
