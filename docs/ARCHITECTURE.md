# VoxGuard 工程架构总览

VoxGuard 采用**双仓零侵入架构**：底层小车底座（`/home/nvidia/jetson_robot_ws`）保持只读复用，所有上层视觉、快慢双脑、安全圈与统一 Web 中控台均独立维护在 `VoxGuard` 仓库（Windows `G:\VoxGuard` ↔ Orin `~/VoxGuard`）。

## 1. 五层架构图

```text
+-----------------------------------------------------------------------------------+
| 5. 统一 Web 中控台与安全控制层 (web_console/ :8080)                                |
|    index.html + css/ + js/{safety_guard,device_switches,panel_vision,panel_lidar} |
|    server.py + module_manager.py + uart_monitor.py (HTTP 423 E-STOP / 300ms WDT)  |
+-----------------------------------------------------------------------------------+
                                        ▲
                                        │ ROS 2 话题 (common/topics.py & schemas.py)
+-----------------------------------------------------------------------------------+
| 4. 地图、禁行区与导航规划层 (lane_map/ :8081 & Nav2)                               |
|    2D SLAM (/map) + CAD 禁行区掩码 (/keepout_filter_mask) + Nav2 代价地图          |
+-----------------------------------------------------------------------------------+
                                        ▲
+-----------------------------------------------------------------------------------+
| 3. 快慢双脑智能层 (brains/)                                                        |
|    慢脑 (brains/slow_brain/): VLM (:11435) + 深度反投影 + t0 历史 TF 查询          |
|    快脑 (brains/fast_brain/): 2D 雷达欧氏聚类 + 30Hz CV-KF + 3s/10s 轨迹回溯 + GC  |
+-----------------------------------------------------------------------------------+
                                        ▲
+-----------------------------------------------------------------------------------+
| 2. 感知与硬件接入层 (perception/)                                                  |
|    CSI 弯道车道识别 (perception/lane_vision/): IPM + 9层滑窗 + 二次拟合 + 单边补全  |
|    LD06 支架遮挡滤波 (perception/lidar_filter/): /scan_raw -> /scan NaN 滤波       |
+-----------------------------------------------------------------------------------+
                                        ▲
+-----------------------------------------------------------------------------------+
| 1. 只读底座硬件层 (/home/nvidia/jetson_robot_ws — 严禁修改)                        |
|    Orbbec Astra Pro (RGB-D) | LD06 LiDAR | C63A 底盘协议 | CI1302 语音模块         |
+-----------------------------------------------------------------------------------+
```

## 2. 端口分配

| 端口 | 服务 | 所在位置 | 说明 |
| :--- | :--- | :--- | :--- |
| **`:8080`** | 统一 Web 中控台 | `web_console/server.py` | 4 器件滑块、SLAM 地图、2D 雷达、视觉/车道调试、慢脑指令、WASD/急停、UART 调试 |
| **`:8081`** | CAD 地图对齐工具 | `lane_map/scripts/web_map_aligner.py` | 拖拽/旋转 CAD 禁行区掩码并热重载 |
| **`:11435`** | 本地 VLM 推理引擎 | `llama-server`（满血 CUDA） | 供慢脑 `semantic_grounding_node.py` 调用（GBNF 约束 JSON 输出） |
| **`:8765`** | Foxglove Bridge | ROS 2 `foxglove_bridge` | 可选 3D/TF 专业可视化 |

## 3. 核心 ROS 2 话题流向（集中定义于 `common/topics.py`）

| 话题 | 消息类型 | 发布者 | 订阅者 | 用途 |
| :--- | :--- | :--- | :--- | :--- |
| `/csi_camera/image_raw` | `sensor_msgs/Image` | `csi_lane_node` | `web_console`, `slow_brain` | CSI 原始图像（慢脑备用源） |
| `/lane_detect/image_debug` | `sensor_msgs/Image` | `csi_lane_node` | `web_console` | 左右分屏车道识别调试画面 |
| `/lane_detect/state` | `std_msgs/String` (JSON) | `csi_lane_node` | `web_console` | 横向偏差、航向角、曲率、锁定状态 |
| `/camera/color/image_raw` | `sensor_msgs/Image` | `astra_camera` | `slow_brain`, `web_console` | Orbbec RGB 图像（慢脑首选源） |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | `astra_camera` | `slow_brain` | Orbbec 深度图（16UC1 mm） |
| `/scan_raw` → `/scan` | `sensor_msgs/LaserScan` | `ros_scan_node` → `scan_bracket_filter` | `fast_detector`, `slam`, `web_console` | 滤除前方 CSI 支架遮挡后的干净雷达数据 |
| `/voxguard/command` | `std_msgs/String` | `web_console` | `slow_brain` | 用户自然语言安全指令 |
| `/voxguard/semantic_anchors` | `std_msgs/String` (JSON) | `slow_brain` | `dynamic_tracker`, `web_console` | 3D 语义锚定结果（含 $t_0$ 时间戳与安全半径） |
| `/voxguard/tracker_markers` | `std_msgs/String` (JSON) | `dynamic_tracker` | `web_console` | 30Hz 追踪目标状态与安全圈 |
| `/voxguard/safety_zones_cloud` | `sensor_msgs/PointCloud2` | `dynamic_tracker` | `Nav2` | 仅含已语义锚定活跃目标的安全圈点云 |
