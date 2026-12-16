# VoxGuard — 端侧智能无人车双平台与快慢双脑导航系统

**VoxGuard** 部署于 **NVIDIA Jetson Orin Nano Super (8GB)**，采用**「一套只读车载底座 + 两大上层平台 + 纯 UART 调参解耦 + 三档资源档案」**架构，同时兼顾展厅级高可靠演示、本科生自动驾驶教学实验以及端侧 VLM 快慢双脑语义安全导航研究。

---

## 1. 总体架构：一套底座 + 两大平台

```text
+--------------------------------------------------------------------------------------+
|                            两大上层交互平台 (web_console/)                            |
|   [:8080] Apollo 平替展览旗舰驾驶舱        |     [:8081] 本科生教学实验平台            |
|   高刷态势监控 / 地图导航 / 安全联锁演示    |     一键 SLAM / 自动循迹 / 在线调参沙盒    |
+--------------------------------------------------------------------------------------+
                                         ▲
                                         │ ROS 2 话题 + 纯 UART 调参解耦协议
+--------------------------------------------------------------------------------------+
|                        上层智能与规控解耦层 (VoxGuard/)                                |
|   planning/ (路径规划)  |  control/ (横纵向控制)  |  lane_map/ (CAD 禁行区掩码)        |
|   perception/ (CSI 车道视觉 + 雷达支架滤波)  |  brains/ (按需启停的 VLM 快慢双脑)      |
+--------------------------------------------------------------------------------------+
                                         ▲
                                         │ 只读复用 (严禁修改底座源码)
+--------------------------------------------------------------------------------------+
|                   一套车载硬件底座 (/home/nvidia/jetson_robot_ws)                     |
|   LD06 2D 雷达  |  Orbbec Astra Pro 深度相机  |  MIPI CSI 摄像头  |  C63A IMU/编码器  |
+--------------------------------------------------------------------------------------+
```

### 1.1 一套车载底座（只读复用 `/home/nvidia/jetson_robot_ws`）
- **2D 激光雷达（LD06）**：提供 360° 平面扫描（`/scan_raw`），经 `perception/lidar_filter/` 滤除前方 CSI 支架遮挡后输出干净 `/scan`。
- **深度相机（Orbbec Astra Pro）**：提供对齐 RGB（`/camera/color/image_raw`）与深度图（`/camera/depth/image_raw`），支撑视觉里程计、YOLOv8 深度测距与慢脑 3D 语义反投影。
- **MIPI CSI 摄像头**：独立低延迟车道线视觉感知（`/csi_camera/image_raw` → `/lane_detect/state`）。
- **C63A 底盘与 IMU/编码器**：通过串口提供 `/imu/data`、`/c63a/status`，并接收底盘运动与调参指令。

### 1.2 两大上层平台（端口隔离）
| 端口 | 平台定位 | 目标场景 | 核心能力 |
| :--- | :--- | :--- | :--- |
| **`:8080`** | **Apollo 平替展览旗舰驾驶舱** | 展厅演示、项目汇报、远程巡检 | 全景态势监控、SLAM 建图与导航调度、车道/禁行区掩码叠加、急停联锁（HTTP 423 E-STOP / 300ms 看门狗） |
| **`:8081`** | **本科生教学实验平台** | 课程实验、算法实训、学生二次开发 | 一键启动/保存 SLAM 建图、基础视觉自动循迹、在线 PID/速度调参、模块化 ROS 2 话题观测 |

### 1.3 纯 UART 调参解耦
- 上层算法与 Web 平台通过标准化串口协议（`jetson_robot_ws/chassis_ctrl/UART_PROTOCOL.md`）及 ROS 2 话题（`/chassis/uart_tx`、`/web/params`、`/web/control`）与底层 MCU 解耦。
- 底盘参数（转向中位、限幅、PID 增益、速度上限等）可经纯 UART 在线微调与回读，无需重新烧录固件或改动底座仓库代码。

---

## 2. 系统运行档案与内存管理（8GB Orin 资源编排）

受限于 Jetson Orin Nano Super 8GB 统一内存，系统通过 `config/system_profile.yaml` 与 `scripts/switch_profile.sh` 实现三档运行模式互斥切换，避免 VLM 与高帧率导航/教学栈争抢内存：

| 档案名称 | VLM (`llama-server :11435`) | 快慢双脑节点 | 推荐前端端口 | 适用场景 |
| :--- | :---: | :---: | :---: | :--- |
| **`EXHIBITION_APOLLO`** | 停止（释放 ~3–4GB RAM） | 停止并清空安全圈点云 | `:8080` | 展览演示、高帧率 SLAM/Nav2 联调与远程巡检 |
| **`TEACHING_SANDBOX`** | 停止 | 停止并清空安全圈点云 | `:8081` | 本科生实验课、SLAM 建图与基础自动循迹教学 |
| **`VOXGUARD_AGENT`** | 按需启动（CUDA 加速） | 启动慢脑 + 30Hz 快脑追踪 | `:8080` | 自然语言动态避障与语义安全圈（`/voxguard/safety_zones_cloud`）演示 |

切换命令示例：
```bash
bash ~/VoxGuard/scripts/switch_profile.sh EXHIBITION_APOLLO
bash ~/VoxGuard/scripts/switch_profile.sh TEACHING_SANDBOX
bash ~/VoxGuard/scripts/switch_profile.sh VOXGUARD_AGENT
```

---

## 3. 四阶段推进路线

1. **第一阶段：底座固化与基础感知闭环（已完成）**
   - 完成 Jetson Orin `MAXN_SUPER` + 8GB 持久化 Swap 环境配置；只读接入 LD06、Orbbec Astra Pro、MIPI CSI 与 C63A IMU/UART 底座；打通融合 SLAM、CAD 禁行区掩码与雷达支架滤波。
2. **第二阶段：双平台架构解耦与展教一体（当前推进中）**
   - 建立 `:8080` Apollo 平替展览驾驶舱与 `:8081` 本科生教学实验平台；打通纯 UART 调参解耦接口；集成一键 SLAM 建图、地图保存与基础自动循迹入口；通过 `switch_profile.sh` 规范化内存释放与场景切换。
3. **第三阶段：规控模块解耦与离线闭环验证**
   - 在 `planning/` 与 `control/` 下沉淀独立可测试的路径规划与横纵向跟踪控制器（Pure Pursuit / Stanley / PID），对接 `eval/` 离线回放与仿真自检脚本，确保上车前完成纯离线验证。
4. **第四阶段：端侧 VLM 快慢双脑按需融合**
   - 在 `VOXGUARD_AGENT` 档案下接入本地 `llama-server` 慢脑（GBNF 约束 JSON 输出 + 深度反投影）与 30Hz 快脑雷达追踪，将语义安全约束以 `/voxguard/safety_zones_cloud` 实时注入 Nav2 代价地图。

---

## 4. 现有 SLAM 建图与基础自动循迹速查（只读底座）

> 以下脚本均位于只读底座仓库 `/home/nvidia/jetson_robot_ws`，保持原样不改，供上层双前端直接调用。

### 4.1 SLAM 建图
- **多传感器融合 SLAM（推荐，LD06 + Astra Pro + C63A IMU + EKF + SLAM Toolbox + Foxglove :8765）**：
  - 启动：`bash /home/nvidia/jetson_robot_ws/scripts/start_fusion_slam.sh`（加 `--fg` 前台运行）
  - 底层 Launch：`/home/nvidia/jetson_robot_ws/src/robot_fusion_bringup/launch/fusion_slam.launch.py`
  - 核心话题：`/scan`、`/scan_slam`、`/camera/color/image_raw`、`/camera/depth/image_raw`、`/imu/data`、`/odom_rf2o`、`/odom_rgbd`、`/odometry/filtered`、`/map`
- **纯 2D 激光 SLAM / 定位**：
  - 启动：`bash /home/nvidia/jetson_robot_ws/slam_mapping/scripts/start_mapping.sh {mapping|toolbox-localization|localization|odom|scan}`
  - 备选 RGB-D 融合：`bash /home/nvidia/jetson_robot_ws/slam_mapping/scripts/start_fusion_mapping.sh`
- **保存地图**：
  - 命令：`bash /home/nvidia/jetson_robot_ws/slam_mapping/scripts/save_map.sh <MAP_NAME>`（调用 `map_saver_cli` 与 `/slam_toolbox/serialize_map`）

### 4.2 基础自动循迹
- **视觉车道线与障碍检测**：
  - 启动：`bash /home/nvidia/jetson_robot_ws/vision_lane/start_lane.sh [--role csi_lane|orbbec_yolo|both]`
  - 话题：发布 `/lane/info`、`/csi/image_overlay`（及 `/compressed`）、`/lane/image_overlay`、`/vision/detections`；订阅 `/camera/color/image_raw`、`/camera/depth/image_raw`、`/web/params`
- **自动循迹控制节点**：
  - 启动：`bash /home/nvidia/jetson_robot_ws/chassis_ctrl/start_autonomy.sh`
  - 话题：订阅 `/lane/info`、`/vision/detections`、`/scan_slam`、`/scan`、`/web/control`、`/web/params`；发布 `/cmd_vel`、`/autonomy/state`、`/chassis/uart_tx`

---

## 5. 目录结构

```text
~/VoxGuard/
├── README.md                  # 项目统一架构基准文档（本文件）
├── VoxGuard_readme.md         # 历史迭代更新日志与基准数据
├── VoxGuard_agent.md          # Agent 交接手册
├── config/
│   └── system_profile.yaml    # 三档系统运行档案配置
├── scripts/
│   ├── switch_profile.sh      # 模式切换与 VLM 内存释放/安全圈清空脚本
│   ├── start_voxguard.sh      # 快慢双脑一键启动脚本
│   ├── stop_voxguard.sh       # 快慢双脑停止脚本
│   └── ...
├── planning/                  # 规划算法模块（预留/迭代目录）
├── control/                   # 控制算法模块（预留/迭代目录）
├── perception/                # CSI 车道视觉与雷达支架遮挡滤波
├── brains/                    # 快脑 (fast_brain) 与慢脑 (slow_brain)
├── lane_map/                  # CAD 车道线与禁行区掩码服务
├── common/                    # 集中话题定义 (topics.py) 与数据结构 (schemas.py)
├── eval/                      # 离线仿真、回放与自检脚本
└── web_console/               # 双前端 Web 服务 (:8080 / :8081)
```
