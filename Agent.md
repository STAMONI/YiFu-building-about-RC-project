# Agent.md — 接手本项目必读（Jetson Orin Nano Super 智能车）

> 任何 AI Agent（无论在 Windows 还是 Mac 上）接手本项目前，**必须先完整阅读本文件**，再查看 `CHANGELOG.md` 最新周期。
> 最后更新：2026-11-30 14:41。**每次完成功能或架构更新后，必须同步更新本文件与 `CHANGELOG.md`！**

---

## 0. 铁律（违反即返工）

1. **单一目录**：所有代码、模型、配置、日志、文档只能放在 `/home/nvidia/jetson_robot_ws`（用户用 VS Code Remote-SSH 管理这个目录）。不要在 `~` 下另建项目目录。
2. **双文档同步**：每次改动必须同步更新：
   - `CHANGELOG.md`（按周四周期，分「解决了什么问题」与「做出了什么新东西」，编号全局连续，当前最新为 **第 34 项**）；
   - `Agent.md`（架构、端口、协议、已踩坑、待办有变化时立即更新，确保下一位 Agent 无缝接手）。
3. **前端 UI 偏好**：浅色主题（**禁止黑色/深色主题**）；视频严格 16:9 无留白（`object-fit: cover`）；单页纵向滚动，**禁止 Tab / 分页**。
4. **底盘安全**：未经用户明确确认（车已架空/场地安全），**不得发送非零速度指令**。默认只发零速帧。
5. **沟通**：用中文、简洁、务实；每个新功能都给出可直接执行的命令或 URL。
6. **改完要实测**：不要只写代码就宣布完成，必须在 Jetson 上跑起来并用 `/api/status`、`ros2 topic hz` 或日志验证。

---

## 1. 访问方式（支持 Mac & Windows）

| 项目 | 值 |
| :--- | :--- |
| 设备 | Jetson Orin Nano Super（Ubuntu 22.04 / L4T R36.4.7 / JetPack 6 / ROS 2 Humble / CUDA 12.6 / TensorRT 10.3） |
| **Mac / 电脑 Type-C 直连（推荐）** | `ssh nvidia@192.168.55.1`（C-to-C 数据线连 Jetson Type-C 口，免驱，不依赖 Wi-Fi） |
| **Wi-Fi 连接** | `ssh nvidia@10.162.229.156` |
| **网线直连（备用）** | `ssh nvidia@192.168.50.2` |
| SSH / sudo 密码 | `nvidia`（用户已授权） |
| Web 中控台 | `http://10.162.229.156:8080`（Wi-Fi）或 `http://192.168.55.1:8080`（Type-C） |
| **Foxglove Studio** | `ws://10.162.229.156:8765`（Wi-Fi）或 `ws://192.168.55.1:8765`（Type-C） |

> 后台启动服务务必使用 `nohup ... </dev/null >log 2>&1 &`，否则 SSH 会话会挂住不返回。

---

## 2. 目录结构

```
/home/nvidia/jetson_robot_ws
├── Agent.md                # 本文件（另有软链 agent.md -> Agent.md）
├── README.md / CHANGELOG.md
├── config/                 # ai_copilot.json(DeepSeek key), runtime_params.json
├── logs/                   # 所有模块日志 (fusion_slam.log, slam.log, lane_csi.log, lane_orbbec.log, voice.log, web_viz.log)
├── scripts/
│   ├── start_all.sh        # 一键启动 Web 中控台 + 普通SLAM + 双摄 + 决策 + 语音
│   ├── start_fusion_slam.sh# 一键启动 无编码器多传感器 EKF 融合建图 + Foxglove (8765)
│   └── stop_all.sh / check_env.sh / record_bag.sh / replay_bag.sh
├── src/robot_fusion_bringup/   # 无编码器多传感器融合定位与建图 ROS 2 包（colcon symlink-install）
│   ├── config/
│   │   ├── static_tf.yaml              # 独立静态 TF（含中文装车尺寸注释）
│   │   ├── ekf_fusion.yaml             # robot_localization EKF (rf2o + rgbd_odom + C63A IMU)
│   │   └── slam_toolbox_fusion.yaml    # slam_toolbox 异步建图配置
│   └── launch/
│       ├── sensors_and_tf.launch.py    # 三路传感器 + 静态 TF
│       └── fusion_slam.launch.py       # 完整 EKF 融合定位 + SLAM + Foxglove Bridge
├── sensors/                # ld06 雷达驱动, camera/astra, camera/csi
├── slam_mapping/           # 普通SLAM + RTAB-Map 融合SLAM；ws/ 下为 astra_camera & rf2o_laser_odometry
├── vision_lane/            # lane_node.py(双角色 csi_lane / orbbec_yolo), camera_source.py, models/
├── chassis_ctrl/           # c63a_protocol.py, c63a_imu_node.py, autonomy_node.py, uart_protocol.py
├── voice_ai/               # voice_node.py, asr_engine.py, ai_copilot.py, tts_speaker.py, ch340_user.py
└── web_viz/                # server.py, module_manager.py(支持 normal/rgbd_fusion/ekf_fusion), uart_monitor.py, static/index.html
```

---

## 3. 硬件与端口映射（已实测）

- **LD06 2D 雷达**：`/dev/ttyUSB0`（by-id: `usb-Silicon_Labs_CP2102...`，230400，发布 `/scan` ~10 Hz）
- **轮趣 C63A 底盘 + IMU**：`/dev/ttyACM0`（`1a86:55d4`，115200 8N1，插在第二层靠近网口的蓝色 USB-A 口）。**注意**：`/dev/ttyACM0` 不能被 `web_viz/uart_monitor` 和 `c63a_imu_node.py` 同时抢占，`start_fusion_slam.sh` 会自动先把 `web_viz` 切到 `/dev/ttyGS0`。
- **Orbbec Astra Pro 深度相机**：`2bc5:0403`（深度）+ `2bc5:0501`（RGB `/dev/video1`），ROS 2 驱动 `astra_camera` 位于 `slam_mapping/ws/install/astra_camera`（启动文件为 **`astra_pro.launch.xml`**，注意是 `.xml` 不是 `.py`）。
- **板载 CAM1 (CSI IMX219)**：**当前已按用户要求暂时注释停用**（代码与驱动保留，随时可恢复）；车道线 + YOLO + 深度测距全部由 **Orbbec Astra Pro**（`--role both`）承担。
- **AI 语音模块 CI1302**：CH340 `1a86:7523`（用户态 libusb）+ USB 声卡 `0c76:161f`。
- **Jetson Type-C 口**：纯从机（`/dev/ttyGS0` + `192.168.55.1`），连 Mac/Windows 电脑用，不能直连底盘。

---

## 4. 轮趣 C63A 通信协议与 6 轴 IMU（已与固件同事对齐，大端序，115200 8N1）

- **Orin → C63A 命令帧（11B）**：`7B | ctrl_mode(0=AUTO申请/1=监视) | safety_flag(0=允许/1=禁止) | vx_mm_s(i16 BE) | vy=0(i16) | vz_mrad_s(i16 BE) | BCC(0..8异或) | 7D`。零速+AUTO申请：`7B 00 00 00 00 00 00 00 00 7B 7D`。
- **C63A → Orin 状态帧 v1（40B，实测 20.0 Hz）**：`A5 5A 01 28` + mode/flags/tick/seq/age/d12/d13/voltage_mv/acc(i16×3,×1000)/gyro(i16×3,×1000) + CRC16(CCITT-FALSE, 0..37)。
- **C63A → Orin IMU 高频帧 v2（36B，已实测 100.1 Hz 零丢帧 `drops=0`）**：`A5 5A 02 24` + imu_tick_ms/rx_seq/量程/gyro(i16×3,rad/s×1000)/acc(i16×3,m/s²×1000) + CRC16(0..31) + seq7 + valid。
- **C63A → Orin 旧遥测（24B，实测 20.0 Hz）**：`7B ... 7D`（速度恒 0，无编码器）。
- **调试文本（~0.5 Hz）**：`#...\n`（如 `#MANUAL ... V:11373 B:0 I:1`；若见 `B:1` 欠压锁存或 `I:0`，开主电池后按一次板子 RESET 即可恢复 `B:0 I:1`）。
- **6 轴 IMU 双兼容策略**：`chassis_ctrl/c63a_imu_node.py` 优先使用 v2 100Hz 帧，当前自动用 v1 20Hz 状态帧兜底发布 `/imu/data`（实测 20.0 Hz，静止 `gyro≈[0.008,0.003,-0.001]`，`acc_z≈9.85 m/s²`）；已设 `orientation_covariance[0] = -1.0`，EKF 仅融合 `vyaw` 角速度（无磁干扰、无加速度积分漂移）。

---

## 5. 无编码器多传感器融合架构（前端已支持一键启动）

- **前端一键启动与存图**：2D SLAM 地图窗口底部提供 **`一键开启 EKF 融合扫描建图`**、**`保存当前地图`**（`POST /api/map/save`，导出标准 ROS 2 `.pgm` + `.yaml` 至 `~/jetson_robot_ws/maps/`）与 **`停止建图`**；顶部「2D 雷达建图」卡片支持 `普通SLAM` / `深度+雷达融合` / `EKF多传感+Foxglove` 三种模式一键切换。
- **TF 树（实测完整无断裂）**：`map --(slam_toolbox)--> odom --(ekf_filter_node)--> base_link --> {laser_frame, camera_link, imu_link}`
- **两路独立里程计（均关闭 `publish_tf`）**：
  - `rf2o_laser_odometry`：`/scan` → `/odom_rf2o`（~10 Hz，EKF 融合 `vx, vy`）
  - `rtabmap_odom/rgbd_odometry`：`/camera/color/image_raw` + `/camera/depth/image_raw` → `/odom_rgbd`（EKF 融合 `vx, vy` 抗退化）
- **IMU**：`c63a_imu_node.py` → `/imu/data`（EKF 融合 `vyaw`）
- **EKF**：`robot_localization/ekf_node`（`two_d_mode: true`）→ `/odometry/filtered` + `odom → base_link`
- **建图 + 可视化**：`slam_toolbox` → `/map`；`foxglove_bridge` → `ws://10.162.229.156:8765`

---

## 6. 已踩过的坑（务必避开）

- `pgrep/pkill -f "--role xxx"` 必须写 `pgrep -f -- "pattern"`。
- `server.py` 锁必须是 `threading.RLock()`，否则 `get_status()` 死锁。
- `colcon build` 必须加 `PYTHONNOUSERSITE=1`。
- `astra_camera` 启动文件是 `astra_pro.launch.xml`（用 `AnyLaunchDescriptionSource`）。
- `ros_scan_node.py` 只接受 `--port`，设置坐标系用 `--ros-args -p frame_id:=laser_frame`。
- OpenCV `CAP_V4L2` 需传整数索引（`1` 而非 `"/dev/video1"`）。
- `nvarguscamerasrc` 报 `Failed to create CaptureSession` 时执行 `sudo systemctl restart nvargus-daemon`。

---

## 7. 下一步待办

1. 车架空后测试 11B `7B ... 7D` 下行速度/舵机控制，并将 `chassis_ctrl/autonomy_node.py` 接入真实 C63A 串口控制（与 `c63a_imu_node.py` 合并为单串口收发节点，避免双进程抢 `/dev/ttyACM0`）。
2. 根据实际装车尺寸微调 `src/robot_fusion_bringup/config/static_tf.yaml` 中的 `(x, y, z, yaw)`。
