# 智能车 & VoxGuard 统一 Agent 交接文档（优先读取）

> **致后续接手的 Agent（Windows / Mac 通用）**：在开始任何开发、调试或部署操作前，**必须先完整阅读本文件**（若涉及小车底座历史细节，再查阅 `~/jetson_robot_ws/CHANGELOG.md` 最新周期）。
> 本文件为统一合并版，同步维护于 `~/jetson_robot_ws/Agent.md`（软链 `agent.md`）与 `~/VoxGuard/VoxGuard_agent.md`（本机 `G:\VoxGuard\VoxGuard_agent.md`）。每次完成阶段性任务后，请同步更新本文件及对应工程文档。
> 最后更新：2026-12-08

---

## 0. 工作铁律与双仓边界（违反即返工）

1. **双仓严格隔离（零侵入原则）**：
   - **小车底座主工程**（底盘/传感器/SLAM/视觉/语音/Web中控）：全部位于 `/home/nvidia/jetson_robot_ws`（GitHub: `STAMONI/YiFu-building-about-RC-project`）。
   - **VoxGuard 工程**（VLM 3D 语义锚定、双图分离 CAD 禁行区掩码、Nav2 扩展）：全部位于 Orin `/home/nvidia/VoxGuard` 与 Windows `G:\VoxGuard`（GitHub: `STAMONI/VoxGuard`）。
   - **严禁**因 VoxGuard 开发修改 `/home/nvidia/jetson_robot_ws` 原有代码；不要在 `~` 下另建第三个项目目录；Windows 端 Ollama 与模型权重必须严格存放在 `G:\VoxGuard_Ollama`（零占用 C 盘）。
2. **双文档同步**：
   - 改动 `jetson_robot_ws` 时，同步更新 `~/jetson_robot_ws/CHANGELOG.md`（周四周期，分「解决了什么问题」与「做出了什么新东西」，编号全局连续，当前最新为 **第 45 项**）与本文件。
   - 改动 `VoxGuard` 时，同步更新 `VoxGuard_readme.md` 与本文件并推送至 GitHub。
3. **前端 UI 偏好（`web_viz`）**：浅色主题（**禁止黑色/深色主题**）；视频严格 16:9 无留白（`object-fit: cover`）；单页纵向滚动，**禁止 Tab / 分页**。
4. **底盘安全**：未经用户明确确认（车已架空/场地安全），**不得发送非零速度指令**，默认只发零速帧。
5. **沟通与实测**：用中文、简洁、务实；每个新功能给出可直接执行的命令或 URL；改完必须在 Jetson 上实测并用 `/api/status`、`ros2 topic hz` 或日志验证，不写明文密码到仓库。

---

## 1. 硬件访问、网络拓扑与系统环境

### 1.1 访问方式（支持 Windows & Mac）
| 项目 | 地址 / 命令 | 说明 |
| :--- | :--- | :--- |
| **有线千兆直连（首选）** | `ssh jetson-eth`（`nvidia@192.168.50.2`） | Windows 网口 `192.168.50.1/24` ↔ Orin `enP8p1s0` `192.168.50.2/24`（已配 `~/.ssh/id_ed25519` 免密，1 Gbps） |
| **Type-C 直连（Mac/PC 推荐）** | `ssh nvidia@192.168.55.1` | C-to-C 线连 Jetson Type-C 口，免驱，不依赖 Wi-Fi |
| **Tailscale 无线直连（推荐）** | `ssh nvidia@100.109.116.59` | 跨校园网隔离固定 IP |
| **校园 Wi-Fi（外网/备用）** | `ssh nvidia@10.162.229.156` | `wlP1p1s0`（已永久关闭省电模式；下载慢时可用 `ssh -R 7897:127.0.0.1:7897 jetson-eth` 借用本地代理） |
| **一体化 Web 中控台** | `http://192.168.50.2:8080` | 由 `~/VoxGuard/web_console/server.py` 统一监听 `:8080`（原 `:8082` 已退役）；集成原小车中控 + 快慢双脑 + CSI 多源切换 + 一键启动（`--keep-web`）+ E-STOP 锁存（`HTTP 423`）+ 300ms 看门狗 |
| **Foxglove Studio** | `ws://192.168.50.2:8765` | 实时查看 `/map`、`/scan`、`/keepout_filter_mask`、`/lane_markings_vis`、TF 与 3D Marker |
| **网页版地图对齐工具** | `http://192.168.50.2:8081` | 拖拽/旋转 CAD 掩码并热重载到 Foxglove（仅在可信直连网络使用） |

> - 用户名：`nvidia`；`sudo` 提权密码请勿写入仓库，需要时向用户确认。
> - 后台启动服务务必使用 `nohup ... </dev/null >log 2>&1 &`，否则 SSH 会话会挂住不返回。

### 1.2 Orin 系统与性能状态
- **设备与系统**：NVIDIA Jetson Orin Nano Super (8GB)，主机名 `nvidia-desktop`，Ubuntu 22.04.5 LTS / L4T `R36.4.7`（JetPack 6.2）/ ROS 2 Humble / CUDA `12.6` / TensorRT `10.3` / Python `3.10.12`。
- **磁盘空间**：`/dev/nvme0n1p1` 总计 `233G`，剩余充足（>160G）。
- **性能模式**：`MAXN_SUPER`（`nvpmodel -m 2`）+ `sudo jetson_clocks`（**避坑**：R36.4.7 上 `ID=0` 是 15W、`ID=1` 是 25W、**`ID=2` 才是 `MAXN_SUPER`**，切勿误设为 `-m 0`）。
- **运行模式与内存**：已切换无头模式（`multi-user.target`，禁用 `gnome-shell`/`Xorg`/ToDesk/iKuuuVPN），开机可用内存 **`6.7 GiB / 7.4 GiB`**；Swap 总量 `11 GiB` = 原生 zram (`3.7 GiB`) + 持久化 **`8 GiB` `/swapfile`**；免密内存整理统一使用 `root:root 0755` `/usr/local/bin/voxguard-prep-mem.sh`，一键启动稳定进入满血 CUDA（实测慢脑 **`1.00s`**）。
- **CSI 摄像头（IMX219）与车道识别**：`~/VoxGuard/vision_lane/csi_lane_node.py` 独占 `/dev/video0`（`nvarguscamerasrc sensor-mode=4`, `640x480@30fps`, `flip_method=2`），同时转发 `/csi_camera/image_raw`、发布带标注调试图 `/lane_detect/image_debug`（实测 `19.9 Hz`）及 JSON 状态 `/lane_detect/state`，支持 `dual_lane` / `single_line` 双模且默认 `enable_control:=false`（不发 `/cmd_vel`）；顶部 `:8080` CSI 绿色滑块自动联动启停与释放 `/dev/video0`。
- **LD06 支架遮挡滤波与 Fast-Brain 零污染**：`config/lidar_filter.json` + `scripts/scan_bracket_filter_node.py` 将前方 CSI 支架（`-6.5°~+3.3°`, `<=0.25m`）置 `NaN`（`/scan_raw -> /scan`, `9.97 Hz`）；`dynamic_tracker_node.py` 稳定 **`30.0 Hz`** 且仅将已语义锚定活跃目标写入 `/voxguard/safety_zones_cloud`。
- **里程碑基线**：`v0.3-audit-clean`（`892cbb7`）→ 最新主线含 CSI 双模车道识别、LD06 滤波、Fast-Brain GC 与 `:8080` 绿色滑动开关双检测同步。

---

## 2. 双仓库目录结构与 Git 规范

### 2.1 小车底座主工程（`STAMONI/YiFu-building-about-RC-project`）
```text
/home/nvidia/jetson_robot_ws
├── Agent.md                    # 统一交接文档（另有软链 agent.md -> Agent.md）
├── README.md / CHANGELOG.md    # 项目说明与连续编号更新日志（最新 #45）
├── config/                     # ai_copilot.json, runtime_params.json
├── maps/                       # 已采集保存的真实房间地图 (map_20261201_180705.{pgm,yaml} 等)
├── logs/                       # 模块日志 (fusion_slam.log, slam.log, lane_*.log, voice.log, web_viz.log)
├── scripts/
│   ├── start_all.sh            # 一键启动 Web 中控台 + 普通SLAM + 视觉 + 决策 + 语音
│   ├── start_fusion_slam.sh    # 一键启动无编码器多传感器 EKF 融合建图 + Foxglove (8765)
│   └── stop_all.sh / check_env.sh / record_bag.sh / replay_bag.sh
├── src/robot_fusion_bringup/   # 无编码器多传感器融合定位与建图 ROS 2 包（colcon symlink-install）
│   ├── config/                 # static_tf.yaml, ekf_fusion.yaml, slam_toolbox_fusion.yaml
│   └── launch/                 # sensors_and_tf.launch.py, fusion_slam.launch.py
├── sensors/                    # ld06 雷达驱动, camera/astra, camera/csi
├── slam_mapping/               # 普通SLAM + RTAB-Map 融合SLAM；ws/ 下为 astra_camera & rf2o_laser_odometry
├── vision_lane/                # lane_node.py, camera_source.py, models/
├── chassis_ctrl/               # c63a_protocol.py, c63a_imu_node.py, autonomy_node.py, uart_protocol.py
├── voice_ai/                   # voice_node.py, asr_engine.py, ai_copilot.py, tts_speaker.py, ch340_user.py
└── web_viz/                    # server.py, module_manager.py, uart_monitor.py, static/index.html
```

### 2.2 VoxGuard 工程（`git@github.com:STAMONI/VoxGuard.git`，分支 `main`）
- Windows 本地：`G:\VoxGuard` ｜ Orin 部署：`/home/nvidia/VoxGuard`
```text
VoxGuard/
├── .gitignore
├── VoxGuard_readme.md
├── VoxGuard_agent.md           # 统一交接文档（与 jetson_robot_ws/Agent.md 保持一致）
├── assets/test_scene.jpg
├── outputs/vis_{320x240,480x360,640x480}.jpg
├── lane_map/
│   ├── 车道平面图.dxf
│   ├── maps/
│   │   ├── lane_keepout_mask.{pgm,yaml}   # 纯净禁行区掩码（free=65.1%, occ=34.9%, unk=0%）
│   │   └── lane_markings_vis.{pgm,yaml}   # 完整标线可视化图（Foxglove 辅助对齐）
│   ├── launch/
│   │   └── keepout_mask.launch.py         # 独立 keepout_mask_server + filter_info + lifecycle
│   ├── config/
│   │   └── nav2_keepout_params.yaml       # Nav2 global/local costmap KeepoutFilter 模板
│   ├── scripts/
│   │   ├── dxf_to_ros2_map.py             # DXF -> PGM/YAML 转换脚本
│   │   ├── calibrate_mask_origin.py       # 命令行 origin 快速标定与 LoadMap 热重载工具
│   │   └── web_map_aligner.py             # 网页版拖拽/旋转地图对齐工具 (8081)
│   └── tests/
│       └── web_map_aligner_geometry.test.cjs
├── ros2_nodes/
│   └── semantic_grounding_node.py         # 原版 ROS 2 3D 语义锚定节点（Ollama 接口）
├── slow_brain/
│   └── semantic_grounding_node.py         # 慢脑节点（直连本地 llama-server:11435 + GBNF + :8082 协议）
├── fast_brain/
│   ├── config/
│   │   └── nav2_voxguard_params.yaml      # 独立 Nav2 参数（scan + keepout_filter + /voxguard/safety_zones_cloud）
│   └── scripts/
│       ├── fast_detector_node.py          # 纯 CPU 零 GPU 2D 雷达背景滤除与欧氏聚类 (0.60ms/帧)
│       ├── dynamic_tracker_node.py        # 30Hz CV-KF + 10s 环形缓存 + 时间回溯 + 膨胀圈 + PointCloud2
│       └── mock_vlm_replay_test.py        # 15s 离线回放与遮挡/重定位验收脚本
├── vision_lane/
│   └── csi_lane_node.py                   # 零冲突 CSI 双模车道识别节点 (/csi_camera/image_raw + /lane_detect/image_debug + /lane_detect/state)
├── config/
│   └── lidar_filter.json                  # LD06 前方 CSI 支架遮挡 NaN 滤波配置 (-6.5..+3.3deg, <=0.25m)
├── web_console/
│   ├── server.py                          # :8080 统一控制台后端（4器件滑块双检测 + 独立2D雷达 + 车道调试 + E-STOP 423 + 300ms看门狗）
│   ├── module_manager.py                  # 模块生命周期管理 + 进程/ROS话题双检测 + 热插拔自动清错
│   └── static/index.html                  # 纯白浅色单页平铺控制台（绿色滑动开关 + 2D LiDAR + 视觉/车道调试 + 慢脑指令）
└── scripts/
    ├── start_voxguard.sh                  # 一键保序启动（免密内存整理 + 满血 CUDA 优先 + 自动降级兜底）
    ├── stop_voxguard.sh                   # 一键干净停止（支持 --keep-web）
    ├── benchmark_vlm.py
    ├── benchmark_vlm_vision.py
    ├── benchmark_pc_3050ti.py             # Windows RTX 3050 Ti 零依赖压测脚本
    ├── bench_vlm_latency.py               # Ollama Baseline vs Optimized 分段耗时压测
    ├── bench_llamacpp_latency.py          # Windows llama-server 3 图无缓存极限耗时压测
    ├── bench_orin_llamacpp.py             # Orin 原生 CUDA 12.6 llama-server 3 图无缓存压测
    ├── bench_orin_gbnf_prompt.py          # Orin 极简 Prompt + GBNF 压测 (稳态 1.18s)
    └── test_semantic_grounding.py         # 2D->3D 单元测试 & 跨机 VLM 联调测试
```

---

## 3. 小车底座与感知 / SLAM / 底盘（`~/jetson_robot_ws`）

### 3.1 硬件与端口映射（已实测）
- **LD06 2D 雷达**：`/dev/ttyUSB0`（`usb-Silicon_Labs_CP2102...`，230400，发布 `/scan` ~10 Hz）。
- **轮趣 C63A 底盘 + IMU**：`/dev/ttyACM0`（`1a86:55d4`，115200 8N1，插在第二层靠近网口的蓝色 USB-A 口）。**注意**：`/dev/ttyACM0` 不能被 `web_viz/uart_monitor` 与 `c63a_imu_node.py` 同时抢占，`start_fusion_slam.sh` 会自动先把 `web_viz` 切到 `/dev/ttyGS0`。
- **Orbbec Astra Pro 深度相机**：`2bc5:0403`（深度）+ `2bc5:0501`（RGB `/dev/video1`），ROS 2 驱动 `astra_camera` 位于 `slam_mapping/ws/install/astra_camera`（启动文件为 **`astra_pro.launch.xml`**，注意是 `.xml` 不是 `.py`）。
- **板载 CAM1 (CSI IMX219)**：**当前已按用户要求暂时注释停用**（代码与驱动保留，随时可恢复）；车道线 + YOLO + 深度测距全部由 **Orbbec Astra Pro**（`--role both`）承担。
- **AI 语音模块 CI1302**：CH340 `1a86:7523`（用户态 libusb）+ USB 声卡 `0c76:161f`。
- **Jetson Type-C 口**：纯从机（`/dev/ttyGS0` + `192.168.55.1`），仅连电脑用，不能直连底盘。

### 3.2 轮趣 C63A 通信协议与 6 轴 IMU（大端序，115200 8N1）
- **Orin → C63A 命令帧（11B）**：`7B | ctrl_mode(0=AUTO申请/1=监视) | safety_flag(0=允许/1=禁止) | vx_mm_s(i16 BE, ±300) | vy=0(i16) | steer_cmd(i16 BE, ±1500 PWM) | BCC(0..8异或) | 7D`。零速+AUTO申请：`7B 00 00 00 00 00 00 00 00 7B 7D`。
- **C63A → Orin 状态帧 v1（40B，实测 20.0 Hz）**：`A5 5A 01 28` + mode/flags/tick/seq/age/d12/d13/voltage_mv/acc(i16×3,×1000)/gyro(i16×3,×1000) + CRC16(CCITT-FALSE, 0..37)。
- **C63A → Orin IMU 高频帧 v2（36B，实测 100.1 Hz 零丢帧 `drops=0`）**：`A5 5A 02 24` + imu_tick_ms/rx_seq/量程/gyro(i16×3,rad/s×1000)/acc(i16×3,m/s²×1000) + CRC16(0..31) + seq7 + valid。
- **C63A → Orin 旧遥测（24B，20.0 Hz）**：`7B ... 7D`（速度恒 0，无编码器）。
- **调试文本（~0.5 Hz）**：`#...\n`（如 `#MANUAL ... V:11373 B:0 I:1`；若见 `B:1` 欠压锁存或 `I:0`，开主电池后按一次板子 RESET 即可恢复 `B:0 I:1`）。
- **6 轴 IMU 双兼容策略**：`chassis_ctrl/c63a_imu_node.py` 优先使用 v2 100Hz 帧，自动兼容 v1 20Hz 状态帧兜底发布 `/imu/data`；已设 `orientation_covariance[0] = -1.0`，EKF 仅融合 `vyaw` 角速度（无磁干扰、无加速度积分漂移）。

### 3.3 无编码器多传感器融合架构与地图
- **前端一键控制**：2D SLAM 窗口底部提供 **`一键开启 EKF 融合扫描建图`**、**`保存当前地图`**（`POST /api/map/save` → `~/jetson_robot_ws/maps/`）与 **`停止建图`**；支持 `普通SLAM` / `深度+雷达融合` / `EKF多传感+Foxglove` 三模式切换。
- **TF 树（实测完整无断裂）**：`map --(slam_toolbox)--> odom --(ekf_filter_node)--> base_link --> {laser_frame, camera_link, imu_link}`。
- **传感器融合**：`rf2o_laser_odometry`（`/odom_rf2o`, `vx/vy`）+ `rtabmap_odom/rgbd_odometry`（`/odom_rgbd`, `vx/vy`）+ `c63a_imu_node.py`（`/imu/data`, `vyaw`）→ `robot_localization/ekf_node`（`two_d_mode: true`）→ `/odometry/filtered` + `odom → base_link` → `slam_toolbox`（`/map`）+ `foxglove_bridge`（`:8765`）。
- **已采集保存的房间地图**：`~/jetson_robot_ws/maps/map_20261201_180705.{pgm,yaml}`（`272×195 @ 0.05m`）、`map_20261201_174906.{pgm,yaml}`（`252×235 @ 0.05m`）。

---

## 4. VoxGuard VLM 语义锚定与双图分离（`~/VoxGuard` & `G:\VoxGuard`）

### 4.1 Ollama 与多模态模型部署
- **Orin 端侧（离线纯单机）**：
  - Ollama `v0.40.19`（`/usr/local/bin/ollama`），`ollama.service` 监听 `127.0.0.1:11434`，100% CUDA GPU（`compute=8.7`, `cuda_jetpack6`）。
  - 关键防 OOM 配置（`/etc/systemd/system/ollama.service.d/jetson_unified.conf`）：`OLLAMA_FLASH_ATTENTION=1`、`OLLAMA_KV_CACHE_TYPE=q8_0`、`LLAMA_ARG_IMAGE_MAX_TOKENS=1024`（不加此项会因 1288×1288 预热缓冲触发 8GB Orin `NvMap error 12` OOM）。
  - 已部署模型：`qwen2.5vl:3b`（`GGUF Q4_K_M`, `3.2 GB`, digest `fb90415cde1e`），已清理临时代理完全离线可用。
- **Windows 上位机开发期分体部署（RTX 3050 Ti 4GB，全部位于 G 盘）**：
  - **Ollama 路径**：`G:\VoxGuard_Ollama\ollama.exe`（`v0.40.19` 便携版，0 字节占 C 盘）、模型 `G:\VoxGuard_Ollama\models`（`qwen2.5vl:3b`, `3.2 GB`, 单文件合并 GGUF `sha256-e9758e589d...fdb4d`）、启动脚本 `G:\VoxGuard_Ollama\start_ollama_g.bat`。
  - **持久化环境变量**：`OLLAMA_MODELS=G:\VoxGuard_Ollama\models`、`OLLAMA_HOST=0.0.0.0:11434`、`OLLAMA_FLASH_ATTENTION=1`、`OLLAMA_KV_CACHE_TYPE=q8_0`、`LLAMA_ARG_IMAGE_MAX_TOKENS=1024`、`OLLAMA_LLM_LIBRARY=vulkan`（驱动 `546.30`/CUDA `12.3` 切 Vulkan 避开 `cuda_v13`/`cuda_v12` PDL kernel invalid 报错）。
  - **独立 `llama-server`（绕开 Ollama 强制放大）**：`G:\VoxGuard_LlamaCpp\llama-server.exe`（复用上述单文件 GGUF 作为 `-m` 与 `--mmproj`，监听 `0.0.0.0:11435`，`-ngl 99 -c 1024`）。
  - **延迟拆解实测结论（2026-12-02）**：
    - Ollama 硬塞 `--image-min-tokens 1024`，无论 `640×480` 还是 `320×240` 均强行放大为 `1085 tok`（新图 `prompt_eval = 4.24~4.68 s`），且桌面占 `1.56 GiB` 显存导致 `ollama ps` 出现 `48%/52% CPU/GPU` 分流（`eval = 1.54 s`）。
    - 直连 `llama-server` 去掉最小 token 限制后，`320×240` JPEG(q=75) 视觉+文本降至 **`148 tok`**，3 张互不相同新图稳态 `prompt_ms` 暴降至 **`562~600 ms`（提速 7.3×）**，坐标识别正常；当前剩余瓶颈为 Vulkan 4GB 显存换页导致 `pred_ms ≈ 2.8 s`，升级驱动至 `555+` 切原生 CUDA 12 + `-np 1` 后端到端可压入 `1.0~1.2 s`。
  - **千兆直连**：Orin → `http://192.168.50.1:11434/api/tags` 实测延迟 **`2.23 ms`**。

### 4.2 非侵入式 ROS 2 话题与 TF 映射表
| 类型 | 话题 / 坐标系 | 说明 |
| :--- | :--- | :--- |
| RGB 图像 | `/camera/color/image_raw` | Orbbec Astra Pro（`640×480`） |
| 对齐深度图 | `/camera/depth/image_raw` | `astra_camera` `depth_registration=true`（`16UC1` mm） |
| 相机内参 | `/camera/color/camera_info` | 3×3 内参矩阵 $\mathbf{K}$ |
| 语音指令触发 | `/voxguard/command` | `std_msgs/String`，触发异步 VLM + 3D 锚定 |
| 3D 可视化输出 | `/voxguard/semantic_marker` | `visualization_msgs/Marker`（球体 + 文本，适配 Foxglove `:8765`） |
| 语义目标输出 | `/voxguard/semantic_target` | `std_msgs/String`（JSON，含 3D 坐标、意图、约束、耗时） |
| CAD 禁行区掩码 | `/keepout_filter_mask` | `nav_msgs/OccupancyGrid`（`TRANSIENT_LOCAL`, `360×220 @ 0.02m`） |
| Keepout Filter 元信息 | `/costmap_filter_info` | `nav2_msgs/CostmapFilterInfo`（`type: 0`，指向 `/keepout_filter_mask`） |
| 道路标线可视化（可选） | `/lane_markings_vis` | `enable_vis_map:=true` 时发布，供 Foxglove 叠加标定 |
| TF 链 | `map -> odom -> base_link -> camera_link -> camera_color_optical_frame` | `tf2_ros.Buffer` 历史缓存 `10 s`，按 $t_0$ 精确对齐 |

### 4.3 双图分离：真实定位图 + CAD 道路禁行区掩码（`~/VoxGuard/lane_map/`）
- **设计原则**：真实房间 2D LiDAR 地图继续占用 `/map`，CAD 道路禁行区通过独立节点发布 `/keepout_filter_mask` 与 `/costmap_filter_info`，零侵入 `/home/nvidia/jetson_robot_ws`。
- **启动掩码服务**：
  ```bash
  ros2 launch ~/VoxGuard/lane_map/launch/keepout_mask.launch.py enable_vis_map:=true
  ```
- **命令行快速对齐与热重载**：
  ```bash
  python3 ~/VoxGuard/lane_map/scripts/calibrate_mask_origin.py -i
  # 亦支持 --dx / --dy / --dyaw-deg / --set / --reset，自动调用 /keepout_mask_server/load_map 热重载
  ```
- **网页版地图对齐工具（`8081`）**：
  ```bash
  source /opt/ros/humble/setup.bash && cd ~/VoxGuard
  nohup python3 -u lane_map/scripts/web_map_aligner.py > /tmp/voxguard-web-map-aligner.log 2>&1 < /dev/null &
  ```
  浏览器打开 `http://192.168.50.2:8081`（左键拖 CAD、右键/空格拖视野、滚轮缩放、滑块/按钮绕中心旋转；“保存并应用到 Foxglove”同步写入两份 YAML 并热重载服务；单测：`node --test lane_map/tests/web_map_aligner_geometry.test.cjs`）。
- **Nav2 参数模板**：`~/VoxGuard/lane_map/config/nav2_keepout_params.yaml`（`global_costmap` & `local_costmap` 挂载 `nav2_costmap_2d::KeepoutFilter`，按 `0.80 m` 车道净宽预设 `inflation_radius: 0.18`）。

### 4.4 VoxGuard 驾驶舱（:8082）

- 入口为 `http://192.168.50.2:8082`。默认进入 Mock，本地模拟 30 Hz 跟踪和 1.18 秒慢脑延迟。Live 接入 `/ws/voxguard`，HTTP 快照位于 `/api/live/state`。
- Orin 每 2 秒刷新硬件和服务状态，功耗模式通过 `nvpmodel -q` 查询并缓存。相机预览用系统 OpenCV 编码到 320×240，最多 2 Hz。Live 沙盘仅叠加有 `map` 坐标变换的雷达点，BBox 只叠在推理时点的邻近相机帧上。
- 急停按钮和页面空格快捷键（输入框和其他交互控件获焦时禁用），在 Live 向 `/cmd_vel` 发布 3 帧全零 `Twist`。回执显示发布数和订阅端数。底盘执行情况取决于订阅端。Mock 急停只暂停当前浏览器的仿真。
- 单独启动控制台可执行 `source /opt/ros/humble/setup.bash && python3 ~/VoxGuard/web_console/server.py`。已有的 `scripts/start_voxguard.sh` 也会启动控制台。

---

### 4.6 实车巡检、实验录包与离线评估

以下工具已部署到 Orin 和 Windows 工作副本。本次同步到 GitHub 的范围限于文档，工具源码暂留工作副本。

```bash
cd ~/VoxGuard
bash scripts/status_voxguard.sh
bash scripts/record_voxguard_bag.sh voxguard_dynamic_01
python3 eval/analyze_bag.py --self-test
source /opt/ros/humble/setup.bash
python3 eval/analyze_bag.py bags/<基线包目录> bags/<VoxGuard包目录>
```

- 巡检为只读操作，约 2.13 秒返回功耗、内存和温度、进程 PID、ROS 话题短时采样结果及最近一次慢脑推理记录。Orin 实测功耗档位为 `MAXN_SUPER`，配置中的 `25W` 为独立档位。
- 录包保存在 `bags/<时间戳>_<实验名>/`，默认要求 5 GiB 可用空间，可通过 `VOXGUARD_BAG_MIN_FREE_GIB` 调整。录包包含当前跟踪节点实际发布的 `/voxguard/tracker_markers`，无原始图像。实车录包及 Ctrl+C 收尾尚待验收。
- 分析输出在 `eval/plots/<实验名>/`，含 `metrics.json`、`trajectory_2d.png`、`distance_over_time.png` 和 `latency_breakdown.png`。合成自测仅需 Python 和 Matplotlib。真实录包读取需 ROS 2 Humble 的 `rosbag2_py` 及对应消息类型。
- 论文比较应统一任务录制起止，并使用 `--human-id <ID>` 选择行人轨迹，可重复指定。距离采用 map 坐标下的中心距离，违规率按有有效距离和阈值覆盖的时间计算。缺测显示 `--`，不可按零违规统计。

## 5. 已踩过的坑（务必避开）

- `pgrep/pkill -f "--role xxx"` 必须写 `pgrep -f -- "pattern"`。
- `server.py` 锁必须是 `threading.RLock()`，否则 `get_status()` 死锁。
- `colcon build` 必须加 `PYTHONNOUSERSITE=1`。
- `astra_camera` 启动文件是 `astra_pro.launch.xml`（用 `AnyLaunchDescriptionSource`）。
- `ros_scan_node.py` 只接受 `--port`，设置坐标系用 `--ros-args -p frame_id:=laser_frame`。
- OpenCV `CAP_V4L2` 需传整数索引（`1` 而非 `"/dev/video1"`）。
- `nvarguscamerasrc` 报 `Failed to create CaptureSession` 时执行 `sudo systemctl restart nvargus-daemon`。
- ROS 2 Humble Python 中 `sensor_msgs/Image.data = bgr.tobytes()` 对 `1280×720` 耗时 ~500ms；视觉推流走 `CompressedImage`（`/lane/image_overlay/compressed`, `640×360` JPEG）。
- Orin `nvpmodel` 中 `ID=2` 才是 `MAXN_SUPER`；8GB Orin 跑 Ollama 必须设置 `LLAMA_ARG_IMAGE_MAX_TOKENS=1024` 防 CUDA OOM。
- `fusion_slam.launch.py` 自带 `foxglove_bridge`（`8765`），拉起前若已有独立 `foxglove_bridge` 需先停掉防端口冲突。

---

## 6. 已完成进度（Done）

- [x] **小车底座**：LD06 + Astra Pro + C63A 100Hz IMU + EKF 无编码器多传感融合 SLAM + Web 浅色中控台 + 一键地图保存（已采集房间地图）
- [x] **双机直连与算力调优**：Windows ↔ Orin 千兆直连免密 SSH、`MAXN_SUPER` + `jetson_clocks`、8GB `/swapfile`
- [x] **VLM 端侧与分体部署**：Orin 端侧与 Windows G 盘（RTX 3050 Ti Vulkan）均完成 Ollama `v0.40.19` + `qwen2.5vl:3b` 部署与多模态基准压测
- [x] **3D 语义锚定节点**：完成 `~/VoxGuard/ros2_nodes/semantic_grounding_node.py` 与单元测试 / 跨机端到端验证
- [x] **双图分离与地图对齐**：完成 `~/VoxGuard/lane_map/`（纯净禁行区掩码、标线可视化图、`keepout_mask.launch.py`、`calibrate_mask_origin.py`、`web_map_aligner.py` 8081、`nav2_keepout_params.yaml`）并完成实机验证
- [x] **VLM 延迟拆解与 `llama-server` 独立验证**：定位 Ollama `image_min_pixels` 强制放大（`1085 tok` / `4.24s`）与 4GB 显存 CPU 分流瓶颈；在 Orin `~/VoxGuard_LlamaCpp/` 复用原生 CUDA 12.6 `llama-server` + 极简 Prompt + GBNF，稳态全新图端到端压降至 **`1.18 s`**（`320×240` 原生像素坐标）
- [x] **快慢双脑全链路闭环与 `:8082` 前端**：完成 `web_console` (`:8082` 纯 Live 真机 + 真实相机图传 + `--keep-web` 一键启动)、`slow_brain/semantic_grounding_node.py`（动态类别 + 显式距离 + 真实 `timings`）、`fast_brain/scripts/{dynamic_tracker_node,fast_detector_node,mock_vlm_replay_test}.py`、`fast_brain/config/nav2_voxguard_params.yaml` 以及 `scripts/{start,stop}_voxguard.sh` + `/usr/local/bin/voxguard-prep-mem.sh` 最小权限免密内存整理，全部实机验收通过

---

## 7. 下一步待办（TODO）

### A. 小车底座（`~/jetson_robot_ws`）
1. 车架空后测试 11B `7B ... 7D` 下行速度/舵机控制，将 `chassis_ctrl/autonomy_node.py` 接入真实 C63A 串口控制（与 `c63a_imu_node.py` 合并为单串口收发节点，避免双进程抢 `/dev/ttyACM0`）。
2. 根据实际装车尺寸微调 `src/robot_fusion_bringup/config/static_tf.yaml` 中的 `(x, y, z, yaw)`。

### B. VoxGuard（`~/VoxGuard`）
1. **完成双图对齐并接入 Nav2**：使用 `http://192.168.50.2:8081` 或 `calibrate_mask_origin.py` 完成已保存房间图与 CAD 禁行区掩码的最终对齐，随后合并 `nav2_keepout_params.yaml` 接入 Nav2。
2. **实车联调 3D 语义锚定与 Foxglove 可视化**：同屏运行 `start_fusion_slam.sh` 与 `semantic_grounding_node.py`，通过 `/voxguard/command` 在 Foxglove (`:8765`) 核验 3D Marker 锚定精度。
3. **动态语义代价地图层与语音闭环**：订阅 `/voxguard/semantic_target` 注入 Nav2 动态避障约束，并打通 `voice_ai`（ASR → `/voxguard/command` → TTS 反馈）。
4. **推理加速（可选）**：升级 Windows NVIDIA 驱动至 `555+` 解锁 `cuda_v12`；端侧部署期验证直连 `llama-server` 将推理压降至 `<3.0s`。


### 2026-12-10 控制台导航与展示路线（#76）

- 在 `:8080` 地图面板先选点预览，再确认开始导航。巡航也需明确确认车辆和场地安全。实机接口验收使用 `dry_run: true`，保持 `vx=0`、`steer=0`。
- 展示路线按 0.15 m 采样并保存至 `config/demo_route.json`。控制台显示路径、前视点和 C63A 舵机实测脉宽，支持异步 360° 扫描重定位。
- 核查接口使用 `GET /api/nav/config`、`GET /api/nav/status`、`GET /api/route` 和 `GET /api/servo`。
