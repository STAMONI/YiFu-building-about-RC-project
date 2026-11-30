# 项目更新日志

> 记录规则：以**每周四**为一个迭代节点周期，每个周期按**连续数字编号**分点记录（先写**解决了什么问题**，再顺延编号写**做出了什么新东西**）。所有项目代码、模型与配置均统一存放在 `~/jetson_robot_ws`。

---

## 周期三：2026-12-03（周四）· 进行中（11-27 ~ 12-03）

### 解决了什么问题
1. **解决 Windows 无法 SSH 连接 Jetson 的问题**：排查定位网段隔离与代理 TUN 虚拟网卡劫持，打通免密 SSH 通道，并在本机 `~/.ssh/config` 中配置稳定可达的 `Host jetson`（`10.162.229.156`）与心跳保活。
2. **解决 LD06 激光雷达接入后无串口节点与 0 Hz 问题**：定位并卸载抢占 CP2102 的 `brltty` 服务，配置永久 udev 权限规则（`/etc/udev/rules.d/99-ld06-cp210x.rules`），恢复 `/dev/ttyUSB0` 并实现 10 Hz 稳定出图。
3. **解决历史工程分散与迁移路径硬编码问题**：将原有雷达、相机与 SLAM 工程统一迁移至 `~/jetson_robot_ws` 并修复 3 处旧路径引用，重新编译通过 `rf2o_laser_odometry` 与 `indoor_tf_audit`。
4. **解决 VS Code Remote-SSH 卡在下载服务器及断连不显示代码的问题**：通过本机代理下载对应 ARM64 `vscode-server` 离线部署至 Jetson，开启 `remote.SSH.localServerDownload: always` 并切换至稳定 Wi-Fi 别名，实现秒连浏览全部代码。
5. **解决 JetPack 6 缺失 `ch341.ko` 无法读取创乐博语音模块串口的问题**：编写纯用户态 `libusb` 双向 CH340 驱动（`voice_ai/ch340_user.py`）并添加 udev 权限规则（`/etc/udev/rules.d/99-ch340-voice.rules`），免编译内核直接打通 `AA 55 XX YY FB` 双向通信。
6. **解决 `web_viz` 端口残留、`/api/voice` 漏接 404 及 `ai_copilot` 锁重入死锁问题**：补全 `SIGTERM` 优雅退出、补齐 `/api/voice` 路由并将锁改为 `RLock`，确保所有 Web 控制与对话接口稳定秒回。
7. **解决本地神经网络 TTS 音素缺失与声卡独占忙报错问题**：安装 `espeak-ng` 音素前端并改用 `ONNX Runtime` 直接推理 `zh_CN-huayan-medium.onnx`，将 `aplay` 切换为 `default` 系统混音器并加上本地↔云端双向自动兜底，彻底消除哑巴与设备忙错误。
8. **修复本地 Piper 音素映射不匹配导致发音“胡言乱语”的问题**：将默认语音切回清晰自然的流式 `edge-tts`（晓晓中文女声，`rate +10%`），并预生成晓晓真人版 `filler_think.wav` 常驻内存，实现 0ms 清晰过渡语 + 流式首句抢断。

### 做出了什么新东西
8. **建立标准化总项目工作空间（`~/jetson_robot_ws`）**：完成模块化目录划分（`sensors/`、`slam_mapping/`、`vision_lane/`、`chassis_ctrl/`、`voice_ai/`、`web_viz/`、`config/`、`scripts/`、`bags/`），配齐精简用法手册 `README.md` 与周四周期更新日志 `CHANGELOG.md`。
9. **搭建 Dreamview 风格 Web 自动驾驶数字孪生中控台（`web_viz/`）**：零额外重依赖，同屏展示 2D 占据栅格地图、激光点云、25cm 红色防撞警戒扇区、车道线+YOLO 实时画面、6 格 FSM 决策流程图与 UART 实时帧；提供手动/自动切换、WASD 虚拟方向盘、红色一键急停、在线滑块调参（可持久化保存）以及带硬件预检与日志弹窗的 5 大模块开关控制栏。
10. **部署纯视觉车道线 + YOLO 交通元素识别模块（`vision_lane/`）**：构建 TensorRT 10.3 FP16 车道线引擎（`tiny_lane_net_fp16.engine`）并集成 `yolov8n` CUDA FP16 交通灯/停车牌/障碍物检测（~43 FPS）与厘米级距离估算，支持 Astra Pro USB 相机并预留 CSI 接口。
11. **完成底盘 UART 通信协议与安全决策状态机（`chassis_ctrl/`）**：定义 `0xAA 0x55 ... 0x0D 0x0A` 12 字节帧协议（`UART_PROTOCOL.md`），实现 20 Hz 视觉 PID 巡线、红灯刹停、障碍绕行、雷达 `<25cm` 强制防撞及 Mock/真串口切换。
12. **新增赛前数据录制与回放闭环（`scripts/record_bag.sh` / `replay_bag.sh`）**：支持一键录制与循环回放 ROS 2 Bag，便于进场地前离线调参。
13. **完成创乐博 CI1302 离线语音双向联动与前端自定义规则编辑器（`voice_ai/`）**：完整对接原厂 `V00729` 固件词库（唤醒词“小创小创”），支持前端快捷点击词条、自定义发送/动作/离线回复规则（`custom_rules.json`）及雷达/视觉事件自动语音播报。
14. **实现双模混合 AI 对话副驾（`voice_ai/ai_copilot.py`）**：已配置 DeepSeek 云端 API（方案 B），支持“有网自动走云端流式分句抢播 → 断网自动降级本地 Ollama/离线规则（方案 A）→ 网络恢复自动切回云端”，结合实时路况作答并支持自然语言控车。
15. **打通全链路现实语音连续对话闭环（`voice_ai/asr_engine.py` + `tts_speaker.py`）**：部署 `sherpa-onnx` 离线中文 ASR（`paraformer-zh-small`, 182ms）与本地极速神经网络 TTS（`zh_CN-huayan-medium.onnx`）+ 6 种云端音色；前端嵌入音色/音量/语速/朗读/试听控件，支持动态底噪 Smart VAD（停嘴 0.5s 接话）、连续多轮对话与零回声防自激。
16. **优化语音流畅度与多句自然过渡语轮播**：取消逗号碎切改为整句一气呵成流畅合成；预缓存 6 句自然口语过渡语（“嗯，让我思考一下”、“好的，我想一想”、“稍等一下，我看看”、“收到，马上回复你”等）随机轮播，并在正式回复首包音频到达的毫秒瞬间无缝打断过渡语，彻底消除段间卡顿。
17. **重构明亮浅色风格前端数字孪生中控台 UI（`web_viz/static/index.html`）**：切换为清爽浅灰/纯白高对比主题，视觉画面严格采用 `16:9` 满幅无留白比例，取消分页 Tab 改为全功能平铺可滚动布局（SLAM地图+16:9视频 → FSM状态机 → 驾驶控制+在线调参 → AI语音副驾+离线词库），兼顾大屏展示美观与单手操作效率。
18. **实现全链路实时交互聊天记录投射（`chat_feed` + `chat_seq`）**：将语音唤醒、ASR 识别文字、离线命令词、模块主动播报、网页提问、DeepSeek/Ollama 回复及执行的控车动作全部带时间戳与来源标签实时投射到前端 AI 语音副驾聊天窗口，支持一键清空并修复满 10 条不刷新问题。
19. **新增免唤醒全时实时对话模式（`always_listen` + 前端一键切换）**：默认开启免唤醒实时对话，无需每次喊“小创小创”即可直接自然交流，内置动态抗底噪门限与防回声锁；展厅嘈杂时可在前端一键切回唤醒词模式。
20. **在 2D SLAM 地图中新增雷达正方向实时可视化**：绘制随实时 `yaw` 旋转的 1.2m 橙红色正前方虚线射线、“正前”动态标签、车体 `+X/+Y` 坐标轴、左上角实时航向角度 HUD 以及右上角迷你航向罗盘。
21. **新增 2D 雷达建图双子模式（普通 SLAM / 深度+雷达 RTAB-Map 融合建图）**：安装 `ros-humble-rtabmap-ros`、修复 Astra Pro 深度 USB udev 权限（`99-orbbec-astra.rules`）并编译通过 `astra_camera`；新建 `fusion_rtabmap.launch.py` 与 `rtabmap_fusion.yaml` 同时融合 Astra Pro RGB-D 与 LD06 激光雷达输出 `/map` 和 3D 点云 `/cloud_map`；支持前端建图卡片一键切换子模式，并自动将视觉节点切为共享 `/camera/color/image_raw` 话题避免 `/dev/video0` 冲突。

---

## 周期二：2026-11-26（周四）（11-20 ~ 11-26）

### 解决了什么问题
1. **解决无轮式里程计下的 2D 激光建图漂移问题**：引入 `rf2o_laser_odometry` 激光里程计与 `slam_toolbox` 联调，完成手持雷达 TF 链路校验。

### 做出了什么新东西
2. **完成室内 2D 激光 SLAM 建图与定位原型**：实现建图、地图保存（`maps/ld06_handheld/map`）及位姿图重定位流程与 RViz2 可视化配置。

---

## 周期一：2026-11-19（周四）（11-13 ~ 11-19）

### 解决了什么问题
1. **打通 LD06 激光雷达底层串口读取与数据解析**：验证 230400 波特率单向串口采集与 ROS 2 `/scan` 话题发布。
2. **打通 Orbbec Astra Pro 相机在 ARM64 下的驱动与图像采集**：完成 RGB、深度图及点云采集验证。

### 做出了什么新东西
3. **完成核心传感器独立测试套件**：沉淀 LD06 激光雷达驱动脚本与 Astra Pro 相机采集/可视化工具，为后续 SLAM 与视觉识别奠定硬件基础。

22. **新增板载 CAM1 (CSI) 摄像头实时视频流与前端操作指南卡片**：新增 `web_viz/csi_cam.py`（基于 `nvarguscamerasrc` 自动探测 `sensor-id=1/0` 输出 16:9 MJPEG `/video_feed_csi`，支持一键 180° 翻转与断线重连）；在 `/boot/extlinux/extlinux.conf` 中将默认启动项切为 `JetsonIO` 以启用 IMX219 双路 CSI 设备树覆盖；在前端中控台新增 CAM1 实时监控窗口、3D 点云 `rviz2` 查看注释与双摄/快捷键使用指南。

23. **修复启用 CSI 摄像头后与 Orbbec USB 摄像头 `/dev/video0` 编号冲突的问题**：启用 IMX219 CSI 设备树后 CSI 占用 `/dev/video0`、Astra Pro 顺延至 `/dev/video1`；更新 `vision_lane/camera_source.py` 与 `web_viz/module_manager.py` 自动跳过 `vi-output` 并通过 `/dev/v4l/by-id/*Astra*-video-index0` 锁定 USB 相机，实现板载 CAM1 (17.7 FPS) 与 Orbbec 视觉双路同时稳定出图。

24. **实现双摄像头智能识别分工与独立开关控制**：将 `vision_lane/lane_node.py` 升级为双角色架构——板载高帧率 **CAM1 (CSI)** 专职 **TensorRT FP16 高速车道线巡线**（发布 `/csi/image_overlay` + `/lane/info`），**Orbbec 深度相机 (USB/RGB-D)** 专职 **YOLOv8n 交通元素/障碍物识别 + 深度图真实毫米级测距**（融合建图开启时自动读取 `/camera/depth/image_raw` 替换单目估算，输出 `/lane/image_overlay` + `/vision/detections`）；前端「视觉感知」卡片新增 **CAM1·车道线** 与 **Orbbec·YOLO深度** 两个独立子开关，支持分别启停与总控联动。

25. **新增板载硬件串口 `/dev/ttyTHS1` 实时收发调试面板与环回测试工具**：新建 `chassis_ctrl/uart_loopback_test.py` 与 `web_viz/uart_monitor.py`（纯 `termios` 零依赖，115200 8N1），验证 40-pin Pin 8 (TX) ↔ Pin 10 (RX) 环回 5/5 帧完全一致；在前端中控台新增实时 TX/RX 十六进制与底盘协议解析面板，支持一键发送 12 字节底盘帧、5 帧连续环回测试及自定义 HEX/ASCII 发送。

26. **底盘通信升级支持 Type-C 串口通信与热插拔自动识别**：升级 `web_viz/uart_monitor.py` 与前端串口调试面板，默认优先识别 Type-C 接入的底盘 USB 串口（`/dev/ttyACM*` 与非雷达 `/dev/ttyUSB*`）以及 Type-C 连电脑从机口（`/dev/ttyGS0`），并保留 `/dev/ttyTHS1` 供一键下拉切换与波特率调整。

27. **定义 11 字节 `7B..7D` 底盘下行协议并在前端上线可视化构造与收发解析**：统一帧头 `0x7B`、帧尾 `0x7D` 与前 9 字节异或校验 `BCC`，涵盖状态字（待机/手动/巡线/避障/急停）、使能标志、线速度 `vx (mm/s)`、舵机角度 `steer (0.1°)`；在前端串口调试面板新增协议说明条、字段实时组帧预览、零速/舵机左右转/急停快捷按钮与定时发送，TX/RX 日志逐帧解析中文语义。

28. **前端串口面板新增 C63A 实时解析数据看板**：在 `web_viz/uart_monitor.py` 集成 `c63a_protocol.parse_stream()` 实时解析 40B 状态帧、36B IMU 高频帧与调试文本；在前端串口调试卡片顶部新增 4 格实时数据看板，直观展示底盘模式/电池电压/IMU 有效状态、三轴陀螺仪 `Gyro (rad/s)`、三轴加速度 `Acc (m/s²)` 以及各类帧接收计数。

29. **部署无轮式编码器多传感器 EKF 融合定位与建图系统（2D 雷达 + 深度相机 + 轮趣 C63A IMU + Foxglove）**：安装 `ros-humble-robot-localization` 与 `ros-humble-foxglove-bridge`；新建 `chassis_ctrl/c63a_protocol.py` 与 `c63a_imu_node.py`（兼容 100Hz v2 / 20Hz v1 IMU 帧并忽略无效轮式 `/odom`）；在 `src/robot_fusion_bringup` 中统一封装三路传感器、独立中文注释静态 TF（`static_tf.yaml`）、`rf2o_laser_odometry`（`/odom_rf2o`）、`rtabmap_odom/rgbd_odometry`（`/odom_rgbd`）、`robot_localization` EKF（`/odometry/filtered` + `odom->base_link`）、`slam_toolbox`（`/map`）与 `foxglove_bridge`（8765 端口），并提供一键启动脚本 `scripts/start_fusion_slam.sh`。

30. **前端 2D 雷达建图窗口新增「一键开启 EKF 融合扫描建图」按钮**：在 `web_viz/module_manager.py` 新增 `ekf_fusion` 模式调用 `scripts/start_fusion_slam.sh`，并在前端建图卡片及 2D 地图窗口底部新增一键启动/停止按钮与 Foxglove WebSocket 连接地址提示。

31. **优化前端数据刷新延迟与串口争抢问题**：在 `web_viz/module_manager.py` 中对模块进程状态增加 1.5s 缓存，将 `/api/status` 响应延迟从 ~400ms 降至 <10ms；同时在 `web_viz/server.py` 订阅 ROS 2 `/c63a/status` 话题，在 EKF 融合建图独占 `/dev/ttyACM0` 期间前端 C63A 电压与 6 轴 IMU 看板仍能零冲突流畅实时刷新。

32. **新增前端一键保存 2D 地图功能（标准 ROS 2 `.pgm` + `.yaml`）**：在 `web_viz/server.py` 新增 `POST /api/map/save` 接口，直接将当前 `/map` 占据栅格保存为 Nav2 兼容的标准 `.pgm` 与 `.yaml` 至 `~/jetson_robot_ws/maps/`；在前端 2D 地图窗口底部新增绿色「保存当前地图」按钮。

33. **实测验证轮趣 C63A v2 高频 IMU 固件满频零丢帧运行**：在 `/dev/ttyACM0` 实测 36 字节 `A5 5A 02 24` IMU 高频帧达 **100.1 Hz（301 帧/3.01s，drops=0）**，40 字节状态帧 19.9 Hz，24 字节旧遥测 20.3 Hz，6 轴静止噪声极低（`acc_z≈9.83 m/s²`）；`c63a_imu_node.py` 自动以 100 Hz 满频发布 `/imu/data` 参与 EKF 融合建图。

34. **暂时注释停用板载 CSI (CAM1) 摄像头，将车道线+YOLO 全部识别交还 Orbbec 深度相机**：在 `web_viz/module_manager.py`、`scripts/start_all.sh` 与前端 `index.html` 中暂时注释/隐藏 CSI 摄像头启动与画面卡片；将 `vision_orbbec` 切回 `--role both`（TensorRT FP16 车道线 + YOLOv8n CUDA FP16 + 深度测距一体化，保留原 CSI 代码便于随时恢复）。

35. **移除已停用 CSI (CAM1) 摄像头的前置报错检查**：在 `web_viz/module_manager.py` 中关闭 `vision_csi` 的缺失硬件报错提示，物理拆除 CSI 摄像头后前端中控台不再弹出红色故障横幅。

---

## 后续周期模板（每周四复制新增）

```markdown
## 周期N：YYYY-MM-DD（周四）（MM-DD ~ MM-DD）

### 解决了什么问题
1. 
2. 

### 做出了什么新东西
3. 
4. 
```
