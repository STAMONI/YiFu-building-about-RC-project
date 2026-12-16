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
41. **部署 Tailscale 穿透校园网客户端隔离并实现视觉推理/推流 15 倍帧率优化**：在 Orin（`100.109.116.59`，开机自启）与 Mac（`100.106.34.41`）两端部署 Tailscale，解决校园网 `10.223.x.x` 网段 AP 客户端隔离与换楼栋 IP 变动问题；定位 `vision_lane/lane_node.py` 在 `role=both` 下以 `1280×720` 运行且 ROS 2 Python `Image.data = bgr.tobytes()` 单帧耗时 498ms 导致 0.96 Hz 严重掉帧，改为统一缩放至 16:9 `640×360`、新增 `/lane/image_overlay/compressed`（`CompressedImage` ~25KB）零重编码透传至 `web_viz/server.py`（条件变量即时唤醒 `/video_feed`）、为 `camera_source.py` 设置 `CAP_PROP_BUFFERSIZE=1` 并对 YOLO 按 `runtime_params.json` 懒加载；实测车道线推理从 17.9 FPS 提升至 **55.9 FPS**，端到端发布帧率从 0.96 Hz 提升至 **15.0~17.0 Hz**（+15×），视觉节点内存由 1.75 GB 降至 745 MB。
42. **升级室内赛道专用视觉寻迹模型（`track-vision-v2`）替换原 `tiny_lane_net`**：针对实拍黑灰胶皮赛道（左黄虚线 + 右白实线 + 路中白箭头 + 右侧停车位/绿锥桶干扰），重写 `vision_lane/lane_detector.py`（原版备份为 `lane_detector.py.bak`）：采用 Lab+HSV+局部对比度双通道分割、按透视车道宽度的抗干扰走廊扫描与两轮 IRLS 离群点剔除拟合，支持双线/单线兜底与前瞻点（68% 高度）EMA 平滑偏移输出，并适配 `640×360` 精简 HUD；实测在真实赛道上从 `L:-- R:--` 变为精准锁定双线（`L:OK R:OK`，`Err:-0.04`），处理帧率达 **60~68 FPS**，可直接驱动底盘 PID 自主视觉寻迹。
43. **修复前端 EKF 融合建图未真正启动与相机抢占 Bug，优化低延迟推流与室内建图参数**：补齐 `web_viz/module_manager.py` 中 `start_module("slam")` 缺失的 `ekf_fusion` 启动分支与进程检测规则（修复此前前端切至 EKF 模式仍悄悄启动普通 2D 建图的问题）；修复 `scripts/start_fusion_slam.sh` 漏杀 `--role both` 视觉节点导致 `/dev/video0` 被抢占的问题，并在融合建图启动后自动以 `--source ros_topic /camera/color/image_raw` 拉起视觉寻迹实现共存；收紧 `slam_toolbox_fusion.yaml`（`max_laser_range: 8.0` 与更严回环阈值）抑制玻璃/围栏外噪点与旋转重影；同时将 Web 推流压缩为 `480×270` JPEG Q45（~14KB）并开启 `TCP_NODELAY` + `SO_SNDBUF=32KB` 消除旧帧积压。实测三路传感器与融合全部在线：`/imu/data` **44.6 Hz**、`/odom_rf2o` **9.6 Hz**、`/odom_rgbd` **6.0 Hz**、`/odometry/filtered` **29.9 Hz**。
44. **深度优化三传感器 EKF 建图抗漂移与挡板外远距点过滤（0.15~3.8 m 源头裁剪）**：给 `sensors/ld06/scripts/ros_scan_node.py` 增加 `min_range`/`max_range` ROS 参数，在 `sensors_and_tf.launch.py` 中启用 `0.15~3.8 m` 源头过滤，彻底剔除穿透/越过白色赛道挡板扫到外面房间的远距点（此前占每帧 31%）；在 `ekf_fusion.yaml` 中关闭阿克曼底盘无效的横向速度 `vy` 融合并增加 `twist_rejection_threshold: 1.5`；在 `chassis_ctrl/c63a_imu_node.py` 中增加 `0.006 rad/s` 静止陀螺仪死区（实测静止 `gz=0.0`，EKF 静止零偏航/零侧移）；将 `slam_toolbox_fusion.yaml` 升级为 `3 cm` 高精分辨率、`max_laser_range: 3.8` 并加强室内扫描匹配与回环权重。
45. **Web 中控台新增「查看地图」与「导入地图」全套管理功能**：在 `web_viz/server.py` 新增 `GET /api/maps`（列出 `~/jetson_robot_ws/maps/` 已保存地图及尺寸/分辨率/时间）、`GET /api/maps/preview?name=...`（将 `.pgm` 渲染为浅色高清 PNG 预览）、`POST /api/map/load`（一键停建图并加载指定地图启动 `nav2_map_server + nav2_amcl` 实时 2D 雷达定位，自动触发全局重定位撒粒子）、`POST /api/map/upload`（支持从本地电脑同时上传 `.pgm` + `.yaml` 导入地图库，自动修正 YAML `image` 字段并可选立即开启定位）与 `POST /api/map/delete`；同步在 `web_viz/module_manager.py` 补全 `map_server`/`amcl` 进程检测与清理规则，并在 `web_viz/static/index.html` 2D 地图栏新增浅色「查看 / 导入地图」折叠面板与大图预览弹窗。

46. **修复前端串口 100Hz 数据流中途同步锁死并永久关闭 Jetson Wi-Fi 省电模式（12-01/12-02 周二–周三）**：修复 `web_viz/uart_monitor.py` 仅在首字节为 `0xA5/0x7B/0x23` 时才调用解析器导致 100Hz C63A 字节流中途同步卡死（`rx=0`）的问题，改为 `ttyACM` 始终滑动同步；永久关闭 Jetson `wlP1p1s0` Wi-Fi 省电模式降低无线抖动。

47. **完成 VoxGuard 端侧与 Windows G 盘分体 VLM 部署（12-02 周三）**：在 Orin 上配置 `MAXN_SUPER (ID=2)`、`jetson_clocks`、持久化 8GB `/swapfile` 与 Ollama `v0.40.19`（`jetson_unified.conf` 设 `LLAMA_ARG_IMAGE_MAX_TOKENS=1024` 解决 8GB 视觉编码器 CUDA OOM）并拉取 `qwen2.5vl:3b`；同时在 Windows 上位机 `G:\VoxGuard_Ollama`（零占 C 盘）部署便携版 Ollama + `qwen2.5vl:3b`（RTX 3050 Ti Vulkan，VRAM `3.15 GB / 4.0 GB`），打通 `192.168.50.1 ↔ 192.168.50.2` 千兆直连（RTT `2.23 ms`）。

48. **完成 Orin 非侵入式 ROS 2 3D 语义锚定节点（12-02 周三）**：在 `~/VoxGuard/ros2_nodes/semantic_grounding_node.py` 实现独立 3D 语义锚定节点（零改动 `jetson_robot_ws`），订阅 `/camera/color/image_raw`、`/camera/depth/image_raw`、`/camera/color/camera_info` 与 `/voxguard/command`，异步调用可配置 VLM 后端输出瘦身 JSON BBox，结合中位数深度与 10s `tf2_ros.Buffer` 历史位姿反投影至 `map` 坐标系，发布 `/voxguard/semantic_marker`（Foxglove 可视化）与 `/voxguard/semantic_target`（JSON），通过单元测试与跨机端到端联调。

49. **完成「双图分离（真实房间定位图 + CAD 道路禁行区掩码）」全套配置与对齐工具（12-02 周三）**：在 `~/VoxGuard/lane_map/` 基于 `车道平面图.dxf` 生成 `0.02 m/px`（`360×220`）纯净禁行区掩码 `lane_keepout_mask.{pgm,yaml}`（`free=65.1%`, `occupied=34.9%`, `unknown=0%`）与完整标线可视化图 `lane_markings_vis.{pgm,yaml}`；新增独立 `keepout_mask.launch.py`（发布 `/keepout_filter_mask`、`Transient Local` 与 `/costmap_filter_info`，支持 `enable_vis_map:=true`）、命令行热重载标定工具 `calibrate_mask_origin.py`、网页版拖拽/旋转地图对齐工具 `web_map_aligner.py`（`http://192.168.50.2:8081`）以及 Nav2 `nav2_keepout_params.yaml` 参数模板（`inflation_radius: 0.18`），实测激活与热重载通过。

50. **新增 C63A 6 轴 IMU 100Hz 实时偏转角测试工具（12-02 周三）**：在 `~/jetson_robot_ws/chassis_ctrl/test_imu_angles.py` 实现零外部依赖（原生 `termios`）的 100Hz 姿态角解算工具（自动向 `web_viz` 借用并归还 `/dev/ttyACM0`，1.5s 静止零偏标定 + 互补滤波 Roll/Pitch + 梯形积分 Yaw）；实机 4s 静态诊断确认 `100.3 Hz` 零丢帧、`|acc|=9.782 m/s²`、`gz` 噪声标准差 `0.064 °/s`、4s 静态漂移仅 `+0.01°`。

51. **完成 Windows RTX 3050 Ti VLM 延迟拆解与独立 `llama-server` 极限压测（12-02 周三）**：编写 `bench_vlm_latency.py` 与 `bench_llamacpp_latency.py`；定位 Ollama 硬塞 `--image-min-tokens 1024` 导致 `320×240` 被强行放大到 `1085 tok`（新图 `prompt_eval = 4.24~4.68 s`）且桌面占显存导致 `48%/52% CPU/GPU` 分流；在 `G:\VoxGuard_LlamaCpp\llama-server.exe`（`:11435`）复用单文件 GGUF 绕开限制后，`320×240` 降至 `148 tok`，3 张互不相同新图稳态视觉编码暴降至 **`562~600 ms`（提速 7.3×）** 且坐标定位正常。

52. **统一双仓交接文档与最终版更新日志（12-02 周三）**：将 `jetson_robot_ws/Agent.md` 与 `VoxGuard_agent.md` 合并为统一交接文档，并将周二/周三全部进展合并归档至最终版 `CHANGELOG.md` 同步推送至 `STAMONI/VoxGuard` 仓库。

53. **完成 Orin 端侧原生 CUDA 12.6 `llama-server` 与极简 Prompt + GBNF 压测（12-02 周三）**：在 Orin `~/VoxGuard_LlamaCpp/` 零编译复用 JetPack 6 原生 CUDA 12.6 (SM 87) `llama-server` + 本地 `qwen2.5vl-3b.gguf`（`--image-max-tokens 256`），3 张互不相同 `320×240` 新图端到端均值压至 **`1.78 s`**（反超 Windows RTX 3050 Ti Vulkan 2.2×）；进一步采用极简 Prompt + GBNF Grammar（`max_tokens: 24`, `pred_n=19~21` 无截断），稳态新图端到端压进 **`1.18 s`**（视觉 `351 ms` + 解码 `828 ms`），并实测确认 Qwen2.5-VL 原生输出 `320×240` 绝对像素坐标（不可按 `[0,1000]` 缩放）。

54. **上线 VoxGuard 快慢双脑监控前端控制台（`:8082`）（12-02 周三）**：在 `~/VoxGuard/web_console/` 新建独立浅色战术监控台（`server.py` + `static/index.html`），支持 **Mock 30Hz 仿真 / Live 真机（ROS 2 WebSocket）**双模式切换、7m×4.2m 战术沙盘（10s 轨迹尾迹 + 绿/黄/红三态安全膨胀圈 + 时间回溯弧线）、`320×240` VLM 视觉窗与耗时拆解条、事件流及自然语言指令下发，浏览器验收零报错。

55. **完成慢脑节点 `slow_brain/semantic_grounding_node.py` 并打通 `:8082` 真机端到端闭环（12-02 周三）**：对接本地 `llama-server:11435`（原生 `320×240` 像素 System Prompt + GBNF）、订阅 `/voxguard/command` 与 `/voxguard/reground_trigger`（1.5s 节流）及相机 RGB/深度/内参，实现 3D 锚点反投影（带桌边无 TF/深度安全兜底），向 `/voxguard/semantic_anchors` 发布 `:8082` 协议 JSON，实测网页下发指令→慢脑推理→`:8082` Live 实时刷新闭环通过。

56. **完成快脑 30Hz 跟踪器与零 GPU 2D 雷达检测前端（`fast_brain/scripts/`）（12-02 周三）**：实现 `dynamic_tracker_node.py`（30Hz 4D CV-KF + 10s 环形缓存 + 跨延迟时间回溯 + 不确定性膨胀圈 + 三层防丢状态机，双路输出 `/voxguard/tracker_markers` 与 Nav2 `/voxguard/safety_zones_cloud`）、`mock_vlm_replay_test.py`（15s 回放实测 `t-1.18s` 回溯误差仅 **`2.6 ms / 9 mm`**、`1.5s` 黄圈膨胀、`>2.0s` 精准触发 `/voxguard/reground_trigger` 唤醒慢脑）以及纯 CPU 零 GPU 的 `fast_detector_node.py`（`/scan` + `/map` 0.25m 膨胀背景滤除 + 2D 欧氏聚类，Orin CPU 实测 **`0.596 ms/帧`**）。

57. **新增一键满血启停套件与最小权限免密内存整理（12-02 周三）**：编写 `scripts/start_voxguard.sh`（支持 `--keep-web` 防自杀参数，优先满血 CUDA 启动 `llama-server:11435`，内存不足时自动降级 `--no-mmproj-offload` 保底不报错退出）与 `scripts/stop_voxguard.sh`；在 Orin 配置 root 只读脚本 `/usr/local/bin/voxguard-prep-mem.sh` 与 `/etc/sudoers.d/voxguard-prep-mem` 最小权限免密规则（清理页缓存 + 内存碎片整理），实测释放至 `6.60 GiB` 可用内存并 8s 拉起满血 CUDA。

58. **新增独立 Nav2 VoxGuard 动态避障参数配置（`fast_brain/config/nav2_voxguard_params.yaml`）（12-02 周三）**：基于 0.80m 车道与 C63A `0.30 m/s` 限速构建完整 Nav2 参数文件，在 `local_costmap` 与 `global_costmap` 中同时挂载 `/scan`、`keepout_filter`（CAD 禁行区）以及 `/voxguard/safety_zones_cloud`（`PointCloud2`, `observation_persistence: 0.25s` 杜绝移动残影）。

59. **升级 `:8082` 为纯 Live 真机模式并修复动态类别/距离与真实延迟拆解（12-02 周三）**：在 `web_console/server.py` 接入真实 Orbbec 相机 `/camera/color/image_raw` 实时 MJPEG 图传（`320×240` JPEG q=70）与 `POST /api/system/start`（`--keep-web` 网页一键启动），相机离线时明确提示不伪装；在 `slow_brain/semantic_grounding_node.py` 与前端修复硬编码 `person 1m`，改为动态目标关键词提取 + 显式距离优先回退 + 完整 `timings (prompt_ms / decode_ms / total_ms)` 实时同步；移除 Mock 仿真功能，精简为纯 Live 真机控制台并与 `:8080` 小车中控台双服务共存。

60. **新增 VoxGuard 实车巡检、录包与论文分析工具（12-03 周四）**：在 Orin 与 Windows 工作副本部署只读巡检 `scripts/status_voxguard.sh`、按实验名录包 `scripts/record_voxguard_bag.sh` 和离线分析 `eval/analyze_bag.py`。Orin 巡检实测 2.13 秒。合成自测与 ROS 2 SQLite 测试包均生成 `metrics.json` 和三张 300 DPI 图，实车长时录包和 Ctrl+C 收尾仍待验收。

61. **合并 `:8082` 快慢双脑控制台至统一 `:8080` 纯白中控台并彻底退役 `:8082`（12-03 周四）**：零侵入拷贝原 `:8080` 至 `~/VoxGuard/web_console/`，100% 保留原有 SLAM 地图、底盘遥控、UART 调试与 AI 语音能力，无缝嵌入 5 服务健康胶囊、Orin 内存/温度、`⚡ 一键启动`（`--keep-web` 保活 `:8080`）、真实 SLAM 坐标系 30Hz 安全圈叠加、动态 BBox 与三色延迟拆解条、慢脑指令前置拦截与 Toast 提示，并移除旧版冗余指南区块。

62. **接入 IMX219 CSI 摄像头并优化至稳态 30.0 FPS 推流与多源切换（12-03 周四）**：新增 `scripts/csi_camera_node.py`（`nvarguscamerasrc sensor-mode=4` + 33ms 曝光上限 + `rclpy` C-buffer 零拷贝 `Image._data` 赋值），实测 `/csi_camera/image_raw` 从 `6.6 FPS` 跃升至 **`30.0 FPS`**（`mean_luma=134.8`，CPU `38%`）；`semantic_grounding_node.py` 自动兼听 `/csi_camera/image_raw` 并上报 `source_topic` 心跳；`:8080` 新增多源图像切换器与「慢脑图像源」一致性徽章。

63. **Orin 切换无头模式（`multi-user.target`）稳定实现 1.00s 满血 CUDA（12-03 周四）**：禁用 ToDesk 与 iKuuuVPN 自启并默认关闭 Ubuntu 图形桌面，开机可用物理内存跃升至 **`6.7 GiB / 7.4 GiB`**；`:8080` 一键启动稳定进入满血 CUDA（无 `--no-mmproj-offload`），实测慢脑端到端延迟 **`1000.6 ms`**（`prompt=916.3ms + decode=59.7ms`）。

64. **完成 3 轮全仓只读安全与逻辑深度审计修复并打标 `v0.3-audit-clean`（12-03 周四）**：消除可写 sudoers 提权隐患（统一使用 `root:root 0755` `/usr/local/bin/voxguard-prep-mem.sh`）；新增 300ms 遥控 Dead-man Watchdog 与 WASD 120ms 心跳/`visibilitychange` 自动停车；强化 E-STOP 锁存（`HTTP 423` 拦截非零遥控 + `CancelGoal` 取消 Nav2 + 手控自动接管）；前端补全 `escapeHtml()` 防 XSS 与 F5 刷新源还原；后端新增 30MB `HTTP 413` 限流与活跃目标保护 TTL；慢脑新增单槽 `pending_cmd` 防丢最新指令；CSI 节点新增指数退避重连与零僵尸退出；同步更新 `status_voxguard.sh` 与 `record_voxguard_bag.sh`。

65. **完成 LD06 前方 CSI 支架遮挡标定与非侵入式 `/scan_raw -> /scan` NaN 滤波（12-08）**：实测 30 帧标定支架扇区（`-4.00° ~ +0.80°`, `0.196–0.209 m`），外置 `config/lidar_filter.json`（`-6.5° ~ +3.3°`, `<= 0.25m`, `global_min_range_m: 0.10`）与纯标准库节点 `scripts/scan_bracket_filter_node.py`（置 `NaN` 不置 `inf`，`9.98 -> 9.97 Hz`）；`POST /api/devices/lidar/start|stop` 原子管理雷达驱动与滤波节点，同时在 `:8080` 主视图嵌入独立 2D LiDAR (`/scan`) 实时卡片。

66. **修复 Fast-Brain 僵尸轨迹泄漏导致 Nav2 代价地图污染与帧率下降（12-08）**：在 `fast_brain/scripts/dynamic_tracker_node.py` 中跳过无语义锚定或 `LOST` 目标写入 `/voxguard/safety_zones_cloud`，新增超时 GC（未锚定 `>2.5s` / 已锚定 `>8.0s`）并停止 `LOST` 状态 CV-KF 外推；`/voxguard/tracker_markers` 从 `6.7 Hz` 恢复至 **`30.000 Hz`**，无语义锚定时安全圈点云 `width=0`。

67. **重构 `:8080` 器件管理区为纯硬件 4 卡片绿色滑动开关 + 进程/话题双检测自动同步（12-08）**：取消“启动中”过渡态，替换为 `#22c55e` 绿色胶囊滑动开关；后端接入 `detect_module_running()`（进程 + 2s ROS 2 话题双检测）与 `Cache-Control: no-store`；同步修复语音模块热插拔清错、`lsusb 2bc5:0403/0501` Orbbec 在线识别、RGB/CSI 永久双订阅消除切源 503，以及 `poll()` 缺失 DOM 空指针保护。

68. **落地零冲突 CSI 双模车道识别节点并接入 `:8080` 调试视图（12-08）**：新增 `vision_lane/csi_lane_node.py`，独占 `/dev/video0`（`nvarguscamerasrc 640x480@30fps, flip_method=2`），同时转发 `/csi_camera/image_raw` 并发布带 ROI/车道线/目标中心/HUD 叠层的 `/lane_detect/image_debug`（实测 `19.90 Hz`）与 JSON 状态 `/lane_detect/state`；支持 `dual_lane`（Canny + HoughLinesP）与 `single_line`（HSV/阈值轮廓）双模参数切换，默认 `enable_control:=false`（零 `/cmd_vel` 输出）；`:8080` 视觉预览区新增车道识别状态徽章并支持一键切换调试画面，顶部 CSI 滑块自动联动启停与释放 `/dev/video0`。

35. **移除已停用 CSI (CAM1) 摄像头的前置报错检查**：在 `web_viz/module_manager.py` 中关闭 `vision_csi` 的缺失硬件报错提示，物理拆除 CSI 摄像头后前端中控台不再弹出红色故障横幅。

36. **优化融合模式下视觉节点端到端帧率**：在 `vision_lane/lane_node.py` 中将 ROS 2 订阅回调改为独立后台 `rclpy.spin` 线程 + `threading.Event` 最新帧唤醒，消除推理与收图互相阻塞，并将一体化模式 YOLO 抽帧间隔调为每 3 帧一次，大幅提升融合模式下的实时视觉闭环帧率。

37. **前端串口调试面板新增独立「停止向下位机发送」红色按钮**：支持随时一键中止向下位机定时发送串口数据，避免误发或占用下行通道。

38. **按 C63A 实车固件参数补全上下位机硬限幅安全保护与前端提示**：在 `web_viz/uart_monitor.py` 与前端组帧器中强制实施 `vx_mm_s ∈ [-300, +300]`（开环油门 D13 1313~1687µs）、`steer_cmd ∈ [-1500, +1500]`（直接转向量非角度 D12 1100~1900µs）、`vy ≡ 0` 硬限幅；前端新增 PWM 映射提示、`±150` 首测安全按钮、以及 `|steer| > 600` 机械顶死二次确认弹窗。

39. **取消前端舵机发送确认弹窗并修复驾驶控制（W/A/S/D 与 Space 急停）直连 C63A 底盘**：移除 `uartSendStructured()` 中的 `confirm()` 弹窗；将前端驾驶控制 `drive()` 与 `toggleEstop()` 直接桥接到 `/api/uart/send`（严格遵循 `vx ∈ [-300, +300]`、`steer ∈ [-1500, +1500]` 硬限幅），按下 W/A/S/D 或虚拟方向键可直接驱动真实底盘，按 Space 急停立即停发并下发安全停车帧。

40. **前端驾驶控制面板新增遥控油门与转向幅度调节滑块**：在「驾驶控制」卡片新增「遥控油门 vx（50~300，默认 100）」与「遥控转向量（100~1500，默认 250）」实时滑块，键盘 W/A/S/D 与虚拟方向键均按滑块设定值平滑下发 C63A 协议帧。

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
