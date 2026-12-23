# 项目更新日志

> 记录规则：以**每周四**为一个迭代节点周期，每个周期按**连续数字编号**分点记录（先写**解决了什么问题**，再顺延编号写**做出了什么新东西**）。主业务仓库统一存放在 `~/VoxGuard`（底座 `~/jetson_robot_ws` 保持只读），现场实车待测安排同步维护于 `~/VoxGuard/FIELD_TEST_LOG.md`。

---

## 周期六：2026-12-24（周四）· 进行中（12-18 ~ 12-24）

### 解决了什么问题
80. **解决开机自启后原版实时数据前端（`:18080`）无法跨网/远程打开的问题（12-19）**：`voxguard-legacy-backend.service` 默认将 `web_console/server.py` 绑定在 `127.0.0.1:18080` 仅限本机回环；现将 `web_console/autostart/start_legacy_backend.sh` 监听地址更新为 `0.0.0.0:18080` 并重启用户态服务，实测工位远程 `http://100.109.116.59:18080` 返回 `HTTP 200`，与 `:8080`（展览前端）、`:8081`（教学前端）三端无冲突共存。
81. **查明远程静态实测 `/imu/data` 全零的硬件根因（12-19）**：通过 `:18080/api/status` 远程读取 C63A 实时状态帧与 `#MANUAL ... V:4143 B:1 I:0` 调试流，确认当前底盘 12V 主电源未开（仅 Orin USB 反供电 `4.14 V`，触发 `batt_latch=true` 欠压锁）且下位机未按 `RESET` 完成 IMU 初始化（`imu_valid=false`、`acc=[0,0,0]`、`gyro=[0,0,0]`），并非上位机解析 Bug；已将「开 12V 总电 + 按 C63A `RESET` + 核对 `IMU✓` 与 `Acc Z ≈ 9.8 m/s²`」记入现场必做首项 `FT-01`。

### 做出了什么新东西
82. **建立「工位远程开发日志 + 现场实车测试日志」双日志常驻同步机制（12-19）**：将历史工程进展与最新周期完整归档至 `~/VoxGuard/CHANGELOG.md`（每次开发随时同步更新），并新建 `~/VoxGuard/FIELD_TEST_LOG.md` 专门管理需在实车旁执行的安全确认、传感器标定、新图采集与实车跑圈验收清单，支持工位远程编码与现场集中测试高效衔接。
83. **完成稳定采图启动链改造与实机验证（12-22）**：
    - 查明此前建图不稳定的 4 项根因：`start_fusion_slam.sh` 释放串口误打旧端口 `:8080` 导致 `c63a_imu_node.py` 与 `:18080 server.py` 争抢 `/dev/ttyACM0`；`stop_module("slam")` 漏杀旧定位/静态 TF 进程且未等待 `/dev/ttyUSB0` 释放；默认 `slam_mode` 分裂；缺少存图非空校验。
    - 新增 `scripts/stable_mapping.launch.py` 与 `scripts/start_stable_mapping.sh`（严禁改动 `jetson_robot_ws`）：串联 `LD06 (/scan_raw) -> scan_bracket_filter_node.py (/scan) -> scan_adapter.py (/scan_slam)`、复用 `:18080` `/imu/data`（零 `/dev/ttyACM0` 冲突）、显式对齐实车雷达外参 `base_link -> laser_frame = (-0.10, 0.0, 0.14)`、保证 `rf2o (publish_tf=False)` + `EKF (odom->base_link)` + `slam_toolbox (map->odom)` TF 唯一。
    - 备份并加固 `web_console/module_manager.py`（`module_manager_bak_slam.py`）与 `web_console/server.py`（`server_bak_slam.py`）：`save_map` 增加有效栅格拦截、时间戳防覆盖 `map_20261210_152729` 并返回占据/空闲栅格数、分辨率与米制尺寸。
    - 现场实测（12V 通电后 `voltage_v = 11.13–11.21 V`、`imu_valid = true`、`Acc Z ≈ 9.91–9.92 m/s²`）：`/scan_raw 9.99 Hz`、`/scan ~10 Hz`、`/scan_slam 9.99 Hz`、`/imu/data 39.96 Hz`、`/odometry/filtered 18.73 Hz`、`/map 1.0–1.25 Hz`，无 blocking topics 与串口冲突。
84. **同步本地定位器 v5.0 增量改进、用户级 systemd 自启核验与 `AGENTS.md` 交接卡（12-22）**：保留 `scripts/imu_scan_localizer_v4_bak.py` 只读备份，同步 `localization/scan_matcher_v5.py`、`scripts/imu_scan_localizer.py`、`config/localizer_v5.yaml`、`eval/test_localizer_v5.py` 最新实现；核验 `Linger=yes` 与用户级 `voxguard-legacy-backend.service`（`:18080`）/`voxguard-expo-frontend.service`（`:8080/:8081`）双服务自启运行；新建根目录 `AGENTS.md` 供 Codex 与协作智能体只读同步现状。
85. **完成新基准地图采集与 CAD 刚体自动拟合工作台闭环（12-22）**：启用新采地图 `map_20261222_155110`（`271×314 @ 0.03 m/px`，四墙闭合零重影）替代旧基准图 `map_20261210_152729`；新增 `web_console/cad_aligner.py`、`/cad_fit` 自动拟合工作台（`cad_fit.html`/`cad_fit.js`）及 `POST /api/map/cad/autofit`、`GET/POST /api/map/cad/alignment` 接口，实现「结束建图保存 → 自动跳转 CAD 拟合」闭环，并按 `map_id` 动态读取 `config/map_alignments/<map_id>.json`（完整支持 `yaw=116.8°` 大旋转角 Canvas 渲染，不修改只读 `lane_map/maps/` 原文件）。
86. **上线稳定定位启动链并根治 v5.0 定位 `AMBIGUOUS|S3` 死锁（12-22）**：新增 `scripts/start_stable_localization.sh` 替代易异常退出的旧 `start_mapping.sh localization`（保留 `LOCALIZER_BACKEND=legacy_amcl` 回退开关），保证 `/scan` 严格单实例与单线程 BLAS 生效；修复 `localization/scan_matcher_v5.py` 无轮速状态下 `AMBIGUOUS|S3` 死锁（拒收帧 3 帧内强衰减归零 `cv_vx`、拆清 `AMBIGUOUS` 与真实丢跟 `LOST`、连续 10 帧拒收转 `0.90 s` 限频自愈重定位与 2 帧一致防 180° 误跳、`/initialpose` 完整清零状态机），`eval/test_localizer_v5.py` 扩展至 8 项回归测试全部通过。
87. **升级寻迹避障消抖保护并上线 `:18080`「保护 & PID 调参」在线窗口（12-22）**：升级 `web_console/nav_route_mixin.py` 避障逻辑（`obs_min_range_m=0.06 m` 盲区过滤、`obs_min_points=3` × `obs_debounce_frames=3` 防单飞点误停、新增 `OBSTACLE_PAUSE` 迟滞自动续跑开关与 `steer_center_cmd` 舵机中位微调、实时 `stop_reason` 与 5 条 `stop_history`）；新增 `POST /api/nav/config/save`（原子落盘 `config/nav_tuning.json`）与 `/api/nav/config/reset`；`:18080` 前端新增「保护 & PID 调参」弹窗与实时诊断徽章，7 项离线单元测试全部通过。
88. **上线 CSI 两阶段 TensorRT FP16 红绿灯识别与巡航路口联动闭环（12-22）**：
    - **两阶段视觉架构**（`perception/traffic_light_detector.py`）：Stage 1 采用本地导出的 `YOLOv8n TensorRT FP16`（`models/yolov8n_fp16.engine`，已 gitignore，自动降级兜底至 `yolov8n.pt` FP16）检出竖直红绿灯柱（`h/w >= 1.15`、`area >= 100 px`，多灯柱按面积与底边 `y2` 选最近主灯）；Stage 2 实行上区（`0~40%` 仅判 `RED`）、中区（`40~60%` 跳过，彻底忽略黄灯与熄灭暗橙中灯罩）、下区（`60~100%` 仅判 `GREEN`）分级判色——近中距优先强色亮核（Level 1，`max V >= 220` + 抗 IMX219 紫红偏色），远距过曝白芯自动切入 Level 2 亮核上下位置辅助判色（兼容三灯与双灯，水平内缩 `15%~85%` + 暗壳基线 `median V <= 135`，前端叠字 `TL:RED(POS)` / `TL:GREEN(POS)`），并保留 3 帧消抖与 2 帧运动丢帧保持；
    - **地图路口标注与自动转向/等灯状态机**（`web_console/nav_route_mixin.py`、`server.py`、`index.html`、`panel_nav_route.js`）：`:18080` 新增「🚦 标注红绿灯」两点标注（停止线 + 入路口方向）并原子落盘至 `config/traffic_lights/<map_id>.json`；巡航进入路口观察区自动按路径转角判定 `RIGHT_TURN`（右转豁免 `RIGHT_EXEMPT` 不看灯）、`STRAIGHT` / `LEFT_TURN`（仅 `RED` 触发停止线前 `TRAFFIC_LIGHT_WAIT` 等待变绿续跑，黄灯忽略正常通行），严格保持 `E-STOP > 串口看门狗 > 雷达避障 > 红绿灯` 安全优先级；调参窗新增 `tl_yolo_conf` 等在线热调项；
    - **离线回归测试**：新建 `eval/test_traffic_light.py`，覆盖两阶段分级判色、远距白芯位置辅助、未亮灯边缘白墙防误报、近远双灯择优、四面灯柱正面绿压侧面红、直/左/右转向判定、右转豁免、黄灯放行、雷达避障优先与循环重布防，12 项回归测试全部通过。
89. **完成红绿灯全链路收口修复与连续平滑寻迹升级（12-23）**：
    - **近距双灯 Stage 1 兜底与纵向放宽**（`perception/traffic_light_detector.py`）：放宽 Stage 1 灯箱纵向截断至 `y_center <= max(tl_roi_bottom, 0.80)`（修复 `tl_roi_bottom=0.58` 误滤近距灯箱问题）；新增 `detect_poles_fallback()` 近距黑箱 + 强色亮核兜底分支（仅 YOLO 未检出时触发，严格校验 `V < 85` 竖直暗壳 `1.20 <= h/w <= 5.0`、`area >= 400 px`、`median_V <= 95`，前端标注 `POLE(FB)`，过滤橙色椅子/白墙/斑马线）；
    - **`:18080` 红绿灯标注增删改查与按图落盘**（`web_console/nav_route_mixin.py`、`server.py`、`index.html`、`panel_nav_route.js`）：修复 `_tl_storage_path()` 绑定 `self.active_map` 自动切换与落盘 `config/traffic_lights/<map_id>.json`；补齐按 `id` 单点删除、`POST /api/nav/traffic_lights/undo` 撤销上一个与 `clear` 一键清空接口，前端工具栏与调参弹窗同步增加「↩️ 撤销」「🗑️ 清空红绿灯」及逐条删除按钮，删除时安全复位等待态；
    - **根治红灯停车后变绿不起步（死人看门狗误杀）**：定位实车 `TRAFFIC_LIGHT_WAIT`（及 `OBSTACLE_PAUSE`）下发零速帧未清除 `_drive_active` 导致 300 ms 后被 `_deadman_watchdog_tick()` 取消导航（`"看门狗停车"`）的根因；主动零速等待时清 `_drive_active = False` 并刷新 `_last_drive_mono`（串口写失败仍立即 `UART_ERROR`），绿灯放行（兼容 `color` 与 `pos`）写入 `_tl_cleared_ids` 防重锁（驶离 `> 1.5 m` 自动重布防）并清零 PID 积分，补充 `[TL]` 状态切换日志；
    - **连续平滑寻迹升级（消除直道 S 形画龙）**：新增 `_smooth_and_resample_path()` 保形平滑（单点最大偏移 `<= 2.5 cm`）+ `0.05 m` 等弧长重采样；新增 `_project_and_lookahead_locked()` 连续线段正交投影前瞻与真实正交 `cte_m`；加入直道微误差死区（`< 2.5 cm` 且 `< 2°` 抑制高频微调）与自适应舵角变化率限幅（直道 `180 / 0.1s`、弯道 `380 / 0.1s`）；
    - **离线回归测试**：`eval/test_traffic_light.py` 扩展至 **15 / 15** 全部通过（新增看门狗防误杀+绿灯起步、直道平滑收敛 `flips=0`、近距双灯 `POLE(FB)` 与负样本拦截测试）。
90. **完成系统图传性能优化、四面灯柱斜视角防串光、入路口切向加固与 Orin 车端离线语音播报（12-23）**：
    - **CSI 与图传性能大幅减负**（`perception/lane_vision/nodes/csi_lane_node.py`、`web_console/server.py`）：`csi_lane_node.py` 默认采集帧率调至 `12 fps` 并默认跳过未使用的重型 `CurveLaneDetector` 拟合（保留 `CSI_ENABLE_LANE_FIT=1` 开关），CPU 占用从 **`211%` 降至 `18.9%`**；`server.py` `/api/camera/stream` 改为 `lane_seq` 事件驱动且限频 `<= 8 FPS`，消除香港 DERP 中继下 `453 KB` 发送积压（降至 **`17 KB`**），后端出帧率从 `0.5 FPS` 恢复至 **`6.0+ FPS`**；
    - **四面灯柱斜视角防串光与入路口切向加固**（`perception/traffic_light_detector.py`、`web_console/nav_route_mixin.py`、`config/nav_tuning.json`）：Stage 2（覆盖 Level 1 与 Level 2）对紧贴灯箱左右边缘的侧面光斑（`rel_x < 0.22` 或 `> 0.78`）施加 `0.20~0.25` 显著降权，同框红绿冲突强制中心区正面 `RED` Fail-Safe 优先；`classify_intersection_turn()` 改用路线自身在停止线前 `0.50 m` 的真实切向作为 `theta_in` 防手偏误判右转豁免；恢复安全默认参数 `tl_trigger_dist_m = 1.20`、`tl_stop_dist_m = 0.25`、`tl_turn_deg = 45.0`；
    - **Orin 车端离线中文语音播报**（`web_console/voice_announcer.py`、`assets/audio/*.wav`）：预生成 8 条离线中文 `.wav`（`nav_start`、`tl_red_wait`、`tl_green_go`、`tl_right_exempt`、`obs_pause`、`low_battery`、`nav_arrived`、`estop`，已纳入版本控制），自动选定 `USB PnP Audio Device`（`pulse:alsa_output.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo`），单守护线程 + 长度 1 覆盖槽严格非阻塞播报（实测 `0.050 ms`），支持独立冷却（`obs_pause 5s`、`low_battery 60s`、其余 `1.5s`）、`VOXGUARD_VOICE_ENABLED=0` 开关、边沿触发及 `POST /api/voice/test` 试听接口；
    - **离线回归测试**：累计 **21 / 21** 全部通过（`eval/test_traffic_light.py` 17 项 + `eval/test_voice_announcer.py` 4 项）。

91. **完成离线语音响度统一与调参集成、全车道宽带停止线包络升级及直接绿灯播报修复（12-23）**：
    - **离线中文语音响度归一化与 `:18080` 调参弹窗集成**（`assets/audio/*.wav`、`web_console/voice_announcer.py`、`nav_route_mixin.py`、`index.html`、`panel_nav_route.js`）：使用 `edge-tts`（`zh-CN-XiaoxiaoNeural`）重新合成 `estop.wav`（「已紧急停车」），并用 `ffmpeg` 对全部 8 条离线语音执行 **EBU R128 + 有效人声 RMS 响度归一化**（`-14.3 ~ -15.1 dBFS`，`22050 Hz` 单声道 16-bit PCM）；将 `voice_enabled`、`voice_volume_pct`（`0~150%` 实时映射 `paplay --volume`）、`voice_obs_cooldown_s`、`voice_low_battery_v`、`voice_battery_cooldown_s` 统一纳入 `config/nav_tuning.json` 与 `:18080`「🎛️ 保护 & PID 调参」弹窗（含 8 条语音下拉选择与「🔊 试听」按钮），支持 `VoiceAnnouncer.apply_config()` 热更新；
    - **全车道宽带停止线 + 车身包络扫线 + 车头前悬测距 + 方向门控**（`perception/traffic_light_detector.py`、`web_console/nav_route_mixin.py`、`index.html`、`panel_nav_route.js`）：适配实车大车身（长 `0.50 m`、宽 `0.30 m`，雷达距车尾 `0.10 m` / 距车头 `0.40 m`），新增 `tl_stopline_half_width_m`（默认 `0.80 m`，总宽 `1.60 m` 覆盖整条道路与借道区）、`robot_width_m`（默认 `0.30 m`，横向扫线包络 `0.95 m`）、`lidar_to_front_m`（默认 `0.40 m`，按车头最前端 `front_dist_m = along_m - lidar_to_front_m` 测距防车头探出停止线）与 `tl_yaw_tol_deg`（默认 `±55°` 严防对向车道误触发）；`:18080` 地图画布同步按真实宽度 `2 * tl_stopline_half_width_m` 绘制红色停止线横杠；
    - **直接绿灯通过语音播报修复**：修复 `nav_route_mixin.py` 中 `tl_green_go` 仅绑定在 `if was_waiting:`（红转绿恢复起步）导致「直接绿灯通过路口」静默不播报的盲区，现首次直接绿灯通过同样触发 1 次「绿灯通行」播报并记录 `[TL] 绿灯直接通行` 日志，`tl_green_go` 冷却调至 `3.0 s` 防止相邻重标路口连播；
    - **离线回归测试**：累计 **25 / 25** 全部通过（`eval/test_traffic_light.py` 20 项含借道宽带/对向过滤、车头前悬提前刹停、直接绿灯首次播报 + `eval/test_voice_announcer.py` 5 项含 `apply_config` 热更新）。

---

## 周期五：2026-12-17（周四）（12-11 ~ 12-17）

### 解决了什么问题
71. **解决 Orin 无线连接偶发断流休眠与跨网远程不可控问题**：永久关闭 NetworkManager Wi-Fi 省电模式（`powersave=2`），部署 `orin-wifi-keepalive.timer` 自动守护校园网 `iFudanNG.1x`（优先级 `100`）与现场局域网 `lzt-M`，配合 Tailscale（`100.109.116.59`）实现场地通电、工位免密 SSH 与 Web 前端跨网直控。
72. **解决浏览器切屏/失焦误停自动巡航及前端点云稀疏滞后问题**：修复 `server.py` `send_manual_drive()` 被动零帧误中断自动导航/舵机测试的问题（保留空格急停与手动接管最高优先级）；将 `/api/pose_stream` SSE 实时激光点数从 `45~56` 点提升至 `180` 点（发送缓冲扩至 `32 KB`），前端视觉平滑时间常数 `tau` 从 `0.14s` 压至 `0.035s`。
73. **定位并解决 `rf2o + AMCL` 严重漂移及「点图校准车位」无响应/偶发冻死问题**：查明原 `rf2o` 在平墙滑移达 `13 cm/0.5s`、转弯滞后 `12°~17°`；查明旧 `global_scan_match_init.py` 全图搜索仅对点击点加 `0.012` 弱偏置导致点图校准跳回旧位；通过实拍点云-地图叠加排除 LD06 雷达硬件故障（左/下/右三墙中位误差 `0.0 cm`），确认偏差源于旧图北墙穿空变化、长方形 180° 对称二义性及新旧切图脚本抢占话题。

### 做出了什么新东西
74. **完成 C63A 底层串口协议解析、分步交互式舵机极限排查脚本与前端一键舵机循环测试**：编写 `scripts/test_servo_limits.py` 支持架空步进测零点与左右机械限位，并在前端新增 `POST /api/servo/sweep/{start,stop}`「一键舵机循环测试（最右 2s ↔ 中间 2s）」按钮（严格遵守 `HTTP 423` 急停锁）。
75. **升级规定路线行驶 · 模式 A 循迹控制器与前端实时调参面板（`web_console/nav_route_mixin.py`）**：将顺序航点判定升级为 24 点前向滑动窗口最近点跟踪，加入条件抗饱和积分、阿克曼 Pure-Pursuit 平滑转向（`L_eff=0.26m`）、转向速率限幅、`0.85m` 弯道预减速与 4 帧防误停消抖；前端新增「单程行驶 / 循环巡航」、醒目红色「■ 停止循环」、实时 `CTE (cm)` 横向误差 HUD 与在线循迹热调参条。
76. **在 `server.py` 内零串口冲突复用 C63A 数据流发布 `50 Hz /imu/data`**：无需额外抢占 `/dev/ttyACM0` 即可向 ROS 2 提供 50 Hz 六轴陀螺仪与加速度计数据，实测原地左转 90° 陀螺仪跟踪为 `91.7°`、静止抖动 `0.0°`。
77. **构建双端口展览（`:8080`）与本科教学实验（`:8081`）前端控制台及开机自启体系（`expo_server.py` + `autostart/`）**：配套语义地图配置（`config/exhibition_map_semantics.yaml`）与任务调度框架，支持开机 systemd 用户服务自动拉起。
78. **研发并升级纯 NumPy 解耦的 2D 激光+轮速+IMU 定位引擎至 v5.0（`localization/scan_matcher_v5.py` + `scripts/imu_scan_localizer.py` + `config/localizer_v5.yaml`）**：
    - 陀螺仪比例系数校准（`gyro_scale_z: 0.9815`）与严格静止零偏低通估计；
    - 轮速编码器（独立话题 `/wheel/odom`，避免被 `rf2o` 污染，超时优雅降级 `WHEEL_STALE`）+ 50 Hz IMU RK2 中点预积分与 `100 ms` 逐束运动去畸变（适配 LD06 扫描起点戳与顺时针负角增量）；
    - 车尾雷达杠杆臂（`laser_offset_x = -0.10 m`）全链路投影与解析雅可比补偿；
    - 各向异性预测协方差 MAP 正则化 + 双线性距离场 7 步 IRLS Levenberg-Marquardt 精配 + 单面平墙退化特征值投影；
    - 孤立 `<3` 点桌椅腿簇剔除、16 扇区配额均衡、非对称穿透惩罚与在线穿空掩码；
    - 防 180° 对称误跳变（航向硬锁窗 + 双峰边际 `<0.08` 判 `AMBIGUOUS` 拒跳 + 大跳变连续 4 帧投票提交）；
    - 支持 `internal_odom_plus_map` 标准 REP-105 TF 树、`15 Hz` `/voxguard/pose_2d` 与 `/voxguard/localizer_diag` 诊断话题及 `--readonly-diag-seconds` 零干扰只读实测模式。
79. **编写并通过 6 项无 ROS 依赖离线定量仿真套件（`eval/test_localizer_v5.py`）**：在 Orin 上实测 90°/360° 陀螺仪误差降至 `0.007° / 0.026°`，运动去畸变墙面残差 `8.94 -> 0.31 cm`，180° 急转杠杆臂漂移 `10.82 -> 0.00 cm`，平墙退化沿墙零滑移，30% 北墙穿空+杂点下位置 RMSE `0.90 cm`、单帧平均耗时 `13.06 ms`（`<15 ms`），对称双峰拒跳与 4 帧投票全部达标。

---

## 周期四：2026-12-10（周四）（12-04 ~ 12-10）

### 解决了什么问题
60. **解决实车定位 AMCL 粒子难收敛与远距穿墙噪点拉偏匹配的问题**：定位模式此前使用 `laser_max_range: 8.0`（29.3% 激光点越过挡板打到外墙）、`max_beams: 90`、`sigma_hit: 0.15` 且 `max_particles: 2500`，导致全局撒粒子后标准差高达 `0.73m / 51.5°`；现将 `slam_mapping/config/amcl.yaml` 优化为 `laser_max_range: 3.8`、`max_beams: 200`、`sigma_hit: 0.07`、`max_particles: 5000`、`update_min_d/a: 0.03` 并配齐 `rf2o` 旋转噪声模型与关闭随机瞬移。

### 做出了什么新东西
61. **新增 360° 全局旋转扫描匹配一键初始化脚本（`slam_mapping/scripts/global_scan_match_init.py`）**：基于 OpenCV 距离变换似然场对 `/map` 全部自由栅格与 360° 航向做粗到精相关扫描匹配（3.8m 内全激光束），5.6s 完成全局求解并向 `/initialpose` 注入高精度位姿；实场验证 317 束激光 `≤10cm` 命中率 **95.0%**、中位误差 **0.0 cm**，AMCL 瞬间收敛至 `std_x=0.115m, std_y=0.091m, std_yaw=5.1°`。
62. **新增持续局部扫描-地图吸附校正节点（`slam_mapping/scripts/scan_to_map_snap.py`）**：以 2.5 Hz 在当前 `map->base_link` 周围 `±0.80m / ±25°` 窗口内做粗到精距离变换似然场匹配（3.8m 内全激光束），一旦检测到 `rf2o` 打滑导致激光偏离地图（偏移 ≥3.5cm 或 ≥2.5° 且匹配得分提升 ≥0.03、命中率 ≥82%），自动通过 `/initialpose` 将 AMCL 精准吸附回墙面真值，彻底解决粒子坍缩后无法自行拉回平移偏差的问题。
63. **修复 `:8080` 中控台 Wi-Fi 卡顿与地图/定位状态不可见问题（`VoxGuard/web_console/`）**：清理 `voxguard.targets` 中 270 个过期 `LOST` 目标将 `/api/status` 从 `1.42 MB` 压降至 `35 KB`（提速 40×）；新增 `/keepout_filter_mask`（青色）与 `/lane_markings_vis`（橙色）CAD 道路图层叠加、`/amcl_pose` 实时收敛状态徽章、一键「360° 扫描重定位」以及 `web_map_aligner.py`（`:8081`）Tailscale/Type-C `HOSTS` 白名单。
64. **升级前端位姿与雷达推流为 15 Hz SSE 长连接 + 60 FPS 平滑插值**：将 `server.py` TF 轮询从 5 Hz 提至 20 Hz，新增单连接长推送流 `GET /api/pose_stream`（`TCP_NODELAY`），无线 Tailscale 实测达 `10.2 FPS`（跑满 LD06 10 Hz 转速），配合前端 60 FPS 最短角平滑插值彻底消除画面卡顿。
65. **接入 C63A 下位机 20 Hz 实时舵机打角显示与实测范围标定**：在 `uart_monitor.py` 提取 40B 状态帧 `d12`/`d13`，按实车实测范围 `1000 ~ 1500 ~ 1880 µs` 标定百分比与等效转角并接入 15 Hz SSE，在 `:8080` 2D 地图 HUD 实时显示 `d12 µs` 与左右打角进度条。
66. **新增地图选点自动导航（A\* + 阿克曼 Pure Pursuit/滤波 PID）与展示路线采集循环巡航**：支持在 `:8080` 2D 地图上点击选点做避障 A\* 规划并低速自动开往目标（解锁满舵 `-1500..+1425`、动态前瞻 `0.36→0.24m`、大角度保底满舵、电机死区下限 `150`、速度 `150~300` 可调、看门狗 `1.5s`、已按需关闭雷达防撞暂停）；新增「🔴 采集路线 → ⏹ 结束保存（`VoxGuard/config/demo_route.json`）→ 🔁 无限循环巡航」展示模式。
67. **全面代码审计并修复 6 项逻辑与鲁棒性隐患（`VoxGuard/web_console/`）**：收窄 `load_map()` 与 `module_manager.py` 的 `pkill` 规则为 `__node:=map_server` / `lifecycle_manager_localization` 彻底杜绝误杀 CAD 道路热重载服务；修复前端 `poll()` 600ms 覆盖 SSE 最新位姿造成的画面回弹；修复 `BEHIND_STOP` 潜在自动窜车、非闭环路线循环自动用 A\* 规划安全返程并清零 `_nav_d_filt`；`load_map()` 自动兜底激活卡死的 `map_server`/`amcl` 并自动拉起 5 Hz `scan_to_map_snap.py`；新增 `POST /api/nav/config` 支持巡航中实时热调速度/打角/Kp/Kd；给 `c63a` 快照加线程锁并在导航栏透出串口发送错误。
68. **二轮安全与边界审计修复（`VoxGuard/web_console/server.py`）**：新增 TF 时间戳新鲜度校验（`>1.5s` 立即触发 `POSE_STALE` 安全停车，杜绝定位断流盲开）；隔离选点导航与循环巡航/采集路线状态机（选点自动退出循环并拦截采集中误触）；修复 `load_map()` 日志句柄泄漏并为 `/api/pose_stream` SSE 增加 8 路并发上限与 3 秒写超时防僵尸线程堆积。
69. **修复 EKF 融合建图重影、按钮卡顿并新增「🔄 重新建图」按钮（12-10）**：将 `sensors_and_tf.launch.py` 与 `slam_toolbox_fusion.yaml` 近距裁剪调至 `0.26 m` 彻底滤除前方 CSI 支架 20cm 假障碍点；建图期禁用 `0 Hz` 无效 `rgbd_odometry`、Astra 节点与自动拉起的 `vision_lane` 释放 CPU 恢复 `rf2o` 满血 10 Hz 与 EKF 30 Hz；在 12-08 版 `:8080` 中修复 `module_manager.py` EKF 进程检测假报错、用纯 Python `/proc` 扫描将状态接口提速 34×（`280ms -> 8.2ms`），新增 `POST /api/map/reset`「🔄 重新建图」按钮及 15 Hz SSE `/api/pose_stream` + 60 FPS 插值 + 地图进度 HUD。
70. **根治 EKF 融合建图左右镜像剧烈漂移 Bug（12-10）**：定位到 `fusion_slam.launch.py` 漏接 `scan_adapter.py`，导致 `rf2o` 与 `slam_toolbox` 直接消费 LD06 顺时针负增量 `/scan`（`angle_increment < 0`），旋转方向与 6 轴 C63A IMU 完全镜像相反；现已在 `sensors_and_tf.launch.py` 接入 `scan_adapter.py` 将 `/scan`（`0.26~3.8m`）转为标准 ROS 逆时针正增量 `/scan_slam`，并将 `rf2o` 与 `slam_toolbox_fusion.yaml` 统一切至 `/scan_slam`，实现雷达与 6 轴 IMU 同向精准融合。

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

71. **2026-12-10 定位 AMCL 启动崩溃修复与闭环加固**：
    - 排查 `map_20261210_152729.yaml`（3cm 新图）导入定位后前端不更新的根因：Nav2 Humble `lifecycle_manager` 并发配置 `map_server` 与 `amcl` 时，`amcl` 在 `/map` 就绪前触发 `uniform distribution` 发生 `SIGSEGV (exit -11)` 退出，导致无 `map->odom` TF。
    - 更新 `slam_mapping/config/amcl.yaml` 将 `laser_min_range` 调整为 `0.26`（剔除 20cm CSI 支架盲区点），在 `slam_mapping/launch/ld06_slam.launch.py` 为 `amcl` 节点启用 `respawn=True`。
    - 同步加固 `VoxGuard/web_console/server.py` 的 `load_map()` 与 `_kick_amcl()`：切定位前清理 `scan_bracket_filter`/`ekf_node`/`c63a_imu_node` 防止 `/scan` 占用冲突，自动拉活并激活 `map_server` 与 `amcl`，随后运行 `global_scan_match_init.py --min-range 0.26 --max-range 3.8` 全局锁姿并拉起 5Hz `scan_to_map_snap.py`。

72. **2026-12-10 系统大体检 Bug 集中修复**：
    - 修复 `slam_mapping/scripts/scan_to_map_snap.py` 发布 `/initialpose` 时间戳使用当前时钟导致 `rf2o` TF 延迟时被 AMCL 判定外推未来并丢弃的问题，改为 `Time(sec=0, nanosec=0)`；同时新增静止高分跳过逻辑并调整默认/拉起频率至 `2.5 Hz`，显著降低定位贴合 CPU 占用。
    - 优化 `VoxGuard/web_console/server.py` 相机与车道线图像 JPEG 编码节流（10 Hz + `INTER_LINEAR`）降低后台 CPU，新增 `_detect_active_map()` 自动从进程命令行反推当前定位地图并在 `/api/status` 返回。
    - 增强 `VoxGuard/web_console/module_manager.py` 动态识别 `localization` 模式（显示「AMCL 2D 激光定位」），并清理遗留卡死的旧 `ros2 service call /reinitialize_global_localization` 进程。

73. **2026-12-10 定位响应速度与初始化速度全面加速**：
    - 优化 `slam_mapping/config/amcl.yaml`：`min_particles` `800->250`、`max_particles` `5000->1000`、`max_beams` `200->80`、`update_min_d` `0.03->0.01`、`update_min_a` `0.03->0.015`、`transform_tolerance` `0.5->0.3`，单次粒子滤波计算量降低 ~12 倍，微小移动即刻刷新。
    - 优化 `slam_mapping/scripts/global_scan_match_init.py`：对高分辨率（>5000 自由栅格）地图的粗搜阶段启用 2×2 步长降采样（精修阶段保持全分辨率），3cm 地图全局锁姿耗时由 ~10.5s 降至 ~2.5s。
    - 优化 `slam_mapping/scripts/scan_to_map_snap.py`：默认频率 `4.0 Hz`、冷却 `0.5s`（移动即刻快速贴合，静止自动跳过省 CPU），并同步更新 `server.py` `_kick_amcl()` 启动参数。

74. **2026-12-10 车体中心定位外参标定（`base_link -> base_laser: x=-0.10m`）**：
    - 因 LD06 激光雷达安装于车尾，`base_link` 沿雷达正前方前移 `10 cm` 对齐车身几何中心：更新 `slam_mapping/launch/ld06_slam.launch.py` 静态 TF `base_link -> base_laser` 为 `--x -0.10`。
    - 同步在 `global_scan_match_init.py`、`scan_to_map_snap.py` 加入 `--laser-offset-x -0.10`，并在 `VoxGuard/web_console/static/js/panel_lidar_map.js` 将点云绘制基准后移 `0.10m`，保证地图上的小车图标居中且点云仍与墙体严丝合缝。
- **#75 重启后 CAD 车道与禁行区叠加图层自动拉起修复 (2026-12-10)**:
  - 原因：换电池重启 Orin 后，`web_console/server.py` 与 `load_map()` 原先不会自动启动 `VoxGuard/lane_map/launch/keepout_mask.launch.py`，导致 `/keepout_filter_mask` 与 `/lane_markings_vis` 话题未发布，`:8080` 前端看不到已对齐保存的 CAD 图层。
  - 修复：在 `VoxGuard/web_console/server.py` 新增 `_ensure_keepout_overlay()`，在前端服务启动（`WebVizNode.__init__`）及加载定位地图（`load_map`）时自动检查并后台拉起 `keepout_mask.launch.py enable_vis_map:=true`，实测重启后 `map=True, keepout=True(360x220), lane_vis=True(360x220)` 自动就绪。

- **#76 恢复 :8080 地图导航、展示路线、舵机 HUD 与扫描重定位（2026-12-10）**
  - 在 VoxGuard 模块化控制台接入 A*、Pure Pursuit/PID、路线采集保存与巡航、1000–1880 µs 舵机反馈及异步 360° 扫描重定位。保留现有 CAD 图层和急停机制。
  - Orin 真机零速验收通过。现有路线 58 点、12.502 m。单点预览 5 个航点，巡航预览 76 个航点，舵机实测 1500 µs，扫描匹配完成。
- **#77 2D 激光定位大偏差四重根因修复与抗动态干扰重定位增强 (2026-12-10)**:
  - 根因：(1) 换电池重启后 `scan_to_map_snap.py` 未自动守护拉起，纯 `rf2o` 激光里程计受车旁人员走动干扰累积漂移超 1.1m；(2) `global_scan_match_init.py` 的 `extract_scan_xy()` 漏加 `args.laser_offset_x (-0.10m)`；(3) `amcl.yaml` 与拟合脚本原先 `max_range=3.8m` 截断了 8m×6.3m 房间对面 6.6m 远墙点云；(4) 车后 0.36~0.57m 站人/电脑占据约 20% 激光束，拉偏普通均值匹配。
  - 修复：补全 `global_scan_match_init.py` 的 `--laser-offset-x -0.10`，将 `amcl.yaml` / `global_scan_match_init.py` / `scan_to_map_snap.py` 统一放宽至 `8.5m` 并引入 **Top-78% Trimmed 抗动态遮挡评分 + 穿墙射线惩罚**（实测墙体 `raw=1.000, hit<=10cm=100.0%, med_err=0.0cm`）；在 `server.py` 增加 `_ensure_localization_snapper()` 自启动守护，并在 `:8080` 前端新增「📌 点图校准车位」一键破除长方形房间 180° 对称二义性。
