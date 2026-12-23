# AGENTS.md — VoxGuard (Jetson Orin Nano Super) 交接与作业规范

> 更新时间：2026-12-23 14:43（CST，Orin 实查）  
> 目标读者：接手现场联调、代码开发与验收的 AI 智能体（Codex / Antigravity 等）

---

## 1. 项目与仓库边界

- **可写主仓库**：`/home/nvidia/VoxGuard`（当前本地分支 `main`）
- **严格只读底座**：`/home/nvidia/jetson_robot_ws`（**严禁修改、覆盖或提交**；仅引用其既有驱动/配置）
- **双 GitHub 远程仓库（脱敏 URL 与推送分支规范）**：
  - `yifu`: `https://github.com/STAMONI/YiFu-building-about-RC-project.git` → **固定推送至独立分支 `voxguard`，严禁覆写 `main`**
  - `drivelab`: `https://github.com/STAMONI/DriveLab.git` → 含多车型分支（`main` / `RC_Car` / `roscar`），推送前必须核对分支归属与快进兼容性，**分叉时停下汇报、严禁强推**
- **默认禁令（未经主人当轮明确授权禁止执行）**：
  - 严禁发布任何非零 `/cmd_vel`、下发底盘运动指令或解除急停；
  - 严禁在未确认安全时启停或重启正在运行的定位/建图/硬件节点；
  - 严禁 `git push --force` / `--force-with-lease`、`git reset --hard`、`git clean -fd`；
  - 严禁打印或提交 `web_console/.expo-data/operator-token`、私钥、密码、带凭据 URL 或 `*_bak_*` 备份文件。

---

## 2. 硬件与串口现状（2026-12-22 实测）

- **主机**：NVIDIA Jetson Orin Nano Super (`nvidia-desktop`，Ubuntu 22.04，ROS 2 Humble)
- **底盘与 IMU（`/dev/ttyACM0`）**：Wheeltec C63A 阿克曼底盘，由 `:18080` `server.py` 独占打开并发布 `/imu/data`（`frame_id: imu_link`）。
  - 2026-12-22 最新实测：12V 总电已开，`mode = AUTO`、`voltage_v = 11.71 V`、`imu_valid = true (I:1)`、`batt_latch = false`、`estop_latch = false`、静止 `Acc Z ≈ 9.74 m/s²`、`/imu/data ≈ 50.16 Hz`。
  - **轮速编码器现状**：当前下位机固件**未输出真实轮速 `/wheel/odom`**（无真实轮式里程计）。
- **2D 激光雷达（`/dev/ttyUSB0`）**：LD06（`/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`），原生 450 束顺时针输出，经 `scan_bracket_filter_node.py` 屏蔽支架后以 `~10.01 Hz` 发布 `/scan`。
- **实车雷达外参**：`base_link -> laser_frame = (-0.10, 0.00, 0.14)`（车尾偏置 `x = -0.10 m`，**区别于**只读底座 `jetson_robot_ws/src/robot_fusion_bringup/config/static_tf.yaml` 中的旧值 `x = 0.08 m`）。

---

## 3. 服务、端口与 systemd 托管

- **用户级 `Linger`**：`loginctl show-user nvidia -p Linger` → `Linger=yes`
- **`voxguard-legacy-backend.service`**（`~/.config/systemd/user/voxguard-legacy-backend.service`）：
  - 状态：`enabled` / `active (running)`，监听 `0.0.0.0:18080`（`web_console/server.py`），持有 `/dev/ttyACM0` 并发布 `/imu/data`。
  - **重启规范**：必须使用 `systemctl --user restart voxguard-legacy-backend.service`，禁止手动 `kill` 后另起实例，避免形成双进程争抢 `/dev/ttyACM0`。
  - **重启后须知**：重启 `:18080` 后，雷达与定位节点不会自动拉起（`scan_hz` 会归零），需在 `:18080` 前端点击加载地图（或调用地图加载接口）重新启动定位与雷达链；重启后导航默认保持 `nav.active = false`。
- **`voxguard-expo-frontend.service`**（`~/.config/systemd/user/voxguard-expo-frontend.service`）：
  - 状态：`enabled` / `active (running)`，监听 `0.0.0.0:8080`（展览前端）、`0.0.0.0:8081`（教学前端），反向代理 `:18080`（鉴权令牌位于本地 gitignored 文件 `web_console/.expo-data/operator-token`）。
- 配置文件源码：`web_console/autostart/`（`start_legacy_backend.sh`、`start_expo_frontend.sh` 及 `user/` 模板）。

---

## 4. 地图与 CAD 旋转对齐资产

- **当前默认基准地图**：`map_20261222_155110.{yaml,pgm}`（`271×314 @ 0.03 m/px`，四墙闭合零重影，替代旧图 `map_20261210_152729`）。
  - 运行期地图库存放在 `web_console/.expo-data/maps/`（按原仓库惯例 gitignored，切勿误删）。
  - 旧基准原件只读保留于 `/home/nvidia/jetson_robot_ws/maps/map_20261210_152729.{yaml,pgm}`。
- **CAD 车道/禁行区真源（严格只读，严禁原地覆写）**：`lane_map/maps/lane_keepout_mask.{yaml,pgm}`、`lane_map/maps/lane_markings_vis.{yaml,pgm}`。
- **按 `map_id` 独立保存的 CAD 刚体对齐**：
  - 存储目录：`config/map_alignments/<map_id>.json`（待确认候选 `*.candidate.json` 与预览图 `eval/map_fit_preview/` 已加入 `.gitignore`）。
  - 当前已确认真值 `config/map_alignments/map_20261222_155110.json`：`dx = 0.03 m`、`dy = -2.86 m`、`yaw_deg = 116.8°`、`scale = 1.0`、`ros_origin = [3.617, -5.081, 2.039]`。
  - 前端 `/cad_fit`（`web_console/cad_aligner.py` + `static/cad_fit.{html,js}`）支持建图保存后自动跳转初拟合与拖拽微调；`:18080` 主画布按 `ros_origin[2]`（`yaw`）完整旋转渲染 CAD 叠加层。
- **展厅语义地图配置**：`config/exhibition_map_semantics.yaml`
- **存图保护**：`server.py` `save_map()` 强制时间戳命名、禁止覆盖 `map_20261210_152729`、拦截空图并返回占据/空闲栅格数、分辨率与米制尺寸。

---

## 5. 定位、建图与寻迹在线调参架构

### 5.1 稳定定位链（当前默认：v5.0）
- **启动入口**：`scripts/start_stable_localization.sh`（由 `web_console/module_manager.py` 在加载地图时调用，默认走 v5.0；保留环境变量 `LOCALIZER_BACKEND=legacy_amcl` 回退旧 `amcl + rf2o` 链路）。
- **核心保障**：
  - 严格单实例：`ros_scan_node.py`（`/dev/ttyUSB0`）与 `scan_bracket_filter_node.py`（`/scan`）先精准清理并等待串口释放后再拉起，严禁双节点抢 `/scan`；
  - 单线程 BLAS：显式设置 `OPENBLAS_NUM_THREADS=1`、`OMP_NUM_THREADS=1`、`MKL_NUM_THREADS=1`；
  - TF 唯一归属：仅 `scripts/imu_scan_localizer.py` 发布 `map -> odom` 与 `odom -> base_link`，静态 TF `base_link -> laser_frame = (-0.10, 0.00, 0.14)`；
  - **v5.0 防死锁状态机**（`localization/scan_matcher_v5.py` + `config/localizer_v5.yaml`）：拒收帧 3 帧内衰减归零 `cv_vx`；拆清 `AMBIGUOUS` 与真实丢跟 `LOST`；连续 10 帧拒收转 `0.90 s` 限频自愈重定位并要求 2 帧一致防 180° 误跳；`/initialpose` 完整清零速度与失锁计数。
  - 实测指标：单帧 `solve_ms` 均值 `20.86 ms`（P95 `22.69 ms`），冷重载 `hit = 95%~97%`、`sc = 0.860~0.876`，`eval/test_localizer_v5.py` 8 项回归全过。

### 5.2 稳定采图链
- **启动入口**：`scripts/start_stable_mapping.sh` + `scripts/stable_mapping.launch.py`（切勿直接裸跑 launch 文件而不传 `launch_bracket_filter:=false`）。
- 链路：`LD06 (/scan_raw)` → `scan_bracket_filter_node.py (/scan)` → `scan_adapter.py (/scan_slam)` + `/imu/data` + `rf2o (publish_tf=False)` + `EKF (odom->base_link)` + `slam_toolbox (map->odom)`。

### 5.3 寻迹保护与在线 PID 调参
- **核心实现**：`web_console/nav_route_mixin.py` + `web_console/server.py` + `web_console/static/js/panel_nav_route.js`。
- **接口与持久化**：
  - `GET /api/nav/config`：读取当前生效参数、`defaults`、`stop_reason`、`stop_history`（最近 5 条）及 `hard_limits`；
  - `POST /api/nav/config`：内存热生效（含参数上下限安全钳位，不重启服务/不断串口）；
  - `POST /api/nav/config/save`：原子写入（临时文件 + `os.replace`）持久化至 `config/nav_tuning.json`；
  - `POST /api/nav/config/reset`：一键恢复默认配置。
- **当前已验证首跑基线（`config/nav_tuning.json`）**：`kp=1.00, ki=0.06, kd=0.08, lookahead_m=0.36, max_vx=160, max_steer=1450, steer_center_cmd=-400, corner_slow_35=0.55, corner_slow_20=0.75, use_keepout=true, obs_enabled=true, stop_dist_m=0.25, obs_min_range_m=0.06, obs_min_points=3, obs_debounce_frames=3, obs_auto_resume=false`。
- **不可关闭安全硬底线**：前端一键急停（E-STOP）、串口通信看门狗与位姿超时硬保护均不可通过调参接口关闭（`hard_limits` 强制锁定）。


### 5.4 CSI 两阶段红绿灯识别与连续平滑寻迹
- **核心模块**：
  - `perception/traffic_light_detector.py`：Stage 1 `YOLOv8n TensorRT FP16`（COCO `cls=9` 竖直灯箱检测，`area >= 100 px`、`y_center <= max(tl_roi_bottom, 0.80)`，多灯柱选最近主灯；YOLO 漏检近距双灯时自动启用 `detect_poles_fallback()` 黑箱+强色亮核兜底 `POLE(FB)`）+ Stage 2 分区判色（上 `0~40%` 判 `RED`、中 `40~60%` 跳过、下 `60~100%` 判 `GREEN`，含 `rel_x < 0.22 / > 0.78` 贴边侧面灯降权与中心区 `RED` Fail-Safe 优先；近中距 Level 1 强色亮核优先，远距过曝白芯切换 Level 2 位置辅助 `TL:RED(POS)`/`TL:GREEN(POS)`；`classify_intersection_turn()` 使用路线真实入路口切向 `theta_in` 防手偏误判右转；兼容三灯/双灯，含 3 帧消抖与 2 帧运动保持）；
  - `web_console/nav_route_mixin.py`：巡航启动自动执行保形平滑 + `0.05 m` 等距重采样（`_smooth_and_resample_path`）、连续线段正交投影前瞻（`_project_and_lookahead_locked`）、直道微误差死区（`< 2.5 cm` 且 `< 2°`）与自适应舵角限幅（直道 `180/0.1s`、弯道 `380/0.1s`）；主动零速等待（`TRAFFIC_LIGHT_WAIT` / `OBSTACLE_PAUSE`）时清除 `_drive_active = False` 防止死人看门狗 300 ms 误杀导航；
  - `perception/lane_vision/nodes/csi_lane_node.py`：默认 `CSI_FPS=12` 且默认跳过未用的重型车道拟合（CPU `~18.9%`，`CSI_ENABLE_LANE_FIT=1` 可恢复）；`server.py` `/api/camera/stream` 采用 `lane_seq` 事件驱动限频 `<= 8 FPS`；
  - `eval/test_traffic_light.py`（20 项）与 `eval/test_voice_announcer.py`（5 项）：共 **25 项**离线回归测试；
  - `config/traffic_lights/<map_id>.json`：绑定 `self.active_map` 按地图 ID 自动切换保存的红绿灯标注（`:18080` 「🚦 标注红绿灯 / ↩️ 撤销 / 🗑️ 清空红绿灯」及逐条删除，`/api/nav/traffic_lights{,/add,/delete,/undo,/clear}`）。
- **本地模型与换机须知**：TensorRT 引擎 `~/VoxGuard/models/yolov8n_fp16.engine`（及 `models/*.{pt,onnx}`）已加入 `.gitignore` 不入库；若换机或重装 JetPack，需从只读底座 `/home/nvidia/jetson_robot_ws/vision_lane/models/yolov8n.pt` 复制至 `~/VoxGuard/models/` 后重新导出 FP16 `.engine`（缺失 `.engine` 时自动安全降级至 `yolov8n.pt` FP16）。
- **红绿灯业务与安全规则**：`evaluate_traffic_light_corridor()` 采用全车道宽带停止线（`tl_stopline_half_width_m=0.80 m`，画布实宽 `1.60 m`）+ 车身包络扫线（`robot_width_m=0.30 m`，有效半宽 `0.95 m`）+ 车头前悬测距（`lidar_to_front_m=0.40 m`）+ `±55°` 严格驶入方向门控；仅 `RED` 触发停止线前 `TRAFFIC_LIGHT_WAIT` 等待变绿续跑（保持 `nav.active = true`，绿灯放行后写入 `_tl_cleared_ids` 驶离 `> 1.5 m` 重布防）；**黄灯（`YELLOW`）全程忽略按正常通行处理**；巡航路线过路口**右转（`RIGHT_TURN`）自动豁免不看灯**，仅直行与左转看灯；安全优先级硬底线为 **`E-STOP > 串口看门狗 > 雷达避障 (OBSTACLE_STOP) > 红绿灯 (TRAFFIC_LIGHT_WAIT)`**。


### 5.5 Orin 车端离线中文语音播报
- **核心模块与素材**：`web_console/voice_announcer.py` + `assets/audio/*.wav`（8 条 `zh-CN-XiaoxiaoNeural` 离线 `.wav` 经 EBU R128 响度归一化至 `-14.3 ~ -15.1 dBFS`，已纳入 Git，拉取即用）；
- **运行机制**：自动探测物理 USB 音箱（`pulse:alsa_output.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo` / `aplay -D plughw:0,0`，无设备静默降级），单守护线程 + 长度 1 覆盖槽非阻塞播报（`< 0.1 ms`），独立冷却（`obs_pause 5s`、`low_battery 60s`、`tl_green_go 3.0s`、其余 `1.5s`），支持通过 `:18080` 调参弹窗与 `config/nav_tuning.json` 热更新开关、音量百分比（`0~150%`）、冷却及低电阈值（亦支持 `VOXGUARD_VOICE_ENABLED=0`）；
- **接口与状态**：在巡航边沿切换点触发 8 类事件（含直接绿灯首次通过与红转绿恢复起步双路径触发 `tl_green_go`），提供 `POST /api/voice/test` 及调参弹窗内试听按钮，并在 `/api/nav/status` 中返回 `last_voice_text` 与 `voice_device`。

---

## 6. 已完成 vs 待办清单

### 已完成
- 稳定采图链上线，采集四墙闭合新基准图 `map_20261222_155110`（`FT-02`）并打通 `/cad_fit` 自动拟合与大旋转角叠加渲染；
- 稳定定位脚本 `start_stable_localization.sh` 上线，根治 v5.0 无轮速 `AMBIGUOUS|S3` 死锁（8 项回归全过，单帧均值 `20.86 ms`，`/imu/data` 回升至 `50.16 Hz`）；
- 排查并解决寻迹中途单飞点误停，上线 `:18080`「保护 & PID 调参」弹窗与 `config/nav_tuning.json` 原子持久化（7 项单测全过），完成实车寻迹首跑验证；
- `:18080` / `:8080` / `:8081` 用户级 `systemd` 自启（`Linger=yes`）稳定运行；
- CSI 两阶段 TensorRT FP16 红绿灯识别（含远距 Level 2 位置辅助）、`:18080` 地图路口标注与直/左看灯+右转豁免+黄灯放行巡航联动、连续平滑寻迹、CSI/图传降载优化及 Orin 车端离线语音播报（25 项单测全过，含全车道宽带停止线包络、EBU R128 统一响度语音调参及直接绿灯播报）。

### 待办（按优先级）
1. **实车多圈精调与舵机核对（`FT-04` / `FT-05` 尾项）**：架空确认舵机零点与左右极限；在当前首跑基线上连跑 3 圈观察弯道 `CTE` 微调 PID；
2. **前端与系统增强**：顶部三态 IMU 状态灯；模式 B 多航点避障路线规划；`server.py` CPU 热点优化；
3. **轮速标定（`FT-06`）**：待 C63A 下位机开放真实 `/wheel/odom` 后完成 5 米 `wheel_scale` 标定。

---

## 7. 常用只读检查命令（零副作用）

```bash
# 1. 服务与 Linger 状态
systemctl --user status voxguard-legacy-backend.service voxguard-expo-frontend.service --no-pager
loginctl show-user nvidia -p Linger

# 2. 端口、核心进程与串口占用
ss -ltnp | grep -E ":8080|:8081|:18080"
ps -eo pid,ppid,%cpu,etime,cmd | grep -E "server\.py|expo_server\.py|ros_scan_node|scan_bracket_filter|scan_adapter|rf2o|ekf_node|async_slam_toolbox|imu_scan_localizer" | grep -v grep
fuser -v /dev/ttyACM0 /dev/ttyUSB0

# 3. :18080 实时底盘、定位与寻迹调参状态
curl -s http://127.0.0.1:18080/api/status | python3 -c "import sys,json; d=json.load(sys.stdin); print(d.get('uart_mon',{}).get('c63a')); print(d.get('rates')); print(d.get('pose'))"
curl -s http://127.0.0.1:18080/api/nav/config
curl -s http://127.0.0.1:18080/api/maps

# 4. ROS 2 话题列表（只读）
source /opt/ros/humble/setup.bash && ros2 topic list
```
