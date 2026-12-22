# AGENTS.md — VoxGuard (Jetson Orin Nano Super) 交接与作业规范

> 更新时间：2026-12-22（CST，Orin 实查）  
> 目标读者：接手现场联调、代码开发与验收的 AI 智能体（Codex / Antigravity 等）

---

## 1. 项目与仓库边界

- **可写主仓库**：`/home/nvidia/VoxGuard`（当前分支 `main`）
- **严格只读底座**：`/home/nvidia/jetson_robot_ws`（**严禁修改、覆盖或提交**；仅引用其既有驱动/配置）
- **双 GitHub 远程仓库（脱敏 URL）**：
  - `drivelab`: `https://github.com/STAMONI/DriveLab.git`
  - `yifu`: `https://github.com/STAMONI/YiFu-building-about-RC-project.git`
- **默认禁令（未经主人当轮明确授权禁止执行）**：
  - 严禁发布任何非零 `/cmd_vel`、下发底盘运动指令或解除急停；
  - 严禁在未确认安全时启停或重启正在运行的建图/硬件节点；
  - 严禁 `git push --force` / `--force-with-lease`、`git reset --hard`、`git clean -fd`；
  - 严禁打印或提交 `web_console/.expo-data/operator-token`、私钥、密码或带凭据 URL。

---

## 2. 硬件与串口现状（2026-12-22 实测）

- **主机**：NVIDIA Jetson Orin Nano Super (`nvidia-desktop`，Ubuntu 22.04，ROS 2 Humble)
- **底盘与 IMU（`/dev/ttyACM0`）**：Wheeltec C63A 阿克曼底盘，由 `:18080` `server.py` 独占打开并发布 `/imu/data`（`frame_id: imu_link`）。
  - 2026-12-22 实测：12V 总电已开，`voltage_v = 11.13–11.21 V`、`imu_valid = true (I:1)`、`batt_latch = false`、`estop_latch = false`、静止 `Acc Z ≈ 9.91–9.92 m/s²`。
  - **轮速编码器现状**：当前下位机固件**未输出真实轮速 `/wheel/odom`**（无真实轮式里程计）。
- **2D 激光雷达（`/dev/ttyUSB0`）**：LD06（`/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`），原生 450 束顺时针输出。
- **实车雷达外参**：`base_link -> laser_frame = (-0.10, 0.00, 0.14)`（车尾偏置 `x = -0.10 m`，**区别于**只读底座 `jetson_robot_ws/src/robot_fusion_bringup/config/static_tf.yaml` 中的旧值 `x = 0.08 m`）。

---

## 3. 服务、端口与 systemd 托管（2026-12-22 实查）

- **用户级 `Linger`**：`loginctl show-user nvidia -p Linger` → `Linger=yes`
- **`voxguard-legacy-backend.service`**（`~/.config/systemd/user/voxguard-legacy-backend.service`）：
  - 状态：`enabled` / `active (running)`，PID `20876`
  - 监听：`0.0.0.0:18080`（`web_console/server.py`），持有 `/dev/ttyACM0` 并发布 `/imu/data`
  - **重启规范**：必须使用 `systemctl --user restart voxguard-legacy-backend.service`，禁止手动 `kill` 后另起实例，避免 systemd 自动拉起形成双进程争抢 `/dev/ttyACM0`。
- **`voxguard-expo-frontend.service`**（`~/.config/systemd/user/voxguard-expo-frontend.service`）：
  - 状态：`enabled` / `active (running)`，PID `1567`
  - 监听：`0.0.0.0:8080`（展览前端）、`0.0.0.0:8081`（教学前端），反向代理 `:18080`（鉴权令牌位于本地 gitignored 文件 `web_console/.expo-data/operator-token`）。
- 配置文件源码：`web_console/autostart/`（`start_legacy_backend.sh`、`start_expo_frontend.sh` 及 `user/` 模板）。

---

## 4. 地图与语义资产

- **基准旧地图**：
  - 原始只读件：`/home/nvidia/jetson_robot_ws/maps/map_20261210_152729.{yaml,pgm}`
  - `:18080` 运行期地图库副本（gitignored）：`web_console/.expo-data/maps/map_20261210_152729.{yaml,pgm}`（`269×211 @ 0.03 m`，北侧墙面与当前场地已有差异）
- **CAD 车道/禁行区图层**：`lane_map/maps/lane_keepout_mask.{yaml,pgm}`、`lane_map/maps/lane_markings_vis.{yaml,pgm}`
- **展厅语义地图配置**：`config/exhibition_map_semantics.yaml`
- **存图保护**：`server.py` `save_map()` 强制时间戳命名、禁止覆盖 `map_20261210_152729`、拦截空图（占据 `<20` 或空闲 `<50` 栅格）并返回占据/空闲栅格数、分辨率与米制尺寸；新地图落盘于 `web_console/.expo-data/maps/`（与 `/api/maps` 读取目录一致）。

---

## 5. 稳定采图链与已知隐患

- **当前稳定采图链**（`scripts/start_stable_mapping.sh` + `scripts/stable_mapping.launch.py`）：
  - `LD06 (/scan_raw, 9.99 Hz)` → `scan_bracket_filter_node.py (/scan, ~10 Hz)` → `scan_adapter.py (/scan_slam, 9.99 Hz, 449 CCW)`
  - `:18080 server.py` → `/imu/data`（`frame_id: imu_link`，实测 `~39.96 Hz`）
  - `rf2o_laser_odometry`（`publish_tf: False`）→ `/odom_rf2o`
  - `ekf_filter_node`（唯一 `odom -> base_link` TF 发布者）→ `/odometry/filtered`（实测 `18.73 Hz`）
  - `async_slam_toolbox_node`（唯一 `map -> odom` TF 发布者）→ `/map`（实测 `1.0–1.25 Hz`，`0.03 m/px`）
  - 静态 TF：`base_link -> laser_frame (-0.10, 0, 0.14)`、`imu_link (0, 0, 0.05)`、`camera_link (0.12, 0, 0.10)`
- **已知注意点 / 隐患**：
  1. `start_stable_mapping.sh` 与 `module_manager.py` 清理旧进程时避开了 `scan_bracket_filter_node.py`（脚本内通过 `pgrep` 检测已存在时传 `launch_bracket_filter:=false` 防重复）；**切勿直接裸跑 `stable_mapping.launch.py`** 而不传 `launch_bracket_filter:=false`，否则在已有滤波节点时会形成双节点争抢 `/scan`。
  2. 建图高负载下 `/imu/data` 实测频率从标称 `50 Hz` 略降至 `~39.96 Hz`，`server.py` CPU 占用偏高（约 `60%–88%`），待后续优化热点循环。
  3. 备份文件 `web_console/module_manager_bak_slam.py`、`web_console/server_bak_slam.py` 及 `scripts/imu_scan_localizer_v4_bak.py` 保留作回退参考。

---

## 6. 已完成 vs 待办清单

### 已完成
- 稳定采图链上线并在实机验证 5 个核心话题频率、TF 唯一性与零串口冲突（`FT-02A`）；
- `localization/scan_matcher_v5.py` + `scripts/imu_scan_localizer.py` + `config/localizer_v5.yaml` v5.0 核心代码与 6 项离线定量测试（`eval/test_localizer_v5.py`），及 v4 只读备份（`scripts/imu_scan_localizer_v4_bak.py`）；
- 查明并解除 `/imu/data` 欠压全零问题（12V 通电后实测恢复正常）；
- `:18080` / `:8080` / `:8081` 用户级 `systemd` 自启与地图库列表恢复。

### 待办（按优先级）
1. **现场采图闭环（`FT-01` 尾项 + `FT-02`）**：原地逆时针轻转车头确认 `gyro z > 0`，慢速绕场一周保存新地图并做 CAD 对齐；
2. **定位器 v5.0.1 补丁与实车验收（`FT-03`）**：补齐无轮速退化防冻死（`cv_damped`）、`imu_frozen` 死帧检测、`wheel_ref_to_base_x`、单线程 BLAS 压降尾延迟，并在实车验收后切换前端默认定位链至 v5.0（摘除旧 `amcl + rf2o + snap`）；
3. **前端与系统增强**：顶部三态 IMU 状态灯；模式 B 多航点避障路线规划；`server.py` CPU 热点优化与 `Linger`/端口切回验收；
4. **底盘与巡航验收（`FT-04` / `FT-05` / `FT-06`）**：架空测舵机零点与左右极限、规定路线跑圈调参、待下位机开放轮速后标定 `wheel_scale`。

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

# 3. :18080 实时底盘/建图状态与地图列表
curl -s http://127.0.0.1:18080/api/status | python3 -c "import sys,json; d=json.load(sys.stdin); print(d.get(\x27uart_mon\x27,{}).get(\x27c63a\x27)); print(d.get(\x27rates\x27)); print(d.get(\x27map\x27))"
curl -s http://127.0.0.1:18080/api/maps

# 4. ROS 2 话题列表（只读）
source /opt/ros/humble/setup.bash && ros2 topic list
```
