# Jetson 实机验收记录 · 2026-11-23

## 环境审计

- Jetson aarch64，Ubuntu 22.04.5，内核 5.15.148-tegra，L4T R36.4.3（JetPack 6.2 对应版本）。六核 Cortex-A78AE，总内存 7620 MB，CUDA 12.6，TensorRT 10.3。RViz2 11.2.17。见 [系统及 ROS 图](logs/environment.log)。
- 未 source 时 ROS 环境变量未设置。加载 `/opt/ros/humble/setup.bash` 后为 Humble，初查无雷达、相机与定位节点。TF2 五秒采样为空，审计期间短时出现的 `/view_frames` 为审计工具自身。见 [初始 TF](logs/frames_initial.gv)。
- 现有 LD06 为独立 Python 驱动，Astra 目录包含 OpenNI 2.3.0.85、旧版 ROS launch 和历史 SDK 测试。系统 ROS 包清单缺少 slam_toolbox、Nav2、RTAB-Map 和 Astra ROS 节点。RF2O 和 TF 检查工具已在本工程构建。
- APT 模拟为 Humble Jammy arm64。完整方案 73 新装、3 升级、0 移除。升级为 bzip2、libbz2-1.0、liblcms2-2。安装待确认。见 [APT 模拟](logs/apt_simulation.log)。

## 结果

| 验收项 | 状态 | 证据或阻塞 |
|---|---|---|
| LD06 实时扫描 | 阻塞 | CP2102 `10c4:ea60` 已绑定 cp210x、12 Mbps，by-id 指向 `/dev/ttyUSB0`。当前用户无 ACL、非 dialout 组，现有驱动实际打开失败。brltty 已安装，两服务均 inactive，本轮未复现活跃抢占。见 [驱动探测](logs/ld06_probe.log)。 |
| 离线扫描与 RF2O | 通过 | 用 11-18 原始串口抓包在隔离 DDS 域回放，94 扫描、94 里程计样本。扫描 9.48 Hz，最长 0.137 s 间隔，中位收包到时间戳差 0.003 s，原始 QoS BEST_EFFORT / VOLATILE。坐标系 base_laser，角度 0 到 -6.26922 rad，步长 -0.01396 rad。450 个角度槽中有效射线中位数 447，观测距离 0.216–2.718 m，消息声明 0.02–12 m。见 [回放验收](logs/replay_acceptance.log) 和 [回放 QoS](logs/replay_qos.log)。 |
| 实机完整 TF、动态里程计 | 未验证 | 回放基座原点定义在雷达上，隔离域观测 `odom → base_link → base_laser` 各有一个发布者。RF2O 由真实历史扫描计算，净位移 0.004 m，无外部运动真值。重复静态边测试被拒绝。实机 TF 需安装外参及连续实机扫描。见 [重复 TF 检查](logs/guard_duplicate.log)。 |
| RViz2 动态地图、闭环 | 未验证 | RViz2 已在桌面用配置初始化 OpenGL 4.6。地图后端尚未安装，待手持或底盘低速走一圈验证。见 [RViz2 日志](logs/rviz_probe.log)。 |
| 二维地图、位姿图保存和加载 | 未验证 | 交付保存脚本与 AMCL 启动配置。离线构造的 2×2 栅格通过 `/map_metadata` 转发测试。见 [元数据测试](logs/metadata_check.log)。 |
| 重启后 AMCL 定位 | 未验证 | 需要先完成实时建图并得到地图 YAML/PGM，再通过 RViz2 初始位姿测试。 |
| 相机 ROS 数据、深度点云 | 阻塞 | 识别到 Astra Pro RGB `2bc5:0501`、深度 `2bc5:0403`。USB 集线器分支以 480 Mbps 枚举，整分支反复断开并重枚举，伴随 xUSB buffer overrun。V4L2 1280×720 MJPG 短测约 24.80–27.39 FPS，驱动报告至少 1 个 dropped buffer。深度 USB 节点不可写，Python OpenNI 探测崩溃，独立 native 探测另一次返回 devices=0。因断枚举与权限同时存在，SDK 崩溃具体根因未确认。见 [USB 日志](logs/usb_kernel.log)、[RGB](logs/rgb_probe.log)、[深度](logs/depth_native_probe.log) 和 [权限预检](logs/camera_preflight.log)。 |
| RGB-D RTAB-Map、内参/对齐/IMU | 未验证 | Legacy Astra ROS 驱动的构建依赖待批准。当前无 ROS 图像、内参、注册深度、点云或 IMU 数据，未生成数据库。 |
| Jetson 性能 | 部分验证 | 基线 4 次采样 RAM 4176–4210 MB。第二次回放采样 RAM 3693–3738 MB，各核瞬时 5–100%，交换区 928 MB，含桌面及其他进程。RF2O 快照 CPU 2.8%、RSS 25960 KiB，154 次匹配核心用时中位 0.341 ms，范围 0.149–0.923 ms。实机 SLAM CPU、内存、丢帧、地图频率、定位稳定性仍待测。见 [基线](logs/tegrastats_baseline.log)、[回放性能](logs/tegrastats_replay.log)。 |

## 复验条件

1. 对 LD06 当前串口授予临时 ACL，确认 `/scan` 持续输出。
2. 现场量取 XYZ 和 RPY，或明确使用手持激光原点作为基座。先静止检查漂移，再缓慢平移和转向。一次闭环路线中记录已知起止点、地图更新和里程计轨迹。
3. 安装批准的 2D 依赖后，实机保存地图和位姿图，在相隔一次进程重启及一次系统重启后分别验收 AMCL。记录定位收敛时间、已知路标位置误差和重复运行波动。
4. Astra Pro 直插 Jetson，确认 USB 稳定，再对当前深度 USB 节点授权，验证内参和对齐后启动 RGB-D。记录传感器帧间隔、CPU、RSS 和数据库重新加载结果。

本次系统包、用户组、udev、服务及原驱动均保持审计时状态。回放测试的 ROS 进程在运行结束时自动停止。

## 手持激光架构复验

- Jetson 上重新构建 RF2O Humble 工作区。默认手持 Launch 定义 `base_link` 与 `base_laser` 同原点同轴，RF2O 负责动态 `odom → base_link`。启动器在已有静态挂载 TF 时拒绝自行添加第二个发布者。见 [挂载预检](logs/handheld_mount_guard.log)。
- 初次模拟运动测试误差 0.1177 m。DDS 发现完成前漏过起始路段；完全相同的静止扫描还使 RF2O 的 IRLS 分母变成零。测试改为收到连续里程计后才运动，RF2O 补丁修复该除零，并且只有求解成功才发布里程计。平面速度两个分量均从估计的基座位姿差导出。见 [首次测试](logs/motion_before_fix.log) 与 [补丁](config/rf2o-humble.patch)。
- 最终已知轨迹测试通过。预期末位姿 `(0.6500 m, 0.2300 m, 0.3000 rad)`，RF2O 估计 `(0.6221 m, 0.2409 m, 0.3249 rad)`。平移误差 0.0300 m，偏航误差 0.0249 rad，95 条里程计时间戳严格递增。测试数据由隔离域中的几何模型生成。见 [最终运动测试](logs/motion_acceptance.log)。
- 用更新后的手持 Launch 回放历史原始串口抓包。收到 114 帧扫描和 112 条里程计，二者均约 9.41 Hz，两条 TF 边各有一个发布者。见 [历史抓包复验](logs/replay_handheld_acceptance.log)。
- Humble 的 slam_toolbox localization 代码在扫描时刻查询 odom TF，支持从位姿图和初始位姿启动。当前模式以 RF2O 提供该 TF。位姿图文件对缺失时启动器已验证会拒绝启动。实机移动、实际建图、YAML/PGM 与位姿图保存和重载、定位收敛与闭环仍未验证。见 [定位预检](logs/toolbox_missing_graph.log)。
- 实机复查串口仍不可读，`slam_toolbox` 仍缺失。仅安装二维建图和地图服务的 APT 模拟为 39 新装、3 升级、0 移除；升级项仍为 bzip2、libbz2-1.0、liblcms2-2。相机独立于二维定位，目前仍待 USB 稳定、权限与 ROS 驱动。见 [串口复验](logs/live_preflight_handheld.log) 和 [二维 APT 模拟](logs/apt_2d_simulation.log)。

## 授权后的实机二维验收

- 已经用户授权，经 Jetson 桌面 sudo 认证，给当前 CP2102 串口添加 `nvidia:rw` 临时 ACL，并安装 `slam_toolbox 2.6.10` 和 `nav2_map_server 1.1.20`。APT 退出码 0。未改动用户组、udev、原有驱动或相机软件。临时 ACL 可能随拔插和重启失效。见 [安装记录](logs/apt_2d_install.log)。
- 实际串口初测 121 帧，9.99 Hz，最大间隔 0.120 s，时间戳中位滞后 0.103 s。建图运动段 35 s 收到 349 帧，9.99 Hz，最长间隔 0.198 s；RF2O 发布 348 条里程计，9.96 Hz，估计路径长 1.409 m。TF 三条边各一个 DDS 权威。同一窗口 19 次地图发布中有 4 张不同栅格。见 [连续扫描](logs/live_scan_acceptance.log) 与 [运动建图](logs/live_mapping_motion.log)。
- RViz2 先后创建 27×17、121×84、187×218 的实时地图。启动阶段存在少量 TF 外推或历史缓存过滤日志，随后观察到新栅格显示。闭环约束和实测起止点误差尚未确认。见 [RViz2](logs/live_rviz.log)。
- 正式地图前缀 `maps/ld06_handheld/map`，包含 PGM/YAML 和 posegraph/data。序列化返回 0。Nav2 在隔离 DDS 域加载并通过 GetMap 回读，187×218、0.05 m/格，原点 `[-2.2, -7.24, 0]`，37526 个未知格、2826 个空闲格、414 个占用格。首轮回读发现默认 free_thresh 0.25 将未知像素 205 读成空闲；已修正 YAML 和保存脚本，将阈值设为 0.19，并复验三态计数。见 [保存](logs/live_save_handheld.log) 与 [重载](logs/handheld_reload_metadata.log)。
- 停止建图并启动 slam_toolbox localization，成功读入新位姿图，在原雷达上生成 map→base_link。首次切换时发现后台启动继承 SIGINT 忽略状态，已修复并验证关停时进程退出、串口释放。向定位节点发送粗位姿后，0.109 s 内收到首条 map 帧下的 /pose，位置 `(-0.190, -0.600)` m，偏航 2.783 rad。该时长表示首条定位输出延迟，绝对定位误差与收敛时间需独立现场基准。见 [定位](logs/handheld_initialpose_test.log)、[关停](logs/handheld_shutdown_test.log) 和 [定位进程重启](logs/handheld_restart_localization.log)。
- 建图与 RViz2 运行时，47 个整机性能样本 RAM 3504–3615 MB，各核瞬时 CPU 14–91%，中位 47%。进程分别约为 RF2O 2.5% CPU / 24 MiB RSS、slam_toolbox 3.0% / 38 MiB。整机负载含桌面和其他进程。见 [tegrastats](logs/live_mapping_tegrastats.log)。
- 整机重启后定位、物理路线闭环、独立场地真值定位精度、Orbbec RGB-D 验收未完成。
- 第二次定位进程重启时，旧进程及子进程退出、串口释放；新进程读取同一位姿图并收到实时 /pose `(-0.180, -0.610)` m、偏航约 2.633 rad。TF2 再次确认三边连通。此轮近距离回波较多，首条位姿与上轮的差值不用于评估绝对精度。定位和 RViz2 保持运行。见 [重启采样](logs/handheld_restart_acceptance.log)、[首条位姿](logs/handheld_restart_pose.log) 和 [TF2](logs/handheld_tf_tree.log)。
