# Jetson Orin Nano 室内 SLAM

工程位于 `/home/nvidia/indoor_slam`，当前可使用手持 LD06 完成二维建图、保存和位姿图定位。详见 [更新日志](CHANGELOG.md) 和 [实机验收记录](TEST_RESULTS.md)。

## 本机快速上手

### 用已有地图定位

实机地图前缀为 `maps/ld06_handheld/map`。若定位已运行，可直接打开 RViz2 并观察地图与 TF。若需重新启动，先在运行中的建图或定位终端按 **Ctrl+C**，然后在雷达处于地图内已知位置时启动定位。

```bash
cd ~/indoor_slam
scripts/start_mapping.sh toolbox-localization pose_graph:="$PWD/maps/ld06_handheld/map"
```

默认初始猜测为地图原点和零偏航。雷达位于其他位置时，在 RViz2 点击 **2D Pose Estimate**，从大致当前位置向雷达正前方拖动箭头。也可在启动时传入 `start_x:=… start_y:=… start_yaw:=…`，单位为米和弧度。

在另一个终端打开 RViz2，已有窗口可以复用。

```bash
cd ~/indoor_slam
source scripts/env.sh
rviz2 -d config/slam.rviz
```

确认固定坐标系为 `map`，查看 **Map**、**LaserScan**、**TF** 和 **SLAM Pose**。若需要确认定位消息，在发送初始位姿前于另一终端执行 `ros2 topic echo /pose geometry_msgs/msg/PoseWithCovarianceStamped --once`。用 `ros2 run tf2_ros tf2_echo map base_link` 可持续查看当前位姿。

### 建一张新地图

1. 停止已运行的定位，再在终端 A 启动建图。

   ```bash
   cd ~/indoor_slam
   scripts/start_mapping.sh mapping
   ```

2. 在 RViz2 看到地图后，保持雷达和支架水平，缓慢平移和转弯。尽量覆盖墙角和通道，最后回到起点附近静止。在终端 B 可用 `scripts/check_slam.sh slam --seconds 30` 查看扫描、里程计、TF 和地图更新。
3. 保持建图进程运行，在终端 B 保存到新的地图名称。

   ```bash
   cd ~/indoor_slam
   scripts/save_map.sh room02
   ```

   输出位于 `maps/room02/`。`map.yaml` 和 `map.pgm` 用于 Nav2 地图服务，`map.posegraph` 和 `map.data` 用于 slam_toolbox 定位。保存命令成功后，可按 **Ctrl+C** 停止建图，并用 `pose_graph:="$PWD/maps/room02/map"` 启动定位。

如果启动提示串口不可读，先检查 `ls -l /dev/serial/by-id/`。拔插或重启后设备号可能变化，临时 ACL 也可能失效。已有建图或定位进程占用串口时，先从原启动终端停止它。

## 当前运行架构

手持模式以 LD06 及刚性支架为参考，`base_link` 原点和轴直接取雷达原点和轴。RF2O 从连续扫描估计平面运动并发布 `/odom` 和 `odom → base_link`。slam_toolbox 消费扫描及其时间戳对应的 TF，发布 `map → odom`。启动不依赖任何外部 `/odom`、编码器、IMU 或下位机通信。手持时应保持雷达水平。Astra Pro 可独立运行，不接入该 TF 链或定位计算。

## 目录

```text
indoor_slam/
├── README.md / CHANGELOG.md / TEST_RESULTS.md
├── config/
│   ├── slam_toolbox.yaml / amcl.yaml / rgbd.yaml
│   ├── slam.rviz / camera.rviz
│   └── rf2o-humble.patch
├── launch/
│   ├── ld06_slam.launch.py
│   ├── camera.launch.py
│   └── rgbd_mapping.launch.py
├── scripts/
│   ├── env.sh / start_mapping.sh / save_map.sh / check_slam.sh
│   ├── scan_adapter.py / observe.py / map_metadata.py
│   └── check_camera.py / replay_ld06.py / test_rf2o_motion.py
├── ws/src/
│   ├── rf2o_laser_odometry/       # MAPIRlab ros2，含本项目补丁
│   ├── ros2_astra_camera/        # Orbbec OpenNI 驱动源码
│   └── indoor_tf_audit/          # C++ DDS 发布者采样
├── ws/{build,install,log}/
├── logs/
└── maps/
```

复用 `~/ld06_test/start_ros.sh` 和 `~/astra_test/astra_pro.launch.xml`。LD06 原始 `/scan` 使用顺时针采集顺序，由 `scan_adapter.py` 重排为供 RF2O、slam_toolbox 和 AMCL 使用的可靠 QoS `/scan_slam`。适配数据去掉正后方一个射线，使角度关于雷达前向对称。适配数据按整帧处理，无逐射线运动补偿，移动时控制速度。

## 依赖安装与构建

Ubuntu 22.04 aarch64 / ROS 2 Humble。二维建图和地图服务包已在本机安装。以下命令可在同版本环境复现；相机及 RTAB-Map 依赖单独部署。

```bash
cd ~/indoor_slam
sudo apt install --no-install-recommends ros-humble-slam-toolbox ros-humble-nav2-map-server

source /opt/ros/humble/setup.bash
cd ws
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential --packages-select indoor_tf_audit rf2o_laser_odometry --cmake-args -DCMAKE_BUILD_TYPE=Release
```

RF2O 上游版本为 `b38c68e46387b98845ecbfeb6660292f967a00d3`，用新检出重建时应用 `config/rf2o-humble.patch`。Orbbec 驱动为 `f7e71d9ce806e788cb48d8580aac2c778fba4214`。Astra Pro 使用 legacy OpenNI 路径，现有 SDK 版本为 2.3.0.85。驱动构建和两个 SLAM 模式的运行验证仍以 [验收记录](TEST_RESULTS.md) 为准。

## LD06、里程计和二维建图

1. 检查 `ls -l /dev/serial/by-id/` 和串口权限。启动一次实机扫描并在另一终端采样。

   ```bash
   cd ~/indoor_slam
   scripts/start_mapping.sh scan
   # 另开终端
   cd ~/indoor_slam
   scripts/check_slam.sh scan --seconds 30
   source scripts/env.sh
   ros2 topic info /scan -v
   ```

2. 关闭扫描测试。默认手持模式自行管理 `base_link → base_laser`，两帧都定义在雷达原点及轴。安装到底盘后，先使用 URDF 或实测 XYZ（米）和 RPY（弧度）设置挂载 TF，再以 `MOUNT=external` 启动。

   ```bash
   source ~/indoor_slam/scripts/env.sh
   ros2 run tf2_ros static_transform_publisher \
     --x "${LASER_X:?实测}" --y "${LASER_Y:?实测}" --z "${LASER_Z:?实测}" \
     --roll "${LASER_ROLL:?实测}" --pitch "${LASER_PITCH:?实测}" --yaw "${LASER_YAW:?实测}" \
     --frame-id base_link --child-frame-id base_laser
   ```

3. 先运行 `scripts/start_mapping.sh odom`，在另一个终端运行 `scripts/check_slam.sh odom --seconds 30`。等 /odom 连续更新后保持静止 10 秒，再在有墙角或家具的室内沿已量取的距离低速平移和转向。检查 `/odom` 的轨迹方向是否正确、位姿是否连续。RF2O 以相邻真实扫描估计运动，长直走廊、重复纹理和快速旋转会减弱约束。未来当真实底盘融合里程计可用时，使用 `MOUNT=external ODOMETRY=external`，由融合节点负责 `odom → base_link` 并发布 `/odom`。若现场已有唯一 LD06 ROS 节点，使用 `SCAN_SOURCE=existing`。

4. 关闭里程计测试，再启动建图。RViz 中固定坐标系为 `map`，确认 LaserScan、Map、TF 和 SLAM Pose 更新，移动后比较 `unique grids`。回到起始区域以观察闭环。保存时保持平台静止。

   ```bash
   cd ~/indoor_slam
   scripts/start_mapping.sh mapping
   # 另开终端
   cd ~/indoor_slam
   source scripts/env.sh
   rviz2 -d config/slam.rviz
   # 再开终端
   cd ~/indoor_slam
   scripts/check_slam.sh slam --seconds 45
   scripts/save_map.sh room01
   ```

   保存到 `maps/room01/map.yaml`、`map.pgm`，若有序列化服务，一并生成 `map.posegraph` 和 `map.data`。名称必须是新的。保存脚本将 Trinary PGM 的空闲阈值设为 0.19，使未知像素 205 在重载时保持未知。若保存中断，当前目录保留诊断文件，重试用新名称。

5. 关闭建图。在原路线上的已知位置启动 slam_toolbox 定位，`pose_graph` 指向不带扩展名的前缀。以下默认初始值适用于回到建图原点的测试。若从别处启动，用 `start_x:=...`、`start_y:=...`、`start_yaw:=...` 指定测得的粗位姿，或在 RViz2 使用 **2D Pose Estimate** 重新初始化。在另一终端执行 `scripts/check_slam.sh slam --seconds 45`、`ros2 topic echo /pose --once` 和 `ros2 run tf2_ros tf2_echo map base_link`。先静止，再重复已走过的路线，记录收敛时间、回到起点的误差及在走廊等退化环境中的表现。

   ```bash
   cd ~/indoor_slam
   scripts/start_mapping.sh toolbox-localization pose_graph:="$PWD/maps/room01/map"
   ```

   Humble 的定位节点按扫描时间获取里程计 TF，并订阅 `/initialpose`。RF2O 提供该 TF 即满足输入架构，能否稳定定位仍取决于连续扫描质量、环境结构和初始位姿。定位模式读取 `map.posegraph` 和 `map.data`。 [Humble 定位节点源码](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_localization.cpp)

6. 单独验证 YAML/PGM 可加载时，在建图和定位均停止后运行下列命令。先启动 map_server，再在另一终端 source 环境并运行 lifecycle 和 service 命令。比较重新加载的尺寸、分辨率和原点与保存前记录。

   ```bash
   cd ~/indoor_slam
   source scripts/env.sh
   ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="$PWD/maps/room01/map.yaml"
   # 另开终端并 source scripts/env.sh
   ros2 lifecycle set /map_server configure
   ros2 lifecycle set /map_server activate
   ros2 service call /map_server/map nav_msgs/srv/GetMap "{}" > /tmp/ld06_reloaded_map.txt
   ```

7. 可选 AMCL 模式需另行安装 `ros-humble-nav2-amcl` 和 `ros-humble-nav2-lifecycle-manager`。使用已保存 YAML 运行 Nav2 地图服务和 AMCL，地图路径解析到绝对路径。在 RViz2 用 **2D Pose Estimate** 设置大致初始位置和朝向，缓慢移动验证收敛。使用 `/amcl_pose`、`map → odom` 与 `scripts/check_slam.sh slam` 检验重定位。重启整机后重复 TF 和权限检查、启动和初始位姿步骤。

   ```bash
   cd ~/indoor_slam
   scripts/start_mapping.sh localization map:="$PWD/maps/room01/map.yaml"
   # 另开终端
   cd ~/indoor_slam
   source scripts/env.sh
   ros2 lifecycle get /amcl
   ros2 lifecycle get /map_server
   ros2 topic echo /amcl_pose --once
   ```

## 隔离域 RF2O 运动测试

在两个终端使用同一隔离 ROS 域。先启动手持里程计 Launch，再启动测试，测试脚本产生带已知平移和偏航的二维扫描，比较 RF2O 输出。离线结果用于验证逻辑和方向，现场验收仍需移动实物。

```bash
cd ~/indoor_slam
source scripts/env.sh
export ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1
ros2 launch launch/ld06_slam.launch.py mode:=odom
```

```bash
cd ~/indoor_slam
source scripts/env.sh
export ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1
/usr/bin/python3 -B scripts/test_rf2o_motion.py
```

## Astra Pro 和 RGB-D

以下为独立部署步骤，当前实机二维建图无需执行。Astra ROS 话题、深度注册和 RTAB-Map 建图仍待验收。经授权后，按需安装和构建相机相关依赖。

```bash
sudo apt install --no-install-recommends ros-humble-rtabmap-launch ros-humble-camera-info-manager ros-humble-image-publisher libuvc-dev
source /opt/ros/humble/setup.bash
cd ~/indoor_slam/ws
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential --packages-up-to astra_camera --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

1. `lsusb -d 2bc5:` 应同时出现 `0403`（OpenNI 深度）与 `0501`（UVC RGB）。检查 `lsusb -t` 和内核日志，确认持续枚举，检查深度 USB 节点访问权限。先关闭旧 SDK 测试工具和相机查看器。
2. 启动 Astra ROS 驱动，检查 `camera_link` 下的光学帧。在 RViz2 用 `config/camera.rviz` 查看 RGB、深度与无色点云。

   ```bash
   cd ~/indoor_slam
   scripts/start_mapping.sh camera
   # 另开终端
   cd ~/indoor_slam
   source scripts/env.sh
   ros2 topic list -t
   /usr/bin/python3 -B scripts/check_camera.py --seconds 30
   rviz2 -d config/camera.rviz
   ```

3. 单独测试驱动的 `depth_registration:=true`。确认 RGB 和注册深度的分辨率、光学帧一致，RGB 内参和畸变来自设备或已测标定，且不同距离的墙边与物体轮廓能对齐。原始 `16UC1` 按毫米、`32FC1` 按米解释，使用量尺验证实际比例。该驱动可能在启用注册后继续使用 `/camera/depth/image_raw` 作为话题名，以消息 frame、几何和实际对齐结果判定。时间戳差仅检验配对窗口，曝光同步另行验证。若注册失败，可经 RGB/深度标定后使用软件注册，或继续用深度点云观察。没有检测到可用 IMU 接口，暂不配置惯性融合。
4. 保持相机驱动开启，在另一个终端启动 RGB-D。相机先以 640×480 测试。若 Jetson 负载过高，先关点云和 RTAB-Map 可视化进程，再尝试经驱动支持并重新标定的更低分辨率、降低检测率或降低帧率。避免在 UVC 与 OpenNI 未验证并采时打开彩色点云。

   ```bash
   cd ~/indoor_slam
   scripts/start_mapping.sh rgbd database:="$PWD/maps/room_rgbd.db" \
     registered_depth:="${REGISTERED_DEPTH:?填入已验证的注册深度话题}"
   ```

   `rgbd_odometry` 发布 `rgbd_odom → camera_link` 和 `/rgbd/odom`。RTAB-Map 发布 `rgbd_map → rgbd_odom` 并维护三维图数据库；正常 Ctrl+C 退出后保留该数据库。重新启动时加 `mode:=localization` 并使用原数据库路径。可用 RTAB-Map 的 MapData 与 `cloud_map` 输出检查三维地图，导出点云前确认完整优化后的图已生成。

## 后续下位机接口

通信完成后再增加编码器 ROS 节点和 `/wheel/odom`，增加 IMU ROS 节点和 `/imu/data`。验收传感器时间戳、轴向与协方差后，用 robot_localization EKF 发布标准 `/odom` 与 `odom → base_link`，并改用 `MOUNT=external ODOMETRY=external` 停用 RF2O 的 TF 和里程计输出。建图与定位模式仍可共用相同的 TF 接口。

## TF 权威与故障排查

| 边 | 发布者 |
|---|---|
| `map → odom` | 建图时 slam_toolbox，加载二维地图时 AMCL |
| `odom → base_link` | RF2O 或已验证的底盘里程计 |
| `base_link → base_laser` | 手持模式定义的同原点坐标系，或外部实测静态 TF |
| `rgbd_map → rgbd_odom → camera_link` | RTAB-Map、RGB-D 里程计 |
| `camera_link → 光学帧` | Astra 驱动 |

一键脚本对本目录的 2D/RGB-D 进程加互斥，允许相机驱动与其消费者并行。DDS 预检采样活跃发布者和 TF 边；串口和视频设备启动前还检查占用。外部程序仍可在预检后启动，验收期间应复查 TF 发布者。检查 `ros2 run tf2_tools view_frames` 和 `ros2 run tf2_ros tf2_echo map base_laser`。同一子帧只能有一个父帧，融合前先完成两套独立测试。未来若采用 RGB-D 里程计作为 2D 连续里程计来源，需要实测相机外参并重新设计 TF 权威。以 SLAM 或 AMCL 的 `map` 位姿回灌 EKF 会重复使用定位信息。

- **串口存在但 EACCES。** 经批准可对当前设备执行 `sudo setfacl -m u:nvidia:rw /dev/ttyUSB0`。长期可配置串口组权限，经批准后添加 `dialout`，重新登录并验证。Astra 深度 ACL 应通过当前 `lsusb -d 2bc5:0403` 得到当前总线与设备号再设置。
- **串口消失。** 看 CP2102 `10c4:ea60` 是否存在、`lsusb -t` 是否绑定 cp210x、`journalctl -k -b` 是否出现 brltty 抢占。仅在复现时另行确认最小干预。
- **无地图或 TF extrapolation。** 检查实际帧名、扫描和里程计同一时间基准、`odom → base_link` 在扫描时刻有数据。确认 TF 无重复，且移动超过建图阈值。
- **深度全零或重连。** 先直插 Jetson、检查供电和线缆，选择 SDK 支持的模式，在有效深度范围放置有纹理、非反光目标。用系统 V4L2 与独立 OpenNI 工具分路定位。
- **缺少定位结果。** 确认 AMCL 和 map_server 为 active，再用已知位置发送 `/initialpose`，观察 `/amcl_pose`、协方差和已知路标误差。
- **性能记录。** 使用 `tegrastats --interval 1000`、`pidstat` 或 `top -b`，同时记录扫描、地图、相机实际频率和最大间隔。CUDA 12.6 和 TensorRT 10.3 保持现有环境。

参考资料 [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox/tree/humble) · [RF2O](https://github.com/MAPIRlab/rf2o_laser_odometry/tree/ros2) · [Astra OpenNI 驱动](https://github.com/orbbec/ros2_astra_camera) · [RTAB-Map ROS 2](https://github.com/introlab/rtabmap_ros/tree/ros2) · [JetPack 6.2](https://docs.nvidia.com/jetson/jetpack/6.2/install-setup/index.html)
