# VoxGuard 展览与本科教学双端

`expo_server.py` 提供 `:8080` 展览端和 `:8081` 教学端。Orin 上的旧 Web 控制台绑定 `127.0.0.1:18080`，提供原地图、相机、循迹与急停接口。外部页面分别通过两个公开端口访问。

## 运行

需要 Python 3.10+、NumPy，以及支持非特权用户命名空间的 Linux 和 Bubblewrap。ROS 可选，展台预览和教学回放可独立运行。无需 npm 或前端构建。

```bash
python3 web_console/expo_server.py --host 127.0.0.1 --no-ros
```

确认三个端口空闲后，从 Orin 的 `~/VoxGuard/web_console` 运行以下入口。第二条命令在另一个终端运行。

```bash
umask 077
mkdir -p .expo-data/ros
test -s .expo-data/operator-token || python3 -c 'import secrets; print(secrets.token_urlsafe(27))' >.expo-data/operator-token
source /opt/ros/humble/setup.bash
export ROS_LOG_DIR="$PWD/.expo-data/ros"
VOXGUARD_EXPO_BACKEND=1 python3 server.py --host 127.0.0.1 --port 18080

source /opt/ros/humble/setup.bash
ROS_LOG_DIR="$PWD/.expo-data/ros" python3 expo_server.py --host 0.0.0.0 \
  --legacy-url http://127.0.0.1:18080 --operator-token-file .expo-data/operator-token
```

课堂排行榜默认存于 `.expo-data/leaderboard.sqlite`。实车操作员口令保存在 `.expo-data/operator-token`。远程操作通过 Tailscale 认证，可进行地图保存、位姿校准、循迹预览和急停。执行实车运动限 Orin 本机显式确认。地图备份保存在 `.expo-data/maps`，载入备份仅切换驾驶舱显示。SLAM 与基础循迹入口复用已有数据与节点。

## ROS 联调契约

下列自定义消息均为 `std_msgs/msg/String` JSON，长度上限 160 KB。轨迹和位姿统一为 `map` 坐标系，位置单位为米，航向和舵角单位为弧度，速度单位为 m/s。实时数据建议持续更新，前端约 2 秒后显示为待连接。静态地图与模式回执用 RELIABLE + TRANSIENT_LOCAL，其余订阅采用 BEST_EFFORT，可接 RELIABLE 发布端。

| 方向 | Topic | 字段 |
| --- | --- | --- |
| 订阅 | `/voxguard/swept_envelope` | `frame_id: "map"`、`polygon: [[x,y],…]`、`borrowing: bool`。若缺失，由已选轨迹扩展得到。只有实时转角时，用演示底盘几何估算，显示用途。 |
| 订阅 | `/voxguard/local_trajectory` | `frame_id: "map"`、`selected: [[x,y],…]`、`candidates: [[[x,y],…],…]`、可选 `global_path`。实时 Pure Pursuit 实验使用当前 `selected`。 |
| 订阅 | `/voxguard/v2v/neighbor_pose` | `vehicles: [{id,x,y,yaw,speed_mps},…]`，位置使用同一地图坐标系。 |
| 订阅 | `/voxguard/exhibition_decision` | `label`、`borrowing: bool`、`traffic: "red" \\| "amber" \\| "green"`。 |
| 订阅 | `/voxguard/teaching_telemetry` | `tracking_error_cm`、`pitch_deg`、`target_speed_mps`、`actual_speed_mps`、`steering_rad`、`obstacle_distance_m`。 |
| 订阅 | `/voxguard/exhibition_detections` | `boxes: [{x,y,w,h,label},…]`。坐标为 CSI 画面归一化矩形。 |
| 订阅 | `/voxguard/exhibition_map` | `stations: [{x,y,label},…]`、`polygons: [{kind, points},…]`。施工区 `kind=construction`，车位等使用地图坐标。可选 `cad` 栅格元数据。 |
| 订阅 | `/amcl_pose`、`/pose` | `geometry_msgs/msg/PoseWithCovarianceStamped`，使用 `map` 坐标系。 |
| 发布 | `/voxguard/exhibition_scenario` | `{schema:1,id,mode,request_id,enable_control:false,dry_run:true}`。场景选择仅供规划展示和联调。 |
| 发布 | `/voxguard/system_profile` | `{schema:1,id,request_id,agent_enabled,enable_control:false}`。模式为 `exhibition`、`teaching`、`voxguard`。资源编排方负责变更服务状态。 |
| 订阅 | `/voxguard/system_profile_status` | `{request_id,status,freed_mb}`。收到相符回执后页面显示已确认和实际回收量。 |
| 发布 | `/voxguard/command` | 实车模式通过现有文本命令话题发送语音交互输入。模拟端在本地处理预览指令和浏览器播报。 |

原控制台 HTTP 代理读取 `/api/fast_pose`、`/api/live/state`、`/api/map.png`、`/api/lane_vis.png` 与相机帧接口。实车急停代理原 `/api/estop` 和 `/api/control` 的解除流程与令牌。安全状态未知时，实车场景与语音接口返回 503。急停锁存时场景和语音接口返回 423。模拟和实车分别显示数据源及急停状态。

## 教学评测

三个实验提供可编辑的本科模板，其中一些默认模板会触发护栏，便于对比改进。AST 白名单只提供受限的 NumPy 及数值函数。每个评测进程有运行时、CPU 和资源限制，单次算法调用上限 50 ms。榜单接受标准参数的回放结果，服务端生成一次性凭证。P95 以毫秒显示，耗时分以 50 ms 为零分线。

影子模式消费真实位姿与参考路径，在模拟车辆上运行学生算法。画布保留学生原始轨迹供对比，并标出模拟护栏的拦截位置。学生代码、评分接口和模拟护栏与底盘控制隔离。

## 回放验收

```bash
curl -sS http://127.0.0.1:8081/
curl -sS -H 'Content-Type: application/json' \
  -d '{"id":"overtake","mode":"preview"}' http://127.0.0.1:8080/api/exhibition/scenario
curl -sS -H 'Content-Type: application/json' \
  -d '{"id":"exhibition","dry_run":true}' http://127.0.0.1:8080/api/system/profile
curl -sS -H 'Content-Type: application/json' \
  -d '{"experiment":"pursuit","code":"def compute_steering(pose, waypoints, lookahead_m):\\n    return 0.0"}' \
  http://127.0.0.1:8081/api/teaching/evaluate
```
