# VoxGuard 本科生开发上手手册（ONBOARDING）

欢迎加入 VoxGuard 项目！本手册帮助你在 **10 分钟内** 理解代码结构、安全边界与提交流程。

---

## 1. 三色修改权限表（开发前必看）

| 权限级别 | 目录 / 文件范围 | 允许操作 | 验收要求 |
| :--- | :--- | :--- | :--- |
| 🟢 **新手安全区** | `*/algo/*.py`<br>`*/config/*`<br>`eval/*`<br>`web_console/static/js/panel_*.js`<br>`web_console/static/css/*` | 自由优化视觉/滤波算法、调参、增加离线测试用例、美化或新增前端可视化面板 | 本地运行 `python eval/run_all_offline_checks.py` 全绿即可提交 |
| 🟡 **进阶联调区** | `*/nodes/*.py`<br>`web_console/server.py`<br>`web_console/module_manager.py`<br>`web_console/static/js/app.js`<br>`web_console/static/js/device_switches.js`<br>`common/*` | 修改 ROS 2 话题、HTTP API、节点启停与状态同步逻辑 | 必须在 Orin **静止状态**下实测接口与帧率，确认零退化 |
| 🔴 **核心安全锁区** | `web_console/uart_monitor.py`<br>`web_console/static/js/safety_guard.js`<br>`/home/nvidia/jetson_robot_ws/*` | **普通开发分支严禁修改！** 涉及急停锁存（HTTP 423）、遥控 `seq`（HTTP 409）、300ms 看门狗、C63A 硬限幅与只读底座 | 必须由负责人评审并架空车轮专项验收 |

---

## 2. 10 分钟快速上手

### 2.1 目录结构（统一「纯算法 + ROS 节点 + 配置」三件套）
- `common/`：全仓 ROS 2 话题常量（`topics.py`）与 JSON 数据契约（`schemas.py`）。
- `perception/`：感知模块
  - `lane_vision/{algo,nodes,config}`：CSI 弯道车道识别（`algo/curve_fitter.py` 无 ROS 依赖，可在 Windows 直接调试）。
  - `lidar_filter/{nodes,config}`：LD06 支架遮挡 NaN 滤波。
- `brains/`：快慢双脑
  - `slow_brain/{algo,nodes}`：VLM 3D 语义锚定（`algo/grounding_math.py` 为纯数学深度反投影）。
  - `fast_brain/{algo,nodes,config}`：30Hz 雷达追踪与延迟补偿（`algo/tracker_kf.py` 为纯 KF + 环形缓冲回溯）。
- `web_console/`：`:8080` 统一 Web 中控台（HTML/CSS/JS 模块化拆分）。
- `eval/`：离线基准测试与一键自检入口（`run_all_offline_checks.py`）。
- `scripts/`：Orin 启停与仓库自检脚本（`start_voxguard.sh`、`verify_repo.sh`）。

### 2.2 在 Windows 笔记本上直接跑离线自检（无需连车）
```powershell
cd G:\VoxGuard
python eval/run_all_offline_checks.py
```
该命令会自动完成：
1. 全仓 `.py` 语法编译校验（`py_compile`）；
2. CSI 弯道 4 组基准测试（直道 / S 弯 / 90° 急弯 / 单边出画，输出预览图至 `eval/offline_preview/`）；
3. 快脑 1.4s 延迟补偿消融基准测试。

### 2.3 在 Orin 上执行提交前全量自检
```bash
cd ~/VoxGuard
bash scripts/verify_repo.sh
```
确保 `.py`、`.sh`、前端 `.js`、离线基准与 `/home/nvidia/jetson_robot_ws` 零修改全部 `PASS` 后再提交。

---

## 3. 安全红线（严禁触碰）
1. **严禁修改 `/home/nvidia/jetson_robot_ws` 内的任何文件**；
2. **默认 `enable_control:=false`**，任何算法测试阶段不得发布非零 `/cmd_vel`；
3. **禁止删除或绕过** `HTTP 423` 急停锁存、`HTTP 409` 遥控 `seq` 校验与 `300ms` 看门狗。
