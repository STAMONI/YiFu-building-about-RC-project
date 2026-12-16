# VoxGuard

**VoxGuard** 是一个面向视觉障碍人士与端侧辅助出行的 **离线 VLM（视觉语言模型）语音导航项目**，部署在 **NVIDIA Jetson Orin Nano Super (8GB)** 边缘计算平台上，目标是在无网/弱网环境下实现低延迟的场景理解、障碍物风险评估与中文语音导航播报。

---

## 目录结构

```text
VoxGuard/
├── .gitignore                        # 忽略模型权重、日志与 Python 缓存
├── VoxGuard_readme.md                # 项目简介与迭代更新日志（Changelog）
├── VoxGuard_agent.md                 # Agent 交接首选文档（环境、进度与 TODO）
├── assets/
│   └── test_scene.jpg                # 实景道路测试图（810x1080，含多行人及公交车）
├── outputs/
│   ├── vis_320x240.jpg               # 320x240 BBox 画框验证图
│   ├── vis_480x360.jpg               # 480x360 BBox 画框验证图
│   └── vis_640x480.jpg               # 640x480 BBox 画框验证图
├── ros2_nodes/
│   └── semantic_grounding_node.py    # 非侵入式 ROS 2 3D 语义锚定节点（反投影 + 历史 TF）
└── scripts/
    ├── benchmark_vlm.py              # 纯文本 Ollama JSON 推理基准测试脚本
    ├── benchmark_vlm_vision.py       # 多模态三档分辨率压测与 BBox 画框验证脚本
    ├── benchmark_pc_3050ti.py        # Windows RTX 3050 Ti (G盘 Ollama) 零依赖基准脚本
    └── test_semantic_grounding.py    # 2D->3D 反投影单元测试 & 跨机 VLM 联调测试脚本
```

---

## 实车地图对齐

Jetson 上的 [地图对齐工具](http://192.168.50.2:8081) 用房间 `/map` 作为底图，可拖动和旋转 CAD 禁行区或标线图。保存后，两份 YAML 共享同一个原点，正在运行的 Nav2 地图服务立即重新发布图层供 Foxglove 查看。启动方式见 [VoxGuard Agent 交接文档](VoxGuard_agent.md) 的 3.3 节。

## 快慢脑驾驶舱

用 Windows 浏览器打开 [VoxGuard 驾驶舱](http://192.168.50.2:8082)，可在同屏查看 Orin、底盘、战术沙盘、慢脑推理和事件流。Mock 支持模拟遮挡及暂停。Live 从 ROS 获取数据，急停向 `/cmd_vel` 下发三帧零速。启动和数据来源见 [Agent 交接文档](VoxGuard_agent.md)。

## 更新日志（Changelog）

### [2026-12-02] v0.3.0 - 开发期分体部署（Windows G 盘 RTX 3050 Ti）+ Orin 非侵入式 ROS 2 3D 语义锚定节点

#### 1. Windows 本机 G 盘部署 Ollama（0 字节占用 C 盘）
- **部署路径**：便携版 Ollama `v0.40.19` 完整解压至 `G:\VoxGuard_Ollama\`，模型目录固定为 `G:\VoxGuard_Ollama\models`（G 盘可用空间 476.8 GB）。
- **持久化环境变量**：
  - `OLLAMA_MODELS=G:\VoxGuard_Ollama\models`
  - `OLLAMA_HOST=0.0.0.0:11434`
  - `OLLAMA_FLASH_ATTENTION=1`、`OLLAMA_KV_CACHE_TYPE=q8_0`、`LLAMA_ARG_IMAGE_MAX_TOKENS=1024`
  - `OLLAMA_LLM_LIBRARY=vulkan`（本机 NVIDIA 驱动 `546.30` / CUDA `12.3` 低于 Ollama `v0.40.19` 内置 `cuda_v13`/`cuda_v12` 内核要求，切 `vulkan` 后端后 RTX 3050 Ti 4GB 稳定满载运行；若后续将驱动升至 `555+` 可切回 `cuda_v12` 进一步提速）。
- **跨机局域网验证**：本机千兆直连网口 `192.168.50.1/24` ↔ Orin `192.168.50.2/24`，Orin 执行 `curl http://192.168.50.1:11434/api/tags` 实测延迟 **`2.23 ms`**（`< 5 ms`）。模型 `qwen2.5vl:3b`（`3.2 GB`, digest `85ba0d3634ea`）通过千兆内网从 Orin 同步至 `G:\VoxGuard_Ollama\models\blobs`。

#### 2. Windows RTX 3050 Ti (4GB) vs Orin Nano Super (8GB) 实测对比
| 平台与后端 | 显存 / 内存占用 | 无视觉缓存热启动 (`wall`) | 视觉前缀命中缓存 (`wall`) | 生成速度 | 核心优势 |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **Orin Nano Super (CUDA 12.6)** | RAM 峰值 `6.15 GB / 7.44 GB` | `8.55 s` | — | `~21.3 tok/s` | 单机离线，但仅剩 ~1.2 GB RAM |
| **Windows RTX 3050 Ti (Vulkan, G 盘)** | VRAM `3.15 GB / 4.0 GB` | `9.31 s` (`prefill 4.33s + eval 4.83s`) | **`5.44 ~ 5.61 s`** | `18.2 ~ 19.7 tok/s` | **Orin 释放 100% 内存/GPU 给 ROS 2 + EKF + SLAM + Nav2**，跨机 RTT 仅 `2.23 ms` |

#### 3. Orin 端非侵入式 ROS 2 3D 语义锚定节点（`ros2_nodes/semantic_grounding_node.py`）
- **完全非侵入**：零修改 `/home/nvidia/jetson_robot_ws`，独立运行于 `~/VoxGuard/ros2_nodes/`。
- **可配置后端**：ROS 2 参数 `vlm_api_url` 默认指向 `http://192.168.50.1:11434/api/chat`，改回 `localhost` 即可一键切回纯单机模式。
- **核心算法链路**：订阅 `/camera/color/image_raw`、`/camera/depth/image_raw`（Astra Pro `depth_registration=true` 对齐深度）、`/camera/color/camera_info` 与 `/voxguard/command`，维护 `10 s` 历史 `tf2_ros.Buffer`；收到指令后原子锁存 RGB/Depth 与精确捕获时间戳 $t_0$，异步调用 VLM 解析瘦身 JSON Schema → 取 BBox 中心区有效深度中位数 $z$ 反投影 $\mathbf{p}_c = z \mathbf{K}^{-1}[u, v, 1]^T$ → 查 $t_0$ 时刻历史 TF $\mathbf{T}_c^w(t_0)$ 锚定至 `map`（兜底 `odom`）→ 发布 `/voxguard/semantic_marker`（球体+文本，供 Foxglove `:8765` 可视化）与 `/voxguard/semantic_target`（JSON）。
- **验证结果**：单元测试 `scripts/test_semantic_grounding.py` 3/3 通过（`0.002s`）；Orin 跨机调用 `http://192.168.50.1:11434/api/chat` 实测成功定位 `穿黑衣服的行人`（`clearance_m: 1.5`）并反投影输出 3D 坐标 `p_c=[-0.4882, 0.3918, 2.2]`。

---

### [2026-12-02] v0.2.0 - 多模态实拍图 2D 目标定位（BBox）+ 瘦身 JSON Schema 三档分辨率压测

#### 1. 完成的任务与关键排障
- 准备实景道路测试图 `assets/test_scene.jpg`（`810x1080`，含多名行人及公交车），模拟语音指令：`"离前面穿米白色外套的人远一点，至少保持1.5米距离"`。
- **解决 Jetson 8GB 视觉编码器 OOM 阻塞**：Ollama `v0.40.19` 默认按 `1288x1288` 预热分配 `569.7 MiB` 连续 CUDA 显存触发 `NvMapMemAllocInternalTagged error 12`。通过 systemd drop-in（`/etc/systemd/system/ollama.service.d/jetson_unified.conf`）配置 `OLLAMA_FLASH_ATTENTION=1`、`OLLAMA_KV_CACHE_TYPE=q8_0`、`LLAMA_ARG_IMAGE_MAX_TOKENS=1024`，成功在全 GPU CUDA 模式下跑通多模态推理。
- 编写 `scripts/benchmark_vlm_vision.py`，启用 JSON Schema 约束（`temperature=0.0`），通过微扰角像素避免 llama.cpp Prompt 缓存失真，对 `320x240`、`480x360`、`640x480` 三档分辨率各跑 2 次无缓存热启动压测，并将 Qwen2.5-VL 原生内部网格（`1036x784`）坐标精确映射回原图绘制 `vis_*.jpg`。

#### 2. 三档分辨率压测对比（热启动无缓存，每档 2 次均值）
- **测试条件**：Jetson Orin Nano Super (8GB，`7.44 GB` 可用总量)，`MAXN_SUPER` + `jetson_clocks`，`qwen2.5vl:3b` (`Q4_K_M`)，`num_ctx=2048`

| 输入分辨率 | 严格 JSON 校验 | Prefill/视觉编码耗时 (`prompt_eval`) | 生成耗时 (`eval`) | 生成 Token 数 | 总 Wall 耗时 | 系统 RAM 峰值 | Swap 峰值 | 原图映射 BBox `[x1,y1,x2,y2]` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **320x240** | 2/2 通过 | **4.217 s** (1138 tok) | **4.383 s** | 94.0 tok | **8.644 s** | **6254.4 MB (6.11 GB)** | 25.8 MB | `[52, 393, 241, 905]` |
| **480x360** | 2/2 通过 | **4.232 s** (1138 tok) | **4.272 s** | 91.0 tok | **8.550 s** | **6300.6 MB (6.15 GB)** | 28.5 MB | `[52, 398, 241, 906]` |
| **640x480** | 2/2 通过 | **4.218 s** (1138 tok) | **4.280 s** | 91.0 tok | **8.550 s** | **6352.3 MB (6.20 GB)** | 28.5 MB | `[52, 398, 242, 904]` |

#### 3. 定位精度与关键瓶颈分析
- **BBox 定位精度**：肉眼核验三张 `outputs/vis_*.jpg`，三档分辨率均精准框中穿米白色外套的行人全身（偏差仅 1~5 像素），且成功排除紧邻的黑衣行人干扰。
- **为何三档耗时几乎一致**：Ollama `v0.40.19` 对 `qwen2.5vl` 强制下限 `image_min_pixels=802816`（约 `1036x784` / `1024` 视觉 token），导致 `320x240` 与 `480x360` 均被内部放大至相同视觉 token 数（`1138` total prompt tokens）。
- **为何生成 token 约 91 个而非 ≤40**：Ollama 的 JSON Schema 语法允许美化缩进空白符，模型输出了多行缩进 JSON，空白符额外消耗约 45~50 个 token（约 2.2s）。后续直连 `llama-server` 并使用无空白 GBNF 语法 + `--image-min-tokens 64` 可将总延迟压缩至 **~2.5–3.0 s**。

#### 4. 8GB 内存余量与 ROS 2 + Nav2 共存评估
- **当前余量**：物理内存总量 `7.44 GB`，多模态推理峰值占用 **`6.11–6.20 GB`**，仅剩 **`~1.24–1.33 GB`** 可用物理内存（当前后台运行了 Ubuntu GNOME 桌面、Xorg、ToDesk、iKuuuVPN，共占约 `1.2–1.5 GB`）。
- **共存结论**：
  - **带桌面 GUI 状态下不支持稳定共存**：ROS 2 + Nav2 + 传感器驱动通常需 `1.5–2.5 GB` 内存，直接同机运行极易触发 `NvMap cudaMalloc` OOM 或严重 Swap 抖动。
  - **推荐策略**：**开发联调期采用分体部署**（Orin 专注运行 ROS 2 + Nav2 与底盘/传感器节点，通过千兆网线直连 `192.168.50.1 <-> 192.168.50.2` 调用上位机 VLM 服务）；**最终单机端侧部署期**可通过切换 Orin 至无头模式（关闭桌面 `multi-user.target`，释放 ~1.0–1.3 GB）+ 直连 `llama-server` 限制视觉 token 上限（`--image-max-tokens 256`）实现与 ROS 2 + Nav2 的稳定同机共存。

---

### [2026-12-02] v0.1.0 - Jetson Orin 基础环境配置与 Qwen2.5-VL-3B 离线基准打通

#### 1. 完成的任务
- 建立 Windows 主机与 Jetson Orin Nano Super 的千兆网线直连及免密 SSH 通道（`jetson-eth` / `192.168.50.2`）。
- 初始化本地与远端 GitHub 仓库（`git@github.com:STAMONI/VoxGuard.git`），建立 `.gitignore`、`VoxGuard_readme.md` 与 `VoxGuard_agent.md`。
- 完成 Jetson Orin 性能模式核验、8GB 持久化 Swap 扩容、最新版 Ollama 部署及 `qwen2.5vl:3b` 权重拉取。
- 编写并执行离线推理基准测试脚本 `scripts/benchmark_vlm.py`，验证本地 API 严格 JSON 输出、推理耗时与内存峰值。

#### 2. 环境配置变动
| 项目 | 变更前 | 变更后 |
| :--- | :--- | :--- |
| 电源/性能模式 | `MAXN_SUPER` (ID=2) | 保持 `MAXN_SUPER` (ID=2) + 启用 `sudo jetson_clocks` 锁频（注：Orin Nano Super 上 ID=0 为 15W，ID=2 才是最高性能模式） |
| Swap 空间 | 3.7 GiB（仅 zram） | 新增 8 GiB `/swapfile` 并写入 `/etc/fstab` 持久化，总 Swap 达 **11 GiB** |
| Ollama 服务 | 手动安装的旧版 `0.9.6`（无 systemd 服务） | 升级至官方最新版 **`v0.40.19`**，注册并启用 `ollama.service`，CUDA 12.6 GPU 加速正常 |
| 离线 VLM 模型 | 无 | 拉取 `qwen2.5vl:3b`（`Q4_K_M`，3.8B 参数，磁盘占用 3.2 GB，digest `fb90415cde1e`） |

#### 3. 首次离线推理基准测试数据
- **测试设备**：Jetson Orin Nano Super (8GB 统一内存，`7.44 GB` 可用总量)，L4T `R36.4.7` (JetPack 6.2)，`MAXN_SUPER` + `jetson_clocks`
- **测试接口**：`POST http://localhost:11434/api/chat`（`format: "json"`, `stream: false`, `temperature: 0.1`）
- **GPU 卸载情况**：100% VRAM/GPU 加载（`size_vram = 2.01 GiB`，`context_length = 4096`，`runner = llamacpp`）

| 测试轮次 | 严格 JSON 校验 | 总耗时 (Wall) | 模型加载耗时 | 推理生成耗时 | 输出速度 | 内存峰值 (RAM) | Swap 峰值 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Run 1（冷启动）** | 通过 (`True`) | **13.365 s** | 10.703 s | 2.493 s (67 tok) | **26.88 tok/s** | **5875.4 MB (5.74 GB)** | 8.2 MB |
| **Run 2（热启动）** | 通过 (`True`) | **2.510 s** | 0.001 s | 2.465 s (67 tok) | **27.18 tok/s** | **5859.6 MB (5.72 GB)** | 8.2 MB |

- **样例严格 JSON 输出**：
  ```json
  {
    "intent": "导航",
    "action": "前往前方3米处的施工围挡左侧",
    "risk_level": "low",
    "speech_zh": "请向左转，前方3米处有施工围挡，左侧有约1.2米的通行空间。"
  }
  ```


---

## 更新日志（Changelog）

### 2026-12-02（v0.4.0）
- **双图分离 CAD 道路禁行区掩码（`lane_map/`）**：
  - 基于 `车道平面图.dxf` 生成 `0.02 m/px`（`360×220`）纯净禁行区掩码 `lane_keepout_mask.{pgm,yaml}`（`free=65.1%`, `occupied=34.9%`, `unknown=0%`）与完整标线可视化图 `lane_markings_vis.{pgm,yaml}`。
  - 新增独立 `keepout_mask.launch.py`（发布 `/keepout_filter_mask`、`Transient Local` QoS 与 `/costmap_filter_info`，可选 `enable_vis_map:=true` 发布 `/lane_markings_vis`）、命令行热重载标定工具 `calibrate_mask_origin.py`、网页版拖拽对齐工具 `web_map_aligner.py`（`:8081`）以及 Nav2 `nav2_keepout_params.yaml` 模板（`inflation_radius: 0.18`）。
- **Windows RTX 3050 Ti VLM 延迟拆解与 `llama-server` 独立验证**：
  - 新增 [bench_vlm_latency.py](scripts/bench_vlm_latency.py) 与 [bench_llamacpp_latency.py](scripts/bench_llamacpp_latency.py)。
  - 定位 Ollama 硬塞 `--image-min-tokens 1024` 导致 `320×240` 被强行放大到 `1085 tok`（新图 `prompt_eval = 4.24~4.68 s`）且桌面占显存导致 `48%/52% CPU/GPU` 分流。
  - 独立部署 `G:\VoxGuard_LlamaCpp\llama-server.exe`（复用 G 盘单文件 GGUF，监听 `0.0.0.0:11435`）后，`320×240` JPEG(q=75) 降至 `148 tok`，3 张互不相同新图稳态 `prompt_ms` 暴降至 **`562~600 ms`（提速 7.3×）**，坐标定位正常。
- **文档统一**：合并 `jetson_robot_ws/Agent.md` 与 `VoxGuard_agent.md` 为统一交接文档。


### 2026-12-10 控制台导航与展示路线（#76）

- 在 `:8080` 地图面板先选点预览，再确认开始导航。巡航也需明确确认车辆和场地安全。实机接口验收使用 `dry_run: true`，保持 `vx=0`、`steer=0`。
- 展示路线按 0.15 m 采样并保存至 `config/demo_route.json`。控制台显示路径、前视点和 C63A 舵机实测脉宽，支持异步 360° 扫描重定位。
- 核查接口使用 `GET /api/nav/config`、`GET /api/nav/status`、`GET /api/route` 和 `GET /api/servo`。
