# Orbbec Astra Pro SDK 环境检查报告

检查日期 2026-11-18。Jetson Orin Nano 8GB（CLB），Ubuntu 22.04.5 LTS，AArch64。USB 检测到 `2bc5:0403` Astra Pro 深度功能和 `2bc5:0501` Astra Pro HD Camera。

**当前实际使用的深度 SDK 为 Orbbec 官方 OpenNI2 2.3.0.85 ARM64 运行时，配合厂商插件 `liborbbec.so`。** Ubuntu 自带的 OpenNI2 2.2.0.33 C/C++ 开发包也已安装，但用系统运行时单独枚举时返回 0 台设备。

**已经具备 Astra Pro 的 C/C++ OpenNI2 开发和采集环境。** 通用开发头文件、编译器和链接库齐全，现有程序已用 Orbbec 运行时完成枚举、打开和采集。厂商目录是项目本地运行时，只有单独的版本头和 ROS 2 启动配置留在项目根目录，没有完整的 Orbbec 2.3 专用头文件套件、示例或文档。Python 可以通过标准库 `ctypes` 调用 OpenNI2 C API，当前 Python 3 环境没有可直接导入的 OpenNI2 或 Orbbec SDK 高层绑定。

## 1. 安装状态和版本

| 组件 | 检查结果 |
| --- | --- |
| Ubuntu OpenNI2 | 已安装 `libopenni2-0:arm64` 和 `libopenni2-dev:arm64`，包版本 `2.2.0.33+dfsg-15`；C API 返回 `2.2.0.33`。本机 `libopenni2.pc` 自报 `2.2.0.3`，以实际加载库的 API 版本为准。 |
| Orbbec OpenNI SDK | 官方 ARM64 OpenNI2 运行时 2.3.0.85 已部署到 `~/astra_test/orbbec-arm64/`，来源为 Orbbec 官方 `ros2_astra_camera` 提交 `f7e71d9ce806e788cb48d8580aac2c778fba4214`。 |
| Orbbec SDK v1 / v2 | 在已检查的 dpkg 清单、动态链接器缓存、系统和用户目录以及当前 Python 环境中，均未发现对应 SDK 安装或 `libOrbbecSDK*`、`libobsensor*`、`pyorbbecsdk*`。 |
| 旧版 OpenNI 1.x | 已安装 `libopenni0`、`libopenni-dev`、`openni-utils` 1.5.4.0 和旧版传感器插件。当前深度程序实际加载的是 OpenNI2。 |

[Orbbec 官方 OpenNI2 ARM64 分发](https://github.com/orbbec/ros2_astra_camera/tree/f7e71d9ce806e788cb48d8580aac2c778fba4214/astra_camera/openni2_redist/arm64)

## 2. 头文件、动态库、配置和插件

| 项目 | Ubuntu OpenNI2 | Orbbec OpenNI2 |
| --- | --- | --- |
| 头文件 | `/usr/include/openni2/`，含 `OpenNI.h`、`OniCAPI.h`、`OniCTypes.h`、`OniVersion.h` 和驱动接口头 | `~/astra_test/OniVersion.h` 仅为版本头；现有程序用 Ubuntu 的 C/C++ 通用头文件编译 |
| 核心库 | `/usr/lib/aarch64-linux-gnu/libOpenNI2.so` → `libOpenNI2.so.0` | `~/astra_test/orbbec-arm64/libOpenNI2.so` |
| 主配置 | `/etc/openni2/OpenNI.ini`，日志文件输出关闭。Linux 路径区分大小写，`/etc/OpenNI2/` 不存在 | `~/astra_test/orbbec-arm64/OpenNI.ini`，日志和驱动目录覆盖项均为注释，使用相对运行库的默认插件目录 |
| 插件 | `/usr/lib/aarch64-linux-gnu/OpenNI2/Drivers/` 内有 `libPS1080.so`、`libPSLink.so`、`libOniFile.so`、`libDummyDevice.so` 及其实际库文件 | `~/astra_test/orbbec-arm64/OpenNI2/Drivers/` 内有 `liborbbec.so`、`libOniFile.so`，同目录配置为 `orbbec.ini`、`OniFile.ini` |
| 开发发现文件 | `/usr/share/pkgconfig/libopenni2.pc`，返回 `-I/usr/include/openni2 -lOpenNI2` | 程序通过项目内库目录和 ELF RUNPATH 选定运行时 |

`/usr/local/lib/`、`/usr/local/include/` 未找到独立的 OpenNI2 或 Orbbec SDK 安装。当前深度程序另外使用 `/usr/local/lib/` 中的 OpenCV 4.10.0。`~/astra_test/astra_pro.launch.xml` 是 ROS 2 启动配置留档，不能据此判断 ROS 2 相机驱动已安装。

## 3. 实际链接及依赖

- `depth_test`、`depth_test_v2` 的 ELF 均为 AArch64，`NEEDED` 含 `libOpenNI2.so`，`RUNPATH` 为 `$ORIGIN/orbbec-arm64`。正常环境下，`ldd` 均解析到项目内的 Orbbec 核心库。
- 对 `depth_test_v2 sync` 执行动态链接器追踪，看到 `/home/nvidia/astra_test/orbbec-arm64/libOpenNI2.so` 实际初始化，并动态加载同目录下 `OpenNI2/Drivers/liborbbec.so` 和 `libOniFile.so`。其中 `liborbbec.so` 提供 USB 摄像头驱动，`libOniFile.so` 是 ONI 文件插件。
- 两套核心库及插件的 `ldd` 检查均未发现缺失依赖。厂商插件链接系统 `libusb-1.0.so.0` 和 `libudev.so.1`，核心库依赖 glibc 和 C++ 运行库等。Ubuntu 核心库还链接 `libjpeg.so.8`。
- 若新程序仅使用 Ubuntu `pkg-config` 的默认链接参数，通常会选中系统库。移植现有项目时，需要保留厂商库及其相对插件目录，并确认最终选择的运行时。

## 4. USB 枚举和实测兼容性

| 检查 | 结果 |
| --- | --- |
| Ubuntu 2.2.0.33 C API | 初始化和枚举 API 均成功返回，设备数为 0 |
| Orbbec 2.3.0.85 C API | 枚举到 1 台，URI `2bc5/0403@1/8`，打开成功，Depth 和 IR 均存在 |
| Orbbec 2.3.0.85 C++ 实测 | 并采读取 180 帧 640×480、1 mm 单位的深度图，180 帧都有非零深度，约 29.81 FPS，无读帧失败或深度帧号缺口 |
| RGB | 通过 `uvcvideo` 和 `/dev/video0` 采集，并采收到 182 帧，约 30.05 FPS；`/dev/video1` 是元数据节点 |
| USB 权限 | `nvidia` 对当前 `2bc5:0403` 的 USB 节点有既有临时读写 ACL；重插或重启后需重新核实。 |

SDK 提示无法提高 USB 事件线程优先级。此次仍稳定出帧，未调整调度配置。并采可用，硬件同步未在本次检查中验证。

## 5. Python 与 C/C++ 开发可用性

- **C/C++ 已实测可用。** G++ 11.4.0 用系统 `OpenNI.h` 和 `OniCAPI.h` 通过了语法检查。现有 C++ 程序已链接厂商运行时，并对实机完成了有效深度采集。
- **Python 3.10.12 可调用原生 C API。** 用标准库 `ctypes` 分别加载两套库，实测初始化和枚举；厂商库成功打开设备并查询 Depth/IR，系统库返回 0 台。此次 Python 验证覆盖设备访问，逐帧读取由 C++ 程序验证。
- **Python 高层绑定未发现。** 当前 Python 3 未找到 `openni`、`openni2`、`primesense`、`pyorbbecsdk` 或 `pyorbbecsdk2`。实际导入的 OpenCV 4.10.0 无可用 `CAP_OPENNI` / `CAP_OPENNI2` 后端；已有 Python RGB 程序使用 `CAP_V4L2`。

本次检查未安装、卸载软件，未改动驱动、权限、SDK 文件、JetPack、CUDA 或 TensorRT。运行检查使用不保存图像的并采模式，唯一新增文件为此报告。
