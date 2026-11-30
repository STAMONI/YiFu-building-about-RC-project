# 纯视觉车道线识别模块 (`vision_lane`)

支持 Jetson Orin Nano 上 **TensorRT 10.3 (FP16) / ONNX Runtime / OpenCV** 自动择优加速。

## 启动命令

```bash
cd ~/jetson_robot_ws
# 默认使用 Astra Pro RGB (/dev/video0) + 自动选择最快推理后端 (TensorRT FP16 优先)
./vision_lane/start_lane.sh

# 如后续接入 CSI 摄像头，可直接切换：
./vision_lane/start_lane.sh --source csi --sensor-id 0
```

## 替换自定义模型权重

将你训练好的车道线分割 ONNX（输入 `1x3x256x512`，输出 `1x1x256x512`）放到 `vision_lane/models/` 并传入 `--model` 或 `--engine` 参数即可。
