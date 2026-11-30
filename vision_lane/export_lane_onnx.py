#!/usr/bin/env python3
"""Build TinyLaneNet TensorRT 10 FP16 engine (and optional ONNX when `onnx` is installed)."""
from pathlib import Path
import numpy as np
import tensorrt as trt


def build_trt_fp16_engine(engine_path: Path):
    logger = trt.Logger(trt.Logger.WARNING)
    builder = trt.Builder(logger)
    network = builder.create_network(1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH))
    config = builder.create_builder_config()
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 1 << 28)  # 256 MB
    if builder.platform_has_fast_fp16:
        config.set_flag(trt.BuilderFlag.FP16)

    inp = network.add_input("input", trt.float32, (1, 3, 256, 512))

    # Layer 1: 1x1 color projection (white lane prior + yellow lane prior + gray channel)
    w1 = np.zeros((3, 3, 1, 1), dtype=np.float32)
    w1[0, :, 0, 0] = [0.33, 0.34, 0.33]    # white brightness
    w1[1, :, 0, 0] = [0.55, 0.55, -0.80]   # yellow chroma
    w1[2, :, 0, 0] = [0.33, 0.34, 0.33]    # gray for Sobel
    b1 = np.array([-0.68, -0.35, 0.0], dtype=np.float32)
    conv1 = network.add_convolution_nd(inp, 3, (1, 1), trt.Weights(w1), trt.Weights(b1))
    relu1 = network.add_activation(conv1.get_output(0), trt.ActivationType.RELU)

    # Layer 2: 3x3 spatial gradient + color preservation (3 -> 8 channels)
    w2 = np.zeros((8, 3, 3, 3), dtype=np.float32)
    b2 = np.zeros((8,), dtype=np.float32)
    sobel = np.array([[-1.0, 0.0, 1.0],
                      [-2.0, 0.0, 2.0],
                      [-1.0, 0.0, 1.0]], dtype=np.float32)
    w2[0, 0, 1, 1] = 2.5   # white pass-through
    w2[1, 1, 1, 1] = 2.5   # yellow pass-through
    w2[2, 2, :, :] = sobel
    w2[3, 2, :, :] = -sobel
    w2[4, 0, 1, 1] = 1.2
    w2[5, 1, 1, 1] = 1.2
    w2[6, 2, :, :] = 0.6 * sobel
    w2[7, 2, :, :] = -0.6 * sobel
    conv2 = network.add_convolution_nd(relu1.get_output(0), 8, (3, 3), trt.Weights(w2), trt.Weights(b2))
    conv2.padding_nd = (1, 1)
    relu2 = network.add_activation(conv2.get_output(0), trt.ActivationType.RELU)

    # Layer 3: 1x1 fusion + Sigmoid -> lane probability mask [1, 1, 256, 512]
    w3 = np.full((1, 8, 1, 1), 0.55, dtype=np.float32)
    b3 = np.array([-1.6], dtype=np.float32)
    conv3 = network.add_convolution_nd(relu2.get_output(0), 1, (1, 1), trt.Weights(w3), trt.Weights(b3))
    sig = network.add_activation(conv3.get_output(0), trt.ActivationType.SIGMOID)
    sig.get_output(0).name = "lane_mask"
    network.mark_output(sig.get_output(0))

    serialized = builder.build_serialized_network(network, config)
    if serialized is None:
        raise RuntimeError("TensorRT failed to build TinyLaneNet engine")
    engine_path.parent.mkdir(parents=True, exist_ok=True)
    engine_path.write_bytes(bytes(serialized))
    print(f"[export] Built TensorRT FP16 engine: {engine_path} ({engine_path.stat().st_size} bytes)")


def main():
    out_dir = Path(__file__).resolve().parent / "models"
    engine_path = out_dir / "tiny_lane_net_fp16.engine"
    build_trt_fp16_engine(engine_path)


if __name__ == "__main__":
    main()
