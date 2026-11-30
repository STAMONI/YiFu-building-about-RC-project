import argparse
from pathlib import Path
from time import monotonic

import cv2
import numpy as np

def main():
    parser = argparse.ArgumentParser(description="Astra Pro UVC RGB test")
    parser.add_argument("--width", type=int, choices=(640, 1280), default=640)
    parser.add_argument("--frames", type=int, default=180)
    parser.add_argument("--preview", action="store_true")
    parser.add_argument("--save", type=Path)
    args = parser.parse_args()
    height = {640: 480, 1280: 720}[args.width]
    cap = cv2.VideoCapture("/dev/video0", cv2.CAP_V4L2)
    try:
        if not cap.isOpened():
            raise RuntimeError("无法打开 /dev/video0")
        for prop, value in (
            (cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")),
            (cv2.CAP_PROP_FRAME_WIDTH, args.width),
            (cv2.CAP_PROP_FRAME_HEIGHT, height),
            (cv2.CAP_PROP_FPS, 30),
        ):
            if not cap.set(prop, value):
                raise RuntimeError(f"设置 V4L2 属性失败: {prop}")
        print("协商 FPS", cap.get(cv2.CAP_PROP_FPS))
        times = []
        previous = None
        changes = 0
        while args.frames == 0 or len(times) < args.frames:
            ok, frame = cap.read()
            if not ok or frame.shape != (height, args.width, 3):
                raise RuntimeError("图像读取失败或分辨率不符")
            times.append(monotonic())
            changes += previous is not None and not np.array_equal(previous, frame)
            previous = frame
            if args.preview:
                cv2.imshow("Astra Pro RGB", frame)
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break
        if args.save and (args.save.exists() or not cv2.imwrite(str(args.save), frame)):
            raise RuntimeError(f"无法写入新样图: {args.save}")
        if len(times) > 1:
            print(f"{args.width}x{height} {len(times)} 帧 {(len(times)-1)/(times[-1]-times[0]):.2f} FPS 相邻内容变化 {changes} 次")
    finally:
        cap.release()
        if args.preview:
            cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
