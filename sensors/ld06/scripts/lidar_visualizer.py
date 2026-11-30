"""LD06 实时极坐标扫描查看器。"""
import argparse
from contextlib import nullcontext
from datetime import datetime
from functools import lru_cache
import math
from pathlib import Path
from time import monotonic

import cv2 as cv
import numpy as np
from PIL import ImageFont

from ld06_parser import RANGE_MAX_M, RANGE_MIN_M
from serial_test import Capture, PORT, ROOT, SerialInput, save_scan

TITLE = "LD06 实时激光扫描"
SIZE = 700
CENTER = SIZE // 2, SIZE // 2 + 25
BG = (24, 29, 34)
INK = (233, 239, 244)
MUTED = (155, 169, 180)


@lru_cache(maxsize=3)
def font(size):
    return ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", size, index=2)


@lru_cache(maxsize=128)
def label_mask(value, size):
    mask, offset = font(size).getmask2(value, mode="L", anchor="lt")
    w, h = mask.size
    return np.asarray(mask, dtype=np.uint16).reshape(h, w, 1), offset


def label(image, value, xy, color=INK, size=17):
    alpha, (dx, dy) = label_mask(value, size)
    x, y = xy[0] + dx, xy[1] + dy
    region = image[y:y+alpha.shape[0], x:x+alpha.shape[1]]
    alpha = alpha[:region.shape[0], :region.shape[1]]
    region[:] = (region * (255 - alpha) + np.array(color, dtype=np.uint16) * alpha + 127) // 255


class Viewer:
    def __init__(self):
        self.radius_m = 4.0
        self.cursor = None
        self.point_pixels = np.empty((0, 2))
        self.points = []
        self.notice = ""
        self.last_frame = None

    @property
    def scale(self):
        return 270 / self.radius_m

    def mouse(self, event, x, y, flags, _=None):
        self.cursor = x, y
        if event == cv.EVENT_MOUSEWHEEL:
            delta = (flags >> 16) & 0xffff
            if delta:
                self.zoom(1.25 if delta >= 32768 else 0.8)

    def zoom(self, factor):
        self.radius_m = float(np.clip(self.radius_m * factor, 0.5, RANGE_MAX_M))

    def draw(self, scan, waiting):
        image = np.full((SIZE, SIZE, 3), BG, dtype=np.uint8)
        cx, cy = CENTER
        for k in range(1, 5):
            radius = round(270 * k / 4)
            cv.circle(image, CENTER, radius, (67, 76, 86), 1, cv.LINE_AA)
            label(image, f"{self.radius_m*k/4:.2f} 米", (cx+8, cy-radius+2), MUTED, 13)
        cv.line(image, (cx-270,cy), (cx+270,cy), (79, 90, 103), 1, cv.LINE_AA)
        cv.line(image, (cx,cy-270), (cx,cy+270), (79, 90, 103), 1, cv.LINE_AA)
        label(image, "0°", (cx-9, 78), MUTED, 14)
        label(image, "90°", (628, cy-9), MUTED, 14)
        label(image, "180°", (cx-17, 650), MUTED, 14)
        label(image, "270°", (35, cy-9), MUTED, 14)
        label(image, "360° 激光扫描", (20, 12), size=23)
        if scan:
            self.points = [p for p in scan.points if p.valid and p.distance_mm / 1000 <= self.radius_m]
            array = np.asarray([(p.angle_deg, p.distance_mm / 1000, p.confidence)
                                for p in self.points]).reshape(-1, 3)
            direction, distance = np.deg2rad(array[:, 0]), array[:, 1]
            self.point_pixels = np.rint(np.column_stack((cx + np.sin(direction)*distance*self.scale,
                                                         cy - np.cos(direction)*distance*self.scale))).astype(int)
            if len(array):
                colors = cv.applyColorMap(array[:, 2].astype(np.uint8), cv.COLORMAP_TURBO)[:, 0]
                for (x, y), color in zip(self.point_pixels, colors):
                    cv.circle(image, (int(x), int(y)), 2, color.tolist(), -1, cv.LINE_AA)
            valid = [p.distance_mm for p in scan.points if p.valid]
            label(image, f"扫描 {1/scan.period_s:.2f} 赫兹  ·  有效 {len(valid)}/{len(scan.points)} 点", (20, 43), MUTED)
            measured = f"本圈 {min(valid)/1000:.2f}–{max(valid)/1000:.2f} 米" if valid else "本圈无有效点"
            label(image, measured, (420, 43), MUTED)
        if waiting:
            label(image, "等待实时完整扫描…" if scan is None else "暂无新扫描，显示上一圈", (420, 15), (95, 192, 250))
        if self.cursor:
            mx, my = self.cursor
            d = math.hypot(mx-cx, my-cy) / self.scale
            angle = math.degrees(math.atan2(mx-cx, cy-my)) % 360
            line = f"光标 {angle:.1f}° / {d:.3f} 米"
            if len(self.point_pixels):
                distances = ((self.point_pixels - self.cursor)**2).sum(axis=1)
                hit = int(distances.argmin())
                if distances[hit] <= 10**2:
                    point = self.points[hit]
                    line = f"测点 {point.angle_deg:.2f}° / {point.distance_mm} 毫米 / 强度 {point.confidence}"
                    cv.circle(image, tuple(self.point_pixels[hit]), 7, INK, 1, cv.LINE_AA)
            label(image, line, (16, 648), size=15)
        label(image, "滚轮缩放  ·  S 保存 PNG 和 CSV  ·  Q 退出", (16, 676), MUTED, 15)
        label(image, self.notice or "标称量程 0.02–12 米 · 点色表示信号强度", (370, 676), MUTED, 14)
        self.last_frame = image
        return image

    def save(self, scan):
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        root = ROOT / "data"
        save_scan(root / f"scan_{stamp}.csv", scan)
        if not cv.imwrite(str(root / f"scan_{stamp}.png"), self.last_frame):
            raise OSError("扫描截图写入失败")
        self.notice = "已保存扫描图和 CSV"


def main():
    parser = argparse.ArgumentParser(description="LD06 实时扫描")
    parser.add_argument("--port", default=PORT)
    parser.add_argument("--replay", type=Path, help="读取原始抓包并离线显示")
    args = parser.parse_args()
    viewer, capture = Viewer(), Capture()
    try:
        if args.replay:
            with args.replay.open("rb") as source:
                for chunk in iter(lambda: source.read(4096), b""):
                    capture.feed(chunk)
            if capture.latest is None:
                raise RuntimeError("回放文件没有完整的扫描")
        with (nullcontext(None) if args.replay else SerialInput(args.port)) as port:
            cv.namedWindow(TITLE, cv.WINDOW_AUTOSIZE)
            cv.setMouseCallback(TITLE, viewer.mouse)
            last_scans, last_update = 0, monotonic()
            while True:
                if port:
                    capture.feed(port.read(0.02))
                if capture.scans != last_scans:
                    last_scans, last_update = capture.scans, monotonic()
                cv.imshow(TITLE, viewer.draw(capture.latest, port and (
                    not capture.latest or monotonic() - last_update > 0.5)))
                key = cv.waitKey(15) & 0xff
                try:
                    if cv.getWindowProperty(TITLE, cv.WND_PROP_AUTOSIZE) < 0:
                        break
                except cv.error:
                    break
                if key in (27, ord("q"), ord("Q")):
                    break
                if key in (ord("+"), ord("="), ord("-")):
                    viewer.zoom(1.25 if key == ord("-") else 0.8)
                if key in (ord("s"), ord("S")) and capture.latest:
                    viewer.save(capture.latest)
    except (OSError, RuntimeError, cv.error) as error:
        parser.exit(1, f"扫描界面错误：{error}\n")
    finally:
        cv.destroyAllWindows()


if __name__ == "__main__":
    main()
