"""Live RGB, depth, measurements and software-rendered XYZ for Astra Pro."""
import argparse
from collections import deque
from datetime import datetime
from functools import lru_cache
from pathlib import Path
from time import monotonic
from threading import Event, Thread

import cv2 as cv
import numpy as np
from PIL import ImageFont

from openni_depth import DepthCamera, Projection, SDK

TITLE = "Astra Pro 实时测距"
MIN_LABEL = "最小深度（毫米）"
MAX_LABEL = "最大深度（毫米）"
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
BACKGROUND = (25, 29, 35)
LIGHT = (225, 231, 238)
MUTED = (166, 178, 192)
ACCENT = (105, 220, 247)
CYAN = (234, 211, 100)
SAMPLE_STEPS = (1, 2, 4, 8)
MIN_MM, MAX_MM = 300, 2000
ROOT = Path(__file__).resolve().parent


class RgbCapture:
    """Read UVC independently of the blocking OpenNI2 depth wait."""
    def __init__(self, device):
        cap = cv.VideoCapture(device, cv.CAP_V4L2)
        settings = ((cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG")),
                    (cv.CAP_PROP_FRAME_WIDTH, 640), (cv.CAP_PROP_FRAME_HEIGHT, 480),
                    (cv.CAP_PROP_FPS, 30))
        if not cap.isOpened() or not all(cap.set(prop, value) for prop, value in settings):
            cap.release()
            raise RuntimeError(f"无法打开 {device} 的 MJPG 640×480 / 30 FPS")
        cap.set(cv.CAP_PROP_BUFFERSIZE, 2)
        self.latest = (0, None, 0.0, 0.0)
        self.error = None
        self.stop_requested = Event()
        self.thread = Thread(target=self._read, args=(cap,), name="RGB capture", daemon=True)
        self.thread.start()

    def _read(self, cap):
        count = failures = 0
        first = 0.0
        try:
            while not self.stop_requested.is_set():
                ok, image = cap.read()
                if ok:
                    count += 1
                    failures = 0
                    now = monotonic()
                    if count == 1:
                        first = now
                    self.latest = (count, image, first, now)
                else:
                    failures += 1
                    if failures == 3:
                        self.error = "连续读取 RGB 失败，请检查设备连接或占用"
                        return
        except cv.error as error:
            self.error = str(error)
        finally:
            cap.release()

    def snapshot(self):
        if self.error:
            raise RuntimeError(self.error)
        return self.latest

    def close(self):
        self.stop_requested.set()
        self.thread.join(timeout=11)
        if self.thread.is_alive():
            raise RuntimeError("RGB 线程未能停止，请检查 USB 设备连接")


def save_ply(points, directory):
    if len(points) == 0:
        raise ValueError("当前没有可保存的有效点云")
    name = f"pointcloud_{datetime.now():%Y%m%d_%H%M%S_%f}.ply"
    path = directory / name
    header = (f"ply\nformat binary_little_endian 1.0\ncomment XYZ in meters\n"
              f"element vertex {len(points)}\nproperty float x\nproperty float y\n"
              "property float z\nend_header\n")
    with path.open("xb") as file:
        file.write(header.encode("ascii"))
        file.write(np.asarray(points, dtype="<f4").tobytes())
    return path


def colorize(depth, low, high):
    levels = cv.convertScaleAbs(np.clip(depth, low, high), alpha=255 / (high - low),
                                beta=-low * 255 / (high - low))
    colors = cv.applyColorMap(levels, cv.COLORMAP_TURBO)
    colors[depth == 0] = 0
    return colors


@lru_cache(maxsize=8)
def font(size):
    return ImageFont.truetype(FONT_PATH, size, index=2)


@lru_cache(maxsize=256)
def text_mask(label, size):
    mask, offset = font(size).getmask2(label, mode="L", anchor="ls")
    width, height = mask.size
    alpha = np.asarray(mask, dtype=np.uint16).reshape(height, width, 1)
    return alpha, offset


def text(image, label, at, scale=0.5, color=LIGHT):
    alpha, (dx, dy) = text_mask(label, round(scale * 30))
    x, y = at[0] + dx, at[1] + dy
    x0, y0 = max(0, x), max(0, y)
    x1 = min(image.shape[1], x + alpha.shape[1])
    y1 = min(image.shape[0], y + alpha.shape[0])
    if x0 >= x1 or y0 >= y1:
        return
    coverage = alpha[y0-y:y1-y, x0-x:x1-x]
    target = image[y0:y1, x0:x1]
    ink = np.asarray(color, dtype=np.uint16)
    target[:] = (target * (255 - coverage) + ink * coverage + 127) // 255


def length_label(meters):
    return f"{meters:.3f} 米 / {meters * 1000:.1f} 毫米"


class CloudView:
    def __init__(self, width, height):
        self.width, self.height = width, height
        self.points = np.empty((0, 3), dtype=np.float32)
        self.ids = np.full((height, width), -1, dtype=np.int32)
        self.selected = None
        self.dirty = True
        self.reset()

    def reset(self):
        self.yaw, self.pitch, self.zoom = 0.0, 0.0, 1.0
        self.pan = np.zeros(2)
        self.center = None
        self.dirty = True

    def update(self, points):
        self.points = points
        if len(points) and self.center is None:
            mid = np.median(points[:, 2])
            self.center = np.array((0, 0, mid), dtype=np.float32)
        self.dirty = True

    def render(self):
        w, h = self.width, self.height
        view = np.full((h, w, 3), (14, 18, 24), dtype=np.uint8)
        self.ids.fill(-1)
        if len(self.points):
            # Keep the displayed view responsive at full-resolution export settings.
            stride = max(1, (len(self.points) + 59999) // 60000)
            indexes = np.arange(0, len(self.points), stride)
            p = self.points[indexes] - self.center
            cy, sy = np.cos(self.yaw), np.sin(self.yaw)
            cp, sp = np.cos(self.pitch), np.sin(self.pitch)
            x = cy * p[:, 0] + sy * p[:, 2]
            z = -sy * p[:, 0] + cy * p[:, 2]
            y = cp * p[:, 1] - sp * z
            camera_z = sp * p[:, 1] + cp * z
            scale = self.zoom * min(w, h) * 1.1 / max(0.30, float(self.center[2]))
            u = np.rint(w / 2 + self.pan[0] + x * scale).astype(np.int32)
            v = np.rint(h / 2 + self.pan[1] - y * scale).astype(np.int32)
            inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
            visible = np.flatnonzero(inside)
            # Sort front first, keeping the nearest point for each screen pixel.
            front = visible[np.argsort(camera_z[visible])]
            flat = v[front] * w + u[front]
            _, first = np.unique(flat, return_index=True)
            front = front[first]
            self.ids[v[front], u[front]] = indexes[front]
            depth_color = np.uint8(np.clip(
                128 + (self.points[indexes[front], 2] - self.center[2]) * 150
                / max(0.15, self.center[2]), 0, 255))
            if len(front):
                view[v[front], u[front]] = cv.applyColorMap(depth_color, cv.COLORMAP_TURBO)[:, 0]
        self.dirty = False
        return view

    def pick(self, u, v):
        radius = 8
        x0, y0 = max(0, u - radius), max(0, v - radius)
        patch = self.ids[y0:min(self.height, v + radius + 1),
                         x0:min(self.width, u + radius + 1)]
        y, x = np.nonzero(patch >= 0)
        if not len(x):
            self.selected = None
            return False
        index = np.argmin((x + x0 - u) ** 2 + (y + y0 - v) ** 2)
        self.selected = self.points[patch[y[index], x[index]]].copy()
        return True

    def wheel(self, flags):
        delta = (flags >> 16) & 0xffff
        delta = delta - 65536 if delta >= 32768 else delta
        if delta:
            self.zoom = float(np.clip(self.zoom * (1.18 ** np.clip(delta / 120, -5, 5)),
                                      0.12, 12))
            self.dirty = True


class Viewer:
    TOP = 54
    FOOTER = 202

    def __init__(self, projection, width, step):
        self.width, self.height = width, width * 3 // 4
        self.step = step
        self.projection = projection
        self.cloud = CloudView(width, self.height)
        self.cloud_image = self.cloud.render()
        self.depth = None
        self.rgb = None
        self.measurements = []
        self.status = "点击深度图开始测距"
        self.fps = deque(maxlen=45)
        self.coverage = 0.0
        self.paused = False
        self.last_cloud = -1.0
        self.drag = None
        self.force_cloud = True
        self.depth_palette_source = None
        self.depth_palette_range = None
        self.depth_palette = None

    def publish(self, depth, rgb, now):
        if depth is not None:
            self.depth = depth
            self.fps.append(now)
            self.coverage = 100 * np.count_nonzero(depth) / depth.size
        if rgb is not None:
            self.rgb = rgb

    def refresh_cloud(self, now):
        if self.depth is not None and (self.force_cloud or (
                not self.paused and now - self.last_cloud >= 1 / 15)):
            self.cloud.update(self.projection.cloud(self.depth, self.step))
            self.last_cloud, self.force_cloud = now, False
        if self.cloud.dirty:
            self.cloud_image = self.cloud.render()

    def measure(self, x, y):
        if self.depth is None:
            self.status = "正在等待深度图"
            return
        h, w = self.depth.shape
        u, v = x * w // self.width, y * h // self.height
        z = int(self.depth[v, u])
        if z == 0:
            self.status = f"像素（{u}, {v}）深度无效，未添加测点"
            return
        if len(self.measurements) == 2:
            self.measurements.clear()
        self.measurements.append((u, v, z, self.projection.point(u, v, z)))
        self.status = ("已记录 A 点，请点击深度图选择 B 点"
                       if len(self.measurements) == 1 else
                       "已测出两点距离，再次点击有效位置开始下一组")

    def mouse(self, event, x, y, flags, _=None):
        y -= self.TOP
        panel, u = divmod(x, self.width)
        inside = 0 <= y < self.height
        if event == cv.EVENT_LBUTTONDOWN and inside and panel == 1:
            self.measure(u, y)
        elif event in (cv.EVENT_LBUTTONDOWN, cv.EVENT_RBUTTONDOWN, cv.EVENT_MBUTTONDOWN):
            if inside and panel == 2:
                self.drag = (event, x, y, x, y, False)
        elif event == cv.EVENT_MOUSEMOVE and self.drag is not None:
            button, sx, sy, px, py, moved = self.drag
            moved = moved or abs(x - sx) + abs(y - sy) > 3
            if moved:
                if button == cv.EVENT_LBUTTONDOWN:
                    self.cloud.yaw += (x - px) * 0.012
                    self.cloud.pitch = float(np.clip(self.cloud.pitch + (y - py) * 0.012, -1.55, 1.55))
                else:
                    self.cloud.pan += (x - px, y - py)
                self.cloud.dirty = True
            self.drag = button, sx, sy, x, y, moved
        elif event in (cv.EVENT_LBUTTONUP, cv.EVENT_RBUTTONUP, cv.EVENT_MBUTTONUP):
            if (event == cv.EVENT_LBUTTONUP and self.drag is not None and
                    self.drag[0] == cv.EVENT_LBUTTONDOWN and not self.drag[-1] and
                    panel == 2 and inside):
                hit = self.cloud.pick(u, y)
                self.status = "已选中点云顶点" if hit else "该位置附近没有可选的点云顶点"
            self.drag = None
        elif event == cv.EVENT_MOUSEWHEEL and panel == 2 and inside:
            self.cloud.wheel(flags)

    def compose(self, low, high):
        w, h = self.width, self.height
        view = np.full((self.TOP + h + self.FOOTER, w * 3, 3), BACKGROUND, np.uint8)
        rows = slice(self.TOP, self.TOP + h)
        fps = (len(self.fps) - 1) / (self.fps[-1] - self.fps[0]) if len(self.fps) > 1 else 0
        text(view, "彩色画面（RGB）", (12, 21), 0.56)
        text(view, "通过 UVC 独立采集", (12, 41), color=MUTED)
        text(view, "深度图（OpenNI2）", (w + 12, 21), 0.56)
        text(view, f"{fps:.1f} 帧/秒   有效像素 {self.coverage:.1f}%   {'已暂停' if self.paused else '实时'}",
             (w + 12, 41), color=ACCENT)
        text(view, "三维点云（XYZ）", (2 * w + 12, 21), 0.56)
        text(view, f"{len(self.cloud.points):,} 点 · 每轴采样间隔 {self.step} 像素",
             (2 * w + 12, 41), color=MUTED)
        if self.rgb is not None:
            view[rows, :w] = cv.resize(self.rgb, (w, h), interpolation=cv.INTER_AREA)
        if self.depth is not None:
            if self.depth is not self.depth_palette_source or (low, high) != self.depth_palette_range:
                colors = colorize(self.depth, low, high)
                self.depth_palette = cv.resize(colors, (w, h), interpolation=cv.INTER_NEAREST)
                self.depth_palette_source = self.depth
                self.depth_palette_range = (low, high)
            view[rows, w:2*w] = self.depth_palette
        view[rows, 2*w:] = self.cloud_image
        marks = []
        for index, (u, v, z, point) in enumerate(self.measurements):
            label = "AB"[index]
            position = (w + int((u + 0.5) * w / DepthCamera.WIDTH),
                        self.TOP + int((v + 0.5) * h / DepthCamera.HEIGHT))
            marks.append(position)
            cv.drawMarker(view, position, ACCENT, cv.MARKER_TILTED_CROSS, 14, 1, cv.LINE_AA)
            text(view, label, (position[0] + 7, position[1] + 3), 0.45, ACCENT)
            offset = self.TOP + h + 48 + index * 65
            text(view, f"{label} 点（{u}, {v}）  深度 {length_label(z / 1000)}",
                 (12, offset), 0.46)
            text(view, f"相机原点距离 {length_label(np.linalg.norm(point))}",
                 (12, offset + 16), 0.45, MUTED)
            text(view, "XYZ（米） " + "  ".join(f"{val:+.3f}" for val in point),
                 (12, offset + 32), 0.45, MUTED)
            text(view, "XYZ（毫米） " + "  ".join(f"{val * 1000:+.1f}" for val in point),
                 (12, offset + 48), 0.45, MUTED)
        if len(marks) == 2:
            cv.line(view, marks[0], marks[1], ACCENT, 1, cv.LINE_AA)
            distance = np.linalg.norm(self.measurements[0][3] - self.measurements[1][3])
            text(view, f"A 到 B 的距离  {length_label(distance)}", (w + 12, self.TOP + h + 65), 0.52, ACCENT)
        if self.cloud.selected is not None:
            text(view, "选中点的 XYZ（米）", (2*w + 12, self.TOP + h + 65), 0.47)
            text(view, "  ".join(f"{val:+.3f}" for val in self.cloud.selected),
                 (2*w + 12, self.TOP + h + 82), 0.49, CYAN)
            text(view, "XYZ（毫米） " + "  ".join(f"{val * 1000:+.1f}" for val in self.cloud.selected),
                 (2*w + 12, self.TOP + h + 99), 0.45, CYAN)
        top = self.TOP + h
        text(view, f"显示范围 {low}–{high} 毫米   |   {self.status}", (12, top + 21), 0.49, ACCENT)
        text(view, "空格 暂停/恢复    C 清除测点    S 保存 PLY    D 切换采样    R 重置视角    Q 退出",
             (12, top + 188), 0.48, MUTED)
        text(view, "左键拖动旋转 · 右键拖动平移", (2*w + 12, top + 123), 0.44, MUTED)
        text(view, "滚轮缩放 · 单击选点", (2*w + 12, top + 141), 0.44, MUTED)
        return view

    def clear(self):
        self.measurements.clear()
        self.cloud.selected = None
        self.status = "已清除测点"


def run_viewer(camera, projection, args):
    viewer = Viewer(projection, args.panel_width, args.step)
    rgb = RgbCapture(args.rgb_device)
    try:
        cv.namedWindow(TITLE, cv.WINDOW_AUTOSIZE | cv.WINDOW_GUI_NORMAL)
        # Prime the window so mouse coordinates refer to the image, below the trackbars.
        cv.imshow(TITLE, viewer.compose(MIN_MM, MAX_MM))
        cv.createTrackbar(MIN_LABEL, TITLE, MIN_MM, 10000, lambda _: None)
        cv.createTrackbar(MAX_LABEL, TITLE, MAX_MM, 10000, lambda _: None)
        cv.setMouseCallback(TITLE, viewer.mouse)
        while True:
            if not viewer.paused:
                depth = camera.read()
                _, color, _, _ = rgb.snapshot()
                viewer.publish(depth, color, monotonic())
            low = min(cv.getTrackbarPos(MIN_LABEL, TITLE), 9999)
            high = max(cv.getTrackbarPos(MAX_LABEL, TITLE), low + 1)
            viewer.refresh_cloud(monotonic())
            cv.imshow(TITLE, viewer.compose(low, high))
            key = cv.waitKey(20 if viewer.paused else 1) & 0xFF
            try:
                window_open = cv.getWindowProperty(TITLE, cv.WND_PROP_AUTOSIZE) >= 0
            except cv.error:
                window_open = False
            if not window_open:
                break
            if key in (27, ord("q"), ord("Q")):
                break
            if key == 32:
                if viewer.paused:
                    rgb = RgbCapture(args.rgb_device)
                    camera.start()
                    viewer.status = "已恢复采集"
                else:
                    camera.stop()
                    rgb.close()
                    viewer.status = "已暂停采集，可在冻结画面上测量"
                viewer.paused = not viewer.paused
                if not viewer.paused:
                    viewer.fps.clear()
            if key in (ord("c"), ord("C")):
                viewer.clear()
            if key in (ord("d"), ord("D")):
                viewer.step = SAMPLE_STEPS[(SAMPLE_STEPS.index(viewer.step) + 1) % len(SAMPLE_STEPS)]
                viewer.force_cloud = True
            if key in (ord("r"), ord("R")):
                viewer.cloud.reset()
                viewer.force_cloud = True
            if key in (ord("s"), ord("S")):
                try:
                    path = save_ply(viewer.cloud.points, args.output_dir)
                    viewer.status = f"已保存 {path.name}"
                    print(f"已保存 {path}", flush=True)
                except (OSError, ValueError) as error:
                    viewer.status = "保存 PLY 失败，详情见终端"
                    print(error, flush=True)
    finally:
        rgb.close()
        cv.destroyAllWindows()


def hardware_test(camera, projection, args):
    rgb = RgbCapture(args.rgb_device)
    viewer = Viewer(projection, args.panel_width, args.step)
    count, rgb_count = 0, 0
    started = monotonic()
    try:
        while count < 90 and monotonic() - started < 12:
            depth = camera.read()
            rgb_count, image, rgb_first, rgb_last = rgb.snapshot()
            count += depth is not None
            viewer.publish(depth, image, monotonic())
    finally:
        rgb.close()
    if count != 90 or rgb_count < 75 or viewer.coverage == 0:
        raise RuntimeError(f"实测采集未通过: depth={count}, RGB={rgb_count}, valid={viewer.coverage:.2f}%")
    depth = viewer.depth
    v, u = np.nonzero(depth)
    for i in np.linspace(0, len(u) - 1, 25, dtype=int):
        projection.check_point(camera, int(u[i]), int(v[i]), int(depth[v[i], u[i]]))
    viewer.refresh_cloud(monotonic())
    points = viewer.cloud.points
    if not len(points) or not np.isfinite(points).all():
        raise RuntimeError("点云没有有效坐标")
    sampled = depth[::args.step, ::args.step]
    np.testing.assert_allclose(points[:, 2], sampled[sampled > 0] / 1000, atol=1e-6)
    positions = np.argwhere(viewer.cloud.ids >= 0)
    if not len(positions):
        raise RuntimeError("点云未显示")
    y, x = positions[len(positions) // 2]
    viewer.mouse(cv.EVENT_LBUTTONDOWN, int(x) + 2 * viewer.width, int(y) + viewer.TOP, 0)
    viewer.mouse(cv.EVENT_LBUTTONUP, int(x) + 2 * viewer.width, int(y) + viewer.TOP, 0)
    np.testing.assert_array_equal(viewer.cloud.selected, points[viewer.cloud.ids[y, x]])
    for x in range(viewer.width):
        for y in range(viewer.height):
            if depth[y * 480 // viewer.height, x * 640 // viewer.width]:
                viewer.measure(x, y)
                if len(viewer.measurements) == 2:
                    break
        if len(viewer.measurements) == 2:
            break
    assert len(viewer.measurements) == 2
    assert np.linalg.norm(viewer.measurements[0][3] - viewer.measurements[1][3]) > 0
    invalid = [(x, y) for y in range(viewer.height) for x in range(viewer.width)
               if not depth[y * 480 // viewer.height, x * 640 // viewer.width]]
    if invalid:
        viewer.measure(*invalid[0])
        assert len(viewer.measurements) == 2 and "深度无效" in viewer.status
    assert viewer.compose(MIN_MM, MAX_MM).shape[1] == viewer.width * 3
    camera.stop()
    assert not camera.running
    camera.start()
    assert camera.read(2000) is not None
    path = save_ply(points, args.output_dir)
    with path.open("rb") as file:
        while (line := file.readline()) and line != b"end_header\n":
            if line.startswith(b"element vertex"):
                assert int(line.split()[-1]) == len(points)
        assert line
        np.testing.assert_array_equal(np.frombuffer(file.read(), dtype="<f4").reshape(-1, 3), points)
    fps = (len(viewer.fps) - 1) / (viewer.fps[-1] - viewer.fps[0])
    rgb_fps = (rgb_count - 1) / (rgb_last - rgb_first)
    print(f"实机测试通过: RGB {rgb_count} 帧 / {rgb_fps:.2f} FPS，深度 {count} 帧 / {fps:.2f} FPS，"
          f"有效像素 {viewer.coverage:.2f}%，PLY {len(points)} 点")
    print(f"SDK: {SDK}\n验收点云: {path}")


def main():
    parser = argparse.ArgumentParser(description="Astra Pro RGB / Depth / XYZ 实时工具")
    parser.add_argument("--rgb-device", default="/dev/video0", help="Astra Pro UVC 设备")
    parser.add_argument("--panel-width", type=int, default=400, choices=(320, 360, 400, 480),
                        help="单个视图宽度，低分辨率屏幕可设 320")
    parser.add_argument("--step", type=int, choices=SAMPLE_STEPS, default=4,
                        help="点云采样间隔")
    parser.add_argument("--output-dir", type=Path, default=ROOT, help="PLY 保存目录")
    parser.add_argument("--test", action="store_true", help="执行实机与 PLY 自动验收，无需桌面")
    args = parser.parse_args()
    try:
        cv.setNumThreads(2)
        if not args.output_dir.is_dir():
            raise RuntimeError(f"PLY 保存目录不存在：{args.output_dir}")
        with DepthCamera() as camera:
            projection = Projection(camera)
            if args.test:
                hardware_test(camera, projection, args)
            else:
                run_viewer(camera, projection, args)
    except (OSError, RuntimeError, AssertionError, cv.error) as error:
        parser.exit(1, f"错误：{error}\n")


if __name__ == "__main__":
    main()
