"""Minimal OpenNI2 C API adapter for the verified Astra Pro runtime."""
import ctypes as c
from pathlib import Path

import numpy as np

SDK = Path(__file__).resolve().parent.parent / "orbbec-arm64" / "libOpenNI2.so"
Handle = c.c_void_p
Int = c.c_int


class Version(c.Structure):
    _fields_ = [(key, Int) for key in ("major", "minor", "maintenance", "build")]


class DeviceInfo(c.Structure):
    _fields_ = [(key, c.c_char * 256) for key in ("uri", "vendor", "name")] + [
        ("vid", c.c_uint16), ("pid", c.c_uint16)]


class VideoMode(c.Structure):
    _fields_ = [(key, Int) for key in ("format", "width", "height", "fps")]


class Frame(c.Structure):
    _fields_ = [
        ("size", Int), ("data", Handle), ("sensor", Int), ("timestamp", c.c_uint64),
        ("index", Int), ("width", Int), ("height", Int), ("mode", VideoMode),
        ("cropped", Int), ("crop_x", Int), ("crop_y", Int), ("stride", Int),
    ]


class DepthCamera:
    WIDTH = 640
    HEIGHT = 480
    FPS = 30
    DEPTH_SENSOR = 3
    DEPTH_MM = 100
    STREAM_VIDEO_MODE = 3
    STREAM_MIRRORING = 7
    TIMEOUT = 102

    def __init__(self):
        self.lib = c.CDLL(str(SDK))
        self.device = Handle()
        self.stream = Handle()
        self.initialized = False
        self.running = False
        self.bind_api()

    def bind_api(self):
        ptr = c.POINTER
        signatures = {
            "GetVersion": (Version,),
            "GetExtendedError": (c.c_char_p,),
            "Initialize": (Int, Int),
            "Shutdown": (None,),
            "GetDeviceList": (Int, ptr(ptr(DeviceInfo)), ptr(Int)),
            "ReleaseDeviceList": (Int, ptr(DeviceInfo)),
            "DeviceOpen": (Int, c.c_char_p, ptr(Handle)),
            "DeviceClose": (Int, Handle),
            "DeviceCreateStream": (Int, Handle, Int, ptr(Handle)),
            "StreamSetProperty": (Int, Handle, Int, Handle, Int),
            "StreamStart": (Int, Handle),
            "StreamStop": (None, Handle),
            "StreamDestroy": (None, Handle),
            "WaitForAnyStream": (Int, ptr(Handle), Int, ptr(Int), Int),
            "StreamReadFrame": (Int, Handle, ptr(ptr(Frame))),
            "FrameRelease": (None, ptr(Frame)),
            "CoordinateConverterDepthToWorld": (
                Int, Handle, c.c_float, c.c_float, c.c_float,
                ptr(c.c_float), ptr(c.c_float), ptr(c.c_float),
            ),
        }
        for name, (result, *args) in signatures.items():
            func = getattr(self.lib, "oni" + name)
            func.restype = result
            func.argtypes = args

    def check(self, status, action):
        if status:
            details = (self.lib.oniGetExtendedError() or b"").decode(errors="replace")
            raise RuntimeError(f"{action}失败 ({status}) {details.strip()}")

    def __enter__(self):
        try:
            version = self.lib.oniGetVersion()
            actual = tuple(getattr(version, key) for key, _ in Version._fields_)
            if actual != (2, 3, 0, 85):
                raise RuntimeError(f"需要 Orbbec OpenNI2 2.3.0.85，实际为 {actual}")
            self.check(self.lib.oniInitialize(2003), "初始化 OpenNI2")
            self.initialized = True
            devices, count = c.POINTER(DeviceInfo)(), Int()
            self.check(self.lib.oniGetDeviceList(c.byref(devices), c.byref(count)), "枚举设备")
            try:
                uri = next((d.uri for d in devices[:count.value]
                            if (d.vid, d.pid) == (0x2BC5, 0x0403)), None)
            finally:
                self.lib.oniReleaseDeviceList(devices)
            if uri is None:
                raise RuntimeError("未枚举到 Astra Pro 深度设备 2bc5:0403")
            self.check(self.lib.oniDeviceOpen(uri, c.byref(self.device)), "打开 Astra Pro 深度设备")
            self.check(self.lib.oniDeviceCreateStream(
                self.device, self.DEPTH_SENSOR, c.byref(self.stream)), "创建深度流")
            self.set_property(self.STREAM_VIDEO_MODE,
                              VideoMode(self.DEPTH_MM, self.WIDTH, self.HEIGHT, self.FPS))
            self.set_property(self.STREAM_MIRRORING, Int(0))
            self.start()
            return self
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def __exit__(self, *_):
        self.stop()
        if self.stream:
            self.lib.oniStreamDestroy(self.stream)
            self.stream = Handle()
        if self.device:
            self.lib.oniDeviceClose(self.device)
            self.device = Handle()
        if self.initialized:
            self.lib.oniShutdown()
            self.initialized = False

    def set_property(self, prop, value):
        self.check(self.lib.oniStreamSetProperty(
            self.stream, prop, c.byref(value), c.sizeof(value)), f"设置深度流属性 {prop}")

    def start(self):
        if not self.running:
            self.check(self.lib.oniStreamStart(self.stream), "启动深度流")
            self.running = True

    def stop(self):
        if self.running:
            self.lib.oniStreamStop(self.stream)
            self.running = False

    def read(self, timeout=100):
        index = Int()
        streams = (Handle * 1)(self.stream.value)
        status = self.lib.oniWaitForAnyStream(streams, 1, c.byref(index), timeout)
        if status == self.TIMEOUT:
            return None
        self.check(status, "等待深度帧")
        frame = c.POINTER(Frame)()
        self.check(self.lib.oniStreamReadFrame(self.stream, c.byref(frame)), "读取深度帧")
        if not frame:
            raise RuntimeError("OpenNI2 返回空深度帧")
        try:
            f = frame.contents
            if (f.width, f.height, f.mode.format) != (self.WIDTH, self.HEIGHT, self.DEPTH_MM):
                raise RuntimeError("深度帧尺寸或数据格式发生变化")
            if not f.data or f.stride < f.width * 2 or f.size < (f.height - 1) * f.stride + f.width * 2:
                raise RuntimeError("深度帧缓冲区大小无效")
            data = (c.c_ubyte * f.size).from_address(f.data)
            return np.ndarray((f.height, f.width), dtype=np.uint16,
                              buffer=data, strides=(f.stride, 2)).copy()
        finally:
            self.lib.oniFrameRelease(frame)

    def world_mm(self, u, v, z):
        pos = [c.c_float() for _ in range(3)]
        self.check(self.lib.oniCoordinateConverterDepthToWorld(
            self.stream, u, v, z, *(c.byref(value) for value in pos)), "投影深度坐标")
        return np.array([value.value for value in pos], dtype=np.float32)


class Projection:
    """Derive per-pixel rays from the SDK projection for this depth stream."""
    def __init__(self, camera):
        w, h = camera.WIDTH, camera.HEIGHT
        self.x = np.asarray([camera.world_mm(u, 0, 1000)[0] / 1000 for u in range(w)],
                            dtype=np.float32)
        self.y = np.asarray([camera.world_mm(0, v, 1000)[1] / 1000 for v in range(h)],
                            dtype=np.float32)
        for z in (500, 1000, 2500):
            for u in (0, w // 4, w // 2, w - 1):
                for v in (0, h // 4, h // 2, h - 1):
                    self.check_point(camera, u, v, z)

    def check_point(self, camera, u, v, z_mm):
        np.testing.assert_allclose(
            self.point(u, v, z_mm), camera.world_mm(u, v, z_mm) / 1000,
            rtol=0, atol=0.00005, err_msg="SDK 深度投影校验失败")

    def point(self, u, v, z_mm):
        z = z_mm * 0.001
        return np.array((self.x[u] * z, self.y[v] * z, z), dtype=np.float32)

    def cloud(self, depth, step):
        v, u = np.nonzero(depth[::step, ::step])
        v, u = v * step, u * step
        z = depth[v, u].astype(np.float32) * 0.001
        return np.column_stack((self.x[u] * z, self.y[v] * z, z))
