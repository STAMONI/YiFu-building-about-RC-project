"""Bidirectional user-space libusb-1.0 driver for CH340 (1a86:7523) on JetPack 6 without ch341.ko."""
import ctypes
import ctypes.util
import threading


VID_CH340 = 0x1A86
PID_CH340 = 0x7523
EP_IN = 0x82
EP_OUT = 0x02

BAUD_TABLE = {
    9600: (0xB2, 0x02),
    19200: (0xD9, 0x02),
    38400: (0x64, 0x03),
    57600: (0x98, 0x03),
    115200: (0xCC, 0x03),
}


class Ch340UserReader:
    def __init__(self, baud: int = 115200):
        self.baud = baud
        self.lib = None
        self.ctx = ctypes.c_void_p()
        self.handle = None
        self.connected = False
        self.error = ""
        self.tx_lock = threading.Lock()

    def open(self) -> bool:
        lib_name = ctypes.util.find_library("usb-1.0") or "libusb-1.0.so.0"
        try:
            self.lib = ctypes.CDLL(lib_name)
        except Exception as e:
            self.error = f"无法加载 libusb-1.0: {e}"
            return False

        self.lib.libusb_init.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        self.lib.libusb_init.restype = ctypes.c_int
        self.lib.libusb_open_device_with_vid_pid.argtypes = [ctypes.c_void_p, ctypes.c_uint16, ctypes.c_uint16]
        self.lib.libusb_open_device_with_vid_pid.restype = ctypes.c_void_p
        self.lib.libusb_detach_kernel_driver.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.libusb_detach_kernel_driver.restype = ctypes.c_int
        self.lib.libusb_claim_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.libusb_claim_interface.restype = ctypes.c_int
        self.lib.libusb_release_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.libusb_close.argtypes = [ctypes.c_void_p]
        self.lib.libusb_exit.argtypes = [ctypes.c_void_p]
        self.lib.libusb_control_transfer.argtypes = [
            ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint8,
            ctypes.c_uint16, ctypes.c_uint16, ctypes.c_char_p, ctypes.c_uint16, ctypes.c_uint
        ]
        self.lib.libusb_control_transfer.restype = ctypes.c_int
        self.lib.libusb_bulk_transfer.argtypes = [
            ctypes.c_void_p, ctypes.c_uint8, ctypes.c_char_p, ctypes.c_int,
            ctypes.POINTER(ctypes.c_int), ctypes.c_uint
        ]
        self.lib.libusb_bulk_transfer.restype = ctypes.c_int

        if self.lib.libusb_init(ctypes.byref(self.ctx)) != 0:
            self.error = "libusb 初始化失败"
            return False

        self.handle = self.lib.libusb_open_device_with_vid_pid(self.ctx, VID_CH340, PID_CH340)
        if not self.handle:
            self.error = "未打开 CH340 (1a86:7523)，请检查 USB 连接或 udev 权限"
            return False

        self.lib.libusb_detach_kernel_driver(self.handle, 0)
        if self.lib.libusb_claim_interface(self.handle, 0) != 0:
            self.error = "CH340 接口占用（claim_interface 失败）"
            return False

        factor, div = BAUD_TABLE.get(self.baud, BAUD_TABLE[115200])
        self._ctrl(0x40, 0xA1, 0x0000, 0x0000)
        self._ctrl(0x40, 0x9A, 0x1312, (factor << 8) | div | 0x80)
        self._ctrl(0x40, 0x9A, 0x0F2C, 0x0008)
        self._ctrl(0x40, 0x9A, 0x2518, 0x00C3)
        self._ctrl(0x40, 0xA4, 0x009F, 0x0000)
        self.connected = True
        self.error = ""
        return True

    def _ctrl(self, req_type, req, val, idx):
        return self.lib.libusb_control_transfer(self.handle, req_type, req, val, idx, None, 0, 500)

    def read(self, timeout_ms: int = 100) -> bytes:
        if not self.connected or not self.handle:
            return b""
        buf = ctypes.create_string_buffer(64)
        transferred = ctypes.c_int(0)
        rc = self.lib.libusb_bulk_transfer(self.handle, EP_IN, buf, 64, ctypes.byref(transferred), timeout_ms)
        if rc == 0 and transferred.value > 0:
            return buf.raw[:transferred.value]
        return b""

    def write(self, data: bytes, timeout_ms: int = 200) -> bool:
        if not self.connected or not self.handle or not data:
            return False
        with self.tx_lock:
            buf = ctypes.create_string_buffer(data, len(data))
            transferred = ctypes.c_int(0)
            rc = self.lib.libusb_bulk_transfer(self.handle, EP_OUT, buf, len(data), ctypes.byref(transferred), timeout_ms)
            return rc == 0 and transferred.value == len(data)

    def close(self):
        if self.lib and self.handle:
            try:
                self.lib.libusb_release_interface(self.handle, 0)
                self.lib.libusb_close(self.handle)
            except Exception:
                pass
        if self.lib and self.ctx:
            try:
                self.lib.libusb_exit(self.ctx)
            except Exception:
                pass
        self.connected = False
        self.handle = None
