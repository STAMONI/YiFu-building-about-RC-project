#!/usr/bin/env python3
"""Real-time Chassis Serial (Type-C USB / Type-C Gadget / GPIO UART) TX/RX live monitor."""
from collections import deque
import glob
import os
import select
import struct
import termios
import threading
import sys
import time
sys.path.insert(0, str(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'chassis_ctrl')))
from c63a_protocol import parse_stream as c63a_parse_stream

LD06_BY_ID = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


def list_serial_ports() -> list[dict]:
    """Enumerate available Type-C USB, Type-C Gadget, and GPIO UART ports (excluding LD06 LiDAR)."""
    ld06_real = os.path.realpath(LD06_BY_ID) if os.path.exists(LD06_BY_ID) else ""
    ports = []
    seen = set()

    # 1. USB-CDC / Type-C Host devices (/dev/ttyACM*)
    for p in sorted(glob.glob("/dev/ttyACM*")):
        real = os.path.realpath(p)
        if real in seen:
            continue
        seen.add(real)
        ports.append({"port": p, "label": f"Type-C / USB 串口 ({p})", "kind": "typec_usb"})

    # 2. USB-UART bridges (/dev/ttyUSB*, skipping LD06 LiDAR)
    for p in sorted(glob.glob("/dev/ttyUSB*")):
        real = os.path.realpath(p)
        if real == ld06_real or real in seen:
            continue
        seen.add(real)
        ports.append({"port": p, "label": f"Type-C / USB转串口 ({p})", "kind": "typec_usb"})

    # 3. Type-C Gadget Device mode (/dev/ttyGS0 -> PC COM port)
    if os.path.exists("/dev/ttyGS0"):
        ports.append({"port": "/dev/ttyGS0", "label": "Type-C 连电脑从机口 (/dev/ttyGS0)", "kind": "typec_gadget"})

    # 4. Onboard 40-pin GPIO UART (/dev/ttyTHS1)
    if os.path.exists("/dev/ttyTHS1"):
        ports.append({"port": "/dev/ttyTHS1", "label": "板载 40-pin UART (/dev/ttyTHS1)", "kind": "gpio_uart"})

    return ports


def pick_default_port() -> str:
    """Prefer Type-C USB chassis port if plugged in, otherwise /dev/ttyGS0 (Type-C), else /dev/ttyTHS1."""
    ports = list_serial_ports()
    for item in ports:
        if item["kind"] == "typec_usb":
            return item["port"]
    for item in ports:
        if item["kind"] == "typec_gadget":
            return item["port"]
    return "/dev/ttyTHS1"



STATE_NAMES = {
    0x00: "待机",
    0x01: "手动",
    0x02: "自动巡线",
    0x03: "避障绕行",
    0xFF: "急停",
}


def build_v2_frame(state: int = 0x00, flags: int = 0x00, vx: int = 0, vy: int = 0, steer: int = 0) -> bytes:
    """11B C63A cmd: 7B | ctrl_mode(0=AUTO,1=MON) | safety_flag(0=OK,1=STOP) | vx(-300..300) | vy=0 | steer(-1500..1500) | BCC | 7D."""
    vx_c = max(-300, min(300, int(vx)))
    vy_c = 0  # Firmware drops non-zero vy frames
    steer_c = max(-1500, min(1500, int(steer)))
    body = bytes([0x7B, state & 0xFF, flags & 0xFF]) + struct.pack(">hhh", vx_c, vy_c, steer_c)
    bcc = 0
    for b in body:
        bcc ^= b
    return body + bytes([bcc, 0x7D])

def build_chassis_frame(cmd: int, lin_mm_s: int, ang_mrad_s: int, flags: int = 1) -> bytes:
    body = struct.pack("<BBhhB", cmd & 0xFF, 5, int(lin_mm_s), int(ang_mrad_s), flags & 0xFF)
    xor = 0
    for b in body:
        xor ^= b
    return b"\xAA\x55" + body + bytes([xor, 0x0D, 0x0A])


def parse_frame_note(data: bytes) -> str:
    if len(data) >= 11 and data[0] == 0x7B and data[-1] == 0x7D:
        x = 0
        for b in data[:-2]:
            x ^= b
        chk = "BCC✓" if x == data[-2] else "BCC✗"
        if len(data) == 24:
            vx = int.from_bytes(data[2:4], "big", signed=True)
            vy = int.from_bytes(data[4:6], "big", signed=True)
            vz = int.from_bytes(data[6:8], "big", signed=True)
            volt = int.from_bytes(data[20:22], "big") / 1000.0
            return f"底盘上报 vx={vx} vy={vy} vz={vz} 电压={volt:.2f}V [{chk}]"
        if len(data) == 11:
            st = data[1]
            fl = data[2]
            vx = int.from_bytes(data[3:5], "big", signed=True)
            vy = int.from_bytes(data[5:7], "big", signed=True)
            steer = int.from_bytes(data[7:9], "big", signed=True)
            m_txt = "AUTO申请" if st == 0 else ("仅监视" if st == 1 else f"0x{st:02X}")
            s_txt = "允许" if fl == 0 else "禁止"
            return f"下发: 模式={m_txt}({st:02X}) 安全={s_txt}({fl:02X}) 油门vx={vx} 舵机量={steer:+d} [{chk}]"
    if len(data) == 12 and data[0:2] == b"\xAA\x55" and data[10:12] == b"\x0D\x0A":
        body = data[2:9]
        xor = 0
        for b in body:
            xor ^= b
        cmd, length, lin, ang, flags = struct.unpack("<BBhhB", body)
        chk = "XOR✓" if xor == data[9] else f"XOR✗(exp={xor:02X})"
        return f"底盘帧 cmd=0x{cmd:02X} v={lin}mm/s w={ang}mrad/s flag=0x{flags:02X} [{chk}]"
    try:
        txt = data.decode("utf-8", errors="replace").replace("\r", "\\r").replace("\n", "\\n")
        if any(32 <= ord(c) < 127 for c in txt):
            return f'ASCII: "{txt[:48]}"'
    except Exception:
        pass
    return f"{len(data)} bytes"


class UartLiveMonitor:
    def __init__(self, port: str = "auto", baud: int = 115200):
        self.port = pick_default_port() if port == "auto" else port
        self.baud = baud
        self.lock = threading.RLock()
        self.fd: int | None = None
        self.is_open = False
        self.error = ""
        self.tx_count = 0
        self.rx_count = 0
        self.seq = 0
        self._estop_latched = False
        self._burst_cancel = threading.Event()
        self.logs: deque = deque(maxlen=120)
        self.c63a = {
            "active": False, "mode": "--", "voltage_v": 0.0, "flags": 0,
            "imu_valid": False, "batt_latch": False, "estop_latch": False,
            "gyro": [0.0, 0.0, 0.0], "acc": [0.0, 0.0, 0.0],
            "counts": {"imu": 0, "status": 0, "legacy": 0, "debug": 0},
            "last_debug": "", "last_ts": 0.0,
        }
        self._stop = threading.Event()
        self._open_port()
        self._thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._thread.start()

    def _open_port(self):
        with self.lock:
            if self.fd is not None:
                try:
                    os.close(self.fd)
                except Exception:
                    pass
                self.fd = None
            try:
                fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                attrs = termios.tcgetattr(fd)
                attrs[0] = 0
                attrs[1] = 0
                attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
                attrs[3] = 0
                spd = {
                    9600: termios.B9600,
                    57600: termios.B57600,
                    115200: termios.B115200,
                    230400: termios.B230400,
                    921600: termios.B921600,
                }.get(self.baud, termios.B115200)
                attrs[4] = spd
                attrs[5] = spd
                attrs[6][termios.VMIN] = 0
                attrs[6][termios.VTIME] = 0
                termios.tcsetattr(fd, termios.TCSANOW, attrs)
                termios.tcflush(fd, termios.TCIOFLUSH)
                self.fd = fd
                self.is_open = True
                self.error = ""
            except Exception as e:
                self.fd = None
                self.is_open = False
                self.error = str(e)

    def set_port(self, port: str, baud: int | None = None) -> dict:
        with self.lock:
            if port == "auto":
                port = pick_default_port()
            self.port = port
            if baud is not None:
                self.baud = int(baud)
            self._open_port()
            self.seq += 1
            return {"ok": self.is_open, "error": self.error, "uart_mon": self.get_status()}

    def _push_log(self, direction: str, data: bytes, note: str = ""):
        with self.lock:
            self.seq += 1
            if direction == "TX":
                self.tx_count += 1
            else:
                self.rx_count += 1
            self.logs.append({
                "seq": self.seq,
                "ts": time.strftime("%H:%M:%S"),
                "dir": direction,
                "hex": data.hex(" ").upper(),
                "len": len(data),
                "note": note or parse_frame_note(data),
            })

    def _rx_loop(self):
        buf = bytearray()
        last_rx_t = 0.0
        while not self._stop.is_set():
            fd = self.fd
            if fd is None:
                time.sleep(1.0)
                self._open_port()
                continue
            try:
                r, _, _ = select.select([fd], [], [], 0.03)
                now = time.monotonic()
                if r:
                    chunk = os.read(fd, 256)
                    if chunk == b"":
                        time.sleep(0.3)
                        self._open_port()
                        continue
                    if chunk:
                        buf.extend(chunk)
                        last_rx_t = now
                        # Try C63A structured stream parser first when A5 5A / 7B / # detected
                        if "ttyACM" in self.port or buf[0] in (0xA5, 0x7B, 0x23):
                            events, buf = c63a_parse_stream(buf)
                            for kind, data in events:
                                with self.lock:
                                    self.c63a["active"] = True
                                    self.c63a["last_ts"] = time.time()
                                    self.c63a["counts"][kind] = self.c63a["counts"].get(kind, 0) + 1
                                    if kind == "imu":
                                        self.c63a["imu_valid"] = bool(data["valid"])
                                        self.c63a["gyro"] = [round(v, 3) for v in data["gyro"]]
                                        self.c63a["acc"] = [round(v, 3) for v in data["acc"]]
                                    elif kind == "status":
                                        fl = data["flags"]
                                        self.c63a["mode"] = data["mode_name"]
                                        self.c63a["voltage_v"] = round(data["mv"] / 1000.0, 2)
                                        self.c63a["d12_us"] = data.get("d12")
                                        self.c63a["d13_us"] = data.get("d13")
                                        self.c63a["flags"] = fl
                                        self.c63a["imu_valid"] = bool(fl & 0x20)
                                        self.c63a["estop_latch"] = bool(fl & 0x40)
                                        self.c63a["batt_latch"] = bool(fl & 0x80)
                                        if self.c63a["counts"]["imu"] == 0:
                                            self.c63a["gyro"] = [round(v, 3) for v in data["gyro"]]
                                            self.c63a["acc"] = [round(v, 3) for v in data["acc"]]
                                    elif kind == "debug":
                                        self.c63a["last_debug"] = data
                                # Throttle high-rate logs so UI stays smooth
                                if kind == "status" and self.c63a["counts"]["status"] % 10 == 1:
                                    note = f"状态帧(40B) {data['mode_name']} 电压={data['mv']/1000:.2f}V Gyro={self.c63a['gyro']} Acc={self.c63a['acc']}"
                                    self._push_log("RX", b"\xA5\x5A\x01\x28", note)
                                elif kind == "imu" and self.c63a["counts"]["imu"] % 50 == 1:
                                    note = f"IMU高频帧(36B) valid={data['valid']} seq7={data['seq7']} Gyro={self.c63a['gyro']} Acc={self.c63a['acc']}"
                                    self._push_log("RX", b"\xA5\x5A\x02\x24", note)
                                elif kind == "debug":
                                    self._push_log("RX", data.encode("ascii", "ignore")[:24], f"调试: {data}")
                            continue
                        while len(buf) >= 12 and buf[0:2] == b"\xAA\x55" and buf[10:12] == b"\x0D\x0A":
                            frame = bytes(buf[:12])
                            del buf[:12]
                            self._push_log("RX", frame)
                if buf and (now - last_rx_t) >= 0.04:
                    frame = bytes(buf)
                    buf.clear()
                    self._push_log("RX", frame)
            except OSError as e:
                with self.lock:
                    self.is_open = False
                    self.error = f"等待设备连接 ({self.port})"
                time.sleep(0.8)
                self._open_port()
            except Exception:
                time.sleep(0.05)

    @staticmethod
    def _locked_response() -> dict:
        return {"ok": False, "code": "estop_locked", "error": "急停已锁存，请先解除急停"}

    def set_estop(self, latched: bool) -> None:
        with self.lock:
            self._estop_latched = latched
            if latched:
                self.periodic_stop()
                self._burst_cancel.set()
                self._burst_cancel = threading.Event()

    def send_bytes(self, data: bytes, note: str = "", *, cancel=None) -> dict:
        if not data:
            return {"ok": False, "error": "发送内容为空"}
        with self.lock:
            if cancel is not None and cancel.is_set():
                return {"ok": False, "code": "cancelled"}
            if self._estop_latched and data not in (
                build_v2_frame(0, 0, 0, 0, 0),
                build_v2_frame(1, 1, 0, 0, 0),
                build_chassis_frame(1, 0, 0, 1),
            ):
                return self._locked_response()
            if self.fd is None:
                self._open_port()
            if self.fd is None:
                return {"ok": False, "error": f"串口未打开: {self.error}"}
            try:
                written = os.write(self.fd, data)
                if written != len(data):
                    raise OSError(f"partial UART write: {written}/{len(data)} bytes")
            except OSError:
                # Reopen on USB Type-C hot-plug (EIO) and retry once
                self._open_port()
                if self.fd is None:
                    return {"ok": False, "error": f"串口重连失败: {self.error}"}
                try:
                    written = os.write(self.fd, data)
                    if written != len(data):
                        raise OSError(f"partial UART write after reopen: {written}/{len(data)} bytes")
                except Exception as e:
                    self.error = str(e)
                    return {"ok": False, "error": str(e)}
            except Exception as e:
                self.error = str(e)
                return {"ok": False, "error": str(e)}
        self._push_log("TX", data, note)
        return {"ok": True, "hex": data.hex(" ").upper(), "len": len(data)}

    def send_structured(self, state: int = 0x01, flags: int = 0x03, vx: int = 0, vy: int = 0, steer: int = 0) -> dict:
        frame = build_v2_frame(state, flags, vx, vy, steer)
        return self.send_bytes(frame)

    def send_chassis_test(self, lin_mm_s: int = 150, ang_mrad_s: int = -50, flags: int = 1) -> dict:
        return self.send_bytes(build_chassis_frame(0x01, lin_mm_s, ang_mrad_s, flags))

    def send_loopback_burst(self, count: int = 5) -> dict:
        with self.lock:
            if self._estop_latched:
                return self._locked_response()
            cancel = self._burst_cancel

        def _worker():
            for i in range(1, count + 1):
                frame = build_chassis_frame(1, 100 + i * 20, -60 + i * 15, 1)
                result = self.send_bytes(frame, cancel=cancel)
                if result.get("code") in ("cancelled", "estop_locked") or cancel.wait(0.22):
                    break

        threading.Thread(target=_worker, daemon=True).start()
        return {"ok": True, "burst": count}

    def send_custom(self, mode: str, text: str) -> dict:
        text = (text or "").strip()
        if not text:
            return {"ok": False, "error": "请输入要发送的数据"}
        if mode == "hex":
            try:
                clean = text.replace(",", " ").replace("0x", "").replace("0X", "")
                data = bytes.fromhex(clean)
            except Exception:
                return {"ok": False, "error": "HEX 格式无效，示例: AA 55 01 05 00 00 00 00 00 04 0D 0A"}
            return self.send_bytes(data)
        return self.send_bytes((text + "\r\n").encode("utf-8"))

    def periodic_start(self, hex_str: str, interval: float = 0.1) -> dict:
        try:
            data = bytes.fromhex(hex_str.replace(",", " "))
        except Exception:
            return {"ok": False, "error": "HEX 格式无效"}
        with self.lock:
            if self._estop_latched:
                return self._locked_response()
            self.periodic_stop()
            cancel = threading.Event()
            self._per_stop = cancel
            status = {"hex": data.hex(" ").upper(), "interval": interval, "sent": 0}
            self.periodic = status

        def _worker():
            while not cancel.is_set():
                result = self.send_bytes(data, "定时发送", cancel=cancel)
                if result.get("ok"):
                    with self.lock:
                        status["sent"] += 1
                cancel.wait(interval)

        threading.Thread(target=_worker, daemon=True).start()
        return {"ok": True, "periodic": status.copy()}

    def periodic_stop(self) -> dict:
        with self.lock:
            ev = getattr(self, "_per_stop", None)
            if ev is not None:
                ev.set()
            self.periodic = None
            return {"ok": True}

    def clear(self):
        with self.lock:
            self.logs.clear()
            self.tx_count = 0
            self.rx_count = 0
            self.seq += 1

    def get_status(self) -> dict:
        with self.lock:
            return {
                "port": self.port,
                "baud": self.baud,
                "open": self.is_open,
                "error": self.error,
                "tx_count": self.tx_count,
                "rx_count": self.rx_count,
                "seq": self.seq,
                "ports": list_serial_ports(),
                "c63a": dict(self.c63a),
                "periodic": getattr(self, "periodic", None),
                "logs": list(self.logs)[-40:],
            }

    def stop(self):
        self._stop.set()
        with self.lock:
            if self.fd is not None:
                try:
                    os.close(self.fd)
                except Exception:
                    pass
                self.fd = None
