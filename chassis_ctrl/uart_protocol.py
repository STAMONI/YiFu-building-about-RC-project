"""Standard Jetson <-> Chassis MCU UART binary frame encoder/decoder."""
import struct

HEADER = b"\xAA\x55"
TAIL = b"\x0D\x0A"
CMD_CONTROL = 0x01
CMD_ESTOP = 0x02


def xor_checksum(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
    return c & 0xFF


def pack_control_frame(linear_m_s: float, angular_rad_s: float,
                       auto_mode: bool = False, estop: bool = False,
                       lidar_brake: bool = False) -> bytes:
    if estop or lidar_brake:
        lin_mm = 0
        ang_mrad = 0
        cmd = CMD_ESTOP
    else:
        lin_mm = max(-1000, min(1000, int(round(linear_m_s * 1000.0))))
        ang_mrad = max(-2000, min(2000, int(round(angular_rad_s * 1000.0))))
        cmd = CMD_CONTROL
    flags = (1 if auto_mode else 0) | (2 if estop else 0) | (4 if lidar_brake else 0)
    body = struct.pack(">BBhhB", cmd, 5, lin_mm, ang_mrad, flags)
    chk = xor_checksum(body)
    return HEADER + body + bytes([chk]) + TAIL


def unpack_control_frame(frame: bytes) -> dict | None:
    if len(frame) != 12 or frame[:2] != HEADER or frame[-2:] != TAIL:
        return None
    body = frame[2:9]
    if xor_checksum(body) != frame[9]:
        return None
    cmd, length, lin_mm, ang_mrad, flags = struct.unpack(">BBhhB", body)
    if length != 5:
        return None
    return {
        "cmd": cmd,
        "linear_m_s": lin_mm / 1000.0,
        "angular_rad_s": ang_mrad / 1000.0,
        "auto_mode": bool(flags & 1),
        "estop": bool(flags & 2),
        "lidar_brake": bool(flags & 4),
    }


def to_hex(frame: bytes) -> str:
    return " ".join(f"{b:02X}" for b in frame)
