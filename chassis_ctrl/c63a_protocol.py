#!/usr/bin/env python3
"""Wheeltec C63A binary stream parser (100Hz IMU v2, 20Hz Status v1, 20Hz Legacy, Debug text)."""
import binascii
import struct

MODE_NAMES = {0: "MANUAL", 1: "AUTO", 2: "ESTOP", 3: "POWER", 4: "RC_LOST"}


def build_c63a_cmd(vx_mm_s: int = 0, vz_mrad_s: int = 0, ctrl_mode: int = 1, safety_flag: int = 0) -> bytes:
    """11B Orin -> C63A command frame: 7B | ctrl_mode | safety_flag | vx(i16 BE) | vy=0 | vz(i16 BE) | BCC | 7D."""
    body = struct.pack(">BBBhhh", 0x7B, ctrl_mode & 0xFF, safety_flag & 0xFF, int(vx_mm_s), 0, int(vz_mrad_s))
    bcc = 0
    for b in body:
        bcc ^= b
    return body + bytes([bcc, 0x7D])


def parse_stream(buf: bytearray):
    """Parse C63A byte stream; returns (events_list, remaining_buf)."""
    out = []
    while buf:
        # 1. Debug text line ('#')
        if buf[0] == 0x23:
            i = buf.find(b"\n")
            if i < 0:
                if len(buf) > 256:
                    del buf[:1]
                    continue
                break
            out.append(("debug", bytes(buf[:i]).decode("ascii", "replace").strip()))
            del buf[:i + 1]
            continue

        # 2. Legacy 24-byte telemetry (7B ... 7D)
        if buf[0] == 0x7B:
            if len(buf) < 24:
                break
            f = bytes(buf[:24])
            bcc = 0
            for b in f[:22]:
                bcc ^= b
            if f[23] != 0x7D or bcc != f[22]:
                del buf[:1]
                continue
            stop, vx, vy, vz, ax, ay, az, gx, gy, gz, mv = struct.unpack_from(">B3h3h3hH", f, 1)
            out.append(("legacy", {
                "stop": stop, "v": (vx, vy, vz), "mv": mv,
                "acc": [ax / 1000.0, ay / 1000.0, az / 1000.0],
                "gyro": [gx / 1000.0, gy / 1000.0, gz / 1000.0],
            }))
            del buf[:24]
            continue

        # 3. New protocol (A5 5A ver len ...)
        if len(buf) >= 2 and buf[0] == 0xA5 and buf[1] == 0x5A:
            if len(buf) < 4:
                break
            ver, ln = buf[2], buf[3]
            if ver not in (1, 2) or ln not in (36, 40):
                del buf[:1]
                continue
            if len(buf) < ln:
                break
            f = bytes(buf[:ln])
            if ver == 2 and ln == 36:
                crc_ok = binascii.crc_hqx(f[:32], 0xFFFF) == struct.unpack_from(">H", f, 32)[0]
                if not crc_ok:
                    del buf[:1]
                    continue
                ts, seq = struct.unpack_from(">II", f, 4)
                g = struct.unpack_from(">6h", f, 20)  # gx, gy, gz, ax, ay, az
                out.append(("imu", {
                    "t": ts, "seq": seq, "seq7": f[34], "valid": f[35],
                    "gyro": [v / 1000.0 for v in g[:3]],
                    "acc": [v / 1000.0 for v in g[3:]],
                }))
                del buf[:36]
                continue
            if ver == 1 and ln == 40:
                crc_ok = binascii.crc_hqx(f[:38], 0xFFFF) == struct.unpack_from(">H", f, 38)[0]
                if not crc_ok:
                    del buf[:1]
                    continue
                mode, flags = f[4], f[5]
                tick, seq = struct.unpack_from(">II", f, 6)
                age, = struct.unpack_from(">H", f, 14)
                d12, d13 = struct.unpack_from(">HH", f, 20)
                mv, = struct.unpack_from(">H", f, 24)
                acc = [v / 1000.0 for v in struct.unpack_from(">3h", f, 26)]
                gyr = [v / 1000.0 for v in struct.unpack_from(">3h", f, 32)]
                out.append(("status", {
                    "mode": mode, "mode_name": MODE_NAMES.get(mode, str(mode)),
                    "flags": flags, "tick": tick, "seq": seq, "age": age,
                    "d12": d12, "d13": d13, "mv": mv, "acc": acc, "gyro": gyr,
                }))
                del buf[:40]
                continue

        del buf[:1]
    return out, buf
