#!/usr/bin/env python3
"""Zero-dependency UART TX/RX loopback tester for Jetson Orin Nano (/dev/ttyTHS1, 115200 8N1)."""
import argparse
import os
import select
import struct
import termios
import time


def build_chassis_frame(cmd: int, lin_mm_s: int, ang_mrad_s: int, flags: int = 0) -> bytes:
    """Build 12-byte chassis protocol frame: AA 55 CMD LEN LIN(i16) ANG(i16) FLAGS XOR 0D 0A."""
    body = struct.pack("<BBhhB", cmd, 5, lin_mm_s, ang_mrad_s, flags)
    xor = 0
    for b in body:
        xor ^= b
    return b"\xAA\x55" + body + bytes([xor, 0x0D, 0x0A])


def open_uart(port: str, baud: int = 115200) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    # Raw 8N1, no flow control, no echo
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    baud_map = {
        9600: termios.B9600,
        57600: termios.B57600,
        115200: termios.B115200,
        230400: termios.B230400,
        921600: termios.B921600,
    }
    spd = baud_map.get(baud, termios.B115200)
    attrs[4] = spd
    attrs[5] = spd
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def main():
    p = argparse.ArgumentParser(description="Jetson UART TX/RX loopback test")
    p.add_argument("--port", default="/dev/ttyTHS1")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--count", type=int, default=5, help="Number of frames to send (0=forever)")
    p.add_argument("--interval", type=float, default=0.5)
    args = p.parse_args()

    fd = open_uart(args.port, args.baud)
    print(f"[UART-TEST] Opened {args.port} @ {args.baud} 8N1 (Pin 8 TX <-> Pin 10 RX)")
    ok_cnt = 0
    i = 0
    try:
        while args.count == 0 or i < args.count:
            i += 1
            tx = build_chassis_frame(cmd=0x01, lin_mm_s=100 + i * 10, ang_mrad_s=-50 + i * 5, flags=0x01)
            termios.tcflush(fd, termios.TCIFLUSH)
            os.write(fd, tx)
            # Wait up to 200ms for loopback RX
            rx = b""
            deadline = time.monotonic() + 0.2
            while time.monotonic() < deadline and len(rx) < len(tx):
                r, _, _ = select.select([fd], [], [], max(0.01, deadline - time.monotonic()))
                if r:
                    chunk = os.read(fd, 64)
                    if chunk:
                        rx += chunk
            match = (rx == tx)
            if match:
                ok_cnt += 1
            status = "PASS (TX==RX)" if match else ("NO_RX (Pin8-Pin10未短接?)" if not rx else "MISMATCH")
            print(f"[{i}] TX={tx.hex(' ').upper()}  |  RX={rx.hex(' ').upper() if rx else '--'}  =>  {status}")
            time.sleep(args.interval)
    finally:
        os.close(fd)
    print(f"[UART-TEST] Summary: {ok_cnt}/{i} frames matched.")


if __name__ == "__main__":
    main()
