"""LD06 单向串口采集与离线回放。"""
import argparse
import csv
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import select
import termios
from time import monotonic

from ld06_parser import Parser, Revolutions

ROOT = Path(__file__).resolve().parent.parent
PORT = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


class SerialInput:
    def __init__(self, port):
        self.port = port
        self.fd = None

    def __enter__(self):
        self.fd = os.open(self.port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.original = termios.tcgetattr(self.fd)
            attrs = self.original.copy()
            attrs[0] = attrs[1] = attrs[3] = 0
            attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.PARODD |
                        termios.CSTOPB | termios.CRTSCTS | termios.HUPCL))
            attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
            attrs[4] = attrs[5] = termios.B230400
            attrs[6] = attrs[6].copy()
            attrs[6][termios.VMIN] = 1
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            return self
        except BaseException:
            os.close(self.fd)
            raise

    def read(self, timeout=0.05):
        if not select.select([self.fd], [], [], timeout)[0]:
            return b""
        try:
            data = os.read(self.fd, 4096)
        except BlockingIOError:
            return b""
        if not data:
            raise OSError("串口已断开或返回 EOF")
        return data

    def __exit__(self, *_):
        try:
            termios.tcsetattr(self.fd, termios.TCSANOW, self.original)
        except (termios.error, OSError):
            pass
        finally:
            os.close(self.fd)


def new_path(name):
    path = ROOT / "data" / name
    if not path.exists():
        return path
    return path.with_name(f"{path.stem}_{datetime.now():%Y%m%d_%H%M%S_%f}{path.suffix}")


def save_scan(path, scan):
    with path.open("x", newline="", encoding="utf-8") as out:
        writer = csv.writer(out)
        writer.writerow(("angle_deg_clockwise", "distance_mm", "confidence", "valid"))
        for point in scan.points:
            writer.writerow((f"{point.angle_deg:.5f}", point.distance_mm,
                             point.confidence, int(point.valid)))


class Capture:
    def __init__(self):
        self.parser = Parser()
        self.revolutions = Revolutions()
        self.bytes = self.scans = self.points = self.valid = 0
        self.speed_sum = self.speed_count = 0
        self.latest = None

    def feed(self, data):
        self.bytes += len(data)
        for packet in self.parser.feed(data):
            self.points += len(packet.points)
            self.valid += sum(point.valid for point in packet.points)
            if packet.speed_dps:
                self.speed_count += 1
                self.speed_sum += packet.speed_dps
            for scan in self.revolutions.feed(packet):
                self.latest = scan
                self.scans += 1
        return self.latest

    def summary(self, elapsed):
        p = self.parser
        valid_distances = [point.distance_mm for point in self.latest.points if point.valid] if self.latest else []
        return {
            "seconds": round(elapsed, 3), "bytes": self.bytes, "crc_ok": p.packets,
            "crc_errors": p.crc_errors, "invalid_fields": p.field_errors,
            "discarded_bytes": p.discarded_bytes, "partial_tail_bytes": len(p.buffer),
            "angular_gaps": p.angular_gaps, "estimated_missing_packets": p.estimated_missing_packets,
            "completed_scans": self.scans, "rejected_revolutions": self.revolutions.incomplete,
            "points": self.points, "valid_points": self.valid,
            "mean_scan_hz_from_speed": round(self.speed_sum / (360 * self.speed_count), 3) if self.speed_count else None,
            "latest_scan_points": len(self.latest.points) if self.latest else None,
            "latest_scan_max_gap_deg": round(self.latest.max_gap_deg, 3) if self.latest else None,
            "latest_valid_range_mm": [min(valid_distances), max(valid_distances)] if valid_distances else None,
            "latest_device_timestamp_ms": p.previous.timestamp_ms if p.previous else None,
        }


def main():
    parser = argparse.ArgumentParser(description="LD06 串口通信测试")
    parser.add_argument("--port", default=PORT)
    parser.add_argument("--seconds", type=float, default=12)
    parser.add_argument("--replay", type=Path, help="离线解析原始数据")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds 必须大于零")
    capture = Capture()
    try:
        if args.replay:
            start = monotonic()
            with args.replay.open("rb") as source:
                for chunk in iter(lambda: source.read(4096), b""):
                    capture.feed(chunk)
        else:
            with SerialInput(args.port) as source:
                start = monotonic()
                raw = new_path("raw_data.bin")
                with raw.open("xb") as output:
                    while monotonic() - start < args.seconds:
                        data = source.read()
                        if data:
                            output.write(data)
                            capture.feed(data)
                print(f"原始数据 {raw}")
        print(json.dumps(capture.summary(monotonic() - start), ensure_ascii=False, indent=2))
        if not capture.latest:
            parser.exit(1, "未收到完整的 360° 扫描。\n")
        path = new_path("scan_data.csv")
        save_scan(path, capture.latest)
        print(f"整圈 CSV {path}")
    except OSError as error:
        parser.exit(1, f"串口或文件操作失败：{error}\n")


if __name__ == "__main__":
    main()
