"""乐动 LD06 开发手册 V2.3，第 3 章。"""
from dataclasses import dataclass
from statistics import median
from struct import Struct
from time import monotonic

HEADER = b"\x54\x2c"
PACKET = Struct("<BBHH" + "HB" * 12 + "HHB")
POINTS = 12
RANGE_MIN_M, RANGE_MAX_M = 0.02, 12.0


def make_crc_table():
    table = []
    for value in range(256):
        for _ in range(8):
            value = ((value << 1) ^ (0x4D if value & 0x80 else 0)) & 0xFF
        table.append(value)
    return bytes(table)


CRC_TABLE = make_crc_table()


def crc8(data):
    crc = 0
    for value in data:
        crc = CRC_TABLE[crc ^ value]
    return crc


@dataclass(frozen=True)
class Point:
    angle_deg: float
    distance_mm: int
    confidence: int

    @property
    def valid(self):
        return RANGE_MIN_M * 1000 <= self.distance_mm <= RANGE_MAX_M * 1000


@dataclass(frozen=True)
class Packet:
    speed_dps: int
    timestamp_ms: int
    points: tuple
    step_deg: float


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.packets = self.crc_errors = self.field_errors = self.discarded_bytes = 0
        self.angular_gaps = self.estimated_missing_packets = 0
        self.previous = None

    def feed(self, data):
        self.buffer.extend(data)
        packets = []
        while self.buffer:
            offset = self.buffer.find(HEADER)
            if offset < 0:
                keep = int(self.buffer[-1] == HEADER[0])
                self.discarded_bytes += len(self.buffer) - keep
                del self.buffer[:len(self.buffer) - keep]
                break
            if offset:
                self.discarded_bytes += offset
                del self.buffer[:offset]
            if len(self.buffer) < PACKET.size:
                break
            wire = self.buffer[:PACKET.size]
            if crc8(wire[:-1]) != wire[-1]:
                self.crc_errors += 1
                self.discarded_bytes += 1
                del self.buffer[:1]
                continue
            _, _, speed, start, *body = PACKET.unpack(wire)
            end, stamp, _ = body[-3:]
            del self.buffer[:PACKET.size]
            if start >= 36000 or end >= 36000 or stamp > 30000:
                self.field_errors += 1
                continue
            step = ((end - start) % 36000) / (100 * (POINTS - 1))
            points = tuple(Point((start / 100 + i * step) % 360,
                                 body[i * 2], body[i * 2 + 1]) for i in range(POINTS))
            packet = Packet(speed, stamp, points, step)
            if self.previous and step > 0 and self.previous.step_deg > 0:
                delta = (points[0].angle_deg - self.previous.points[-1].angle_deg) % 360
                expected = (step + self.previous.step_deg) / 2
                if expected * 3 < delta < 180:
                    self.angular_gaps += 1
                    self.estimated_missing_packets += max(0, round((delta / expected - 1) / POINTS))
            self.previous = packet
            self.packets += 1
            packets.append(packet)
        return packets


@dataclass(frozen=True)
class Scan:
    points: tuple
    speed_dps: float
    period_s: float
    first_receipt: float
    max_gap_deg: float


class Revolutions:
    def __init__(self):
        self.points = []
        self.speeds = []
        self.last_angle = None
        self.first_receipt = None
        self.max_gap = 0.0
        self.incomplete = 0

    def feed(self, packet, received=None):
        received = monotonic() if received is None else received
        if packet.speed_dps <= 0 or packet.step_deg <= 0:
            return []
        scans = []
        for point in packet.points:
            angle = point.angle_deg
            if self.last_angle is not None:
                gap = (angle - self.last_angle) % 360
                self.max_gap = max(self.max_gap, gap)
                if self.last_angle - angle > 180:
                    if self.first_receipt is not None and self.speeds:
                        if len(self.points) >= 100 and self.max_gap <= 20:
                            speed = median(self.speeds)
                            scans.append(Scan(tuple(self.points), speed, 360 / speed,
                                              self.first_receipt, self.max_gap))
                        else:
                            self.incomplete += 1
                    self.points.clear()
                    self.speeds.clear()
                    self.first_receipt = received
                    self.max_gap = gap
            self.last_angle = angle
            if self.first_receipt is not None:
                self.points.append(point)
        if self.points:
            self.speeds.append(packet.speed_dps)
        return scans
