"""THUMAC 串口帧解码与实时统计。"""
import math
import re
import statistics
import struct
from collections import Counter, deque
from dataclasses import dataclass


KINDS = {0x32: "UWB 测量", 0x37: "IMU", 0x38: "组网诊断",
         0x39: "任务计时", 0x3C: "时间戳矩阵"}
DIAG_LENGTHS = (92, 124, 172, 280, 408, 472, 496)
PROFILE_VERSIONS = {208: (1,), 136: (2,), 144: (3, 4)}
LENGTH_TYPES = {544: 0x32, 22: 0x37, **dict.fromkeys(DIAG_LENGTHS, 0x38),
                **dict.fromkeys(PROFILE_VERSIONS, 0x39)}
MATRIX_SLOTS = {20 + 8 * n * (n + 1): n for n in range(1, 33)}
FRAME_LENGTHS = LENGTH_TYPES.keys() | MATRIX_SLOTS.keys()


@dataclass
class Frame:
    kind: int
    raw: bytes
    node: int = 0
    pairs: tuple = ()
    stamps: tuple = ()
    imu: tuple = ()
    words: tuple = ()

    @property
    def seq(self):
        return self.raw[-2]


def decode(raw):
    kind = raw[-4]
    if kind == 0x32:
        node, = struct.unpack_from("<I", raw, 4)
        pairs = []
        for k in range(19):
            _, peer, flags, cm, angle, phase_a, phase_b = struct.unpack_from(
                "<HBB16xHhhh", raw, 8 + k * 28)
            if not peer:
                continue
            valid_angle = bool(flags & 1) if flags & 128 else bool(angle or phase_a or phase_b)
            distance = cm / 100 if cm else None
            azimuth = (angle + 180) % 360 - 180 if valid_angle else None
            pairs.append((peer, distance, azimuth))
        return Frame(kind, raw, node=node, pairs=tuple(pairs))
    if kind == 0x37:
        return Frame(kind, raw, imu=struct.unpack_from("<6h", raw, 6))
    if kind == 0x3C:
        _, role, node, _, n = struct.unpack_from("<d4B", raw, 4)
        if n != MATRIX_SLOTS[len(raw)] or not node or (role == 1 and node > n):
            raise ValueError("matrix header")
        values = struct.unpack_from(f"<{n * n}Q", raw, 16)
        stamps = tuple(values[i * n:(i + 1) * n] for i in range(n))
        return Frame(kind, raw, node=node, stamps=stamps)

    words = struct.unpack_from(f"<{(len(raw) - 8) // 4}I", raw, 4)
    expected = (DIAG_LENGTHS.index(len(raw)) + 1,) if kind == 0x38 else PROFILE_VERSIONS[len(raw)]
    if words[0] not in expected or raw[-3] != 1:
        raise ValueError("version")
    node = words[29] if kind == 0x38 and len(words) > 29 else 0
    return Frame(kind, raw, node=node, words=words)


def snapshot_span(before, after):
    if len(before) < 2 or len(after) < 2 or before[0] != after[0]:
        return None
    seconds = ((after[1] - before[1]) & 0xFFFFFFFF) / 1024
    return seconds if 0 < seconds <= 30 else None


def timing_summary(before, after):
    seconds = snapshot_span(before, after)
    if seconds is None or after[0] not in (2, 3, 4):
        return None
    names = ("UWB 初始化", "组网计算" if after[0] == 4 else "AoA", "IMU", "UWB 上报", "串口命令")
    rows = []
    for index, name in enumerate(names):
        offset = 2 + 6 * index
        calls = (after[offset] - before[offset]) & 0xFFFFFFFF
        cycles = ((after[offset + 2] << 32) + after[offset + 1]
                  - (before[offset + 2] << 32) - before[offset + 1])
        if cycles < 0:
            return None
        if calls:
            rows.append((name, cycles / (64 * calls), calls))
    idle = None
    if after[0] >= 3:
        cycles = (after[33] << 32) + after[32] - (before[33] << 32) - before[32]
        if cycles < 0:
            return None
        idle = 100 * cycles / (64e6 * seconds)
    return seconds, rows, idle


def diagnostic_summary(before, after):
    seconds = snapshot_span(before, after)
    if seconds is None:
        return None
    rows = []
    for index, name in ((5, "TX 尝试"), (9, "TX 成功"), (6, "TX 失败"), (35, "同步门限跳过"),
                        (37, "参考 RX"), (46, "延迟发射警告"), (18, "UART 丢帧")):
        if index < len(after):
            rows.append((name, (after[index] - before[index]) & 0xFFFFFFFF))
    return seconds, rows


class Stream:
    """Incrementally demultiplex text and checksum-verified binary frames."""
    def __init__(self):
        self.buf = bytearray()
        self.text = bytearray()
        self.errors = Counter()

    def _text(self, data, events):
        self.text.extend(data)
        lines = self.text.split(b"\n")
        self.text = lines.pop()[-1024:]
        for line in lines:
            # Connecting mid-stream can leave a partial binary frame before the first reply.
            cleaned = re.split(rb"[^ -~\t]", line.strip(b"\r"))[-1]
            if cleaned:
                events.append(cleaned.decode("ascii"))

    def feed(self, data):
        self.buf.extend(data)
        events = []
        while self.buf:
            start = self.buf.find(b"\xeb\x90")
            if start < 0:
                end = len(self.buf) - self.buf.endswith(b"\xeb")
                self._text(self.buf[:end], events)
                del self.buf[:end]
                break
            if start:
                self._text(self.buf[:start], events)
                del self.buf[:start]
            if len(self.buf) < 4:
                break
            size = int.from_bytes(self.buf[2:4], "little") + 4
            if size not in FRAME_LENGTHS:
                self.errors["长度"] += 1
            elif len(self.buf) < size:
                break
            else:
                raw = bytes(self.buf[:size])
                kind = raw[-4]
                if kind != LENGTH_TYPES.get(size) and not (kind == 0x3C and size in MATRIX_SLOTS):
                    self.errors["类型"] += 1
                elif sum(raw[2:-1]) & 255 != raw[-1]:
                    self.errors["校验"] += 1
                else:
                    try:
                        events.append(decode(raw))
                    except ValueError:
                        self.errors["字段"] += 1
                    else:
                        if not re.fullmatch(rb"[ -~\r\t]*", self.text):
                            self.text.clear()
                        del self.buf[:size]
                        continue
            del self.buf[0]
        return events


class Observation:
    """Use the observing board's UWB frame count as the denominator."""
    def __init__(self):
        self.frames = deque()
        self.node = 0

    def update(self, frame, now):
        if frame.node != self.node:
            self.frames.clear()
            self.node = frame.node
        self.frames.append((now, frame.pairs))
        while self.frames and self.frames[0][0] < now - 60:
            self.frames.popleft()

    def window(self, now, seconds):
        return [pairs for stamp, pairs in self.frames if stamp >= now - seconds]


def measurement_summary(values, circular=False):
    """Return mean, median and sample deviation for one link and measurement."""
    if not values:
        return None, None, None
    if circular:
        radians = [math.radians(value) for value in values]
        x, y = math.fsum(map(math.cos, radians)), math.fsum(map(math.sin, radians))
        if math.hypot(x, y) <= 1e-12 * len(values):
            return None, None, None
        mean = (math.degrees(math.atan2(y, x)) + 180) % 360 - 180
        offsets = [(value - mean + 180) % 360 - 180 for value in values]
        median = (mean + statistics.median(offsets) + 180) % 360 - 180
        deviation = statistics.stdev(offsets) if len(offsets) > 1 else 0.0
        return mean, median, deviation
    return (statistics.mean(values), statistics.median(values),
            statistics.stdev(values) if len(values) > 1 else 0.0)


def summarize(samples, frame_count, circular):
    if not samples:
        return None
    if circular:
        radians = [math.radians(x) for x in samples]
        mean = math.degrees(math.atan2(sum(map(math.sin, radians)), sum(map(math.cos, radians))))
        mean = (mean + 180) % 360 - 180
        residuals = [(value - mean + 180) % 360 - 180 for value in samples]
    else:
        mean, residuals = statistics.median(samples), samples
    return mean, statistics.stdev(residuals) if len(samples) > 1 else 0.0, 100 * len(samples) / frame_count
