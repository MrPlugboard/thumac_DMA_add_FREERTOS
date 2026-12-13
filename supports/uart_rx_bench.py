"""Generate and measure EB 90 sensor-like frames on a THUMAC running AT+RXTEST."""
import argparse
import json
import math
import re
import struct
import time

import serial


def make_frame(size, sequence, pattern):
    body = (struct.pack("<I", sequence) + pattern[:size - 12]
            + bytes((0x3D, 1, sequence & 0xFF)))
    checked = struct.pack("<H", size - 4) + body
    return b"\xeb\x90" + checked + bytes((sum(checked) & 0xFF,))


def command(port, line, expected):
    port.reset_input_buffer()
    port.write(line.encode("ascii") + b"\r\n")
    deadline = time.perf_counter() + 3
    reply = bytearray()
    while time.perf_counter() < deadline:
        reply.extend(port.read(port.in_waiting or 1))
        match = re.search(expected, reply)
        if match:
            return match.group(0).decode("ascii")
    raise RuntimeError(f"{line}: expected reply {expected!r}")


def benchmark(port, size, hz, seconds, baud):
    line_bytes_per_sec = baud / 10
    if not 12 <= size <= 2048 or not 0 <= hz <= line_bytes_per_sec / size:
        raise ValueError(f"invalid frame size or rate: {size}:{hz}")
    at_capacity = hz == 0
    requested_rate = line_bytes_per_sec / size if at_capacity else hz
    count = max(1, round(seconds * requested_rate))
    pattern = bytes((i * 73 + 19) & 0xFF for i in range(size - 12))
    frames = b"".join(make_frame(size, seq, pattern) for seq in range(count))
    command(port, "AT+RXTEST=ON", rb"CMD PASS!\r\n")
    try:
        batch = max(1, math.ceil(0.012 * requested_rate))
        started = time.perf_counter()
        for first in range(0, count, batch):
            if not at_capacity:
                pause = started + first / requested_rate - time.perf_counter()
                if pause > 0:
                    time.sleep(pause)
            port.write(frames[first * size:min(first + batch, count) * size])
            if port.in_waiting:
                port.read(port.in_waiting)
        port.flush()
        elapsed = time.perf_counter() - started
        time.sleep(0.22)
        reply = command(port, "AT+RXTEST?", rb"\+RXTEST:[ -~]+\r\n")
        stats = {key: int(value) for key, value in re.findall(r"(\w+)=(\d+)", reply)}
    finally:
        command(port, "AT+RXTEST=OFF", rb"CMD PASS!\r\n")
    errors = ("CRC", "LENGTH", "PARTIAL", "SEQ", "TAIL", "DROPPED")
    passed = (stats["BYTES"] == len(frames) and stats["FRAMES"] == count
              and not any(stats.get(key, 0) for key in errors))
    return {"frame_bytes": size, "requested_fps": round(requested_rate, 1),
            "actual_fps": round(count / elapsed, 1),
            "wire_bytes_per_s": round(len(frames) / elapsed),
            "payload_bytes_per_s": round((size - 12) * count / elapsed),
            "sent": count, "ok": passed, **stats}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--baud", type=int, default=460800)
    parser.add_argument("--seconds", type=float, default=5)
    parser.add_argument("--case", action="append", required=True,
                        metavar="FRAME_BYTES:HZ", help="use HZ=0 to saturate the line")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    with serial.Serial(args.port, args.baud, timeout=0.05, write_timeout=5) as port:
        command(port, "AT+RXTEST?", rb"\+RXTEST:[ -~]+\r\n")
        passed = True
        for test in args.case:
            size, hz = test.split(":")
            result = benchmark(port, int(size), float(hz), args.seconds, args.baud)
            print(json.dumps(result, ensure_ascii=False), flush=True)
            passed &= result["ok"]
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
