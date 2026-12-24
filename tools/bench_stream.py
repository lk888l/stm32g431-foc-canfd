"""Read alternating halves of the Bench trace RAM without stopping the drive."""
import math
import struct
import time


class SweepStream:
    """Every sweep bin must be read before the next publication."""

    def __init__(self, bench):
        if "roller_stream_generation" not in bench.symbols:
            raise RuntimeError("Stream support requires a matching updated Bench ELF")
        self.bench = bench
        self.count = 0
        self.size = 125
        self.generation = bench.arm_capture(9)

    def read(self, name):
        return self.bench.read(self.bench.symbols["roller_" + name], 1)[0]

    def fetch(self, count, refresh=None):
        """Return a complete angular bin only after two identical reads."""
        size = self.size * 12
        address = self.bench.symbols["roller_trace_data"] + ((count // self.size - 1) % 2) * size
        data = self.bench.stable_bytes(address, size, refresh)
        if self.read("trace_count") != count:
            return None
        if (self.read("stream_generation") != self.generation or
                self.read("trace_request") != self.generation):
            raise RuntimeError("Bench stream was replaced")
        return data

    def next_block(self, refresh):
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            refresh()
            if self.read("stream_generation") != self.generation:
                time.sleep(.005)
                continue
            count = self.read("trace_count")
            if count == self.count:
                time.sleep(.02)
                continue
            if count != self.count + self.size:
                raise RuntimeError(f"Missing or corrupt stream block at {self.count} → {count}")
            data = self.fetch(count, refresh)
            if not data:
                continue
            rows = list(struct.iter_unpack("<ffHH", data))
            if any(point != i + self.count or raw >= 16384 or not math.isfinite(d + q)
                   for i, (d, q, raw, point) in enumerate(rows)):
                raise RuntimeError("Invalid grid sample")
            self.count = count
            return rows
        raise TimeoutError("No complete Bench stream block")


def speed_capture(bench, refresh):
    generation = bench.arm_capture(10)
    data = bench.frozen_capture(generation, 256, 256 * 12, refresh)
    word, = bench.frozen_words(bench.symbols["roller_stream_position"], 1)
    pos, = struct.unpack("<f", struct.pack("<I", word))
    _, end = bench.capture_ticks(generation, 255, 20)
    return decode_speed(data, pos, end)


def monitor(bench, target):
    """Start a signed threshold in encoder counts, or freeze with zero."""
    count = math.ceil(.1 * abs(target) * 16384 * .010)
    value = (-count if target < 0 else count) & 0xffffffff
    request = bench.symbols["roller_speed_request"]
    ack = bench.symbols["roller_speed_ack"]
    bench.write(request, [value])
    deadline = time.monotonic()+.2
    while time.monotonic() < deadline:
        if bench.read(ack, 1)[0] == value and bench.frozen_words(request, 1) == [value]:
            return
    raise TimeoutError("Continuous speed monitor did not acknowledge")


def monitor_result(bench, min_ms):
    words = bench.frozen_words(bench.symbols["roller_speed_summary"], 10)
    n, slow, longest, invalid, low, high, total, squares = struct.unpack("<4I2iqQ", struct.pack("<10I", *words))
    if (invalid or not 0 < min_ms <= n <= 360000 or not longest <= slow <= n or
            not -512 < low <= total/n <= high < 512 or not total**2 <= n*squares or
            squares > n*max(low**2, high**2)):
        raise RuntimeError(f"Invalid or incomplete continuous speed record: {words}")
    scale = 6000 / 16384
    return dict(windows=n, slow_windows=slow, longest_ms=longest, min_directed_rpm=low*scale,
                max_directed_rpm=high*scale, mean_directed_rpm=total*scale/n,
                raw_sd_10ms_rpm=math.sqrt(n*squares-total**2)*scale/n)


def decode_speed(data, last_position, last_tick):
    # Absolute position anchors the last sample. The raw SSI coordinate drives
    # all spatial calculations. Restore sub-count correction separately.
    if not math.isfinite(last_position):
        raise ValueError("Invalid position")
    rows = []
    for velocity, raw, d, q, target in struct.iter_unpack("<fH3h", data):
        if raw >= 16384 or not math.isfinite(velocity):
            raise ValueError("Missing SSI sample or nonfinite velocity")
        rows.append(dict(velocity=velocity, encoder=raw, id=d / 10000, iq=q / 10000, iq_target=target / 10000))
    for i, row in enumerate(reversed(rows)):
        row["samples"] = (last_tick - 20*i) & 0xffffffff
        row["position"] = round(last_position - row["encoder"]/16384) + row["encoder"]/16384
    return rows
