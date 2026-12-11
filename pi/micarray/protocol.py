"""Frame format, mirrored from firmware/src/main.c (frame_header_t)."""
import struct
import zlib
from dataclasses import dataclass

MAGIC = b"MICF"
HEADER_FMT = "<4sHHIQIHIIHII"
HEADER_LEN = struct.calcsize(HEADER_FMT)  # 44
assert HEADER_LEN == 44


@dataclass
class FrameHeader:
    magic: bytes
    version: int
    header_len: int
    frame_id: int
    pico_time_us: int
    n_words: int
    clkdiv: int
    sysclk_khz: int
    trigger_offset_words: int
    burst_cycles: int
    mask: int
    crc32: int

    @classmethod
    def parse(cls, raw: bytes) -> "FrameHeader":
        h = cls(*struct.unpack(HEADER_FMT, raw[:HEADER_LEN]))
        if h.magic != MAGIC:
            raise ValueError(f"bad magic {h.magic!r}")
        if h.header_len != HEADER_LEN:
            raise ValueError(f"header_len {h.header_len} != {HEADER_LEN}")
        return h

    def to_dict(self) -> dict:
        d = dict(self.__dict__)
        d["magic"] = self.magic.decode()
        return d


def crc_ok(header: FrameHeader, payload: bytes) -> bool:
    return zlib.crc32(payload) == header.crc32


def read_frame(ser, timeout_s: float = 5.0):
    """Read one frame after a CAP command. Returns (header, raw_bytes) where
    raw_bytes is header + payload exactly as received."""
    import time
    deadline = time.monotonic() + timeout_s
    buf = b""
    while MAGIC not in buf:
        if time.monotonic() > deadline:
            raise TimeoutError(f"no frame magic; got {buf[-200:]!r}")
        buf += ser.read(max(1, ser.in_waiting))
    buf = buf[buf.index(MAGIC):]
    while len(buf) < HEADER_LEN:
        buf += ser.read(HEADER_LEN - len(buf))
    header = FrameHeader.parse(buf)
    total = HEADER_LEN + 4 * header.n_words
    while len(buf) < total:
        if time.monotonic() > deadline:
            raise TimeoutError(f"short frame {len(buf)}/{total}")
        buf += ser.read(total - len(buf))
    return header, buf[:total]
