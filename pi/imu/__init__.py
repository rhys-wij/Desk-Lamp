"""MPU-6050 IMUs on the Pi's I2C buses (smbus2, no other dependencies)."""
import json
import math
import os
import time

from smbus2 import SMBus

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CFG = os.path.join(ROOT, "hardware", "imu.json")

PWR_MGMT_1, SMPLRT_DIV, CONFIG, GYRO_CONFIG, ACCEL_CONFIG, ACCEL_XOUT_H, WHO_AM_I = 0x6B, 0x19, 0x1A, 0x1B, 0x1C, 0x3B, 0x75


def load_cfg():
    with open(CFG) as f:
        return json.load(f)


def save_cfg(cfg):
    tmp = CFG + ".tmp"
    with open(tmp, "w") as f:
        json.dump(cfg, f, indent=2)
        f.write("\n")
    os.replace(tmp, CFG)


_buses = {}


def bus(n):
    if n not in _buses:
        _buses[n] = SMBus(n)
    return _buses[n]


def scan(n):
    """addresses that ACK on bus n (quick read probe, 0x08-0x77)"""
    found = []
    b = bus(n)
    for a in range(0x08, 0x78):
        try:
            b.read_byte(a)
            found.append(a)
        except OSError:
            pass
    return found


def s16(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v & 0x8000 else v


class MPU:
    def __init__(self, cfg, name):
        c = cfg["imus"][name]
        self.cfg, self.name, self.c = cfg, name, c
        self.b, self.addr = bus(c["bus"]), c["addr"]
        self.who = self.b.read_byte_data(self.addr, WHO_AM_I)  # 0x68 genuine; clones often 0x70/0x72/0x98
        self.b.write_byte_data(self.addr, PWR_MGMT_1, 0x01)  # wake, PLL on gyro X
        time.sleep(0.05)
        self.b.write_byte_data(self.addr, CONFIG, cfg["dlpf"])  # DLPF 3: ~44 Hz, 1 kHz internal
        self.b.write_byte_data(self.addr, SMPLRT_DIV, int(1000 / cfg["rate_hz"]) - 1)
        self.b.write_byte_data(self.addr, GYRO_CONFIG, 0x00)  # +-250 dps
        self.b.write_byte_data(self.addr, ACCEL_CONFIG, 0x00)  # +-2 g
        time.sleep(0.05)
        self.cal = c.get("cal") or {}

    def raw(self):
        d = self.b.read_i2c_block_data(self.addr, ACCEL_XOUT_H, 14)
        v = [s16(d[i], d[i + 1]) for i in range(0, 14, 2)]
        return v[0:3], v[3], v[4:7]

    def read(self, corrected=True):
        """accel (g), gyro (deg/s), temp (C); gyro bias removed if calibrated"""
        a, t, g = self.raw()
        acc = [x / self.cfg["accel_lsb_per_g"] for x in a]
        gyr = [x / self.cfg["gyro_lsb_per_dps"] for x in g]
        if corrected and self.cal.get("accel_offset_g"):
            acc = [(x - o) / k for x, o, k in zip(acc, self.cal["accel_offset_g"], self.cal["accel_scale"])]
        if corrected and self.cal.get("gyro_bias_dps"):
            gyr = [x - b for x, b in zip(gyr, self.cal["gyro_bias_dps"])]
        # MPU-6050 (WHO_AM_I 0x68) vs MPU-6500-family clones (0x70-0x75) use different temperature scales
        temp = t / 340.0 + 36.53 if self.who == 0x68 else t / 333.87 + 21.0
        return acc, gyr, temp


def tilt(acc):
    """pitch, roll (deg) from gravity: pitch = rotation about Y (x axis up = +), roll = about X"""
    ax, ay, az = acc
    return (math.degrees(math.atan2(-ax, math.hypot(ay, az))),
            math.degrees(math.atan2(ay, az)))


def _hinge_basis(n):
    """unit hinge n plus an in-plane basis u (board x projected off n, or y if x is ~along n), v = n x u"""
    m = math.sqrt(sum(x * x for x in n))
    n = [x / m for x in n]
    for e in ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]):
        d = sum(a * b for a, b in zip(e, n))
        u = [a - d * b for a, b in zip(e, n)]
        mu = math.sqrt(sum(x * x for x in u))
        if mu > 0.5:
            u = [x / mu for x in u]
            break
    v = [n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2], n[0] * u[1] - n[1] * u[0]]
    return n, u, v


def hinge_phase(acc, hinge):
    """angle (deg) of gravity about the hinge axis in board coordinates; the out-of-plane part is ignored"""
    n, u, v = _hinge_basis(hinge)
    return math.degrees(math.atan2(sum(a * b for a, b in zip(acc, v)), sum(a * b for a, b in zip(acc, u))))


def mount_angle(acc, mount):
    """calibrated angle of the part the IMU is fixed to: sign * phase + offset, wrapped to (-180, 180]"""
    a = mount["sign"] * hinge_phase(acc, mount["hinge"]) + mount["offset_deg"]
    return (a + 180.0) % 360.0 - 180.0 if a != 180.0 else a


def axis_from_vertical(acc, axis):
    """angle (deg) between the board's +axis ('x', 'y' or 'z') and straight up"""
    i = "xyz".index(axis)
    n = math.sqrt(sum(x * x for x in acc)) or 1.0
    return math.degrees(math.acos(max(-1.0, min(1.0, acc[i] / n))))
