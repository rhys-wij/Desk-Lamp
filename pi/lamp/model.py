"""Brightness / colour temperature for the two-channel COB: warm = B(1-t)L, cool = BtL."""


def clip01(x):
    return min(1.0, max(0.0, float(x)))


def mix(cfg, b, t):
    """(warm_mA, cool_mA) for brightness b and colour t, both 0..1"""
    b, t = clip01(b), clip01(t)
    lim = cfg["cobs"][cfg["cob"]]["limit_ma_channel"]
    return b * (1 - t) * lim, b * t * lim


def kelvin(cfg, t):
    """Approximate CCT: linear between the two channels' nominal CCTs (not measured)."""
    k = cfg.get("kelvin", {"t0": 2700, "t1": 6500})
    return round(k["t0"] + clip01(t) * (k["t1"] - k["t0"]))
