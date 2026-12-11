"""Pi hardware PWM through sysfs. Needs dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4."""
import glob
import os
import time

PWM0_ADDR = "20c000"  # BCM2711 PWM0 block at 0x7e20c000 (GPIO12/13 in ALT0)


def find_chip(want="auto"):
    if want != "auto":
        return f"/sys/class/pwm/{want}"
    chips = sorted(glob.glob("/sys/class/pwm/pwmchip*"))
    if not chips:
        raise RuntimeError("no /sys/class/pwm/pwmchip*: add dtoverlay=pwm-2chan to config.txt and reboot")
    for c in chips:
        if PWM0_ADDR in os.path.realpath(os.path.join(c, "device")):
            return c
    for c in chips:
        if int(open(os.path.join(c, "npwm")).read()) >= 2:
            return c
    raise RuntimeError(f"no 2-channel PWM chip among {chips}")


def _w(path, v):
    with open(path, "w") as f:
        f.write(str(v))


def _r(path):
    with open(path) as f:
        return f.read().strip()


class Channel:
    def __init__(self, chip, n, freq_hz):
        self.base = os.path.join(chip, f"pwm{n}")
        if not os.path.isdir(self.base):
            _w(os.path.join(chip, "export"), n)
        for _ in range(100):  # udev fixes permissions shortly after export
            if all(os.access(os.path.join(self.base, a), os.W_OK) for a in ("period", "duty_cycle", "enable")):
                break
            time.sleep(0.02)
        else:
            raise PermissionError(f"{self.base} not writable (is the user in group gpio?)")
        self.period = round(1e9 / freq_hz)
        cur = int(_r(self.p("period")))
        if cur != self.period:
            if cur:
                _w(self.p("duty_cycle"), 0)  # duty must stay <= period while changing it
            _w(self.p("period"), self.period)
        _w(self.p("duty_cycle"), 0)
        _w(self.p("enable"), 1)

    def p(self, a):
        return os.path.join(self.base, a)

    def set(self, frac):
        """frac 0..1 of the period"""
        frac = min(1.0, max(0.0, frac))
        _w(self.p("duty_cycle"), round(frac * self.period))

    def get(self):
        return int(_r(self.p("duty_cycle"))) / self.period


def zero_all(chip_want="auto"):
    """Write duty 0 to every exported channel, without the lock or the config. Used by `lamp off`."""
    try:
        chip = find_chip(chip_want)
    except RuntimeError:
        return []
    done = []
    for d in sorted(glob.glob(os.path.join(chip, "pwm[0-9]*"))):
        try:
            _w(os.path.join(d, "duty_cycle"), 0)
            done.append(os.path.basename(d))
        except OSError:
            pass
    return done
