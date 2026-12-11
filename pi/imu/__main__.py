"""imu CLI.  Run from ~/desklamp/pi:

  python3 -m imu scan
  python3 -m imu read [--name lower]
  python3 -m imu still --name lower
  python3 -m imu faces --name lower
  python3 -m imu mount --name lower --angle -38 --hinge 0,0,-1 --sign 1
  python3 -m imu angles
  python3 -m imu log --secs 30
"""
import argparse
import csv
import math
import os
import statistics as st
import sys
import time

from . import MPU, ROOT, WHO_AM_I, bus, hinge_phase, load_cfg, mount_angle, save_cfg, scan, tilt


def open_all(cfg, names):
    out = {}
    for n in names:
        try:
            out[n] = MPU(cfg, n)
        except OSError as e:
            print(f"{n}: bus {cfg['imus'][n]['bus']} addr 0x{cfg['imus'][n]['addr']:02x} not answering ({e})", file=sys.stderr)
    return out


def main():
    p = argparse.ArgumentParser(prog="imu")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("scan")
    s = sub.add_parser("read")
    s.add_argument("--name")
    s.add_argument("--hz", type=float, default=5)
    s = sub.add_parser("still")
    s.add_argument("--name", required=True)
    s.add_argument("--secs", type=float, default=5)
    s = sub.add_parser("faces")
    s.add_argument("--name", required=True)
    s = sub.add_parser("mount")
    s.add_argument("--name", required=True)
    s.add_argument("--angle", type=float, required=True, help="true angle of the part now (deg)")
    s.add_argument("--hinge", required=True, help="board-frame axis the part rotates about, e.g. 0,0,-1")
    s.add_argument("--sign", type=int, choices=(-1, 1), default=1)
    s.add_argument("--secs", type=float, default=3)
    s.add_argument("--note", default="")
    s = sub.add_parser("angles")
    s.add_argument("--hz", type=float, default=2)
    s = sub.add_parser("log")
    s.add_argument("--secs", type=float, default=30)
    s.add_argument("--hz", type=float, default=50)
    a = p.parse_args()
    cfg = load_cfg()

    if a.cmd == "scan":
        for n in sorted({c["bus"] for c in cfg["imus"].values()}):
            try:
                found = scan(n)
            except OSError as e:
                print(f"I2C{n}: cannot open ({e})")
                continue
            desc = []
            for ad in found:
                try:
                    w = bus(n).read_byte_data(ad, WHO_AM_I)
                    desc.append(f"0x{ad:02x} (WHO_AM_I 0x{w:02x})")
                except OSError:
                    desc.append(f"0x{ad:02x}")
            print(f"I2C{n}: {', '.join(desc) or 'nothing'}")
        for name, c in cfg["imus"].items():
            print(f"  expected {name:5s} on I2C{c['bus']} at 0x{c['addr']:02x}")
        return

    if a.cmd == "read":
        names = [a.name] if a.name else list(cfg["imus"])
        imus = open_all(cfg, names)
        if not imus:
            sys.exit("no IMU answering")
        print("Ctrl-C to stop.  acc g (x y z) |a|   pitch roll deg   gyro dps (x y z)   temp")
        try:
            while True:
                for n, m in imus.items():
                    acc, gyr, t = m.read()
                    pt, rl = tilt(acc)
                    print(f"{n:5s} {acc[0]:+.3f} {acc[1]:+.3f} {acc[2]:+.3f} {math.sqrt(sum(x*x for x in acc)):.3f}"
                          f"   {pt:+7.2f} {rl:+7.2f}   {gyr[0]:+7.2f} {gyr[1]:+7.2f} {gyr[2]:+7.2f}   {t:5.1f}C")
                if len(imus) > 1:
                    print()
                time.sleep(1 / a.hz)
        except KeyboardInterrupt:
            return

    if a.cmd == "still":
        m = MPU(cfg, a.name)
        print(f"{a.name}: hold still for {a.secs} s ...")
        A, G = [], []
        t_end = time.time() + a.secs
        while time.time() < t_end:
            acc, gyr, _ = m.read(corrected=False)
            A.append(acc)
            G.append(gyr)
            time.sleep(0.01)
        bias = [st.mean(g[i] for g in G) for i in range(3)]
        gnoise = [st.pstdev(g[i] for g in G) for i in range(3)]
        amean = [st.mean(x[i] for x in A) for i in range(3)]
        anoise = [st.pstdev(x[i] for x in A) for i in range(3)]
        pt, rl = tilt(amean)
        pn = st.pstdev(tilt(x)[0] for x in A)
        cal = dict(gyro_bias_dps=[round(x, 4) for x in bias], gyro_noise_dps=[round(x, 4) for x in gnoise],
                   accel_mean_g=[round(x, 5) for x in amean], accel_noise_g=[round(x, 5) for x in anoise],
                   pitch_deg=round(pt, 3), roll_deg=round(rl, 3), pitch_noise_deg=round(pn, 4), n=len(G),
                   who_am_i=f"0x{m.who:02x}", date=time.strftime("%Y-%m-%d %H:%M"))
        cfg["imus"][a.name]["cal"] = cal
        save_cfg(cfg)
        path = os.path.join(ROOT, "docs", "tests", "imu_still.csv")
        new = not os.path.exists(path)
        with open(path, "a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["date", "imu", "n", "gx_bias", "gy_bias", "gz_bias", "gx_sd", "gy_sd", "gz_sd",
                            "ax", "ay", "az", "|a|", "pitch", "roll", "pitch_sd"])
            w.writerow([cal["date"], a.name, len(G), *cal["gyro_bias_dps"], *cal["gyro_noise_dps"], *cal["accel_mean_g"],
                        round(math.sqrt(sum(x * x for x in amean)), 5), cal["pitch_deg"], cal["roll_deg"], cal["pitch_noise_deg"]])
        print(f"gyro bias  {bias[0]:+.3f} {bias[1]:+.3f} {bias[2]:+.3f} dps  (noise sd {gnoise[0]:.3f} {gnoise[1]:.3f} {gnoise[2]:.3f})")
        print(f"accel mean {amean[0]:+.4f} {amean[1]:+.4f} {amean[2]:+.4f} g  |a| {math.sqrt(sum(x*x for x in amean)):.4f}"
              f"  -> pitch {pt:+.2f} roll {rl:+.2f} deg (pitch sd {pn:.3f})")
        print(f"saved to hardware/imu.json and docs/tests/imu_still.csv ({len(G)} samples)")
        return

    if a.cmd == "faces":
        m = MPU(cfg, a.name)
        print(f"{a.name} (WHO_AM_I 0x{m.who:02x}): rest the board on each face, still, then press Enter")
        up, dn = [0.0] * 3, [0.0] * 3
        for i, ax in enumerate("xyz"):
            for sign, store in ((+1, up), (-1, dn)):
                input(f"  {'+' if sign > 0 else '-'}{ax} axis pointing UP (see the silkscreen arrows), Enter: ")
                vals = []
                for _ in range(100):
                    vals.append(m.read(corrected=False)[0][i])
                    time.sleep(0.01)
                store[i] = st.mean(vals)
                print(f"     {ax} = {store[i]:+.4f} g")
        off = [(u + d) / 2 for u, d in zip(up, dn)]
        k = [(u - d) / 2 for u, d in zip(up, dn)]
        if any(x <= 0.3 for x in k):
            sys.exit(f"scale {k} looks wrong (an axis was not up/down as asked); nothing saved")
        cal = cfg["imus"][a.name].get("cal") or {}
        cal.update(accel_offset_g=[round(x, 5) for x in off], accel_scale=[round(x, 5) for x in k],
                   faces_date=time.strftime("%Y-%m-%d %H:%M"), who_am_i=f"0x{m.who:02x}")
        cfg["imus"][a.name]["cal"] = cal
        save_cfg(cfg)
        path = os.path.join(ROOT, "docs", "tests", "imu_faces.csv")
        new = not os.path.exists(path)
        with open(path, "a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["date", "imu", "who_am_i", "x_up", "x_down", "y_up", "y_down", "z_up", "z_down",
                            "off_x", "off_y", "off_z", "scale_x", "scale_y", "scale_z"])
            w.writerow([cal["faces_date"], a.name, cal["who_am_i"], *[round(v, 5) for p_ in zip(up, dn) for v in p_],
                        *cal["accel_offset_g"], *cal["accel_scale"]])
        print(f"offset {off[0]:+.4f} {off[1]:+.4f} {off[2]:+.4f} g, scale {k[0]:.4f} {k[1]:.4f} {k[2]:.4f}; saved. "
              f"Check: `imu read --name {a.name}` should now show |a| = 1.000 in any orientation")
        return

    if a.cmd == "mount":
        m = MPU(cfg, a.name)
        hinge = [float(x) for x in a.hinge.split(",")]
        A, t_end = [], time.time() + a.secs
        while time.time() < t_end:
            A.append(m.read()[0])
            time.sleep(0.02)
        acc = [st.mean(x[i] for x in A) for i in range(3)]
        sd = st.pstdev(hinge_phase(x, hinge) for x in A)
        ph = hinge_phase(acc, hinge)
        mount = dict(hinge=hinge, sign=a.sign, offset_deg=round(a.angle - a.sign * ph, 3), ref_angle_deg=a.angle,
                     ref_accel_g=[round(x, 4) for x in acc], phase_sd_deg=round(sd, 3), n=len(A),
                     date=time.strftime("%Y-%m-%d %H:%M"), note=a.note)
        cfg["imus"][a.name]["mount"] = mount
        save_cfg(cfg)
        print(f"{a.name}: phase {ph:+.2f} deg (sd {sd:.3f}) -> offset {mount['offset_deg']:+.2f}; "
              f"now reads {mount_angle(acc, mount):+.2f} (target {a.angle:+.2f}). Saved as 'mount'.")
        return

    if a.cmd == "angles":
        imus = {n: m for n, m in open_all(cfg, list(cfg["imus"])).items() if cfg["imus"][n].get("mount")}
        if not imus:
            sys.exit("no IMU has a 'mount' calibration yet (python3 -m imu mount ...)")
        try:
            while True:
                print("   ".join(f"{n} {mount_angle(m.read()[0], cfg['imus'][n]['mount']):+7.2f}" for n, m in imus.items()))
                time.sleep(1 / a.hz)
        except KeyboardInterrupt:
            return

    if a.cmd == "log":
        imus = open_all(cfg, list(cfg["imus"]))
        path = os.path.join(ROOT, "sessions", time.strftime("imu_%Y-%m-%d_%H%M%S.csv"))
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["pi_time_ns", "imu", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps", "temp_c", "pitch", "roll"])
            t_end, n = time.time() + a.secs, 0
            try:
                while time.time() < t_end:
                    for name, m in imus.items():
                        acc, gyr, t = m.read()
                        w.writerow([time.time_ns(), name, *[round(x, 5) for x in acc], *[round(x, 4) for x in gyr],
                                    round(t, 2), *[round(x, 3) for x in tilt(acc)]])
                    n += 1
                    time.sleep(1 / a.hz)
            except KeyboardInterrupt:
                pass
        print(f"{n} rows per IMU -> {path}")


if __name__ == "__main__":
    main()
