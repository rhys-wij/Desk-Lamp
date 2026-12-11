"""A13: MQTT command latency and data rate from the Mac log (mac/data/iot.db); exports data/examples/iot_log.csv.

    .venv/bin/python analysis/appendix_mqtt.py -> appendix/figures/A13_mqtt.png
"""
import csv
import os
import sqlite3

import numpy as np

from figstyle import BLUE, GREYS, ROOT, W2, plt, save, style

DB = os.path.join(ROOT, "mac", "data", "iot.db")
EXPORT = os.path.join(ROOT, "data", "examples", "iot_log.csv")
RAW_PER_PING = 384e3  # bytes: one raw 20-mic frame
# replies timed by hand during the first live test
LIVE_TEST_MS = {"light": [182, 32], "aim": [35, 28], "mode": [106]}


def main():
    style()
    con = sqlite3.connect("file:" + DB + "?mode=ro", uri=True)
    q = con.execute

    lat = {}
    for cmd, t_rx, t_sent in q("select cmd, t_rx, t_sent from reply where t_sent is not null"):
        lat.setdefault(cmd, []).append((t_rx - t_sent) * 1000)
    t0, t1, n_msg = q("select min(t_rx), max(t_rx), count(*) from messages").fetchone()
    hours = (t1 - t0) / 3600
    print(f"messages {n_msg}, {hours:.2f} h ({t0:.0f}..{t1:.0f})")
    print("reply latency from db (ms):", {k: [round(x) for x in v] for k, v in lat.items()})

    topics = [t for (t,) in q("select topic from messages group by topic order by sum(length(payload)) desc")]
    hb = {t: np.zeros(int(np.ceil(hours))) for t in topics}
    for t, h, b in q("select topic, cast((t_rx-?)/3600 as int), sum(length(payload)+length(topic)) "
                     "from messages group by 1, 2", (t0,)):
        hb[t][min(h, len(hb[t]) - 1)] += b
    total_h = sum(hb.values())
    total = total_h.sum()
    n_det = q("select count(*) from messages where topic like '%/detection'").fetchone()[0]
    ping_hz = n_det / (hours * 3600)
    # the busy hours, when the tracker was publishing a detection per ping
    det_h = hb[[t for t in topics if t.endswith("/detection")][0]]
    busy = det_h > 0.5 * det_h.max()
    busy_mb = np.median(total_h[busy]) / 1e6
    busy_rate = np.median([c for (c,) in q(
        "select count(*) from messages where topic like '%/detection' group by cast((t_rx-?)/3600 as int)", (t0,))
        ][: busy.sum()]) / 3600
    raw_gb = RAW_PER_PING * busy_rate * 3600 / 1e9
    print(f"published {total / 1e6:.2f} MB total = {total / 1e6 / hours:.2f} MB/h mean; "
          f"busy hours ({busy.sum()}) median {busy_mb:.2f} MB/h")
    print(f"detections {n_det} -> mean {ping_hz:.2f} Hz, busy-hour {busy_rate:.2f} Hz; "
          f"raw at busy rate {raw_gb:.2f} GB/h; ratio {raw_gb * 1e3 / busy_mb:.0f}x")

    fig, (a, b) = plt.subplots(1, 2, figsize=(W2, 2.6), gridspec_kw={"width_ratios": [1, 1.5]})
    cmds = sorted(set(lat) | set(LIVE_TEST_MS))
    for i, c in enumerate(cmds):
        v = lat.get(c, [])
        a.scatter(np.full(len(v), i - 0.1), v, s=14, color=BLUE, label="logged (iot.db)" if i == 0 else None)
        w = LIVE_TEST_MS.get(c, [])
        a.scatter(np.full(len(w), i + 0.1), w, s=14, marker="s", facecolor="none", edgecolor=GREYS[0],
                  label="first live test" if i == 0 else None)
    allv = [x for v in lat.values() for x in v] + [x for v in LIVE_TEST_MS.values() for x in v]
    print(f"all reply latencies {min(allv):.0f}-{max(allv):.0f} ms")
    a.set_xticks(range(len(cmds)), [f"cmd/{c}" for c in cmds])
    a.set_xlim(-0.6, len(cmds) - 0.4)
    a.set_ylim(0, 200)
    a.set_ylabel("reply latency (ms)")
    a.set_title(f"Command → reply: {min(allv):.0f}–{max(allv):.0f} ms")
    a.legend(frameon=False, loc="upper left")

    x = np.arange(len(total_h))
    bottom = np.zeros(len(x))
    shades = [BLUE, GREYS[0], GREYS[1], GREYS[2]]
    for i, t in enumerate(topics[:3]):
        b.bar(x, hb[t] / 1e6, bottom=bottom, color=shades[i], width=0.8, label=t.split("/")[-1])
        bottom += hb[t] / 1e6
    rest = sum(hb[t] for t in topics[3:])
    b.bar(x, rest / 1e6, bottom=bottom, color=shades[3], width=0.8, label="other")
    b.set_xlabel(f"hour of the overnight run (from {np.datetime64(int(t0), 's')} UTC)")
    b.set_ylabel("published (MB per hour)")
    b.legend(frameon=False, ncol=4, loc="upper right", fontsize=6.5)
    b.set_ylim(0, total_h.max() / 1e6 * 1.3)
    b.set_title(f"{busy_mb:.2f} MB/h while tracking vs ≈{raw_gb:.1f} GB/h raw audio "
                f"(≈{raw_gb * 1e3 / busy_mb:,.0f}×)")
    fig.tight_layout()
    save(fig, "A13_mqtt.png")

    os.makedirs(os.path.dirname(EXPORT), exist_ok=True)
    with open(EXPORT, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_rx", "topic", "payload"])
        w.writerows(q("select t_rx, topic, payload from messages order by t_rx"))
    print("wrote", os.path.relpath(EXPORT, ROOT), f"({os.path.getsize(EXPORT) / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
