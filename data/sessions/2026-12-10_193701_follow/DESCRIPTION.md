# 2026-12-10_193701_follow

**Status:** Complete (27 pings, 20 s).

**What this is:** Spotlight-on-movement run: ping-to-ping motion energy per range bin -> nearest strong mover's range, direction by delay-and-sum on that shell, with the motors disabled (--no-move).

**Setup:** Full assembly, array fixed to the 2020 extrusion. Ping 64000 words, burst at 4000, 20 cycles 40 kHz. Focus phases from none (phase_cal false). Settings: hardware/follow.json (copied in track.jsonl header). height check after raising the lamp (19:40)

**Results:** 2 pings with movement, 0 head moves, 0 arm movements. Mics clean at start: True (tries 1).

**Caveats:** Base yaw is not sensed (only the arm's vertical plane). Geometry values marked PLACEHOLDER in follow.json until measured.

**Files:** frames/*.bin + manifest.csv (raw, same format as the logger), track.jsonl (header + one line per ping: tracker output, aim, world target, spot size, head, IMU angles, light; arm_moved events), mic_map.csv.

**Use for the report:** Closed-loop demo evidence: target vs head angles over time, spot size vs activity, lock during arm moves.
