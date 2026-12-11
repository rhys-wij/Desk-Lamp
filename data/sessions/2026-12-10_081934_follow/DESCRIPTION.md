# 2026-12-10_081934_follow

**Status:** Complete (61 pings, 122 s).

**What this is:** Spotlight-on-movement run: ping-to-ping motion energy per range bin -> nearest strong mover's range, direction by delay-and-sum on that shell, aiming the pan/tilt head at it; target held in world coordinates from the arm IMUs (stays on the spot when the arm is moved); zoom from the activity's spread; light on while tracking.

**Setup:** Full assembly, array fixed to the 2020 extrusion. Ping 64000 words, burst at 4000, 20 cycles 40 kHz. Focus phases from none (phase_cal false). Settings: hardware/follow.json (copied in track.jsonl header). camera ground-truth run (follow.camrec)

**Results:** 10 pings with movement, 18 head moves, 2 arm movements. Mics clean at start: True (tries 1).

**Caveats:** Base yaw is not sensed (only the arm's vertical plane). Geometry values marked PLACEHOLDER in follow.json until measured.

**Files:** frames/*.bin + manifest.csv (raw, same format as the logger), track.jsonl (header + one line per ping: tracker output, aim, world target, spot size, head, IMU angles, light; arm_moved events), mic_map.csv.

**Use for the report:** Closed-loop demo evidence: target vs head angles over time, spot size vs activity, lock during arm moves.
