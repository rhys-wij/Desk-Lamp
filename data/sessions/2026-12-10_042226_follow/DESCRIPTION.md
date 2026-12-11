# 2026-12-10_042226_follow

**Status:** Complete (46 pings, 25 s).

**What this is:** Head-follows-hand run: live hand tracking from the array (causal port of analysis/hand_track.py) with the motors disabled (--no-move).

**Setup:** Full assembly, array fixed to the 2020 extrusion. Ping 64000 words, burst at 4000, 20 cycles 40 kHz. Focus phases from /home/rhys/luxo/sessions/2026-12-09_025938_hand-wave2/derived/hand_track.json. Settings: hardware/follow.json (copied in track.jsonl header). pipeline test, no motors

**Results:** 0 pings with a hand, 0 head moves. Mics clean at start: True (tries 1).

**Caveats:** Peak choice uses the previous ping only (no look-ahead). Pivot offset from the array is a placeholder until measured. First 8 pings are the empty-desk background.

**Files:** frames/*.bin + manifest.csv (raw, same format as the logger: re-run analysis/hand_track.py on this folder), track.jsonl (header + one line per ping: tracker output, aim, head position, IMU angles), mic_map.csv.

**Use for the report:** Closed-loop demo evidence: hand position vs head angles over time; offline re-tracking for comparison.
