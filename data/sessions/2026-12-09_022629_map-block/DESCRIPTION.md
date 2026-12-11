# 2026-12-09_022629_map-block

**Status:** VALID.

**What this is:** Mic mapping by blocking: each mic's sound hole covered in turn while the centre transducer pinged (CAP 24000 words, burst at word 3000, 20 cycles, TX D); slot with the largest drop in direct-burst level (100-500 us, 30-50 kHz) = that mic.

**Setup:** 20 candidate slots from slot_health.json; 6 pings per measurement, 10 for baselines.

**Results:** 20 mics kept this run; map now has 20 mics. Duplicates: none. Unmapped slots: none. Drops: mic 1=GP3L 26.5 dB (margin 22.2), mic 2=GP3R 15.2 dB (margin 10.0), mic 3=GP6L 17.6 dB (margin 7.1), mic 4=GP6R 21.0 dB (margin 19.8), mic 5=GP0L 40.3 dB (margin 30.9), mic 6=GP0R 34.8 dB (margin 30.6), mic 7=GP7L 28.7 dB (margin 25.7), mic 8=GP7R 19.8 dB (margin 14.1), mic 9=GP5L 28.4 dB (margin 27.2), mic 10=GP5R 43.2 dB (margin 38.0), mic 11=GP1L 25.0 dB (margin 17.5), mic 12=GP1R 23.1 dB (margin 22.4), mic 13=GP8L 27.4 dB (margin 23.3), mic 14=GP8R 29.8 dB (margin 28.7), mic 15=GP9L 34.6 dB (margin 31.7), mic 16=GP9R 21.7 dB (margin 14.5), mic 17=GP4L 33.0 dB (margin 32.7), mic 18=GP4R 20.3 dB (margin 17.7), mic 19=GP2L 22.8 dB (margin 21.5), mic 20=GP2R 31.6 dB (margin 29.8)

**Caveats:** rise_db in mic_map.csv holds the DROP for this method. A covered mic still hears some sound through the seal, so drops of 6-20 dB are normal.

**Files:** events.jsonl (baseline + every per-slot drop), mic_map.csv

**Use for the report:** Mic ID -> slot table for beamforming and the Blender stream.
