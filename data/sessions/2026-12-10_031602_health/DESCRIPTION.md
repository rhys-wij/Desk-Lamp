# 2026-12-10_031602_health

**Status:** VALID (array health check: 20/26 slots alive)

**What this is:** Automated health check of the full mic array harness: clock edge count on the loopback pin, then one 7.7 ms frame with a 40 kHz burst, classifying each of the 26 slots (GP0-12 x L/R edge).

**Setup:** Harness of 20 mics (positions 1-20 of hardware/mic_positions_v2.csv) on breakout tiles; data pairs on GP0-12 (order unknown), power chains on GP16-21, clock GP27 through SN74AHCT125N with loopback to GP13, 40 kHz transducer on GP28. full assembly check

**Results:** Clock: CLKTEST pin=13 hyst=1 period=64 clkdiv=16 freq_hz=2343750 gate_ms=100 edges=0 expected=234375 err=-234375 FAIL; CLKTEST pin=13 hyst=1 period=48 clkdiv=12 freq_hz=3125000 gate_ms=100 edges=0 expected=312500 err=-312500 FAIL. Alive slots (20): GP0L GP0R GP1L GP1R GP2L GP2R GP3L GP3R GP4L GP4R GP5L GP5R GP6L GP6R GP7L GP7R GP8L GP8R GP9L GP9R. Dead pins: {10: 'open (nothing connected)', 11: 'open (nothing connected)', 12: 'open (nothing connected)'}. 

**Caveats:** 'alive' = PDM-like bitstream (density 0.25-0.75, toggling, independent of partner, noise-shaped: 20-60 kHz PSD below -100 dB); 'noise' = toggling but white (broken clock); 'held' = no tile drives that edge (bus-hold copy of partner); 'stuck-0/1' = line static. Mic IDs are not known here, see map_mics sessions. Power map = slots alive with only that power pin on; a pair whose L and R tiles are on different power pins drops out under every single pin (the unpowered tile clamps the shared data line), so such pairs are missing from the map. CLOCK CHECK DID NOT PASS.

**Files:** frame.bin = MICF frame (BOTH-edge, bit 27 = clock level, 0 = rising = L tile), burst at header.trigger_offset_words. summary.json = per-slot stats.

**Use for the report:** Array bring-up record: how many mics were working and how the harness was wired.
