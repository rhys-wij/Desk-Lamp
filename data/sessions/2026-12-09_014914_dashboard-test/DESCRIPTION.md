# 2026-12-09_014914_dashboard-test

**Status:** VALID. no mic_map.csv at record time (slots only)

**What this is:** Data-collection run 'dashboard-test' from pi/logger: 1 empty-desk baseline scene(s) and 0 labelled object scene(s), 6 ping frames each (96000 words = 15.4 ms, burst 20 cycles at 40 kHz, TX D, trigger at word 4000). Notes: test that the live preview feeds the dashboard

**Setup:** Host lamp-pi; 20 mics on GP0-9 L/R, clocks GP27/14/15/22, power GP16-19. Health check (ensure_clean power-cycle) before every scene. Camera: top-down still per scene. git d1b06d9dc0 dirty.

**Results:** 6 frames (2 MB), 0 CRC failures skipped. Scenes: baselines only.

**Caveats:** Raw frames are BOTH-edge words; use analysis/arraylib.slot_bits and mic_map.csv to get per-mic bits. Label coordinates are as typed by the operator (cm, see config.json coords).

**Files:** config.json, scenes.csv, manifest.csv, mic_map.csv, frames/*.bin+json, photos/*.jpg

**Use for the report:** Desk-profiling dataset: baseline subtraction + beamforming / TDOA per scene against the labelled positions and photos.
