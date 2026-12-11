# 2026-12-09_020203_ui-test

**Status:** VALID. no mic_map.csv at record time (slots only)

**What this is:** Data-collection run 'ui-test' from pi/logger: 2 empty-desk baseline scene(s) and 1 labelled object scene(s), 4 ping frames each (96000 words = 15.4 ms, burst 20 cycles at 40 kHz, TX D, trigger at word 4000). Notes: dashboard button test, desk as-is

**Setup:** Host lamp-pi; 20 mics on GP0-9 L/R, clocks GP27/14/15/22, power GP16-19. Health check (ensure_clean power-cycle) before every scene. Camera: top-down still per scene. git 597c68dd67 dirty.

**Results:** 12 frames (5 MB), 0 CRC failures skipped. Scenes: 2:obj=desk_as_is x=0 y=0.

**Caveats:** Raw frames are BOTH-edge words; use analysis/arraylib.slot_bits and mic_map.csv to get per-mic bits. Label coordinates are as typed by the operator (cm, see config.json coords).

**Files:** config.json, scenes.csv, manifest.csv, mic_map.csv, frames/*.bin+json, photos/*.jpg, stream.jsonl (per-mic echo envelopes per ping, docs/stream_format.md)

**Use for the report:** Desk-profiling dataset: baseline subtraction + beamforming / TDOA per scene against the labelled positions and photos.
