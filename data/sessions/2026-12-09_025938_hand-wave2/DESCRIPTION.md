# 2026-12-09_025938_hand-wave2

**Status:** VALID.

**What this is:** Data-collection run 'hand-wave2' from pi/logger: 0 empty-desk baseline scene(s) and 1 labelled object scene(s), 60 ping frames each (96000 words = 15.4 ms, burst 20 cycles at 40 kHz, TX D, trigger at word 4000). Notes: cluttered desk, array about 65cm off desk

**Setup:** Host lamp-pi; 20 mics on GP0-9 L/R, clocks GP27/14/15/22, power GP16-19. Health check (ensure_clean power-cycle) before every scene. Camera: top-down still per scene. git 0c19692d6e dirty.

**Results:** 60 frames (23 MB), 0 CRC failures skipped. Scenes: 1:.

**Caveats:** Raw frames are BOTH-edge words; use analysis/arraylib.slot_bits and mic_map.csv to get per-mic bits. Label coordinates are as typed by the operator (cm, see config.json coords).

**Files:** config.json, scenes.csv, manifest.csv, mic_map.csv, frames/*.bin+json, photos/*.jpg, stream.jsonl (per-mic echo envelopes + 3D point clouds per ping, docs/stream_format.md), video.mp4 + video.mjpeg + video_frames.csv (camera, per-frame Pi time to align with manifest pi_time_ns)

**Use for the report:** Desk-profiling dataset: baseline subtraction + beamforming / TDOA per scene against the labelled positions and photos.
