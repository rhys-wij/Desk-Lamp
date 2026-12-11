# 2026-12-09_181252_test-fastping

**Status:** VALID (TEST ONLY: checks the 48000-word, live-every-6 gesture settings give ~3 pings/s; not experiment data).

**What this is:** Data-collection run 'test-fastping' from pi/logger: 0 empty-desk baseline scene(s) and 1 labelled object scene(s), 15 ping frames per wave per scene, ping set 'std' = 40x20 (kHz x cycles, F0-F1 = chirp; first = reference for stream.jsonl) (48000 words = 7.7 ms, TX D, trigger at word 4000). Notes: test of fast gesture settings, not data

**Setup:** Host lamp-pi; 20 mics on GP0-9 L/R, clocks GP27/14/15/22, power GP16-19. Health check (ensure_clean power-cycle) before every scene. Camera: none. git 26b3289647 dirty.

**Results:** 15 frames (3 MB), 0 CRC failures skipped. Scenes: 1:.

**Caveats:** Raw frames are BOTH-edge words; use analysis/arraylib.slot_bits and mic_map.csv to get per-mic bits. Label coordinates are as typed by the operator (cm, see config.json coords).

**Files:** config.json, scenes.csv, manifest.csv, mic_map.csv, frames/*.bin+json, photos/*.jpg, stream.jsonl (per-mic echo envelopes + 3D point clouds per ping, docs/stream_format.md), video.mp4 + video.mjpeg + video_frames.csv (camera, per-frame Pi time to align with manifest pi_time_ns)

**Use for the report:** Desk-profiling dataset: baseline subtraction + beamforming / TDOA per scene against the labelled positions and photos.
