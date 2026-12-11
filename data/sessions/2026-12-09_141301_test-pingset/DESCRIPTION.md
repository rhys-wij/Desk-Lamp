# 2026-12-09_141301_test-pingset

**Status:** VALID.

**What this is:** Data-collection run 'test-pingset' from pi/logger: 0 empty-desk baseline scene(s) and 1 labelled object scene(s), 2 ping frames per wave per scene, ping set 'full' = 40x20, 40x5, 40x60, 38x20, 42x20, 38-42x40, 42-38x40, 36-44x60 (kHz x cycles, F0-F1 = chirp; first = reference for stream.jsonl) (96000 words = 15.4 ms, TX D, trigger at word 4000). Notes: Claude deploy test of firmware 0.2.0 ping sets + 1080p video

**Setup:** Host lamp-pi; 20 mics on GP0-9 L/R, clocks GP27/14/15/22, power GP16-19. Health check (ensure_clean power-cycle) before every scene. Camera: top-down still per scene. git cbc9cb5f90 dirty.

**Results:** 16 frames (6 MB), 0 CRC failures skipped. Scenes: 1:test empty desk.

**Caveats:** Raw frames are BOTH-edge words; use analysis/arraylib.slot_bits and mic_map.csv to get per-mic bits. Label coordinates are as typed by the operator (cm, see config.json coords).

**Files:** config.json, scenes.csv, manifest.csv, mic_map.csv, frames/*.bin+json, photos/*.jpg, stream.jsonl (per-mic echo envelopes + 3D point clouds per ping, docs/stream_format.md), video.mp4 + video.mjpeg + video_frames.csv (camera, per-frame Pi time to align with manifest pi_time_ns)

**Use for the report:** Desk-profiling dataset: baseline subtraction + beamforming / TDOA per scene against the labelled positions and photos.
