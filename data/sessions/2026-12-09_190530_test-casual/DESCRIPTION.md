# 2026-12-09_190530_test-casual

**Status:** VALID (TEST ONLY: casual-mode roll-over + label test, not experiment data). open-ended casual logging (activity labels in events.csv)

**What this is:** Data-collection run 'test-casual' from pi/logger: 0 empty-desk baseline scene(s) and 0 labelled object scene(s), 2 ping frames per wave per scene, ping set 'casual' = 42x20, 40x5, 38-42x40 (kHz x cycles, F0-F1 = chirp; first = reference for stream.jsonl) (48000 words = 7.7 ms, TX D, trigger at word 4000). Notes: TEST of casual mode, not data

**Setup:** Host lamp-pi; 20 mics on GP0-9 L/R, clocks GP27/14/15/22, power GP16-19. Health check (ensure_clean power-cycle) before every scene. Camera: top-down still per scene. git b1502b81e8 dirty.

**Results:** 42 frames (8 MB), 0 CRC failures skipped. Scenes: 1:working; 2:working; 3:working; 4:typing; 5:typing; 6:typing; 7:typing.

**Caveats:** Raw frames are BOTH-edge words; use analysis/arraylib.slot_bits and mic_map.csv to get per-mic bits. Label coordinates are as typed by the operator (cm, see config.json coords).

**Files:** config.json, scenes.csv, manifest.csv, mic_map.csv, frames/*.bin+json, photos/*.jpg, stream.jsonl (per-mic echo envelopes + 3D point clouds per ping, docs/stream_format.md), video.mp4 + video.mjpeg + video_frames.csv (camera, per-frame Pi time to align with manifest pi_time_ns)

**Use for the report:** Desk-profiling dataset: baseline subtraction + beamforming / TDOA per scene against the labelled positions and photos.
