# 2026-12-09_174505_guided-sweep

**Status:** VALID.

**What this is:** Data-collection run 'guided-sweep' from pi/logger: 0 empty-desk baseline scene(s) and 1 labelled object scene(s), 3 ping frames per wave per scene, ping set 'sweep' = 40x20, 30x20, 32x20, 34x20, 36x20, 38x20, 42x20, 44x20, 46x20, 48x20, 50x20, 30-50x80 (kHz x cycles, F0-F1 = chirp; first = reference for stream.jsonl) (96000 words = 15.4 ms, TX D, trigger at word 4000). Notes: guided run; array 63 cm above desk

**Setup:** Host lamp-pi; 20 mics on GP0-9 L/R, clocks GP27/14/15/22, power GP16-19. Health check (ensure_clean power-cycle) before every scene. Camera: top-down still per scene. git cbc9cb5f90 dirty.

**Results:** 36 frames (14 MB), 0 CRC failures skipped. Scenes: 1:obj=mug x=0 y=0.

**Caveats:** Raw frames are BOTH-edge words; use analysis/arraylib.slot_bits and mic_map.csv to get per-mic bits. Label coordinates are as typed by the operator (cm, see config.json coords).

**Files:** config.json, scenes.csv, manifest.csv, mic_map.csv, frames/*.bin+json, photos/*.jpg, stream.jsonl (per-mic echo envelopes + 3D point clouds per ping, docs/stream_format.md), video.mp4 + video.mjpeg + video_frames.csv (camera, per-frame Pi time to align with manifest pi_time_ns)

**Use for the report:** Desk-profiling dataset: baseline subtraction + beamforming / TDOA per scene against the labelled positions and photos.
