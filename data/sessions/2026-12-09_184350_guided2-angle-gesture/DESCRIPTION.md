# 2026-12-09_184350_guided2-angle-gesture

**Status:** VALID.

**What this is:** Data-collection run 'guided2-angle-gesture' from pi/logger: 0 empty-desk baseline scene(s) and 1 labelled object scene(s), 150 ping frames per wave per scene, ping set 'std' = 40x20 (kHz x cycles, F0-F1 = chirp; first = reference for stream.jsonl) (48000 words = 7.7 ms, TX D, trigger at word 4000). Notes: guided part 2, ANGLED lamp; array centre 29 cm above desk, straight above desk point x=0 y=-21 cm; tilt 53 deg from straight down, aimed at the tape (0,0)

**Setup:** Host lamp-pi; 20 mics on GP0-9 L/R, clocks GP27/14/15/22, power GP16-19. Health check (ensure_clean power-cycle) before every scene. Camera: top-down still per scene. git 26b3289647 dirty.

**Results:** 150 frames (29 MB), 0 CRC failures skipped. Scenes: 1:gesture=swipe.

**Caveats:** Raw frames are BOTH-edge words; use analysis/arraylib.slot_bits and mic_map.csv to get per-mic bits. Label coordinates are as typed by the operator (cm, see config.json coords).

**Files:** config.json, scenes.csv, manifest.csv, mic_map.csv, frames/*.bin+json, photos/*.jpg, stream.jsonl (per-mic echo envelopes + 3D point clouds per ping, docs/stream_format.md), video.mp4 + video.mjpeg + video_frames.csv (camera, per-frame Pi time to align with manifest pi_time_ns)

**Use for the report:** Desk-profiling dataset: baseline subtraction + beamforming / TDOA per scene against the labelled positions and photos.
