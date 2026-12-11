# 2026-12-09_183913_guided2-angle

**Status:** VALID.

**What this is:** Data-collection run 'guided2-angle' from pi/logger: 2 empty-desk baseline scene(s) and 7 labelled object scene(s), 3 ping frames per wave per scene, ping set 'full' = 40x20, 40x5, 40x60, 38x20, 42x20, 38-42x40, 42-38x40, 36-44x60 (kHz x cycles, F0-F1 = chirp; first = reference for stream.jsonl) (96000 words = 15.4 ms, TX D, trigger at word 4000). Notes: guided part 2, ANGLED lamp; array centre 29 cm above desk, straight above desk point x=0 y=-21 cm; tilt 53 deg from straight down, aimed at the tape (0,0)

**Setup:** Host lamp-pi; 20 mics on GP0-9 L/R, clocks GP27/14/15/22, power GP16-19. Health check (ensure_clean power-cycle) before every scene. Camera: top-down still per scene. git 26b3289647 dirty.

**Results:** 216 frames (83 MB), 0 CRC failures skipped. Scenes: 2:obj=mug_inv x=0 y=0; 3:obj=mug_inv x=0 y=20; 4:obj=mug_inv x=0 y=40; 5:obj=mug_inv x=20 y=0; 6:obj=jug x=0 y=0; 7:obj=jug x=0 y=40; 8:obj=hand x=0 y=20 h=15.

**Caveats:** Raw frames are BOTH-edge words; use analysis/arraylib.slot_bits and mic_map.csv to get per-mic bits. Label coordinates are as typed by the operator (cm, see config.json coords).

**Files:** config.json, scenes.csv, manifest.csv, mic_map.csv, frames/*.bin+json, photos/*.jpg, stream.jsonl (per-mic echo envelopes + 3D point clouds per ping, docs/stream_format.md), video.mp4 + video.mjpeg + video_frames.csv (camera, per-frame Pi time to align with manifest pi_time_ns)

**Use for the report:** Desk-profiling dataset: baseline subtraction + beamforming / TDOA per scene against the labelled positions and photos.

**Analysis (2026-12-09):** The upside-down mug at y=0/20/40 comes out at range 39/52/71 cm; x=20 is detected with 42x20. A pose fitted to the 4 mug detections (3 cm range bias assumed) gives array centre 38 cm above the desk (typed: 29), 21.5 cm back, 36 deg tilt from vertical (the typed 53 was from horizontal), and a 13 deg in-plane panel rotation. The residuals are 0.5-2.5 cm, but this is an in-sample fit. The desk patch straight below the array (range ~34 cm) drifts and dominates the change images; it is masked in the analysis. The upside-down bowl at y=40 (labelled jug at record time, relabelled below) and the hand are lost in it.

**Relabelled 2026-12-09T19:03:54:** scenes [6, 7]: obj=jug -> obj=bowl_inv. Why: Operator (Rhys): there was no jug in round 2; the guided 'jug' steps were done with the upside-down bowl (confirmed in the scene photos) (log: relabel.json)
