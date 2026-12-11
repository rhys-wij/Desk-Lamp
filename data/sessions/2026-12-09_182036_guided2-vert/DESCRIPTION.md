# 2026-12-09_182036_guided2-vert

**Status:** VALID.

**What this is:** Data-collection run 'guided2-vert' from pi/logger: 2 empty-desk baseline scene(s) and 11 labelled object scene(s), 3 ping frames per wave per scene, ping set 'full' = 40x20, 40x5, 40x60, 38x20, 42x20, 38-42x40, 42-38x40, 36-44x60 (kHz x cycles, F0-F1 = chirp; first = reference for stream.jsonl) (96000 words = 15.4 ms, TX D, trigger at word 4000). Notes: guided part 2, vertical lamp; array 63 cm above desk; mug height 9.5 cm, mug diameter 8.3 cm; upside-down bowl height 5.5 cm (entered as 'jug'); saucepan diameter 18 cm

**Setup:** Host lamp-pi; 20 mics on GP0-9 L/R, clocks GP27/14/15/22, power GP16-19. Health check (ensure_clean power-cycle) before every scene. Camera: top-down still per scene. git 26b3289647 dirty.

**Results:** 312 frames (120 MB), 0 CRC failures skipped. Scenes: 2:obj=book_raised x=0 y=0 h=5.6; 3:obj=book_raised x=0 y=0 h=10.9; 4:obj=book_raised x=0 y=0 h=17.8; 5:obj=book_raised x=0 y=0 h=29; 6:obj=mug_inv x=0 y=0; 7:obj=mug_inv x=-20 y=20; 8:obj=mug_inv x=0 y=30; 9:obj=two_mugs_inv x=0 y=0 edge_gap=10; 10:obj=two_mugs_inv x=0 y=0 edge_gap=5; 11:obj=saucepan x=0 y=0; 12:obj=saucepan x=20 y=0.

**Caveats:** Raw frames are BOTH-edge words; use analysis/arraylib.slot_bits and mic_map.csv to get per-mic bits. Label coordinates are as typed by the operator (cm, see config.json coords).

**Files:** config.json, scenes.csv, manifest.csv, mic_map.csv, frames/*.bin+json, photos/*.jpg, stream.jsonl (per-mic echo envelopes + 3D point clouds per ping, docs/stream_format.md), video.mp4 + video.mjpeg + video_frames.csv (camera, per-frame Pi time to align with manifest pi_time_ns)

**Use for the report:** Desk-profiling dataset: baseline subtraction + beamforming / TDOA per scene against the labelled positions and photos.

**Analysis (2026-12-09):** The raised book gives depths of 59/55/49/37 cm against 57.4/52.1/45.2/34 cm expected: a constant ~3 cm range bias, about ±1 cm after correcting it. The upside-down mug at (0,0) comes out at 54 cm against 53.5 cm expected. Mugs at (-20,20) and (0,30) are missed because their range (~61 cm) falls inside the desk echo onset; the vertical lamp's field of view is about a 25 deg cone. The two upside-down mugs were placed along y, and only the -y one is detected. The saucepan shows its nearest rim. From the empty-desk mirror echo, the panel is tilted 4.3 deg towards array +x (the same on both days). Camera homography: hardware/camera_fit_vertical.json, 2.4 cm RMS. Notes field: the "jug height 5.5" disagrees with the Part 1 echo (top ~20 cm above the desk) and needs checking.

**Relabelled 2026-12-09T19:03:54:** notes: 'jug height 5.5 cm' -> 'upside-down bowl height 5.5 cm (entered as 'jug')'. Why: Operator (Rhys): there was no jug in round 2; the guided 'jug' steps were done with the upside-down bowl (confirmed in the scene photos) (log: relabel.json)
