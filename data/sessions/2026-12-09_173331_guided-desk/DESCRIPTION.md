# 2026-12-09_173331_guided-desk

**Status:** VALID.

**What this is:** Data-collection run 'guided-desk' from pi/logger: 3 empty-desk baseline scene(s) and 14 labelled object scene(s), 3 ping frames per wave per scene, ping set 'full' = 40x20, 40x5, 40x60, 38x20, 42x20, 38-42x40, 42-38x40, 36-44x60 (kHz x cycles, F0-F1 = chirp; first = reference for stream.jsonl) (96000 words = 15.4 ms, TX D, trigger at word 4000). Notes: guided run; array 63 cm above desk

**Setup:** Host lamp-pi; 20 mics on GP0-9 L/R, clocks GP27/14/15/22, power GP16-19. Health check (ensure_clean power-cycle) before every scene. Camera: top-down still per scene. git cbc9cb5f90 dirty.

**Results:** 408 frames (157 MB), 0 CRC failures skipped. Scenes: 2:obj=mug x=0 y=0; 3:obj=mug x=0 y=20; 4:obj=mug x=20 y=0; 5:obj=mug x=-20 y=0; 6:obj=mug x=20 y=20; 7:obj=mug x=-20 y=20; 8:obj=mug x=0 y=35; 10:obj=book x=0 y=0; 11:obj=phone x=0 y=0; 12:obj=bottle x=0 y=0; 13:obj=bowl-upside_down x=0 y=0; 14:obj=hand x=0 y=0 h=10; 15:obj=two_mugs x=0 y=0 gap=20; 16:obj=two_mugs x=0 y=0 gap=10.

**Caveats:** Raw frames are BOTH-edge words; use analysis/arraylib.slot_bits and mic_map.csv to get per-mic bits. Label coordinates are as typed by the operator (cm, see config.json coords).

**Files:** config.json, scenes.csv, manifest.csv, mic_map.csv, frames/*.bin+json, photos/*.jpg, stream.jsonl (per-mic echo envelopes + 3D point clouds per ping, docs/stream_format.md), video.mp4 + video.mjpeg + video_frames.csv (camera, per-frame Pi time to align with manifest pi_time_ns)

**Use for the report:** Desk-profiling dataset: baseline subtraction + beamforming / TDOA per scene against the labelled positions and photos.

**Analysis (2026-12-09, analysis/guided_analysis.py + guided_maps.py):** Array axes = desk axes (no rotation needed). Desk echo onset 64 cm, peak 66 cm (40x5) vs 63 cm measured. Imaging the change only at range < 60 cm (silent when the desk is empty) puts mugs at (0,20), (20,0), (-20,0), (20,20) within 2-5 cm of their labels with 40x5 / 42x20 / 38x20. Mugs at (-20,20) and (0,35) are missed, and the two-mug scenes don't clearly separate. 40x5 and 42x20 give about 10 dB more SNR than 40x20. The long pings (40x60, chirps without matched filtering) are worst. Thin objects (book, phone) sit inside the desk echo and show only as a range-profile change. The bottle (scene 12) top is at about 39 cm range. Mugs are open, so they show mostly as desk shadow.
