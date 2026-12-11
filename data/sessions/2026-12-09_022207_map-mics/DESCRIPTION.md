# 2026-12-09_022207_map-mics

**Status:** VALID (mic-to-slot mapping: 0 mics mapped)

**What this is:** Acoustic mapping of physical mic IDs to bus slots by scratching. Frames were captured back to back for the whole session; for each mic Rhys pressed Enter and scratched the tile beside its port for ~2 s; the slot whose median 20-60 kHz level (frames 0.3-2.3 s after Enter) rose most over a quiet baseline is that mic.

**Setup:** 20-mic harness (positions hardware/mic_positions_v2.csv), data GP0-12 BOTH-edge, power GP16-21, clock chains driven directly from GP27/GP14/GP15/GP22, 40 kHz transducer fixed at the array centre (not used here).

**Results:** Mapped 0 mics (hardware/mic_map.csv). Duplicates: none. Unassigned alive slots: ['GP0L', 'GP0R', 'GP1L', 'GP1R', 'GP2L', 'GP2R', 'GP3L', 'GP3R', 'GP4L', 'GP4R', 'GP5L', 'GP5R', 'GP6L', 'GP6R', 'GP7L', 'GP7R', 'GP8L', 'GP8R', 'GP9L', 'GP9R']. 1623 frames logged over 173 s.

**Caveats:** Scratch position and force by hand; structure-borne vibration also reaches neighbouring tiles. Margins under 3 dB are less certain.

**Files:** frames.bin = every captured MICF frame back to back (16000 words each, BOTH-edge, no burst). live.csv = per frame: t_s since start, frame_id, pico_time_us, 20-60 kHz level (dB) of each candidate slot. events.csv = timestamped prompts, Enter presses and results (JSON). derived/live_levels.png = slot x time heatmap with Enter markers. summary.json = map + results.

**Use for the report:** Defines the channel map (mic ID -> data pin and edge) used by every later array recording.
