# Data

## `examples/iot_log.csv`

Every MQTT message logged on the Mac over about 12.4 hours (an export of `mac/data/iot.db`; used for appendix A13). Topic names are as recorded.

## `example_run/`

`2026-12-10_081934_follow_overlay.mp4` (1 min, real time: seconds 57–117 of the 2-minute run): one live tracking run with the head moving. Left: the top-down webcam. Right: the desk from above with the hand position measured from the camera (green), the sonar estimate (yellow) and where the spot was aimed (orange), plus the per-ping error. Made from that session's `cam/` frames and `derived/cameval_live.csv`.

## `sessions/`

Recordings from the Pi, 9–11 Dec 2026. One folder per run, named `date_time_label`; `INDEX.md` lists them all.

| Label | Sessions | What they are |
|---|---|---|
| `guided-*`, `guided2-*` | 11 | Guided captures: desk objects, sweeps, book heights, angles, gestures |
| `follow` | 28 | Live tracking runs |
| `pointcal`, `pointcheck` | 12 | Head pointing calibration and checks |
| `hand-wave*` | 2 | Hand-wave recordings with offline tracker output |
| `health`, `map-*`, `test-*` | 9 | Array health checks, mic mapping, early tests |
| other | 6 | Logger, dashboard and video setup tests |

Sessions cited in the report: A4–A5 `2026-12-09_174505_guided-sweep` and `2026-12-09_174545_guided-sweep`; A6 `2026-12-09_182036_guided2-vert`; A7 `2026-12-09_173331_guided-desk`; A10 `2026-12-10_213725_follow`.

Files in a session folder (not every session has all of them):

| File | Contents |
|---|---|
| `DESCRIPTION.md` | Setup, ping settings and results for that run |
| `manifest.csv` | One row per ping frame |
| `stream.jsonl` | Per-ping processed echo data (logger runs) |
| `track.jsonl` | Per-ping tracker output, aim, head position and IMU angles (`follow` runs) |
| `cam/` | Three sample webcam stills and `cam.csv` (frame timings) for runs with camera ground truth |
| `photos/` | One top-down photo per scene (logger runs) |
| `derived/` | Analysis outputs, e.g. `cameval_live.csv` (sonar vs camera error) and `hand_track.json` |
| `config.json`, `scenes.csv`, `summary.json`, `mic_map.csv` | Run settings, scene labels, summary numbers, mic layout |

Loose files: IMU calibrations and checks (`fbcal_*`, `fbcheck_*`), steering tests (`*_steertest*.csv`), and head, lamp and motor logs.

## Not included

- Raw 1-bit PDM frames (`frames/*.bin`, about 50 GB). Available on request.
- Webcam videos (`.mjpeg`) and most stills. The hand positions measured from them are in `derived/cameval_live.csv`.
- Calibration photos from the `pointcal` and `pointcheck` runs. The fit they produced is in `docs/tests/`.
- Eight sessions recorded with another person in view.
