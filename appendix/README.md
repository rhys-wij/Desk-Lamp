# Appendix figures

Run from the repo root with `.venv/bin/python`. Report Figs. 1–3 are in the main text.

| A# | Figure | Report section → claim | Regenerate | Source data |
|---|---|---|---|---|
| A1 | [signal chain](figures/A1_signal_chain.png) | 4.1 Forming an acoustic image | — (raw recordings) | one recorded ping |
| A2 | [spiral vs grid](figures/A2_spiral_vs_grid.png) **SIMULATED** | Hardware: spiral PSL vs grid | `python sim/array_beam_patterns.py` | `hardware/mic_positions_v2.csv` |
| A3 | [3D image](figures/A3_simulated_3d_image.png) **SIMULATED** | Design-stage prediction of the 3D image | `python sim/simulate_image.py` | geometry + made-up scene |
| A4 | [transducer response](figures/A4_transducer_response.png) | Ping setup: usable band | — (raw recordings) | guided sweep sessions |
| A5 | [blind zone, burst vs chirp](figures/A5_blindzone_burst_vs_chirp.png) | Ping setup: echo widths, blind zone | — (raw recordings) | same |
| A6 | [range calibration](figures/A6_range_calibration.png) | Calibration: range | — (raw recordings) | `2026-12-09_182036_guided2-vert` |
| A7 | [guided desk maps](figures/A7_guided_desk_maps.png) | Results, motion detection | — (raw recordings) | `2026-12-09_173331_guided-desk` |
| A8 | [confidence vs error](figures/A8_confidence_vs_error.png) | Results: MVDR confidence predicts accuracy | `python analysis/appendix_confidence.py` | `analysis/figures/sonar_study/per_ping.csv` |
| A9 | [sonar checks](figures/A9_sonar_checks.png) | Results: the three checks | `python analysis/appendix_sonar_checks.py` | `analysis/figures/sonar_study/diag.json` |
| A10 | [tilted](figures/A10_range_time_tilted.png), [flat](figures/A10b_range_time_flat.png) | Results: tilting the array made it worse | — (raw recordings) | session `2026-12-10_213725` |
| A11 | [closed loop](figures/A11_closed_loop.png) | Pointing / R3 | `python analysis/appendix_closed_loop.py` | `docs/tests/fbcheck_*.csv`, `pointcal_fit_2026-12-10_1942_raised.txt`, `pointcal_poses_2026-12-10_1942_raised.csv` |
| A12 | [tilt circle](figures/A12_tilt_circle.png) | Calibration: hinge axis from the head IMU | `python analysis/appendix_tilt_circle.py` | `docs/tests/fbcal_20261210_190142.csv`, `fbcal_20261210_193911.csv` |
| A13 | [MQTT](figures/A13_mqtt.png) | IoT / R4, R5: latency and data rate | `python analysis/appendix_mqtt.py` | Mac MQTT log; exported as `data/examples/iot_log.csv` |
| A14 | [lamp calibration](figures/A14_lamp_calibration.png) | Actuation: LED current vs PWM duty | — | `docs/tests/lamp_calibration.csv` |

## Notes


- A9: desk-echo coherence and the shuffled-mic control are reference lines; they are not in `diag.json`.
- A11: the open-loop 11.0 cm is the median of an earlier calibration run; its per-pose values are not included.
- A13: needs the Mac's SQLite log (`mac/data/iot.db`), not included; `data/examples/iot_log.csv` is its export. 4 replies in the log carry a send time (33–54 ms); the others in the 28–182 ms range were timed by hand.
