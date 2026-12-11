# Design-stage simulations

Run from the repo root with `.venv/bin/python`. Outputs go to `sim/figures/` and are copied to `appendix/figures/`. Every figure is titled SIMULATED.

| Simulation | Predicted | Measured later | Report |
|---|---|---|---|
| `array_beam_patterns.py` | spiral PSL −4.7 dB (40 kHz), −6.9 dB (36–44 kHz); 5 × 4 grid 0 dB; spiral beam 5.8° (−3 dB) | — (design choice) | Hardware, Ultrasonic (A2) |
| `simulate_image.py` | 3D image of a mug and book from the real geometry | mugs found within 2–5 cm (A7) | Design stage (A3) |

## Simulated vs measured (sound)

Design-stage sound models against the measurements (figures A4–A5).

| Quantity | Simulated | Measured | Figure |
|---|---|---|---|
| Transducer Q | 18 | 14 (−6 dB band 4.95 kHz) | A4 |
| Blind zone (shortest ping) | 19 cm | 32 cm (40x5; 35 cm at 40x20, 46 cm at 40x60) | A5 |
| Off-axis echo loss (piston model) | −8.5 dB | −3 to −5 dB | — |
