# Desk lamp

A motorised desk spotlight that uses ultrasonic echoes to detect movement and position, and focuses a light beam on where you're working.

## Folders

| Folder | Contents |
|---|---|
| `firmware/` | Pico 2: PDM capture from the 20 mics, ping output, framed USB stream |
| `pi/` | Pi services: sound tracking (`follow`), head steppers, lamp PWM, IMUs, MQTT service (`service`) |
| `mac/` | MQTT control page (`control.html`) and SQLite logger (`store.py`) |
| `hardware/` | Config: mic positions, pins, calibration tables |
| `analysis/` | Appendix figure scripts and the data they read |
| `sim/` | Design-stage simulations ([README](sim/README.md)) |
| `appendix/` | Figures cited in the report ([README](appendix/README.md)) |
| `data/` | Recorded sessions and the MQTT log ([README](data/README.md)) |
| `docs/` | Pin map; `docs/tests/` holds the calibration data behind the appendix |
| `sessions/` | Runtime output; empty in the repo |

## Quick start

```bash
python3 -m venv .venv && .venv/bin/pip install -r mac/requirements.txt numpy scipy matplotlib
.venv/bin/python sim/array_beam_patterns.py      # one appendix figure
```

On the lamp: `pi/install.sh`, then `systemctl start desklamp`. On the Mac: `mac/get_creds.sh`, `python mac/store.py`, open `mac/control.html`.
