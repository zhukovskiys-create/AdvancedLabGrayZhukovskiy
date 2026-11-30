# Advanced Lab — Thermoelectric (TEC) Rod Experiments

Team GrayZhukovskiy · Phys 39 · Arduino + Peltier (TEC) heating/cooling of a metal rod.

Each `module_*` folder holds the code for that module, the raw data it produced (`data/`) and figures where applicable.
Python scripts are run from their own folder; Arduino sketches sit in a folder with the same name as the `.ino` file so the Arduino IDE opens them directly.

## Layout

| Folder | Contents |
|---|---|
| `module_01_arduino_basics/` | LED/PWM and analog-read sketch (`ArduinoCode-1`), write-up notes (`README.md`), photos/screenshots/videos (`evidence/`) |
| `module_03_serial_gui/` | Serial-controlled TEC sketch (`M3Arduino`) and PySide6 GUI |
| `module_04_steady_state/` | Steady-state temperature vs. signed-PWM scan: script, logs, figures, `feedforward_table.csv` |
| `module_05_p_control/` | Proportional (P-only) temperature controller and its run logs |
| `module_06_modeling/` | One- and two-lump thermal model/simulation GUI (`lab_6_7_modeling_tec.py`) |
| `module_07_rod_controller/` | Six-sensor rod controller: Arduino sketch, GUI, telemetry logs |
| `module_08_tec_control/` | Current controller GUI (open loop, feedforward, P, PI, raw sinusoid diagnostics), Stage 2 data and analysis |
| `assignments/` | Submitted write-ups (A1, A2) and their data |
| `archive/earlier_versions/` | Superseded drafts of the Module 8 / simulation code, kept for history |

## Running

Requirements: Python 3, `pyserial`, `numpy`, `matplotlib`; `PySide6` and `pyqtgraph` for the Module 3–7 GUIs.

```
python module_08_tec_control/module_08_tec_control.py            # simulation GUI
python module_08_tec_control/module_08_tec_control.py --hardware --port COM3
python module_08_tec_control/stage2_analysis.py [path/to/telemetry.csv]
```

In hardware mode the Module 8 GUI logs every Arduino `DATA` row to `module_08_tec_control/data/arduino_telemetry_<date>_<time>.csv`.

## Module 8 status

- Stage 2, zero-centered sinusoidal PWM: the 100 s run is analysed (`module_08_tec_control/results/`); the 200 s and 300 s runs and the positive-only (S18.4) run are still to be collected.
- Setpoint limits in the GUI are 10–56 °C (`SETPOINT_MIN_C` / `SETPOINT_MAX_C`); extend `EXTRA_HEATING_POINTS` after measuring the high-PWM steady states.
