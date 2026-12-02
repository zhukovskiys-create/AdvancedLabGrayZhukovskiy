# Stage 3 tables (S18.5 – S18.8, S19) — 100 s unless stated; room 20.1 °C, χ_h = 0.616 °C/PWM

All values come from the common time fit (mean + fundamental) of the settled cycles (first cycle skipped).
Phase lag is TEC relative to the requested setpoint (or to the applied PWM for the raw runs). Sample interval 5.03 s.

## S18.5 / S18.6 — feedforward (T_set = 40 + 16 sin(2πt/100 s))
|  | u_a (PWM) | u_b (PWM) | Mean TEC (°C) | Oscillation amplitude (°C) | Phase lag to setpoint (°) |
|---|---|---|---|---|---|
| S18.5 steady-state prediction | 32.3 | 26.0 | 40.0 | 16.0 | 0 |
| S18.6 measured response | 32.3 (applied) | 26.0 (applied) | 40.55 | 3.23 | 81.7 |

Predicted dynamic response of a first-order lag (τ = 80 s): amplitude 3.1 °C, lag 79° — matches the measurement.
Peak TEC 44.6 °C, T1 36.7 °C; PWM 6–58, no saturation. Log: `data/arduino_telemetry_20261201_174215.csv` (raw_offset_sine).

## S18.7 — gain log (P-only and PI, Kp changed only where noted)
| Period (s) | Trial | Kp | Ki | Sample interval (s) | Mean TEC (°C) | Amplitude ratio (fitted/requested) | Phase lag (°) | RMS tracking error (°C) | PWM saturation | Log / notes |
|---|---|---|---|---|---|---|---|---|---|---|
| 100 | P-only trial 0 | 10 | 0 | 5.03 | 36.99 | 0.78 | 36.1 | 7.35 | 0 % | `…174215.csv`; 3 °C low mean offset |
| 100 | Initial PI (same Kp) | 10 | 0.12 | 5.03 | 40.50 | 0.86 | 36.5 | 6.82 | 2.5 % | `…174215.csv`; offset removed; TEC peak 54.9 °C |
| 100 | PI selected | 10 | 0.12 | 5.03 | 40.50 | 0.86 | 36.5 | 6.82 | 2.5 % | selected: higher Kp not tried (cooling PWM already reaches −255) |
| 200 | P with selected 100 s gains | 10 | 0 | 5.03 | 37.08 | 0.83 | 18.7 | 4.87 | 0 % | `…192007.csv` |
| 200 | PI, selected gains | 10 | 0.12 | 5.03 | 40.02 | 0.93 | 20.8 | 4.04 | 0 % | TEC peak 55.1 °C |
| 300 | P with selected 100 s gains | 10 | 0 | 5.03 | 37.25 | 0.84 | 13.3 | 4.08 | 0 % | `…192007.csv` |
| 300 | PI, selected gains | 10 | 0.12 | 5.03 | 40.00 | 0.96 | 15.1 | 2.96 | 0 % | TEC peak 55.6 °C (limit 56 °C) |

Saturation = fraction of settled samples with |applied PWM| ≥ 250. Cooling commands are multiplied by the measured ratio r = 5.35 before saturation.

## S18.8 — measured boundary responses (control summary)
100 s waveform-shape trial
| Trial | Run | Fundamental amplitude (°C) | Residual amplitude (°C) |
|---|---|---|---|
| Zero-centered PWM (S18.3) | `data/stage2_T100_raw_20261118_111507.csv` (Ub = 80) | 6.67 | 1.97 |
| Positive-only PWM (S18.4) | `data/arduino_telemetry_20261201_174215.csv` (Ua = 32.3, Ub = 26.0) | 3.23 | 3.15 |

100 s tracking trial (requested 40 ± 16 °C)
| Trial | Run | Mean error (°C) | Fitted / requested amplitude | Phase lag (°) | RMS tracking error (°C) |
|---|---|---|---|---|---|
| Feedforward (S18.6) | `…174215.csv` | +0.55 | 3.23 / 16 | 81.7 | 11.30 |
| P-only (S18.7) | `…174215.csv` | −3.01 | 12.48 / 16 | 36.1 | 7.35 |
| Selected PI (S18.7) | `…174215.csv` | +0.50 | 13.79 / 16 | 36.5 | 6.82 |

Residual amplitude = (max − min)/2 of the fit residual; 100 s P-only 0.66 °C, PI 1.30 °C.
200 s and 300 s: P-only residual 0.63 / 0.42 °C, PI 0.67 / 0.46 °C.

## S19 — simulation comparison (one-lump, χ_h 0.615, χ_c 0.115, r = 5.35, τ = 80 s, T_amb 20.1 °C, saturation ±255, anti-windup)
| Controller | Period (s) | Kp | Ki | | Mean (°C) | Amp. ratio | Lag (°) | RMS err. (°C) | Saturation |
|---|---|---|---|---|---|---|---|---|---|
| P-only | 100 | 10 | 0 | sim | 37.61 | 0.67 | 36.8 | 7.34 | 24 % |
|  |  |  |  | measured | 36.99 | 0.78 | 36.1 | 7.35 | 0 % |
| PI | 100 | 10 | 0.12 | sim | 42.13 | 0.72 | 38.9 | 7.45 | 21 % |
|  |  |  |  | measured | 40.50 | 0.86 | 36.5 | 6.82 | 2.5 % |
| P-only | 200 | 10 | 0 | sim | 37.22 | 0.81 | 19.3 | 4.89 | 0 % |
|  |  |  |  | measured | 37.08 | 0.83 | 18.7 | 4.87 | 0 % |
| PI | 200 | 10 | 0.12 | sim | 40.00 | 0.92 | 22.1 | 4.26 | 0 % |
|  |  |  |  | measured | 40.02 | 0.93 | 20.8 | 4.04 | 0 % |
| P-only | 300 | 10 | 0 | sim | 37.22 | 0.84 | 13.1 | 4.09 | 0 % |
|  |  |  |  | measured | 37.25 | 0.84 | 13.3 | 4.08 | 0 % |
| PI | 300 | 10 | 0.12 | sim | 40.00 | 0.96 | 15.3 | 2.98 | 0 % |
|  |  |  |  | measured | 40.00 | 0.96 | 15.1 | 2.96 | 0 % |

Changing only Ki at 100 s (simulation, Kp = 10): Ki 0 / 0.04 / 0.12 / 0.30 → mean 37.6 / 40.5 / 42.1 / 43.0 °C, amplitude ratio 0.67 / 0.69 / 0.72 / 0.78, lag 36.8 / 37.7 / 38.9 / 40.8°, RMS error 7.34 / 7.06 / 7.45 / 7.99 °C.
Integral action removes the mean offset but does not reduce the lag, and raising Ki lengthens it; the plant lag, not the missing integral term, limits tracking at 100 s.
Simulation vs experiment: agreement within about 1–2 % at 200 s and 300 s; at 100 s the simulation predicts a larger saturation fraction and a lower amplitude ratio than measured (0.67/0.72 vs 0.78/0.86), i.e. the model over-limits the cooling side.
