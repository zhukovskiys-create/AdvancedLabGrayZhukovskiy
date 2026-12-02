"""Consistent one- and two-lump TEC control simulation for Module 8.

The program uses the same dimensional variables and controller definitions as
``Lab_6_pi_contribution_rolling_demo.py``.

One-lump process:

    C*dT/dt = P_u(u)*u - H*(T - T_amb),    C = C_T + C_m

Two-lump process:

    C_T*dT/dt   = P_u(u)*u - G*(T - T_m)
    C_m*dT_m/dt = G*(T - T_m) - H*(T_m - T_amb)

The controller always uses the measured temperature: T for the one-lump model
and T_m for the two-lump model.

The TEC coefficient is piecewise: P_u = P_u,h for heating and P_u = P_u,c for
cooling.  Their ratio r = P_u,h/P_u,c = chi_h/chi_c defaults to 2.

    open loop: u = u_user
    feedforward: u_ff = inverse measured steady-state susceptibility curve
    P:         u = Kp*e
    PI:        u = Kp*e + Ki*integral(e dt)
    e = T_set - T_measured

For feedforward, P, and PI, ``T_set = center + amplitude*sin(2*pi*t/period)``.
Negative P/PI commands are multiplied by the measured heating/cooling ratio
before PWM saturation; anti-windup checks that compensated, saturated command.

Run the desktop GUI from this repository root:

    python "Module 8.py"

Run a non-interactive two-lump demonstration and save a PNG:

    python "Module 8.py" --demo

The GUI can run the mathematical model or connect to the Module 7 Arduino
controller over a 9600-baud serial connection. For hardware control, select
"Arduino hardware", choose the board's serial port, connect, then resume.
Start connected and paused with ``python "Module 8.py" --hardware
--port COM3``.

Feedforward interpolates the measured heating and cooling steady-state
susceptibility curves shown in ``steady_state_temperature_vs_signed_pwm.png``.
"""

from __future__ import annotations

import argparse
import base64
from dataclasses import dataclass, replace
import io
import math
import os
from pathlib import Path
import tempfile
import time
import tkinter as tk
from tkinter import messagebox, ttk

import serial
from serial.tools import list_ports


UPDATE_INTERVAL_MS = 50
ARDUINO_REPORT_INTERVAL_S = 5.0
MAX_TEC_VOLTAGE_V = 12.0
MAX_SCHEDULE_STEPS = 8
MAX_SCHEDULE_DURATION_S = 86400
MAX_DIAGNOSTIC_OMEGA_RAD_S = 2.0 * math.pi
MEASURED_COOLING_INTERCEPT_C = 20.8
MEASURED_COOLING_SLOPE_C_PER_PWM = 0.1164
MEASURED_HEATING_INTERCEPT_C = 22.5
MEASURED_HEATING_SLOPE_C_PER_PWM = 0.6160
# Measured scan knots; cooling PWM is signed and negative. Keep the two
# zero-PWM temperatures separate because the measured branches have offsets.
MEASURED_COOLING_CURVE = (
    (10.0, -90.0),
    (12.9, -67.0),
    (16.0, -45.0),
    (18.8, -22.0),
    (20.2, 0.0),
)
# Stage 3 needs setpoints up to 56 C. Append NEW measured steady-state points
# here as (steady_temperature_C, PWM), in increasing order, e.g. (52.0, 50.0).
# Until you do, the feedforward saturates at PWM 40 above 46.9 C.
EXTRA_HEATING_POINTS: tuple = ()
MEASURED_HEATING_CURVE = (
    (22.3, 0.0),
    (28.6, 10.0),
    (34.9, 20.0),
    (41.2, 30.0),
    (46.9, 40.0),
) + tuple(EXTRA_HEATING_POINTS)
# Allowed setpoint window for schedules/sinusoids (Stage 3: 40 +/- 16 C).
SETPOINT_MIN_C = 10.0
SETPOINT_MAX_C = 56.0
MAX_SETPOINT_AMPLITUDE_C = 30.0


@dataclass(frozen=True)
class ModelConfig:
    """Physical, controller, display, and numerical parameters with units."""

    ambient_c: float = 22.0
    initial_c: float = 22.0
    setpoint_c: float = 30.0
    sinusoid_amplitude_c: float = 0.0
    sinusoid_period_s: float = 120.0
    total_capacitance_j_per_c: float = 90.93492469451549
    tec_capacitance_fraction: float = 0.35
    coupling_w_per_c: float = 2.0
    heat_loss_w_per_c: float = 1.1366865586814436
    tec_power_w_per_pwm: float = 0.261437908496732
    heating_to_cooling_ratio: float = 2.0
    measured_cooling_chi_c_per_pwm: float = 0.1164
    measured_heating_chi_c_per_pwm: float = 0.6160
    measured_tau_s: float = 80.0
    diagnostic_ua_pwm: float = 0.0
    diagnostic_ub_pwm: float = 100.0
    diagnostic_omega_rad_s: float = 1.0
    tec_voltage_v: float = 12.0
    tec_resistance_ohm: float = 1.50
    open_loop_pwm: float = 100.0
    kp_pwm_per_c: float = 18.0
    ki_pwm_per_c_s: float = 0.08
    pwm_limit: float = 255.0
    dt_s: float = 0.05
    window_s: float = 180.0
    simulation_speed: float = 10.0
    anti_windup: bool = True

    @property
    def one_lump_capacitance_j_per_c(self) -> float:
        return self.total_capacitance_j_per_c

    @property
    def tec_capacitance_j_per_c(self) -> float:
        return self.tec_capacitance_fraction * self.total_capacitance_j_per_c

    @property
    def measured_capacitance_j_per_c(self) -> float:
        return (1.0 - self.tec_capacitance_fraction) * self.total_capacitance_j_per_c


@dataclass(frozen=True)
class DerivedConstants:
    """One-lump constants inferred from measured susceptibility and time scale."""

    total_capacitance_j_per_c: float
    heat_loss_w_per_c: float
    cooling_power_w_per_pwm: float
    heating_to_cooling_ratio: float


def constants_from_measurements(
    cooling_chi_c_per_pwm: float,
    heating_chi_c_per_pwm: float,
    tau_s: float,
    tec_voltage_v: float,
    tec_resistance_ohm: float,
    full_scale_pwm: float = 255.0,
) -> DerivedConstants:
    """Infer C, H, P_u,c, and r using the simplified TEC heat balance.

    The voltage is the on-state voltage across the TEC. Joule heating at the
    object face is V^2/(2R). Heating/cooling asymmetry separates that term
    from the reversible Peltier term.
    """

    if cooling_chi_c_per_pwm <= 0.0:
        raise ValueError("Measured cooling susceptibility chi_c must be positive.")
    if heating_chi_c_per_pwm <= cooling_chi_c_per_pwm:
        raise ValueError(
            "Measured heating susceptibility chi_h must be greater than chi_c "
            "for this simplified TEC inversion."
        )
    if tau_s <= 0.0:
        raise ValueError("Measured time constant tau must be positive.")
    if not 0.0 < tec_voltage_v <= MAX_TEC_VOLTAGE_V:
        raise ValueError(f"TEC voltage must be between 0 and {MAX_TEC_VOLTAGE_V:g} V.")
    if tec_resistance_ohm <= 0.0:
        raise ValueError("TEC resistance must be positive.")

    ratio = heating_chi_c_per_pwm / cooling_chi_c_per_pwm
    joule_power_w = tec_voltage_v**2 / (2.0 * tec_resistance_ohm)
    peltier_power_w = joule_power_w * (ratio + 1.0) / (ratio - 1.0)
    cooling_power_w = peltier_power_w - joule_power_w
    cooling_power_w_per_pwm = cooling_power_w / full_scale_pwm
    heat_loss_w_per_c = cooling_power_w_per_pwm / cooling_chi_c_per_pwm
    total_capacitance_j_per_c = heat_loss_w_per_c * tau_s
    return DerivedConstants(
        total_capacitance_j_per_c=total_capacitance_j_per_c,
        heat_loss_w_per_c=heat_loss_w_per_c,
        cooling_power_w_per_pwm=cooling_power_w_per_pwm,
        heating_to_cooling_ratio=ratio,
    )


@dataclass
class ModelState:
    """Temperatures and controller memory at the current model time."""

    time_s: float
    tec_temperature_c: float
    measured_temperature_c: float
    integral_error_c_s: float = 0.0


@dataclass(frozen=True)
class StepResult:
    """Values produced by one forward-Euler update."""

    time_s: float
    tec_temperature_c: float
    measured_temperature_c: float
    error_c: float
    p_pwm: float
    i_pwm: float
    applied_pwm: float
    saturated: bool
    feedforward_pwm: float = 0.0
    raw_command_pwm: float = 0.0
    cooling_ratio: float = 1.0
    setpoint_c: float = 0.0
    schedule_step: int = 0


@dataclass(frozen=True)
class ArduinoTelemetry:
    """One validated CSV row from the six-thermistor Arduino sketch."""

    elapsed_ms: int
    operating_state: str
    control_mode: str
    schedule_step: int
    setpoint_center_c: float
    sinusoid_amplitude_c: float
    sinusoid_period_s: float
    setpoint_c: float
    feedforward_pwm: float
    tec_c: float
    rod_temperatures_c: tuple[float, float, float, float, float]
    raw_command_pwm: float
    cooling_ratio: float
    applied_signed_pwm: int
    segment_duration_ms: int = 0
    diagnostic_ua_pwm: float = 0.0
    diagnostic_ub_pwm: float = 0.0
    diagnostic_omega_rad_s: float = 0.0


@dataclass(frozen=True)
class ArduinoScheduleStep:
    duration_s: int
    mean_c: float
    amplitude_c: float
    period_s: float


def serialize_arduino_schedule(
    steps: list[ArduinoScheduleStep],
) -> str:
    if not 1 <= len(steps) <= MAX_SCHEDULE_STEPS:
        raise ValueError(
            f"A schedule must contain between 1 and {MAX_SCHEDULE_STEPS} steps."
        )
    fields = ["SCHEDULE", str(len(steps))]
    for step in steps:
        if not 1 <= step.duration_s <= MAX_SCHEDULE_DURATION_S:
            raise ValueError("Schedule duration is outside the Arduino limits.")
        if (
            not all(
                math.isfinite(value)
                for value in (step.mean_c, step.amplitude_c, step.period_s)
            )
            or step.amplitude_c < 0.0
            or step.amplitude_c > MAX_SETPOINT_AMPLITUDE_C
            or step.period_s < 0.1
            or step.period_s > MAX_SCHEDULE_DURATION_S
            or (
                step.mean_c - step.amplitude_c < SETPOINT_MIN_C
                and not math.isclose(
                    step.mean_c - step.amplitude_c, SETPOINT_MIN_C, abs_tol=1e-9
                )
            )
            or (
                step.mean_c + step.amplitude_c > SETPOINT_MAX_C
                and not math.isclose(
                    step.mean_c + step.amplitude_c, SETPOINT_MAX_C, abs_tol=1e-9
                )
            )
        ):
            raise ValueError("Schedule step parameters are outside the allowed range.")
        fields.extend(
            (
                str(step.duration_s * 1000),
                f"{step.mean_c:.6g}",
                f"{step.amplitude_c:.6g}",
                f"{step.period_s:.6g}",
            )
        )
    return ",".join(fields)


def parse_arduino_data_line(line: str) -> ArduinoTelemetry | None:
    """Parse telemetry rows from current and legacy Arduino firmware."""

    line = line.strip()
    if line in {
        (
            "DATA,elapsed_ms,operating_state,control_mode,run_segment,"
            "segment_duration_ms,segment_mean_C,segment_amplitude_C,"
            "segment_period_s,setpoint_C,feedforward_pwm,tec_C,rod1_C,rod2_C,"
            "rod3_C,rod4_C,rod5_C,raw_controller_pwm,"
            "cooling_compensation_ratio,applied_signed_pwm,diagnostic_ua_pwm,"
            "diagnostic_ub_pwm,diagnostic_omega_rad_s"
        ),
        (
            "DATA,elapsed_ms,operating_state,control_mode,schedule_step,"
            "setpoint_center_C,sinusoid_amplitude_C,sinusoid_period_s,setpoint_C,"
            "feedforward_pwm,tec_C,rod1_C,rod2_C,rod3_C,rod4_C,rod5_C,"
            "raw_controller_pwm,cooling_compensation_ratio,applied_signed_pwm"
        ),
    }:
        return None
    fields = line.split(",")
    if not fields or fields[0] != "DATA":
        return None
    if len(fields) not in {19, 23}:
        raise ValueError(f"Expected 19 or 23 DATA fields, received {len(fields)}.")

    numeric_indices = (
        (1,) + tuple(range(4, 23)) if len(fields) == 23
        else (1, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18)
    )
    try:
        numeric = {index: float(fields[index]) for index in numeric_indices}
    except ValueError as error:
        raise ValueError("DATA row contains a non-numeric field.") from error
    if not all(math.isfinite(value) for value in numeric.values()):
        raise ValueError("DATA row contains a non-finite field.")

    if len(fields) == 19:
        elapsed_ms = numeric[1]
        schedule_step = numeric[4]
        segment_duration_ms = 0
        center = numeric[5]
        amplitude = numeric[6]
        period = numeric[7]
        setpoint = numeric[8]
        feedforward = numeric[9]
        tec_c = numeric[10]
        rods = tuple(numeric[index] for index in range(11, 16))
        raw_command = numeric[16]
        cooling_ratio = numeric[17]
        applied_pwm = numeric[18]
        diagnostic_ua = diagnostic_ub = diagnostic_omega = 0.0
        valid_states = {"RUNNING", "PAUSED", "SHUTDOWN"}
        valid_modes = {"open_loop", "feedforward", "p", "pi"}
        schedule_valid = schedule_step >= 0 and schedule_step.is_integer()
        period_valid = period > 0.0
    else:
        elapsed_ms = numeric[1]
        schedule_step = numeric[4]
        segment_duration = numeric[5]
        center = numeric[6]
        amplitude = numeric[7]
        period = numeric[8]
        setpoint = numeric[9]
        feedforward = numeric[10]
        tec_c = numeric[11]
        rods = tuple(numeric[index] for index in range(12, 17))
        raw_command = numeric[17]
        cooling_ratio = numeric[18]
        applied_pwm = numeric[19]
        diagnostic_ua = numeric[20]
        diagnostic_ub = numeric[21]
        diagnostic_omega = numeric[22]
        valid_states = {"RUNNING", "PAUSED", "COMPLETE", "SHUTDOWN"}
        valid_modes = {
            "open_loop", "feedforward", "p", "pi", "raw_sine",
            "raw_offset_sine",
        }
        schedule_valid = (
            schedule_step >= -1
            and schedule_step.is_integer()
            and segment_duration >= 0
            and segment_duration.is_integer()
        )
        segment_duration_ms = int(segment_duration)
        period_valid = (
            period == 0.0 if segment_duration_ms == 0 else period > 0.0
        )

    if (
        elapsed_ms < 0 or not elapsed_ms.is_integer()
        or not schedule_valid or not period_valid
        or amplitude < 0.0 or cooling_ratio <= 0.0
        or not applied_pwm.is_integer() or not -255 <= applied_pwm <= 255
        or fields[2] not in valid_states or fields[3] not in valid_modes
    ):
        raise ValueError("DATA row contains an invalid state, mode, or range.")
    if fields[3] == "raw_sine":
        diagnostics_valid = (
            diagnostic_ua == 0.0
            and 0.0 < diagnostic_ub <= 255.0
            and 0.0 < diagnostic_omega <= 2.0 * math.pi
        )
    elif fields[3] == "raw_offset_sine":
        diagnostics_valid = (
            diagnostic_ua > diagnostic_ub > 0.0
            and diagnostic_ua + diagnostic_ub <= 255.0
            and 0.0 < diagnostic_omega <= 2.0 * math.pi
        )
    else:
        diagnostics_valid = (
            diagnostic_ua == 0.0
            and diagnostic_ub == 0.0
            and diagnostic_omega == 0.0
        )
    if not diagnostics_valid:
        raise ValueError("DATA row contains invalid diagnostic parameters.")
    return ArduinoTelemetry(
        elapsed_ms=int(elapsed_ms),
        operating_state=fields[2],
        control_mode=fields[3],
        schedule_step=int(schedule_step),
        setpoint_center_c=center,
        sinusoid_amplitude_c=amplitude,
        sinusoid_period_s=period,
        setpoint_c=setpoint,
        feedforward_pwm=feedforward,
        tec_c=tec_c,
        rod_temperatures_c=rods,
        raw_command_pwm=raw_command,
        cooling_ratio=cooling_ratio,
        applied_signed_pwm=int(applied_pwm),
        segment_duration_ms=segment_duration_ms,
        diagnostic_ua_pwm=diagnostic_ua,
        diagnostic_ub_pwm=diagnostic_ub,
        diagnostic_omega_rad_s=diagnostic_omega,
    )


def arduino_temperature_legend_labels(
    tec_c: float, rod_temperatures_c: list[list[float]]
) -> tuple[str, str, str, str, str, str]:
    """Build legend text for the latest T0-T5 Arduino readings."""

    temperatures = (tec_c,) + tuple(
        values[-1] if values else math.nan for values in rod_temperatures_c
    )
    return tuple(
        f"T{index} (A{index}): {temperature:.2f} C"
        if math.isfinite(temperature)
        else f"T{index} (A{index}): --"
        for index, temperature in enumerate(temperatures)
    )


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def measured_temperature(state: ModelState, process_mode: str) -> float:
    if process_mode == "one_lump":
        return state.tec_temperature_c
    if process_mode == "two_lump":
        return state.measured_temperature_c
    raise ValueError("process_mode must be 'one_lump' or 'two_lump'")


def validate_diagnostic_mode(config: ModelConfig, controller_mode: str) -> None:
    if controller_mode not in {"raw_sine", "raw_offset_sine"}:
        return
    if not 0.0 < config.diagnostic_ub_pwm <= 255.0:
        raise ValueError("Diagnostic Ub must be between 0 and 255 PWM.")
    if not 0.0 < config.diagnostic_omega_rad_s <= MAX_DIAGNOSTIC_OMEGA_RAD_S:
        raise ValueError("Diagnostic angular frequency must be between 0 and 2π rad/s.")
    if controller_mode == "raw_sine" and config.diagnostic_ua_pwm != 0.0:
        raise ValueError("Raw sine mode requires Ua = 0 PWM.")
    if controller_mode == "raw_offset_sine" and (
        config.diagnostic_ua_pwm <= config.diagnostic_ub_pwm
        or config.diagnostic_ua_pwm + config.diagnostic_ub_pwm > 255.0
    ):
        raise ValueError(
            "Offset sine mode requires Ua > Ub > 0 and Ua + Ub <= 255 PWM."
        )


def controller_command(
    state: ModelState,
    config: ModelConfig,
    process_mode: str,
    controller_mode: str,
    advance_integral: bool = True,
) -> tuple[float, float, float, float, bool, float, float, float, float]:
    """Return error, P/I terms, applied command, saturation and schedule data."""

    validate_diagnostic_mode(config, controller_mode)
    setpoint = scheduled_setpoint(config, state.time_s)
    target_temperature = (
        controller_target_temperature(config, controller_mode)
        if controller_mode == "open_loop"
        else setpoint
    )
    error = target_temperature - measured_temperature(state, process_mode)
    feedforward = invert_measured_steady_state_curve(config, setpoint)

    if controller_mode == "open_loop":
        raw_command = config.open_loop_pwm
        p_term = 0.0
        i_term = 0.0
    elif controller_mode == "feedforward":
        raw_command = feedforward
        p_term = 0.0
        i_term = 0.0
    elif controller_mode in {"raw_sine", "raw_offset_sine"}:
        if controller_mode == "raw_sine":
            raw_command = config.diagnostic_ub_pwm * math.sin(
                config.diagnostic_omega_rad_s * state.time_s
            )
        else:
            raw_command = config.diagnostic_ua_pwm + (
                config.diagnostic_ub_pwm
                * math.sin(config.diagnostic_omega_rad_s * state.time_s)
            )
        p_term = 0.0
        i_term = 0.0
    elif controller_mode in {"p", "pi"}:
        p_term = config.kp_pwm_per_c * error
        if controller_mode == "pi":
            if advance_integral:
                proposed_integral = state.integral_error_c_s + error * config.dt_s
                proposed_i = config.ki_pwm_per_c_s * proposed_integral
                proposed_command = p_term + proposed_i
                proposed_applied = compensate_cooling_command(
                    proposed_command, config.heating_to_cooling_ratio
                )
                drives_farther_into_saturation = (
                    proposed_applied > config.pwm_limit and error > 0.0
                ) or (
                    proposed_applied < -config.pwm_limit and error < 0.0
                )
                if not (config.anti_windup and drives_farther_into_saturation):
                    state.integral_error_c_s = proposed_integral
            i_term = config.ki_pwm_per_c_s * state.integral_error_c_s
        else:
            state.integral_error_c_s = 0.0
            i_term = 0.0
        raw_command = p_term + i_term
    else:
        raise ValueError(
            "controller_mode must be 'open_loop', 'feedforward', 'p', or 'pi'"
        )

    compensated_command = (
        compensate_cooling_command(raw_command, config.heating_to_cooling_ratio)
        if controller_mode in {"p", "pi"}
        else raw_command
    )
    applied = clamp(compensated_command, -config.pwm_limit, config.pwm_limit)
    saturated = not math.isclose(compensated_command, applied)
    return (
        error, p_term, i_term, applied, saturated, feedforward, raw_command,
        config.heating_to_cooling_ratio, setpoint
    )


def compensate_cooling_command(raw_command: float, measured_ratio: float) -> float:
    """Scale negative P/PI output by the measured heating/cooling ratio."""

    return raw_command * measured_ratio if raw_command < 0.0 else raw_command


def scheduled_setpoint(config: ModelConfig, time_s: float) -> float:
    """Return the requested sinusoidal setpoint; set amplitude to zero for DC."""

    return config.setpoint_c + config.sinusoid_amplitude_c * math.sin(
        2.0 * math.pi * time_s / config.sinusoid_period_s
    )


def advance_model(
    state: ModelState,
    config: ModelConfig,
    process_mode: str,
    controller_mode: str,
) -> StepResult:
    """Advance the selected dimensional thermal model by one Euler step."""

    (
        error, p_term, i_term, command, saturated, feedforward, raw_command,
        cooling_ratio, setpoint
    ) = controller_command(
        state, config, process_mode, controller_mode
    )
    tec_power_w = active_tec_coefficient(config, command) * command

    if process_mode == "one_lump":
        capacitance = config.one_lump_capacitance_j_per_c
        heat_loss_w = config.heat_loss_w_per_c * (
            state.tec_temperature_c - config.ambient_c
        )
        dtemperature_dt = (tec_power_w - heat_loss_w) / capacitance
        next_temperature = state.tec_temperature_c + config.dt_s * dtemperature_dt
        state.tec_temperature_c = next_temperature
        state.measured_temperature_c = next_temperature
    else:
        coupling_w = config.coupling_w_per_c * (
            state.tec_temperature_c - state.measured_temperature_c
        )
        measured_heat_loss_w = config.heat_loss_w_per_c * (
            state.measured_temperature_c - config.ambient_c
        )
        dtec_dt = (
            tec_power_w - coupling_w
        ) / config.tec_capacitance_j_per_c
        dmeasured_dt = (
            coupling_w - measured_heat_loss_w
        ) / config.measured_capacitance_j_per_c
        state.tec_temperature_c += config.dt_s * dtec_dt
        state.measured_temperature_c += config.dt_s * dmeasured_dt

    state.time_s += config.dt_s
    return StepResult(
        time_s=state.time_s,
        tec_temperature_c=state.tec_temperature_c,
        measured_temperature_c=state.measured_temperature_c,
        error_c=(
            controller_target_temperature(config, controller_mode)
            if controller_mode == "open_loop"
            else scheduled_setpoint(config, state.time_s)
        ) - measured_temperature(state, process_mode),
        p_pwm=p_term,
        i_pwm=i_term,
        applied_pwm=command,
        saturated=saturated,
        feedforward_pwm=feedforward,
        raw_command_pwm=raw_command,
        cooling_ratio=cooling_ratio,
        setpoint_c=setpoint,
        schedule_step=int(round(state.time_s / config.dt_s)),
    )


def cooling_tec_coefficient(config: ModelConfig) -> float:
    return config.tec_power_w_per_pwm


def heating_tec_coefficient(config: ModelConfig) -> float:
    return config.heating_to_cooling_ratio * cooling_tec_coefficient(config)


def active_tec_coefficient(config: ModelConfig, command: float) -> float:
    if command >= 0.0:
        return heating_tec_coefficient(config)
    return cooling_tec_coefficient(config)


def predicted_open_loop_steady_temperature(config: ModelConfig) -> float:
    """Return the measured steady temperature for the open-loop command."""

    return config.ambient_c + (
        active_tec_coefficient(config, config.open_loop_pwm)
        * config.open_loop_pwm
        / config.heat_loss_w_per_c
    )


def controller_target_temperature(config: ModelConfig, controller_mode: str) -> float:
    """Return the temperature reference used for display and error."""

    if controller_mode == "open_loop":
        return predicted_open_loop_steady_temperature(config)
    return scheduled_setpoint(config, 0.0)


def cooling_susceptibility(config: ModelConfig) -> float:
    return cooling_tec_coefficient(config) / config.heat_loss_w_per_c


def heating_susceptibility(config: ModelConfig) -> float:
    return heating_tec_coefficient(config) / config.heat_loss_w_per_c


def open_loop_susceptibility(config: ModelConfig) -> float:
    """Return the susceptibility for the selected setpoint direction."""

    if config.setpoint_c >= config.ambient_c:
        return heating_susceptibility(config)
    return cooling_susceptibility(config)


def measured_steady_state_temperature(signed_pwm: float) -> float:
    """Evaluate the measured best-fit line for signed PWM."""

    if signed_pwm >= 0.0:
        return (
            MEASURED_HEATING_INTERCEPT_C
            + MEASURED_HEATING_SLOPE_C_PER_PWM * signed_pwm
        )
    return (
        MEASURED_COOLING_INTERCEPT_C
        + MEASURED_COOLING_SLOPE_C_PER_PWM * signed_pwm
    )


def invert_measured_steady_state_curve(
    config: ModelConfig, target_temperature_c: float
) -> float:
    """Interpolate signed PWM from the measured steady-state curve lookup."""

    curve = (
        MEASURED_HEATING_CURVE
        if target_temperature_c >= config.ambient_c
        else MEASURED_COOLING_CURVE
    )
    if target_temperature_c <= curve[0][0]:
        return curve[0][1]
    if target_temperature_c >= curve[-1][0]:
        return curve[-1][1]
    for (low_temp, low_pwm), (high_temp, high_pwm) in zip(curve, curve[1:]):
        if low_temp <= target_temperature_c <= high_temp:
            fraction = (target_temperature_c - low_temp) / (high_temp - low_temp)
            return low_pwm + fraction * (high_pwm - low_pwm)
    raise ValueError("Measured steady-state lookup table is not monotonic.")


def one_lump_time_constant(config: ModelConfig) -> float:
    return config.one_lump_capacitance_j_per_c / config.heat_loss_w_per_c


def two_lump_time_constants(config: ModelConfig) -> tuple[float, float]:
    """Return the fast and slow passive decay times of the two-lump model."""

    rate_sum = (
        config.coupling_w_per_c / config.tec_capacitance_j_per_c
        + (config.coupling_w_per_c + config.heat_loss_w_per_c)
        / config.measured_capacitance_j_per_c
    )
    rate_product = (
        config.coupling_w_per_c
        * config.heat_loss_w_per_c
        / (
            config.tec_capacitance_j_per_c
            * config.measured_capacitance_j_per_c
        )
    )
    discriminant = max(0.0, rate_sum**2 - 4.0 * rate_product)
    fast_rate = 0.5 * (rate_sum + math.sqrt(discriminant))
    slow_rate = 0.5 * (rate_sum - math.sqrt(discriminant))
    return 1.0 / fast_rate, 1.0 / slow_rate


def predicted_p_droop(config: ModelConfig) -> float:
    loop_gain = open_loop_susceptibility(config) * config.kp_pwm_per_c
    return (config.setpoint_c - config.ambient_c) / (1.0 + loop_gain)


def predicted_p_time_constant(config: ModelConfig) -> float:
    tec_coefficient = (
        heating_tec_coefficient(config)
        if config.setpoint_c >= config.ambient_c
        else cooling_tec_coefficient(config)
    )
    return config.one_lump_capacitance_j_per_c / (
        config.heat_loss_w_per_c + tec_coefficient * config.kp_pwm_per_c
    )


def one_lump_pi_damping_ratio(config: ModelConfig) -> float:
    tec_coefficient = (
        heating_tec_coefficient(config)
        if config.setpoint_c >= config.ambient_c
        else cooling_tec_coefficient(config)
    )
    denominator = 2.0 * math.sqrt(
        config.one_lump_capacitance_j_per_c
        * tec_coefficient
        * config.ki_pwm_per_c_s
    )
    if denominator == 0.0:
        return math.inf
    return (
        config.heat_loss_w_per_c
        + tec_coefficient * config.kp_pwm_per_c
    ) / denominator


def two_lump_p_damping_ratio(
    config: ModelConfig, kp_pwm_per_c: float | None = None
) -> float:
    """Return the two-lump damping ratio for open-loop or P dynamics."""

    tec_coefficient = (
        heating_tec_coefficient(config)
        if config.setpoint_c >= config.ambient_c
        else cooling_tec_coefficient(config)
    )
    c_tec = config.tec_capacitance_j_per_c
    c_mass = config.measured_capacitance_j_per_c
    coupling = config.coupling_w_per_c
    heat_loss = config.heat_loss_w_per_c
    kp = config.kp_pwm_per_c if kp_pwm_per_c is None else kp_pwm_per_c
    numerator = c_tec * (coupling + heat_loss) + c_mass * coupling
    denominator = 2.0 * math.sqrt(
        c_tec
        * c_mass
        * coupling
        * (heat_loss + tec_coefficient * kp)
    )
    return numerator / denominator


def two_lump_pi_critical_integral_gain(config: ModelConfig) -> float:
    """Return the Routh-Hurwitz stability boundary for two-lump PI control."""

    tec_coefficient = (
        heating_tec_coefficient(config)
        if config.setpoint_c >= config.ambient_c
        else cooling_tec_coefficient(config)
    )
    c_tec = config.tec_capacitance_j_per_c
    c_mass = config.measured_capacitance_j_per_c
    coupling = config.coupling_w_per_c
    heat_loss = config.heat_loss_w_per_c
    return (
        (c_tec * (coupling + heat_loss) + c_mass * coupling)
        * (heat_loss + tec_coefficient * config.kp_pwm_per_c)
        / (c_tec * c_mass * tec_coefficient)
    )


def damping_description(value: float) -> str:
    if math.isinf(value):
        return "no integral action"
    if value < 1.0 - 1e-9:
        return "underdamped"
    if value > 1.0 + 1e-9:
        return "overdamped"
    return "critically damped"


def validate_config(config: ModelConfig) -> None:
    positive = {
        "total capacitance C": config.total_capacitance_j_per_c,
        "coupling G": config.coupling_w_per_c,
        "heat-loss conductance H": config.heat_loss_w_per_c,
        "PWM limit": config.pwm_limit,
        "Euler time step": config.dt_s,
        "rolling window": config.window_s,
        "simulation speed": config.simulation_speed,
        "sinusoid period": config.sinusoid_period_s,
    }
    for label, value in positive.items():
        if value <= 0.0:
            raise ValueError(f"{label} must be positive.")
    if not 0.0 < config.tec_capacitance_fraction < 1.0:
        raise ValueError("The TEC capacitance fraction C_T/C must be between 0 and 1.")
    if config.tec_power_w_per_pwm < 0.0:
        raise ValueError("TEC coefficient P_u cannot be negative.")
    if config.heating_to_cooling_ratio <= 0.0:
        raise ValueError("Heating/cooling susceptibility ratio r must be positive.")
    if config.kp_pwm_per_c < 0.0 or config.ki_pwm_per_c_s < 0.0:
        raise ValueError("Kp and Ki must be zero or positive.")
    if config.sinusoid_amplitude_c < 0.0:
        raise ValueError("Sinusoid amplitude must be zero or positive.")
    if not 0.0 <= config.diagnostic_ua_pwm <= 255.0:
        raise ValueError("Diagnostic Ua must be between 0 and 255 PWM.")
    if not 0.0 <= config.diagnostic_ub_pwm <= 255.0:
        raise ValueError("Diagnostic Ub must be between 0 and 255 PWM.")
    if not 0.0 < config.diagnostic_omega_rad_s <= MAX_DIAGNOSTIC_OMEGA_RAD_S:
        raise ValueError("Diagnostic angular frequency must be between 0 and 2π rad/s.")
    setpoint_min_c = SETPOINT_MIN_C
    setpoint_max_c = SETPOINT_MAX_C
    lowest_setpoint_c = config.setpoint_c - config.sinusoid_amplitude_c
    highest_setpoint_c = config.setpoint_c + config.sinusoid_amplitude_c
    if (
        (
            lowest_setpoint_c < setpoint_min_c
            and not math.isclose(lowest_setpoint_c, setpoint_min_c, abs_tol=1e-9)
        )
        or (
            highest_setpoint_c > setpoint_max_c
            and not math.isclose(highest_setpoint_c, setpoint_max_c, abs_tol=1e-9)
        )
    ):
        raise ValueError(
            "All setpoints must stay within the measured feedforward range "
            f"({setpoint_min_c:g} to {setpoint_max_c:g} °C)."
        )

    fastest_time = min(
        config.one_lump_capacitance_j_per_c / config.heat_loss_w_per_c,
        config.tec_capacitance_j_per_c / config.coupling_w_per_c,
        config.measured_capacitance_j_per_c
        / (config.coupling_w_per_c + config.heat_loss_w_per_c),
    )
    if config.dt_s > fastest_time / 5.0:
        raise ValueError("Use a time step no larger than one fifth of the fastest thermal time scale.")


def simulate(
    config: ModelConfig,
    process_mode: str,
    controller_mode: str,
    duration_s: float,
) -> list[StepResult]:
    """Return a complete simulation for tests and the non-interactive demo."""

    validate_config(config)
    state = ModelState(0.0, config.initial_c, config.initial_c)
    results: list[StepResult] = []
    while state.time_s < duration_s:
        results.append(advance_model(state, config, process_mode, controller_mode))
    return results


def run_demo(output: Path) -> None:
    """Save a reproducible two-lump PI demonstration plot."""

    os.environ.setdefault(
        "MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "phys39_matplotlib_cache")
    )
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    config = ModelConfig()
    results = simulate(config, "two_lump", "pi", duration_s=600.0)
    times = [row.time_s for row in results]
    tec = [row.tec_temperature_c for row in results]
    measured = [row.measured_temperature_c for row in results]
    commands = [row.applied_pwm for row in results]
    errors = [row.error_c for row in results]

    figure, axes = plt.subplots(3, 1, figsize=(7, 9), sharex=True)
    axes[0].plot(times, tec, color="tab:red", label=r"TEC-side $T$")
    axes[0].plot(times, measured, color="tab:blue", label=r"measured $T_m$")
    axes[0].axhline(config.setpoint_c, color="black", linestyle="--", label="setpoint")
    axes[0].set_ylabel(r"temperature ($^\circ$C)")
    axes[0].legend(loc="best")
    axes[1].plot(times, commands, color="black")
    axes[1].axhline(0.0, color="gray", linewidth=0.8)
    axes[1].set_ylabel("signed PWM")
    axes[2].plot(times, errors, color="tab:green")
    axes[2].axhline(0.0, color="gray", linewidth=0.8)
    axes[2].set_ylabel(r"error ($^\circ$C)")
    axes[2].set_xlabel("time (s)")
    for axis in axes:
        axis.grid(True, alpha=0.25)

    figure.suptitle("Module 6 Part II: dimensional two-lump PI model")
    figure.tight_layout(rect=(0, 0, 1, 0.97))
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=160)
    print(f"Saved demo plot: {output}")
    print(
        "Final state: "
        f"T={tec[-1]:.3f} C; T_m={measured[-1]:.3f} C; "
        f"error={errors[-1]:.3f} C; u={commands[-1]:.3f} PWM"
    )


class ModelingTECGui:
    """Rolling-window GUI for consistent one- and two-lump TEC models."""

    FIELD_SPECS = (
        (r"T_{\mathrm{amb}}", "Ambient temperature", "ambient_c", "°C", -10.0, 60.0, 0.5),
        (r"T_0", "Initial temperature", "initial_c", "°C", -10.0, 60.0, 0.5),
        (r"\bar{T}_{\mathrm{set}}", "Sinusoid center", "setpoint_c", "°C", SETPOINT_MIN_C, SETPOINT_MAX_C, 0.1),
        (r"A_{\mathrm{set}}", "Sinusoid amplitude", "sinusoid_amplitude_c", "°C", 0.0, 30.0, 0.5),
        (r"P_{\mathrm{set}}", "Sinusoid period", "sinusoid_period_s", "s", 1.0, 3600.0, 1.0),
        (r"\chi_c", "Measured cooling susceptibility", "measured_cooling_chi_c_per_pwm", "°C/PWM", 0.01, 0.50, 0.005),
        (r"\chi_h", "Measured heating susceptibility", "measured_heating_chi_c_per_pwm", "°C/PWM", 0.01, 0.75, 0.005),
        (r"\tau", "Measured time constant", "measured_tau_s", "s", 5.0, 500.0, 5.0),
        (r"V_{\mathrm{TEC}}", "On-state voltage across TEC", "tec_voltage_v", "V", 0.1, MAX_TEC_VOLTAGE_V, 0.1),
        (r"R_M", "TEC module resistance", "tec_resistance_ohm", "Ω", 0.1, 5.0, 0.05),
        (r"C", "Total thermal capacitance", "total_capacitance_j_per_c", "J/K", 5.0, 500.0, 5.0),
        (r"C_T/C", "TEC capacitance fraction", "tec_capacitance_fraction", "dimensionless", 0.05, 0.95, 0.05),
        (r"G", "Thermal coupling", "coupling_w_per_c", "W/K", 0.1, 100.0, 1.0),
        (r"H", "Heat-loss conductance", "heat_loss_w_per_c", "W/K", 0.1, 10.0, 0.05),
        (r"P_{u,c}", "Cooling TEC coefficient", "tec_power_w_per_pwm", "W/PWM", 0.01, 0.5, 0.01),
        (r"r", "Heating/cooling ratio", "heating_to_cooling_ratio", "dimensionless", 0.25, 4.0, 0.05),
        (r"u_{\mathrm{user}}", "Open-loop command", "open_loop_pwm", "PWM", -255.0, 255.0, 1.0),
        (r"K_p", "Proportional gain", "kp_pwm_per_c", "PWM/°C", 0.0, 250.0, 1.0),
        (r"K_i", "Integral gain", "ki_pwm_per_c_s", "PWM/(°C s)", 0.0, 5.0, 0.02),
        (r"u_{\max}", "PWM limit", "pwm_limit", "PWM", 1.0, 255.0, 1.0),
        (r"\Delta t", "Euler time step", "dt_s", "s", 0.01, 2.0, 0.01),
        (r"t_{\mathrm{window}}", "Rolling window", "window_s", "s", 30.0, 600.0, 10.0),
        (r"s", "Simulation speed", "simulation_speed", "sim s/real s", 1.0, 50.0, 1.0),
    )

    def __init__(
        self,
        root: tk.Tk,
        hardware_port: str | None = None,
        start_hardware: bool = False,
    ) -> None:
        os.environ.setdefault(
            "MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "phys39_matplotlib_cache")
        )
        import matplotlib

        matplotlib.use("TkAgg")
        matplotlib.rcParams["mathtext.fontset"] = "stix"
        import matplotlib.pyplot as plt
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
        from matplotlib.font_manager import FontProperties
        from matplotlib.mathtext import math_to_image

        self.plt = plt
        self.matplotlib = matplotlib
        self.FigureCanvasTkAgg = FigureCanvasTkAgg
        self.NavigationToolbar2Tk = NavigationToolbar2Tk
        self.FontProperties = FontProperties
        self.math_to_image = math_to_image
        self.math_symbol_images: list[tk.PhotoImage] = []
        self.live_symbol_widgets: dict[str, ttk.Label] = {}
        self.live_value_frames: dict[str, ttk.Frame] = {}
        self.live_symbol_cache: dict[str, tk.PhotoImage] = {}
        self.root = root
        self.root.title("Module 8: TEC Feedforward and Control Models")
        self.root.geometry("1540x940")
        self.root.minsize(1260, 800)

        self.defaults = ModelConfig()
        self.config = self.defaults
        self.process_mode = tk.StringVar(value="one_lump")
        self.controller_mode = tk.StringVar(
            value="pi" if start_hardware else "p"
        )
        self.parameter_source = tk.StringVar(value="measured")
        self.run_mode = tk.StringVar(value="Simulation")
        self.serial_port_name = tk.StringVar()
        self.anti_windup = tk.BooleanVar(value=self.defaults.anti_windup)
        self.mass_temperature_only = tk.BooleanVar(value=False)
        self.entries: dict[str, tk.DoubleVar] = {}
        self.field_widgets: dict[str, tuple[tk.Widget, ...]] = {}
        self.running = False
        self.syncing_derived_fields = False
        self.after_job: str | None = None
        self.arduino_serial: serial.Serial | None = None
        self.arduino_rx_buffer = bytearray()
        self.arduino_integral_error_c_s = 0.0
        self.arduino_last_time_s: float | None = None
        self.arduino_schedule_step = 0
        self.arduino_schedule_steps: list[ArduinoScheduleStep] = []
        self.arduino_schedule_uploaded = False
        self.arduino_schedule_upload_pending = False
        self.arduino_schedule_pending_steps: tuple[
            ArduinoScheduleStep, ...
        ] | None = None
        self.diagnostic_ua_pwm = tk.DoubleVar(
            value=self.defaults.diagnostic_ua_pwm
        )
        self.diagnostic_ub_pwm = tk.DoubleVar(
            value=self.defaults.diagnostic_ub_pwm
        )
        self.diagnostic_omega_rad_s = tk.DoubleVar(
            value=self.defaults.diagnostic_omega_rad_s
        )
        self.rod_temperatures: list[list[float]] = [
            [math.nan] for _ in range(5)
        ]

        self.live_temperature = tk.StringVar()
        self.live_p = tk.StringVar()
        self.live_i = tk.StringVar()
        self.live_error = tk.StringVar()
        self.live_command = tk.StringVar()
        self.live_susceptibility = tk.StringVar()
        self.live_time_scale = tk.StringVar()
        self.live_required_command = tk.StringVar()
        self.live_required_power = tk.StringVar()
        self.live_p_prediction = tk.StringVar()
        self.live_damping = tk.StringVar()
        self.live_status = tk.StringVar()
        self.arduino_status = tk.StringVar(value="Arduino disconnected")
        self.run_button_text = tk.StringVar(value="Resume")

        self._build_layout()
        self._refresh_serial_ports()
        self._reset_experiment()
        for variable in self.entries.values():
            variable.trace_add("write", self._on_parameter_edit)
        for variable in (
            self.diagnostic_ua_pwm,
            self.diagnostic_ub_pwm,
            self.diagnostic_omega_rad_s,
        ):
            variable.trace_add("write", self._on_parameter_edit)
        self.anti_windup.trace_add("write", self._on_parameter_edit)
        self._schedule_next_tick()
        self.root.protocol("WM_DELETE_WINDOW", self._close_window)
        if hardware_port is not None:
            self.run_mode.set("Arduino hardware")
            self._change_run_mode()
            self.serial_port_name.set(hardware_port)
            self._toggle_arduino_connection()
            if start_hardware and self.arduino_serial is not None:
                self._toggle_running()

    def _build_layout(self) -> None:
        outer = ttk.Panedwindow(self.root, orient=tk.HORIZONTAL)
        outer.pack(fill=tk.BOTH, expand=True)
        controls = ttk.Frame(outer, padding=10)
        plots = ttk.Frame(outer, padding=(4, 8, 8, 8))
        # Reserve enough horizontal space for both the sliders and their
        # exact-value entry boxes.  A zero-weight control pane collapses the
        # sliders to zero width on macOS when the plot requests extra space.
        outer.add(controls, weight=2)
        outer.add(plots, weight=3)

        ttk.Label(
            controls,
            text="Consistent one- and two-lump TEC models",
            font=("TkDefaultFont", 14, "bold"),
        ).grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 6))

        row = 1
        ttk.Label(controls, text="Physical model").grid(row=row, column=0, sticky="w")
        process_box = ttk.Combobox(
            controls,
            textvariable=self.process_mode,
            values=("one_lump", "two_lump"),
            state="readonly",
            width=15,
        )
        self.process_mode_box = process_box
        process_box.grid(row=row, column=1, columnspan=2, sticky="ew")
        process_box.bind("<<ComboboxSelected>>", self._change_process)
        row += 1

        self.mass_only_button = ttk.Checkbutton(
            controls,
            text="Plot measured mass T_m only",
            variable=self.mass_temperature_only,
            command=self._draw,
        )
        self.mass_only_button.grid(
            row=row, column=0, columnspan=3, sticky="w", pady=(2, 4)
        )
        row += 1

        ttk.Label(controls, text="Controller").grid(row=row, column=0, sticky="w")
        controller_box = ttk.Combobox(
            controls,
            textvariable=self.controller_mode,
            values=(
                "open_loop", "feedforward", "p", "pi",
                "raw_sine", "raw_offset_sine",
            ),
            state="readonly",
            width=15,
        )
        controller_box.grid(row=row, column=1, columnspan=2, sticky="ew")
        controller_box.bind("<<ComboboxSelected>>", self._change_controller)
        row += 1

        ttk.Label(controls, text="Physical parameters").grid(row=row, column=0, sticky="w")
        parameter_box = ttk.Combobox(
            controls,
            textvariable=self.parameter_source,
            values=("measured", "direct constants"),
            state="readonly",
            width=15,
        )
        parameter_box.grid(row=row, column=1, columnspan=2, sticky="ew")
        parameter_box.bind("<<ComboboxSelected>>", self._change_parameter_source)
        row += 1

        ttk.Label(controls, text="Run mode").grid(row=row, column=0, sticky="w")
        run_mode_box = ttk.Combobox(
            controls,
            textvariable=self.run_mode,
            values=("Simulation", "Arduino hardware"),
            state="readonly",
            width=18,
        )
        run_mode_box.grid(row=row, column=1, columnspan=2, sticky="ew")
        run_mode_box.bind("<<ComboboxSelected>>", self._change_run_mode)
        row += 1

        serial_controls = ttk.Frame(controls)
        serial_controls.grid(row=row, column=0, columnspan=3, sticky="ew", pady=(2, 5))
        ttk.Label(serial_controls, text="Arduino port").pack(side=tk.LEFT)
        self.serial_port_box = ttk.Combobox(
            serial_controls,
            textvariable=self.serial_port_name,
            state="readonly",
            width=12,
        )
        self.serial_port_box.pack(side=tk.LEFT, padx=(5, 2))
        self.serial_refresh_button = ttk.Button(
            serial_controls, text="Refresh", command=self._refresh_serial_ports
        )
        self.serial_refresh_button.pack(side=tk.LEFT, padx=2)
        self.serial_connect_button = ttk.Button(
            serial_controls, text="Connect", command=self._toggle_arduino_connection
        )
        self.serial_connect_button.pack(side=tk.LEFT, padx=2)
        ttk.Button(
            serial_controls,
            text="Build schedule…",
            command=self._open_schedule_builder,
        ).pack(side=tk.RIGHT, padx=2)
        diagnostic_controls = ttk.Frame(controls)
        diagnostic_controls.grid(
            row=row + 1, column=0, columnspan=3, sticky="ew", pady=(1, 3)
        )
        for label, variable in (
            ("Ua (PWM)", self.diagnostic_ua_pwm),
            ("Ub (PWM)", self.diagnostic_ub_pwm),
            ("ω (rad/s)", self.diagnostic_omega_rad_s),
        ):
            ttk.Label(diagnostic_controls, text=label).pack(side=tk.LEFT)
            entry = ttk.Entry(
                diagnostic_controls, textvariable=variable, width=8
            )
            entry.pack(side=tk.LEFT, padx=(2, 8))
            entry.bind("<Return>", self._apply_parameter_edit)
            entry.bind("<KP_Enter>", self._apply_parameter_edit)
        ttk.Label(
            controls, textvariable=self.arduino_status, anchor="w"
        ).grid(row=row + 2, column=0, columnspan=3, sticky="ew")
        row += 3

        for symbol, label, attribute, units, low, high, resolution in self.FIELD_SPECS:
            variable = tk.DoubleVar(value=getattr(self.defaults, attribute))
            self.entries[attribute] = variable
            label_widget = ttk.Frame(controls)
            label_widget.grid(row=row, column=0, sticky="w", pady=1)
            symbol_image = self._render_math_symbol(symbol)
            symbol_box = ttk.Frame(label_widget, width=94, height=26)
            symbol_box.grid(row=0, column=0, sticky="w")
            symbol_box.grid_propagate(False)
            symbol_widget = ttk.Label(symbol_box, image=symbol_image)
            symbol_widget.grid(row=0, column=0, sticky="w")
            description_widget = ttk.Label(label_widget, text=label)
            description_widget.grid(row=0, column=1, sticky="w")
            field = ttk.Frame(controls)
            field.grid(row=row, column=1, sticky="ew", padx=(7, 5))
            field.columnconfigure(0, weight=1)
            slider = tk.Scale(
                field,
                from_=low,
                to=high,
                resolution=resolution,
                orient=tk.HORIZONTAL,
                variable=variable,
                showvalue=False,
                highlightthickness=0,
                length=205,
            )
            slider.grid(row=0, column=0, sticky="ew")
            entry = ttk.Entry(field, textvariable=variable, width=9)
            entry.grid(row=0, column=1, padx=(5, 0))
            entry.bind("<Return>", self._apply_parameter_edit)
            entry.bind("<KP_Enter>", self._apply_parameter_edit)
            units_widget = ttk.Label(controls, text=units)
            units_widget.grid(row=row, column=2, sticky="w")
            self.field_widgets[attribute] = (
                symbol_widget,
                description_widget,
                slider,
                entry,
                units_widget,
            )
            row += 1

        ttk.Checkbutton(
            controls, text="Prevent integral windup", variable=self.anti_windup
        ).grid(row=row, column=0, columnspan=3, sticky="w", pady=(5, 5))
        row += 1

        buttons = ttk.Frame(controls)
        buttons.grid(row=row, column=0, columnspan=3, sticky="ew")
        ttk.Button(
            buttons, textvariable=self.run_button_text, command=self._toggle_running
        ).pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Button(buttons, text="Zero integral", command=self._zero_integral).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(6, 0)
        )
        ttk.Button(buttons, text="Reset experiment", command=self._reset_experiment).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(6, 0)
        )
        row += 1

        ttk.Separator(controls).grid(
            row=row, column=0, columnspan=3, sticky="ew", pady=7
        )
        row += 1
        ttk.Label(
            controls,
            text="Live model and controller values",
            font=("TkDefaultFont", 14, "bold"),
        ).grid(row=row, column=0, columnspan=3, sticky="w", pady=(0, 5))
        row += 1

        live_values = ttk.Frame(controls)
        live_values.grid(row=row, column=0, columnspan=3, sticky="ew")
        left_values = (
            ("temperature", "Temperature", r"T", self.live_temperature),
            ("error", "Error", r"e", self.live_error),
            ("p", "P term", r"u_P", self.live_p),
            ("i", "I term", r"u_I", self.live_i),
            ("command", "Applied", r"u", self.live_command),
        )
        right_values = (
            (
                "susceptibility",
                "Susceptibility",
                r"\chi_c,\ \chi_h",
                self.live_susceptibility,
            ),
            (
                "time_scale",
                "Time scale",
                r"\tau_{\mathrm{OL}},\ \tau_P",
                self.live_time_scale,
            ),
            (
                "required_command",
                "Required command",
                r"u_{\mathrm{ss}}",
                self.live_required_command,
            ),
            (
                "required_power",
                "Required power",
                r"\dot Q_{\mathrm{ss}}",
                self.live_required_power,
            ),
            (
                "p_prediction",
                "Predicted P droop",
                r"\Delta T_{\mathrm{droop}}",
                self.live_p_prediction,
            ),
            ("damping", "Damping ratio", r"\zeta", self.live_damping),
        )
        for column, rows in enumerate((left_values, right_values)):
            for value_row, (key, description, symbol, variable) in enumerate(rows):
                value_frame = ttk.Frame(live_values)
                value_frame.grid(
                    row=value_row,
                    column=column,
                    sticky="w",
                    padx=(0, 12) if column == 0 else 0,
                    pady=1,
                )
                self.live_value_frames[key] = value_frame
                ttk.Label(
                    value_frame,
                    text=description,
                    font=("TkDefaultFont", 12, "bold"),
                    width=17,
                    anchor="w",
                ).pack(side=tk.LEFT)
                symbol_image = self._live_symbol_image(symbol)
                symbol_widget = ttk.Label(value_frame, image=symbol_image)
                symbol_widget.pack(side=tk.LEFT, padx=(5, 2))
                self.live_symbol_widgets[key] = symbol_widget
                ttk.Label(
                    value_frame,
                    textvariable=variable,
                    font=("TkFixedFont", 13, "bold"),
                    width=29,
                    anchor="w",
                ).pack(side=tk.LEFT)
            live_values.columnconfigure(column, weight=1)
        row += 1
        ttk.Label(
            controls,
            textvariable=self.live_status,
            font=("TkDefaultFont", 11, "bold"),
        ).grid(row=row, column=0, columnspan=3, sticky="w", pady=(5, 0))
        row += 1
        controls.columnconfigure(1, weight=1)

        self.figure, (
            self.ax_temperature,
            self.ax_command,
            self.ax_error,
        ) = self.plt.subplots(
            3, 1, figsize=(9, 8), sharex=True
        )
        self.figure.subplots_adjust(
            top=0.67, left=0.11, right=0.75, bottom=0.08, hspace=0.36
        )
        self.left_equations = self.figure.text(
            0.035, 0.98, "", ha="left", va="top", fontsize=16.0, linespacing=1.25
        )
        self.right_equations = self.figure.text(
            0.52, 0.98, "", ha="left", va="top", fontsize=16.0, linespacing=1.25
        )
        self.canvas = self.FigureCanvasTkAgg(self.figure, master=plots)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        toolbar = self.NavigationToolbar2Tk(self.canvas, plots, pack_toolbar=False)
        toolbar.update()
        toolbar.pack(fill=tk.X)
        def position_plot_sash(_event: tk.Event) -> None:
            outer.unbind("<Map>", map_binding)
            self.root.after(100, lambda: outer.sashpos(0, 700))

        map_binding = outer.bind("<Map>", position_plot_sash, add="+")

    def _render_math_symbol(self, expression: str) -> tk.PhotoImage:
        """Render a control symbol with the same math engine as the plots."""

        buffer = io.BytesIO()
        with self.matplotlib.rc_context({"savefig.transparent": True}):
            self.math_to_image(
                f"${expression}$",
                buffer,
                prop=self.FontProperties(size=13.5),
                dpi=120,
                format="png",
                color="black",
            )
        encoded = base64.b64encode(buffer.getvalue()).decode("ascii")
        image = tk.PhotoImage(data=encoded)
        self.math_symbol_images.append(image)
        return image

    def _live_symbol_image(self, expression: str) -> tk.PhotoImage:
        """Return a cached MathText image for a live-value symbol."""

        if expression not in self.live_symbol_cache:
            self.live_symbol_cache[expression] = self._render_math_symbol(expression)
        return self.live_symbol_cache[expression]

    def _set_live_symbol(self, key: str, expression: str) -> None:
        """Change a live-row symbol when the selected process model changes."""

        self.live_symbol_widgets[key].configure(
            image=self._live_symbol_image(expression)
        )

    def _read_config(self) -> ModelConfig:
        values = {
            attribute: float(self.entries[attribute].get())
            for _symbol, _label, attribute, _units, _low, _high, _resolution
            in self.FIELD_SPECS
        }
        values["diagnostic_ua_pwm"] = float(self.diagnostic_ua_pwm.get())
        values["diagnostic_ub_pwm"] = float(self.diagnostic_ub_pwm.get())
        values["diagnostic_omega_rad_s"] = float(
            self.diagnostic_omega_rad_s.get()
        )
        values["anti_windup"] = self.anti_windup.get()
        config = replace(self.defaults, **values)
        if self.parameter_source.get() == "measured":
            derived = constants_from_measurements(
                config.measured_cooling_chi_c_per_pwm,
                config.measured_heating_chi_c_per_pwm,
                config.measured_tau_s,
                config.tec_voltage_v,
                config.tec_resistance_ohm,
            )
            config = replace(
                config,
                total_capacitance_j_per_c=derived.total_capacitance_j_per_c,
                heat_loss_w_per_c=derived.heat_loss_w_per_c,
                tec_power_w_per_pwm=derived.cooling_power_w_per_pwm,
                heating_to_cooling_ratio=derived.heating_to_cooling_ratio,
            )
            self._show_derived_constants(config)
        validate_config(config)
        validate_diagnostic_mode(config, self.controller_mode.get())
        return config

    def _show_derived_constants(self, config: ModelConfig) -> None:
        """Keep the locked direct-constant fields synchronized with measurements."""

        if self.syncing_derived_fields:
            return
        self.syncing_derived_fields = True
        try:
            for attribute in (
                "total_capacitance_j_per_c",
                "heat_loss_w_per_c",
                "tec_power_w_per_pwm",
                "heating_to_cooling_ratio",
            ):
                self.entries[attribute].set(getattr(config, attribute))
        finally:
            self.syncing_derived_fields = False

    def _reset_experiment(self) -> None:
        if self.running:
            self._stop_running()
        self.arduino_integral_error_c_s = 0.0
        try:
            self.config = self._read_config()
        except ValueError as error:
            messagebox.showerror("Check the model parameters", str(error))
            return
        self.state = ModelState(
            0.0, self.config.initial_c, self.config.initial_c, 0.0
        )
        self.arduino_schedule_step = 0
        self.times = [0.0]
        self.tec_temperatures = [self.config.initial_c]
        self.measured_temperatures = [self.config.initial_c]
        self.rod_temperatures = [[math.nan] for _ in range(5)]
        self.p_terms = [0.0]
        self.i_terms = [0.0]
        self.commands = [0.0]
        target_temperature = controller_target_temperature(
            self.config, self.controller_mode.get()
        )
        self.errors = [target_temperature - self.config.initial_c]
        self.latest = self._current_result()
        self.running = False
        self.run_button_text.set("Resume")
        self._draw()

    def _current_result(self) -> StepResult:
        (
            error, p_term, i_term, command, saturated, feedforward,
            raw_command, cooling_ratio, setpoint
        ) = controller_command(
            self.state,
            self.config,
            self.process_mode.get(),
            self.controller_mode.get(),
            advance_integral=False,
        )
        return StepResult(
            self.state.time_s,
            self.state.tec_temperature_c,
            self.state.measured_temperature_c,
            error,
            p_term,
            i_term,
            command,
            saturated,
            feedforward,
            raw_command,
            cooling_ratio,
            setpoint,
            int(round(self.state.time_s / self.config.dt_s)),
        )

    def _change_process(self, _event=None) -> None:
        self._reset_experiment()

    def _change_controller(self, _event=None) -> None:
        self.state.integral_error_c_s = 0.0
        self.arduino_integral_error_c_s = 0.0
        try:
            self.config = self._read_config()
            self.latest = self._current_result()
        except ValueError as error:
            messagebox.showerror("Check the diagnostic parameters", str(error))
            self.controller_mode.set("pi")
            self.config = self._read_config()
            self.latest = self._current_result()
        self._draw()

    def _change_run_mode(self, _event=None) -> None:
        if self.running:
            self._stop_running()
        if self.run_mode.get() == "Arduino hardware":
            self.process_mode.set("one_lump")
        self.arduino_integral_error_c_s = 0.0
        self.arduino_last_time_s = None
        self._reset_experiment()

    def _open_schedule_builder(self) -> None:
        window = tk.Toplevel(self.root)
        window.title("Build Arduino setpoint schedule")
        window.transient(self.root)
        window.grab_set()
        window.columnconfigure(0, weight=1)

        ttk.Label(
            window,
            text=(
                f"Create up to {MAX_SCHEDULE_STEPS} steps. Each setpoint range "
                f"must stay between {SETPOINT_MIN_C:.1f} and {SETPOINT_MAX_C:.1f} °C."
            ),
            wraplength=560,
        ).grid(row=0, column=0, columnspan=5, sticky="w", padx=10, pady=8)

        columns = ("duration", "mean", "amplitude", "period")
        tree = ttk.Treeview(window, columns=columns, show="headings", height=8)
        for column, heading, width in (
            ("duration", "Duration (s)", 100),
            ("mean", "Mean setpoint (°C)", 130),
            ("amplitude", "Amplitude (°C)", 120),
            ("period", "Period (s)", 100),
        ):
            tree.heading(column, text=heading)
            tree.column(column, width=width, anchor="center")
        tree.grid(row=1, column=0, columnspan=5, sticky="nsew", padx=10)
        window.rowconfigure(1, weight=1)

        duration_var = tk.StringVar(value="60")
        mean_var = tk.StringVar(value="30")
        amplitude_var = tk.StringVar(value="0")
        period_var = tk.StringVar(value="120")
        form = ttk.Frame(window)
        form.grid(row=2, column=0, columnspan=5, sticky="ew", padx=10, pady=8)
        for index, (label, variable, width) in enumerate(
            (
                ("Duration (s)", duration_var, 8),
                ("Mean (°C)", mean_var, 8),
                ("Amplitude (°C)", amplitude_var, 8),
                ("Period (s)", period_var, 8),
            )
        ):
            ttk.Label(form, text=label).grid(row=0, column=index * 2, padx=2)
            ttk.Entry(form, textvariable=variable, width=width).grid(
                row=0, column=index * 2 + 1, padx=2
            )

        def refresh_tree() -> None:
            tree.delete(*tree.get_children())
            for index, step in enumerate(self.arduino_schedule_steps):
                tree.insert(
                    "",
                    tk.END,
                    iid=str(index),
                    values=(
                        step.duration_s,
                        f"{step.mean_c:g}",
                        f"{step.amplitude_c:g}",
                        f"{step.period_s:g}",
                    ),
                )

        def select_step(_event=None) -> None:
            selected = tree.selection()
            if not selected:
                return
            step = self.arduino_schedule_steps[int(selected[0])]
            duration_var.set(str(step.duration_s))
            mean_var.set(str(step.mean_c))
            amplitude_var.set(str(step.amplitude_c))
            period_var.set(str(step.period_s))

        def read_step() -> ArduinoScheduleStep:
            try:
                duration_s = int(duration_var.get())
                mean_c = float(mean_var.get())
                amplitude_c = float(amplitude_var.get())
                period_s = float(period_var.get())
            except ValueError as error:
                raise ValueError("Enter numeric values for every schedule field.") from error
            if not all(
                math.isfinite(value)
                for value in (mean_c, amplitude_c, period_s)
            ):
                raise ValueError("Schedule values must be finite.")
            if not 1 <= duration_s <= MAX_SCHEDULE_DURATION_S:
                raise ValueError(
                    f"Duration must be between 1 and {MAX_SCHEDULE_DURATION_S} seconds."
                )
            if amplitude_c < 0.0 or amplitude_c > MAX_SETPOINT_AMPLITUDE_C:
                raise ValueError(
                    f"Amplitude must be between 0 and {MAX_SETPOINT_AMPLITUDE_C:.0f} °C."
                )
            if period_s < 0.1 or period_s > MAX_SCHEDULE_DURATION_S:
                raise ValueError(
                    "Period must be between 0.1 and 86400 seconds."
                )
            lowest_c = mean_c - amplitude_c
            highest_c = mean_c + amplitude_c
            if (
                (
                    lowest_c < SETPOINT_MIN_C
                    and not math.isclose(lowest_c, SETPOINT_MIN_C, abs_tol=1e-9)
                )
                or (
                    highest_c > SETPOINT_MAX_C
                    and not math.isclose(highest_c, SETPOINT_MAX_C, abs_tol=1e-9)
                )
            ):
                raise ValueError(
                    f"Every setpoint in a step must stay between {SETPOINT_MIN_C:.1f} and {SETPOINT_MAX_C:.1f} °C."
                )
            return ArduinoScheduleStep(
                duration_s, mean_c, amplitude_c, period_s
            )

        def add_step() -> None:
            try:
                step = read_step()
            except ValueError as error:
                messagebox.showerror("Invalid schedule step", str(error), parent=window)
                return
            if len(self.arduino_schedule_steps) >= MAX_SCHEDULE_STEPS:
                messagebox.showerror(
                    "Schedule is full",
                    f"The Arduino supports at most {MAX_SCHEDULE_STEPS} steps.",
                    parent=window,
                )
                return
            self.arduino_schedule_steps.append(step)
            self.arduino_schedule_uploaded = False
            self.arduino_schedule_upload_pending = False
            self.arduino_schedule_pending_steps = None
            refresh_tree()

        def update_step() -> None:
            selected = tree.selection()
            if not selected:
                messagebox.showerror(
                    "Select a schedule step",
                    "Select a step before updating it.",
                    parent=window,
                )
                return
            try:
                step = read_step()
            except ValueError as error:
                messagebox.showerror("Invalid schedule step", str(error), parent=window)
                return
            self.arduino_schedule_steps[int(selected[0])] = step
            self.arduino_schedule_uploaded = False
            self.arduino_schedule_upload_pending = False
            self.arduino_schedule_pending_steps = None
            refresh_tree()

        def remove_step() -> None:
            selected = tree.selection()
            if not selected:
                messagebox.showerror(
                    "Select a schedule step",
                    "Select a step before removing it.",
                    parent=window,
                )
                return
            del self.arduino_schedule_steps[int(selected[0])]
            self.arduino_schedule_uploaded = False
            self.arduino_schedule_upload_pending = False
            self.arduino_schedule_pending_steps = None
            refresh_tree()

        def upload_schedule() -> None:
            if self.arduino_serial is None:
                messagebox.showerror(
                    "Connect to the Arduino",
                    "Connect to the Arduino before uploading a schedule.",
                    parent=window,
                )
                return
            if not self.arduino_schedule_steps:
                messagebox.showerror(
                    "Empty schedule",
                    "Add at least one schedule step before uploading.",
                    parent=window,
                )
                return
            if self.running:
                self._stop_running()
            try:
                command = serialize_arduino_schedule(
                    self.arduino_schedule_steps
                )
            except ValueError as error:
                messagebox.showerror("Invalid schedule", str(error), parent=window)
                return
            try:
                self.arduino_serial.write(
                    (command + "\n").encode("ascii")
                )
            except (serial.SerialException, OSError) as error:
                self._handle_arduino_error(error)
                return
            self.arduino_schedule_uploaded = False
            self.arduino_schedule_upload_pending = True
            self.arduino_schedule_pending_steps = tuple(
                self.arduino_schedule_steps
            )
            self.arduino_status.set("Schedule sent; waiting for Arduino acknowledgement")

        tree.bind("<<TreeviewSelect>>", select_step)
        actions = ttk.Frame(window)
        actions.grid(row=3, column=0, columnspan=5, sticky="ew", padx=10, pady=(0, 10))
        ttk.Button(actions, text="Add step", command=add_step).pack(side=tk.LEFT, padx=2)
        ttk.Button(
            actions, text="Update selected", command=update_step
        ).pack(side=tk.LEFT, padx=2)
        ttk.Button(
            actions, text="Remove selected", command=remove_step
        ).pack(side=tk.LEFT, padx=2)
        ttk.Button(
            actions, text="Upload to Arduino", command=upload_schedule
        ).pack(side=tk.RIGHT, padx=2)
        refresh_tree()

    def _refresh_serial_ports(self) -> None:
        ports = [port.device for port in list_ports.comports()]
        self.serial_port_box.configure(values=ports)
        if self.serial_port_name.get() not in ports:
            self.serial_port_name.set(ports[0] if ports else "")
        self.arduino_status.set(
            "Arduino disconnected" if ports else "No serial ports found"
        )

    def _toggle_arduino_connection(self) -> None:
        if self.arduino_serial is not None:
            self._disconnect_arduino()
            return
        port_name = self.serial_port_name.get()
        if not port_name:
            messagebox.showerror(
                "Select an Arduino port",
                "Refresh the port list and select the Arduino port.",
            )
            return
        try:
            self.arduino_serial = serial.Serial(
                port_name, 9600, timeout=0, write_timeout=1
            )
            self.arduino_rx_buffer.clear()
            self.arduino_integral_error_c_s = 0.0
            self.arduino_last_time_s = None
            self.arduino_schedule_uploaded = False
            self.arduino_schedule_upload_pending = False
            self.arduino_schedule_pending_steps = None
            self.arduino_serial.write(b"SET PWM 0 DIR HEAT\n")
            self.arduino_serial.write(
                b"ACTUATOR,PAUSED,pi,0,0,1.0,0,0,0,0\n"
            )
        except (serial.SerialException, OSError) as error:
            if self.arduino_serial is not None:
                self.arduino_serial.close()
                self.arduino_serial = None
            messagebox.showerror("Arduino connection failed", str(error))
            self.arduino_status.set(f"Connection failed: {error}")
            return
        self.serial_connect_button.configure(text="Disconnect")
        self.serial_port_box.configure(state="disabled")
        self.serial_refresh_button.configure(state="disabled")
        self.arduino_status.set(
            f"Connected to {port_name}; waiting for DATA telemetry"
        )

    def _disconnect_arduino(self) -> None:
        self._close_telemetry_log()
        self.running = False
        self.run_button_text.set("Resume")
        connection = self.arduino_serial
        self.arduino_serial = None
        self.arduino_schedule_uploaded = False
        self.arduino_schedule_upload_pending = False
        self.arduino_schedule_pending_steps = None
        disconnect_error: Exception | None = None
        if connection is not None:
            try:
                connection.write(
                    b"ACTUATOR,PAUSED,pi,0,0,1.0,0,0,0,0\n"
                )
                connection.write(b"SET PWM 0 DIR HEAT\n")
            except (serial.SerialException, OSError) as error:
                disconnect_error = error
            try:
                connection.close()
            except (serial.SerialException, OSError) as error:
                if disconnect_error is None:
                    disconnect_error = error
        self.serial_connect_button.configure(text="Connect")
        self.serial_port_box.configure(state="readonly")
        self.serial_refresh_button.configure(state="normal")
        if disconnect_error is not None:
            self.arduino_status.set(
                f"Disconnect safety command failed: {disconnect_error}"
            )
        else:
            self.arduino_status.set("Arduino disconnected")

    def _stop_running(self) -> None:
        self.running = False
        self.run_button_text.set("Resume")
        if self.arduino_serial is not None:
            try:
                self.arduino_serial.write(
                    b"ACTUATOR,PAUSED,pi,0,0,1.0,0,0,0,0\n"
                )
                self.arduino_serial.write(b"SET PWM 0 DIR HEAT\n")
            except (serial.SerialException, OSError) as error:
                self._handle_arduino_error(error)

    def _close_window(self) -> None:
        self._stop_running()
        self._disconnect_arduino()
        if self.after_job is not None:
            self.root.after_cancel(self.after_job)
        self.root.destroy()

    def _change_parameter_source(self, _event=None) -> None:
        """Switch between measured inputs and independently entered constants."""

        self._on_parameter_edit()

    def _zero_integral(self) -> None:
        """Clear controller memory without resetting time or temperature."""

        self.state.integral_error_c_s = 0.0
        self.arduino_integral_error_c_s = 0.0
        self.latest = self._current_result()
        self._draw()

    def _on_parameter_edit(self, *_trace_arguments: str) -> None:
        """Apply valid slider and entry changes without restarting the model."""

        if self.syncing_derived_fields:
            return
        try:
            self.config = self._read_config()
        except (ValueError, tk.TclError):
            return
        if hasattr(self, "state"):
            self.latest = self._current_result()
            self._draw()

    def _apply_parameter_edit(self, _event=None) -> str:
        try:
            self.config = self._read_config()
        except ValueError as error:
            messagebox.showerror("Check the model parameters", str(error))
            return "break"
        self.latest = self._current_result()
        self._draw()
        return "break"

    def _toggle_running(self) -> None:
        if self.running:
            self._stop_running()
        else:
            try:
                self.config = self._read_config()
            except ValueError as error:
                messagebox.showerror("Check the model parameters", str(error))
                return
            if (
                self.run_mode.get() == "Arduino hardware"
                and self.arduino_serial is None
            ):
                messagebox.showerror(
                    "Connect to the Arduino",
                    "Connect to the Arduino before starting hardware control.",
                )
                return
            if (
                self.run_mode.get() == "Arduino hardware"
                and self.controller_mode.get()
                not in {"raw_sine", "raw_offset_sine"}
                and not self.arduino_schedule_uploaded
            ):
                messagebox.showerror(
                    "Upload a schedule first",
                    (
                        "Build and upload a schedule, then wait for the Arduino "
                        "acknowledgement before starting hardware control."
                    ),
                )
                return
            self.running = True
            self.run_button_text.set("Pause")
        self._draw()

    def _schedule_next_tick(self) -> None:
        self.after_job = self.root.after(UPDATE_INTERVAL_MS, self._tick)

    def _tick(self) -> None:
        if self.arduino_serial is not None:
            self._poll_arduino()
        if self.run_mode.get() != "Arduino hardware" and self.running:
            simulated_interval = (
                self.config.simulation_speed * UPDATE_INTERVAL_MS / 1000.0
            )
            steps = max(1, round(simulated_interval / self.config.dt_s))
            for _ in range(steps):
                self.latest = advance_model(
                    self.state,
                    self.config,
                    self.process_mode.get(),
                    self.controller_mode.get(),
                )
                self._record(self.latest)
            self._trim_history()
            self._draw()
        self._schedule_next_tick()

    def _log_telemetry_line(self, line: str) -> None:
        """Append every raw DATA row from the Arduino to a timestamped CSV."""
        if not line.startswith("DATA,"):
            return
        try:
            log = getattr(self, "_telemetry_log", None)
            if log is None:
                name = time.strftime("arduino_telemetry_%Y%m%d_%H%M%S.csv")
                log_dir = Path(__file__).resolve().parent / "data"
                log_dir.mkdir(exist_ok=True)
                path = log_dir / name
                log = open(path, "w", encoding="utf-8", newline="")
                self._telemetry_log = log
                self.arduino_status.set(f"Logging telemetry to {path.name}")
            log.write(line + "\n")
            log.flush()
        except OSError as error:
            self.arduino_status.set(f"Telemetry logging failed: {error}")

    def _close_telemetry_log(self) -> None:
        log = getattr(self, "_telemetry_log", None)
        self._telemetry_log = None
        if log is not None:
            try:
                log.close()
            except OSError:
                pass

    def _poll_arduino(self) -> None:
        connection = self.arduino_serial
        if connection is None:
            return
        try:
            available = connection.in_waiting
            if available:
                self.arduino_rx_buffer.extend(connection.read(available))
            while b"\n" in self.arduino_rx_buffer:
                raw_line, _, remainder = self.arduino_rx_buffer.partition(b"\n")
                self.arduino_rx_buffer = bytearray(remainder)
                line = raw_line.decode("ascii", errors="replace").strip()
                self._log_telemetry_line(line)
                if line.startswith("SCHEDULE_ACK,"):
                    self._handle_schedule_ack(line)
                    continue
                try:
                    telemetry = parse_arduino_data_line(line)
                except ValueError as error:
                    self.arduino_status.set(
                        f"Ignored malformed Arduino DATA row: {error}"
                    )
                    continue
                if telemetry is not None:
                    self._handle_arduino_telemetry(telemetry)
        except (serial.SerialException, OSError) as error:
            self._handle_arduino_error(error)

    def _handle_schedule_ack(self, line: str) -> None:
        fields = line.split(",")
        self.arduino_schedule_upload_pending = False
        pending_steps = self.arduino_schedule_pending_steps
        self.arduino_schedule_pending_steps = None
        if len(fields) == 3 and fields[1] == "OK":
            try:
                uploaded_count = int(fields[2])
            except ValueError:
                self.arduino_schedule_uploaded = False
                self.arduino_status.set(
                    f"Malformed Arduino schedule acknowledgement: {line}"
                )
                return
            if (
                pending_steps is None
                or pending_steps != tuple(self.arduino_schedule_steps)
                or uploaded_count != len(pending_steps)
            ):
                self.arduino_schedule_uploaded = False
                self.arduino_status.set(
                    "Arduino acknowledged a schedule that no longer matches "
                    "the editor; upload the current schedule again."
                )
                return
            self.arduino_schedule_uploaded = True
            self.arduino_status.set(
                f"Arduino accepted {uploaded_count} schedule step(s)"
            )
        elif len(fields) == 3 and fields[1] == "ERROR":
            self.arduino_schedule_uploaded = False
            self.arduino_status.set(f"Arduino rejected schedule: {fields[2]}")
        else:
            self.arduino_schedule_uploaded = False
            self.arduino_status.set(
                f"Malformed Arduino schedule acknowledgement: {line}"
            )

    def _handle_arduino_error(self, error: Exception) -> None:
        self.running = False
        self.run_button_text.set("Resume")
        self._disconnect_arduino()
        self.arduino_status.set(f"Arduino communication error: {error}")
        messagebox.showerror("Arduino communication error", str(error))

    def _handle_arduino_telemetry(self, telemetry: ArduinoTelemetry) -> None:
        if self.run_mode.get() != "Arduino hardware":
            return
        if telemetry.operating_state == "COMPLETE":
            self.running = False
            self.run_button_text.set("Resume")
        time_s = telemetry.elapsed_ms / 1000.0
        if self.arduino_last_time_s is not None:
            elapsed_s = time_s - self.arduino_last_time_s
            if elapsed_s <= 0.0:
                self.arduino_status.set(
                    "Ignored duplicate or out-of-order DATA row"
                )
                return
        else:
            elapsed_s = ARDUINO_REPORT_INTERVAL_S
        self.arduino_last_time_s = time_s
        self.state.time_s = time_s
        self.state.tec_temperature_c = telemetry.tec_c
        self.state.measured_temperature_c = telemetry.tec_c
        self.state.integral_error_c_s = self.arduino_integral_error_c_s

        hardware_config = replace(self.config, dt_s=elapsed_s)
        if telemetry.segment_duration_ms > 0:
            hardware_config = replace(
                hardware_config,
                setpoint_c=telemetry.setpoint_c,
                sinusoid_amplitude_c=0.0,
            )
        (
            error, p_term, i_term, command, saturated, feedforward,
            raw_command, cooling_ratio, setpoint
        ) = controller_command(
            self.state,
            hardware_config,
            "one_lump",
            self.controller_mode.get(),
            advance_integral=self.running
            and telemetry.operating_state != "SHUTDOWN",
        )
        self.arduino_integral_error_c_s = self.state.integral_error_c_s
        if telemetry.operating_state == "SHUTDOWN":
            command = 0.0
        operating_state = (
            "RUNNING"
            if self.running and telemetry.operating_state != "SHUTDOWN"
            else "PAUSED"
        )
        pwm = int(round(command)) if operating_state == "RUNNING" else 0
        schedule_step = self.arduino_schedule_step
        self.arduino_schedule_step += 1
        diagnostic_ua = (
            self.config.diagnostic_ua_pwm
            if self.controller_mode.get() == "raw_offset_sine"
            else 0.0
        )
        diagnostic_ub = (
            self.config.diagnostic_ub_pwm
            if self.controller_mode.get() in {"raw_sine", "raw_offset_sine"}
            else 0.0
        )
        diagnostic_omega = (
            self.config.diagnostic_omega_rad_s
            if self.controller_mode.get() in {"raw_sine", "raw_offset_sine"}
            else 0.0
        )
        command_line = (
            f"ACTUATOR,{operating_state},{self.controller_mode.get()},"
            f"{feedforward:.4f},{raw_command:.4f},{cooling_ratio:.4f},"
            f"{pwm},{diagnostic_ua:.4f},{diagnostic_ub:.4f},"
            f"{diagnostic_omega:.6f}\n"
        )
        try:
            if self.arduino_serial is not None:
                self.arduino_serial.write(command_line.encode("ascii"))
        except (serial.SerialException, OSError) as error:
            self._handle_arduino_error(error)
            return

        self.latest = StepResult(
            time_s,
            telemetry.tec_c,
            telemetry.tec_c,
            error,
            p_term,
            i_term,
            pwm,
            saturated,
            feedforward,
            raw_command,
            cooling_ratio,
            setpoint,
            schedule_step,
        )
        self.times.append(time_s)
        self.tec_temperatures.append(telemetry.tec_c)
        self.measured_temperatures.append(telemetry.tec_c)
        for rod_values, temperature in zip(
            self.rod_temperatures, telemetry.rod_temperatures_c
        ):
            rod_values.append(temperature)
        self.p_terms.append(p_term)
        self.i_terms.append(i_term)
        self.commands.append(pwm)
        self.errors.append(error)
        self._trim_history()
        self._draw()
        status = (
            f"Safety shutdown reported by Arduino at {telemetry.tec_c:.2f} °C"
            if telemetry.operating_state == "SHUTDOWN"
            else f"Arduino DATA received at {time_s:.2f} s"
        )
        self.arduino_status.set(status)

    def _record(self, result: StepResult) -> None:
        self.times.append(result.time_s)
        self.tec_temperatures.append(result.tec_temperature_c)
        self.measured_temperatures.append(result.measured_temperature_c)
        self.p_terms.append(result.p_pwm)
        self.i_terms.append(result.i_pwm)
        self.commands.append(result.applied_pwm)
        self.errors.append(result.error_c)

    def _trim_history(self) -> None:
        earliest = self.state.time_s - 1.2 * self.config.window_s
        first = 0
        while first < len(self.times) - 1 and self.times[first] < earliest:
            first += 1
        if first:
            self.times = self.times[first:]
            self.tec_temperatures = self.tec_temperatures[first:]
            self.measured_temperatures = self.measured_temperatures[first:]
            self.p_terms = self.p_terms[first:]
            self.i_terms = self.i_terms[first:]
            self.commands = self.commands[first:]
            self.errors = self.errors[first:]
            self.rod_temperatures = [
                values[first:] for values in self.rod_temperatures
            ]

    def _draw(self) -> None:
        self._update_field_states()
        for axis in (self.ax_temperature, self.ax_command, self.ax_error):
            axis.clear()
            axis.grid(True, alpha=0.25)

        process = self.process_mode.get()
        controller = self.controller_mode.get()
        target_temperature = (
            controller_target_temperature(self.config, controller)
            if controller == "open_loop"
            else scheduled_setpoint(self.config, self.state.time_s)
        )
        target_label = r"$T_{ss}$" if controller == "open_loop" else r"$T_{set}$"
        if self.run_mode.get() == "Arduino hardware":
            temperature_labels = arduino_temperature_legend_labels(
                self.tec_temperatures[-1], self.rod_temperatures
            )
            self.ax_temperature.plot(
                self.times,
                self.tec_temperatures,
                color="tab:blue",
                linewidth=2,
                label=temperature_labels[0],
            )
            for index, temperatures in enumerate(self.rod_temperatures, start=1):
                self.ax_temperature.plot(
                    self.times,
                    temperatures,
                    linewidth=1,
                    label=temperature_labels[index],
                )
        elif process == "one_lump":
            self.ax_temperature.plot(
                self.times,
                self.tec_temperatures,
                color="tab:blue",
                linewidth=2,
                label=r"$T$",
            )
        else:
            if not self.mass_temperature_only.get():
                self.ax_temperature.plot(
                    self.times,
                    self.tec_temperatures,
                    color="tab:red",
                    linewidth=1.8,
                    label=r"TEC-side $T$",
                )
            self.ax_temperature.plot(
                self.times,
                self.measured_temperatures,
                color="tab:blue",
                linewidth=2,
                label=r"measured $T_m$",
            )
        reference_values = (
            [target_temperature] * len(self.times)
            if controller == "open_loop"
            else [scheduled_setpoint(self.config, time_s) for time_s in self.times]
        )
        self.ax_temperature.plot(
            self.times,
            reference_values,
            color="black",
            linestyle="--",
            linewidth=1,
            label=target_label,
        )
        self.ax_temperature.set_ylabel(r"Temperature ($^\circ$C)")
        self.ax_temperature.legend(
            loc="center left",
            bbox_to_anchor=(1.01, 0.5),
            fontsize=14.0,
            handlelength=2.2,
            borderaxespad=0.25,
        )

        self.ax_command.plot(
            self.times, self.p_terms, color="tab:blue", label=r"$u_P$"
        )
        self.ax_command.plot(
            self.times, self.i_terms, color="tab:orange", label=r"$u_I$"
        )
        self.ax_command.plot(
            self.times, self.commands, color="black", linewidth=2, label=r"applied $u$"
        )
        self.ax_command.axhline(0.0, color="gray", linewidth=0.8)
        self.ax_command.set_ylabel("Signed PWM")
        self.ax_command.legend(
            loc="center left",
            bbox_to_anchor=(1.01, 0.5),
            fontsize=14.0,
            handlelength=2.2,
            borderaxespad=0.25,
        )

        self.ax_error.plot(
            self.times,
            self.errors,
            color="tab:green",
            linewidth=2,
            label=(
                r"$e=T_{ss}-T_{measured}$"
                if controller == "open_loop"
                else r"$e=T_{set}-T_{measured}$"
            ),
        )
        self.ax_error.axhline(0.0, color="gray", linewidth=0.8)
        self.ax_error.set_ylabel(r"Error ($^\circ$C)")
        self.ax_error.set_xlabel("Model time (s)")
        self.ax_error.legend(
            loc="center left",
            bbox_to_anchor=(1.01, 0.5),
            fontsize=14.0,
            handlelength=2.2,
            borderaxespad=0.25,
        )

        left = max(0.0, self.state.time_s - self.config.window_s)
        right = max(self.config.window_s, self.state.time_s)
        self.ax_error.set_xlim(left, right)

        visible_temperatures = [
            value
            for time_s, value in zip(self.times, self.measured_temperatures)
            if time_s >= left
        ]
        if process == "one_lump" or not self.mass_temperature_only.get():
            visible_temperatures.extend(
                value
                for time_s, value in zip(self.times, self.tec_temperatures)
                if time_s >= left
            )
        visible_temperatures.extend((self.config.ambient_c, target_temperature))
        visible_temperatures.extend(
            reference
            for time_s, reference in zip(self.times, reference_values)
            if time_s >= left
        )
        if self.run_mode.get() == "Arduino hardware":
            visible_temperatures.extend(
                temperature
                for values in self.rod_temperatures
                for time_s, temperature in zip(self.times, values)
                if time_s >= left and math.isfinite(temperature)
            )
        low_t = min(visible_temperatures)
        high_t = max(visible_temperatures)
        margin_t = max(1.0, 0.1 * (high_t - low_t))
        self.ax_temperature.set_ylim(low_t - margin_t, high_t + margin_t)

        visible_commands = [0.0]
        for time_s, p_term, i_term, command in zip(
            self.times, self.p_terms, self.i_terms, self.commands
        ):
            if time_s >= left:
                visible_commands.extend((p_term, i_term, command))
        low_u = min(visible_commands)
        high_u = max(visible_commands)
        margin_u = max(1.0, 0.08 * (high_u - low_u))
        self.ax_command.set_ylim(low_u - margin_u, high_u + margin_u)

        visible_errors = [
            value
            for time_s, value in zip(self.times, self.errors)
            if time_s >= left
        ] + [0.0]
        low_e = min(visible_errors)
        high_e = max(visible_errors)
        margin_e = max(0.25, 0.10 * (high_e - low_e))
        self.ax_error.set_ylim(low_e - margin_e, high_e + margin_e)

        cooling_chi = cooling_susceptibility(self.config)
        heating_chi = heating_susceptibility(self.config)
        susceptibility = (
            active_tec_coefficient(self.config, self.config.open_loop_pwm)
            / self.config.heat_loss_w_per_c
            if controller == "open_loop"
            else open_loop_susceptibility(self.config)
        )
        if controller == "open_loop":
            thermal_input = r"P_u(u)u_{user}"
            controller_lines = (
                rf"$u=u_{{user}}={self.config.open_loop_pwm:.3g}\,\mathrm{{PWM}}$",
            )
        elif controller == "feedforward":
            feedforward_pwm = invert_measured_steady_state_curve(
                self.config, self.latest.setpoint_c
            )
            thermal_input = r"P_u(u_{ff})u_{ff}"
            controller_lines = (
                rf"$T_{{ss,c}}={MEASURED_COOLING_INTERCEPT_C:.2f}"
                rf"+{MEASURED_COOLING_SLOPE_C_PER_PWM:.4f}u,\quad u<0$",
                rf"$T_{{ss,h}}={MEASURED_HEATING_INTERCEPT_C:.2f}"
                rf"+{MEASURED_HEATING_SLOPE_C_PER_PWM:.4f}u,\quad u\geq0$",
                rf"$u_{{ff}}={feedforward_pwm:.3g}\,\mathrm{{PWM}}$",
            )
        elif controller in {"raw_sine", "raw_offset_sine"}:
            thermal_input = r"P_u(u)u_d(t)"
            controller_lines = (
                (
                    r"$u_d(t)=U_b\sin(\omega t)$"
                    if controller == "raw_sine"
                    else r"$u_d(t)=U_a+U_b\sin(\omega t)$"
                ),
                rf"$U_a={self.config.diagnostic_ua_pwm:.3g},\quad"
                rf"U_b={self.config.diagnostic_ub_pwm:.3g}\,\mathrm{{PWM}}$",
                rf"$\omega={self.config.diagnostic_omega_rad_s:.3g}\,\mathrm{{rad/s}}$",
            )
        elif controller == "p":
            thermal_input = r"P_u(u)K_p e"
            controller_lines = (
                r"$T_{set}(t)=\bar{T}+A\sin(2\pi t/P)$",
                r"$u_{raw}=K_p e;\quad u=u_{raw}$ if $u_{raw}\geq0$",
                r"$u=r\,u_{raw}$ if $u_{raw}<0$",
            )
        else:
            thermal_input = r"P_u(u)\left(K_p e+K_i\int e\,dt\right)"
            controller_lines = (
                r"$T_{set}(t)=\bar{T}+A\sin(2\pi t/P)$",
                r"$u_{raw}=K_p e+K_i\int e\,dt$",
                r"$u=r\,u_{raw}$ if $u_{raw}<0$; otherwise $u=u_{raw}$",
            )

        if process == "one_lump":
            self.left_equations.set_text(
                r"$\bf{Thermal\ model}$"
                "\n"
                r"$C=C_T+C_m$"
                "\n"
                rf"$C\frac{{dT}}{{dt}}={thermal_input}-H(T-T_{{amb}})$"
                "\n"
                rf"$\chi_c=\frac{{P_{{u,c}}}}{{H}}={cooling_chi:.3g},\quad"
                rf"\chi_h=\frac{{P_{{u,h}}}}{{H}}={heating_chi:.3g}\,^\circ\mathrm{{C/PWM}}$"
                "\n"
                rf"$r=\frac{{\chi_h}}{{\chi_c}}=\frac{{P_{{u,h}}}}{{P_{{u,c}}}}="
                rf"{self.config.heating_to_cooling_ratio:.3g}$"
                "\n"
                rf"$\tau=C/H={one_lump_time_constant(self.config):.3g}\,\mathrm{{s}}$"
            )
        else:
            tau_fast, tau_slow = two_lump_time_constants(self.config)
            self.left_equations.set_text(
                r"$\bf{Thermal\ model}$"
                "\n"
                rf"$C_T\frac{{dT}}{{dt}}={thermal_input}-G(T-T_m)$"
                "\n"
                r"$C_m\frac{dT_m}{dt}=G(T-T_m)-H(T_m-T_{amb})$"
                "\n"
                rf"$\chi_c={cooling_chi:.3g},\quad\chi_h={heating_chi:.3g}"
                r"\,^\circ\mathrm{C/PWM}$"
                "\n"
                rf"$r=\chi_h/\chi_c={self.config.heating_to_cooling_ratio:.3g}$"
                "\n"
                rf"$\tau_{{fast}}={tau_fast:.3g}\,\mathrm{{s}},\quad\tau_{{slow}}={tau_slow:.3g}\,\mathrm{{s}}$"
            )

        right_lines = [r"$\bf{Selected\ controller}$", "", "", *controller_lines]
        zeta: float | None = None
        if process == "one_lump" and controller == "pi":
            zeta = one_lump_pi_damping_ratio(self.config)
            zeta_text = r"\infty" if math.isinf(zeta) else f"{zeta:.3f}"
            right_lines.extend(
                (
                    r"One-lump PI:",
                    r"$\zeta_{1L,PI}=\frac{H+P_uK_p}"
                    r"{2\sqrt{CP_uK_i}}$"
                    rf"$={zeta_text}$ ({damping_description(zeta)})",
                )
            )
        elif process == "two_lump" and controller == "p":
            zeta = two_lump_p_damping_ratio(self.config)
            right_lines.extend(
                (
                    r"Two-lump P:",
                    r"$\zeta_{2L,P}=\frac{C_T(G+H)+C_mG}"
                    r"{2\sqrt{C_TC_mG(H+P_uK_p)}}$"
                    rf"$={zeta:.3f}$ ({damping_description(zeta)})",
                )
            )
        elif process == "two_lump" and controller in {"open_loop", "feedforward"}:
            zeta = two_lump_p_damping_ratio(self.config, kp_pwm_per_c=0.0)
            right_lines.extend(
                (
                    (
                        "Two-lump feedforward:"
                        if controller == "feedforward"
                        else "Two-lump open loop:"
                    ),
                    r"$\zeta_{2L,OL}=\frac{C_T(G+H)+C_mG}"
                    r"{2\sqrt{C_TC_mGH}}$"
                    rf"$={zeta:.3f}$ ({damping_description(zeta)})",
                )
            )
        elif process == "two_lump" and controller == "pi":
            critical_ki = two_lump_pi_critical_integral_gain(self.config)
            integral_ratio = self.config.ki_pwm_per_c_s / critical_ki
            if integral_ratio < 1.0 - 1e-3:
                stability = "stable"
            elif integral_ratio > 1.0 + 1e-3:
                stability = "unstable"
            else:
                stability = "marginal"
            right_lines.extend(
                (
                    r"Two-lump PI stability:",
                    r"$K_{i,crit}=\frac{[C_T(G+H)+C_mG](H+P_uK_p)}"
                    r"{C_TC_mP_u}$",
                    rf"$K_i/K_{{i,crit}}={integral_ratio:.3f}$ ({stability})",
                )
            )
        self.right_equations.set_text("\n".join(right_lines))

        current_measured = measured_temperature(self.state, process)
        if process == "one_lump":
            self._set_live_symbol("temperature", r"T")
            self._set_live_symbol("time_scale", r"\tau_{\mathrm{OL}},\ \tau_P")
            self.live_temperature.set(f"= {self.state.tec_temperature_c:7.2f} °C")
            self.live_time_scale.set(
                f"= {one_lump_time_constant(self.config):.2f}; "
                f"{predicted_p_time_constant(self.config):.2f} s"
            )
        else:
            tau_fast, tau_slow = two_lump_time_constants(self.config)
            self._set_live_symbol("temperature", r"T,\ T_m")
            self._set_live_symbol(
                "time_scale", r"\tau_{\mathrm{fast}},\ \tau_{\mathrm{slow}}"
            )
            self.live_temperature.set(
                f"= {self.state.tec_temperature_c:7.2f}; "
                f"{current_measured:7.2f} °C"
            )
            self.live_time_scale.set(
                f"= {tau_fast:7.2f}; {tau_slow:7.2f} s"
            )
        self.live_error.set(f"= {self.latest.error_c:8.2f} °C")
        self.live_p.set(f"= {self.latest.p_pwm:8.2f} PWM")
        self.live_i.set(f"= {self.latest.i_pwm:8.2f} PWM")
        saturation = " (saturated)" if self.latest.saturated else ""
        self.live_command.set(
            f"= {self.latest.applied_pwm:8.2f} PWM{saturation}"
        )
        if controller == "feedforward":
            self.live_susceptibility.set(
                f"= {MEASURED_COOLING_SLOPE_C_PER_PWM:.4f}; "
                f"{MEASURED_HEATING_SLOPE_C_PER_PWM:.4f} °C/PWM (lookup)"
            )
        else:
            self.live_susceptibility.set(
                f"= {cooling_chi:.2f}; {heating_chi:.2f} °C/PWM"
            )
        delta_t = target_temperature - self.config.ambient_c
        if susceptibility > 0.0:
            required_command = (
                invert_measured_steady_state_curve(
                    self.config, self.latest.setpoint_c
                )
                if controller == "feedforward"
                else delta_t / susceptibility
            )
            self.live_required_command.set(
                (
                    f"= inverse curve: {required_command:7.2f} PWM"
                    if controller == "feedforward"
                    else f"= ΔT/χ = {required_command:7.2f} PWM"
                )
            )
        else:
            self.live_required_command.set("= ΔT/χ = undefined")
        required_power = self.config.heat_loss_w_per_c * delta_t
        self.live_required_power.set(f"= HΔT = {required_power:7.2f} W")
        self.live_p_prediction.set(
            f"= {predicted_p_droop(self.config):7.2f} °C"
        )
        if zeta is None:
            self.live_damping.set("")
            self.live_value_frames["damping"].grid_remove()
        else:
            self.live_value_frames["damping"].grid()
            zeta_display = "∞" if math.isinf(zeta) else f"{zeta:.2f}"
            self.live_damping.set(
                f"= {zeta_display} ({damping_description(zeta)})"
            )
        run_state = "Running" if self.running else "Paused"
        self.live_status.set(
            f"{run_state} | {process.replace('_', ' ')} | "
            f"{controller.replace('_', ' ')} | {self.run_mode.get()} | "
            f"{self.parameter_source.get()}"
        )
        self.canvas.draw_idle()

    def _update_field_states(self) -> None:
        """Disable sliders that do not affect the selected model or controller."""

        process = self.process_mode.get()
        controller = self.controller_mode.get()
        self.process_mode_box.configure(
            state="disabled" if self.run_mode.get() == "Arduino hardware" else "readonly"
        )
        measured_parameters = self.parameter_source.get() == "measured"
        enabled = {
            attribute: True for attribute in self.field_widgets
        }
        enabled["coupling_w_per_c"] = process == "two_lump"
        for attribute in (
            "measured_cooling_chi_c_per_pwm",
            "measured_heating_chi_c_per_pwm",
            "measured_tau_s",
            "tec_voltage_v",
            "tec_resistance_ohm",
        ):
            enabled[attribute] = measured_parameters
        for attribute in (
            "total_capacitance_j_per_c",
            "heat_loss_w_per_c",
            "tec_power_w_per_pwm",
            "heating_to_cooling_ratio",
        ):
            enabled[attribute] = not measured_parameters
        enabled["open_loop_pwm"] = controller == "open_loop"
        enabled["setpoint_c"] = controller != "open_loop"
        enabled["sinusoid_amplitude_c"] = controller != "open_loop"
        enabled["sinusoid_period_s"] = controller != "open_loop"
        enabled["kp_pwm_per_c"] = controller in {"p", "pi"}
        enabled["ki_pwm_per_c_s"] = controller == "pi"

        ki_slider = self.field_widgets["ki_pwm_per_c_s"][2]
        ki_upper = max(5.0, self.entries["ki_pwm_per_c_s"].get())
        if process == "two_lump" and controller == "pi":
            critical_ki = two_lump_pi_critical_integral_gain(self.config)
            ki_upper = max(ki_upper, math.ceil(1.25 * critical_ki))
        ki_slider.configure(to=ki_upper)

        self.mass_only_button.configure(
            state="normal" if process == "two_lump" else "disabled"
        )
        for attribute, widgets in self.field_widgets.items():
            state = "normal" if enabled[attribute] else "disabled"
            for widget in widgets:
                try:
                    if str(widget.cget("state")) != state:
                        widget.configure(state=state)
                except tk.TclError:
                    pass


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Module 8 TEC feedforward, simulation, and Arduino controller"
    )
    parser.add_argument(
        "--demo", action="store_true", help="save a non-interactive two-lump PI plot"
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path(__file__).resolve().parent / "results" / "module_08_tec_demo.png",
        help="output path used with --demo",
    )
    parser.add_argument(
        "--hardware",
        action="store_true",
        help="start the GUI in Arduino hardware mode, paused at zero PWM",
    )
    parser.add_argument(
        "--port",
        help="serial port to connect on startup (requires --hardware), e.g. COM3",
    )
    parser.add_argument(
        "--start",
        action="store_true",
        help="start PI hardware control immediately (requires --hardware and --port)",
    )
    args = parser.parse_args()
    if args.demo:
        run_demo(args.output)
        return
    if args.port and not args.hardware:
        parser.error("--port requires --hardware")
    if args.hardware and not args.port:
        parser.error("--hardware requires --port")
    if args.start and not args.hardware:
        parser.error("--start requires --hardware and --port")

    root = tk.Tk()
    ModelingTECGui(
        root,
        hardware_port=args.port,
        start_hardware=args.start,
    )
    root.mainloop()


if __name__ == "__main__":
    main()
