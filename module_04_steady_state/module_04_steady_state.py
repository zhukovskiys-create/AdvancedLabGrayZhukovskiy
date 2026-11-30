import sys
import re
import csv
import time
from statistics import mean
import serial
import numpy as np
from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout,
                               QHBoxLayout, QGridLayout, QLabel, QSlider, QSpinBox,
                               QRadioButton, QButtonGroup, QGroupBox, QCheckBox,
                               QDoubleSpinBox, QTabWidget)
from PySide6.QtCore import Qt, QTimer
import pyqtgraph as pg

# =============================================================================
# USER CONFIGURATION PARAMETERS
# =============================================================================
SERIAL_PORT = 'COM3'         # Serial port name
BAUD_RATE = 9600             # Baud rate
WINDOW_DURATION = 60.0       # Plot rolling window (seconds)
UPDATE_INTERVAL_MS = 50      # Loop check interval (ms)
TEMP_MIN = 15.0              # Min plot temp (°C)
TEMP_MAX = 45.0              # Max plot temp (°C)
CSV_FILENAME = 'temperature_control_log.csv'

LINE_PATTERN = re.compile(
    r"^Temperature \(C\):\s*([0-9\.-]+),\s*Time \(s\):\s*([0-9\.-]+),\s*PWM:\s*([0-9]+),\s*Heat/Cool:\s*([01])(?:,\s*Safety:.*)?$"
)

STEADY_PERCENTAGES = [0, 25, 50, 75, 100]
DIRECTIONS = ["HEAT", "COOL"]
STEADY_SLOPE_LIMIT_C_PER_S = 0.01
STABLE_WINDOW_SECONDS = 15.0
MIN_STEADY_SAMPLES = 8
MAX_STEADY_SECONDS = 60.0
CSV_STEADY_FILENAME = 'steady_state_temperature_scan.csv'
SUMMARY_FILENAME = 'steady_state_summary.csv'
AUTO_SWEEP_SECONDS = 30.0
AUTO_SWEEP_SEQUENCE = [
    ('HEAT', 0), ('COOL', 0),
    ('HEAT', 25), ('COOL', 25),
    ('HEAT', 50), ('COOL', 50),
    ('HEAT', 75), ('COOL', 75),
    ('HEAT', 100), ('COOL', 100),
]


def calculate_p_control(temp_c, setpoint_c, kp):
    error = setpoint_c - temp_c
    signed_pwm = kp * error
    direction = 'HEAT' if signed_pwm >= 0 else 'COOL'
    pwm = int(max(0, min(255, round(abs(signed_pwm)))))
    return error, direction, pwm


def wait_for_steady_state(ser, direction, target_percent):
    """Send a constant command and return the steady-state temperature for that setting."""
    requested_pwm = int(round((target_percent / 100.0) * 255))
    ser.write(f"SET PWM {requested_pwm} DIR {direction}\n".encode('utf-8'))
    print(f"Requested {direction} at {target_percent}% -> PWM {requested_pwm}")

    samples = []
    start_time = time.monotonic()
    last_log_time = start_time
    start_temp_c = None

    while time.monotonic() - start_time < MAX_STEADY_SECONDS:
        while ser.in_waiting > 0:
            try:
                line = ser.readline().decode('utf-8', errors='ignore').strip()
            except Exception:
                continue

            if not line:
                continue

            match = LINE_PATTERN.match(line)
            if not match:
                continue

            temp_c = float(match.group(1))
            time_s = float(match.group(2))
            actual_pwm = int(match.group(3))
            heat_cool = int(match.group(4))
            if start_temp_c is None:
                start_temp_c = temp_c

            samples.append({
                'time_s': time_s,
                'temp_c': temp_c,
                'actual_pwm': actual_pwm,
                'direction': 'HEAT' if heat_cool == 1 else 'COOL',
            })

        if time.monotonic() - last_log_time >= 2.0 and samples:
            latest = samples[-1]
            print(f"  t={latest['time_s']:.1f}s, temp={latest['temp_c']:.2f}C, actual PWM={latest['actual_pwm']}")
            last_log_time = time.monotonic()

        if len(samples) >= MIN_STEADY_SAMPLES:
            tail = samples[-MIN_STEADY_SAMPLES:]
            tail_start_t = tail[0]['time_s']
            tail_end_t = tail[-1]['time_s']
            if tail_end_t - tail_start_t >= STABLE_WINDOW_SECONDS:
                temps = [pt['temp_c'] for pt in tail]
                slope = (temps[-1] - temps[0]) / max(tail_end_t - tail_start_t, 1e-9)
                spread = max(temps) - min(temps)
                if abs(slope) <= STEADY_SLOPE_LIMIT_C_PER_S and spread <= 0.25:
                    steady_temp = mean(temps)
                    actual_pwm = tail[-1]['actual_pwm']
                    print(f"Steady state reached: {steady_temp:.2f}C with actual PWM {actual_pwm}.")
                    return {
                        'direction': direction,
                        'requested_percent': target_percent,
                        'requested_pwm': requested_pwm,
                        'actual_pwm': actual_pwm,
                        'start_temp_c': start_temp_c if start_temp_c is not None else steady_temp,
                        'steady_temp_c': steady_temp,
                        'time_s': tail_end_t,
                        'wait_time_s': max(tail_end_t - samples[0]['time_s'], 0.0),
                    }

        time.sleep(0.2)

    if samples:
        tail = samples[-MIN_STEADY_SAMPLES:]
        steady_temp = mean(pt['temp_c'] for pt in tail)
        actual_pwm = tail[-1]['actual_pwm']
        print(f"Timed out; using last stable window mean {steady_temp:.2f}C with actual PWM {actual_pwm}.")
        return {
            'direction': direction,
            'requested_percent': target_percent,
            'requested_pwm': requested_pwm,
            'actual_pwm': actual_pwm,
            'start_temp_c': start_temp_c if start_temp_c is not None else steady_temp,
            'steady_temp_c': steady_temp,
            'time_s': tail[-1]['time_s'],
            'wait_time_s': max(tail[-1]['time_s'] - samples[0]['time_s'], 0.0),
        }

    return {
        'direction': direction,
        'requested_percent': target_percent,
        'requested_pwm': requested_pwm,
        'actual_pwm': requested_pwm,
        'start_temp_c': start_temp_c,
        'steady_temp_c': float('nan'),
        'time_s': float('nan'),
        'wait_time_s': 0.0,
    }


def save_summary_csv(results):
    """Write a lab-table style CSV summary matching the expected worksheet format."""
    rows = []
    for direction in DIRECTIONS:
        for percent in STEADY_PERCENTAGES:
            match = next((row for row in results if row['direction'] == direction and row['requested_percent'] == percent), None)
            if match is None:
                continue
            rows.append({
                'Direction': direction,
                'PWM': match['actual_pwm'],
                'Start Temperature (°C)': match.get('start_temp_c', ''),
                'Steady Temperature (°C)': match.get('steady_temp_c', ''),
                'Time Waited (s)': match.get('wait_time_s', 0.0),
                'Notes': '',
            })

    with open(SUMMARY_FILENAME, 'w', newline='') as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=['Direction', 'PWM', 'Start Temperature (°C)', 'Steady Temperature (°C)', 'Time Waited (s)', 'Notes'])
        writer.writeheader()
        writer.writerows(rows)

    print(f"Saved summary table to {SUMMARY_FILENAME}")
    return rows


def summarize_existing_csv(path=CSV_STEADY_FILENAME):
    """Read the saved scan CSV and generate the lab-sheet summary table from it."""
    results = []
    with open(path, newline='') as csv_file:
        reader = csv.DictReader(csv_file)
        for row in reader:
            results.append({
                'direction': row['direction'],
                'requested_percent': int(float(row['requested_percent'])),
                'requested_pwm': int(float(row['requested_pwm'])),
                'actual_pwm': int(float(row['actual_pwm'])),
                'start_temp_c': float(row['start_temp_c']) if row.get('start_temp_c') not in ('', None) else float('nan'),
                'steady_temp_c': float(row['steady_temp_c']) if row.get('steady_temp_c') not in ('', None) else float('nan'),
                'time_s': float(row['time_s']) if row.get('time_s') not in ('', None) else float('nan'),
                'wait_time_s': float(row['wait_time_s']) if row.get('wait_time_s') not in ('', None) else 0.0,
            })
    save_summary_csv(results)
    return results


def run_steady_state_scan():
    """Run the requested 0,25,50,75,100% scan for heating and cooling and save the results."""
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.2)
    time.sleep(2.0)
    ser.reset_input_buffer()
    ser.flush()
    print(f'Connected to {SERIAL_PORT} at {BAUD_RATE} baud')

    results = []
    try:
        for direction in DIRECTIONS:
            for percent in STEADY_PERCENTAGES:
                result = wait_for_steady_state(ser, direction, percent)
                results.append(result)
                print(result)
                time.sleep(1.0)

        with open(CSV_STEADY_FILENAME, 'w', newline='') as csv_file:
            writer = csv.writer(csv_file)
            writer.writerow(['direction', 'requested_percent', 'requested_pwm', 'actual_pwm', 'start_temp_c', 'steady_temp_c', 'time_s', 'wait_time_s'])
            for row in results:
                writer.writerow([
                    row['direction'],
                    row['requested_percent'],
                    row['requested_pwm'],
                    row['actual_pwm'],
                    row.get('start_temp_c', ''),
                    row.get('steady_temp_c', ''),
                    row.get('time_s', ''),
                    row.get('wait_time_s', 0.0),
                ])

        print(f"Saved steady-state scan to {CSV_STEADY_FILENAME}")
        save_summary_csv(results)
        return results
    finally:
        try:
            ser.close()
        except Exception:
            pass


class TECControlGUI(QMainWindow):
    def __init__(self, auto_run=False):
        super().__init__()
        self.setWindowTitle("TEC Temperature Control")
        self.resize(1100, 850)

        # Plot Data Arrays
        self.time_data = []
        self.temp_data = []
        self.pwm_heat_data = []
        self.pwm_cool_data = []
        self.direction_data = []
        self.setpoint_data = []
        self.error_data = []

        # CSV Logging Setup
        self.csv_file = open(CSV_FILENAME, 'a', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        if self.csv_file.tell() == 0:
            self.csv_writer.writerow(['time_s', 'temperature_C', 'pwm', 'heat_cool'])
            self.csv_file.flush()

        # Serial Setup
        try:
            self.ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
            # Discard any buffered startup data from previous runs so the plot starts clean.
            self.ser.reset_input_buffer()
            self.ser.flush()
        except Exception as e:
            print(f"Serial Connection Error on {SERIAL_PORT}: {e}")
            self.ser = None

        # Temperature safety thresholds
        self.SHUTDOWN_TEMP_C = 60.0
        self.RECOVERY_TEMP_C = 55.0
        self.shutdown_latched = False
        self.saved_pwm_value = 0

        # Build GUI Layout
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)

        # --- Section 1: Control Panel ---
        ctrl_layout = QGridLayout()

        # Control mode selector
        mode_box = QGroupBox("Control Mode")
        mode_inner = QHBoxLayout()
        self.radio_manual = QRadioButton("Manual")
        self.radio_p_only = QRadioButton("P-only")
        self.radio_manual.setChecked(True)
        self.control_mode_group = QButtonGroup()
        self.control_mode_group.addButton(self.radio_manual)
        self.control_mode_group.addButton(self.radio_p_only)
        mode_inner.addWidget(self.radio_manual)
        mode_inner.addWidget(self.radio_p_only)
        mode_box.setLayout(mode_inner)

        # Direction Switch (Radio Buttons)
        dir_box = QGroupBox("Direction")
        dir_inner = QHBoxLayout()
        self.radio_heat = QRadioButton("HEAT")
        self.radio_cool = QRadioButton("COOL")
        self.radio_heat.setChecked(True)
        self.dir_group = QButtonGroup()
        self.dir_group.addButton(self.radio_heat)
        self.dir_group.addButton(self.radio_cool)
        dir_inner.addWidget(self.radio_heat)
        dir_inner.addWidget(self.radio_cool)
        dir_box.setLayout(dir_inner)

        # Safety cutoff switch
        safety_box = QGroupBox("Safety")
        safety_inner = QVBoxLayout()
        self.auto_shutdown = QCheckBox("Cutoff at 60°C")
        self.auto_shutdown.setChecked(True)
        safety_inner.addWidget(self.auto_shutdown)
        safety_box.setLayout(safety_inner)

        # Synchronized PWM Slider and Clamped Text Box (0-255)
        pwm_box = QGroupBox("PWM Output (0-255)")
        pwm_inner = QHBoxLayout()
        self.pwm_slider = QSlider(Qt.Horizontal)
        self.pwm_slider.setRange(0, 255)
        self.pwm_spin = QSpinBox()
        self.pwm_spin.setRange(0, 255)

        # Connect Slider and SpinBox to keep them synchronized
        self.pwm_slider.valueChanged.connect(self.pwm_spin.setValue)
        self.pwm_spin.valueChanged.connect(self.pwm_slider.setValue)

        # Command sending signals
        self.pwm_slider.valueChanged.connect(self.send_command)
        self.radio_heat.toggled.connect(self.send_command)

        pwm_inner.addWidget(self.pwm_slider)
        pwm_inner.addWidget(self.pwm_spin)
        pwm_box.setLayout(pwm_inner)

        # P-only controller parameters
        p_box = QGroupBox("P Controller")
        p_inner = QVBoxLayout()
        self.setpoint_spin = QDoubleSpinBox()
        self.setpoint_spin.setRange(-50.0, 150.0)
        self.setpoint_spin.setDecimals(1)
        self.setpoint_spin.setValue(25.0)
        self.setpoint_spin.setSuffix(" °C")
        self.kp_spin = QDoubleSpinBox()
        self.kp_spin.setRange(0.0, 100.0)
        self.kp_spin.setDecimals(2)
        self.kp_spin.setValue(10.0)
        self.kp_spin.setSuffix(" PWM/°C")
        p_inner.addWidget(QLabel("Setpoint"))
        p_inner.addWidget(self.setpoint_spin)
        p_inner.addWidget(QLabel("Kp"))
        p_inner.addWidget(self.kp_spin)
        p_box.setLayout(p_inner)

        # Live Display Labels
        disp_box = QGroupBox("Live Status")
        disp_inner = QVBoxLayout()
        self.lbl_time = QLabel("Time: 0.00 s")
        self.lbl_temp = QLabel("Temp: -- °C")
        self.lbl_pwm = QLabel("PWM: 0")
        self.lbl_dir = QLabel("Dir: HEAT")
        self.lbl_error = QLabel("Error: -- °C")
        disp_inner.addWidget(self.lbl_time)
        disp_inner.addWidget(self.lbl_temp)
        disp_inner.addWidget(self.lbl_pwm)
        disp_inner.addWidget(self.lbl_dir)
        disp_inner.addWidget(self.lbl_error)
        disp_box.setLayout(disp_inner)

        ctrl_layout.addWidget(mode_box, 0, 0)
        ctrl_layout.addWidget(dir_box, 0, 1)
        ctrl_layout.addWidget(safety_box, 0, 2)
        ctrl_layout.addWidget(pwm_box, 1, 0)
        ctrl_layout.addWidget(p_box, 1, 1)
        ctrl_layout.addWidget(disp_box, 1, 2)
        main_layout.addLayout(ctrl_layout)

        self.last_temp_c = None
        self.last_pwm_value = 0
        self.radio_p_only.toggled.connect(self._on_control_mode_changed)
        self.setpoint_spin.valueChanged.connect(self._on_p_parameter_changed)
        self.kp_spin.valueChanged.connect(self._on_p_parameter_changed)
        self._on_control_mode_changed()

        # --- Section 2: Charts ---
        self.chart_tabs = QTabWidget()

        # Temperature and setpoint strip chart
        self.temp_plot = pg.PlotWidget(title="Temperature vs. Arduino Time")
        self.temp_plot.setLabel('left', "Temperature", units="°C")
        self.temp_plot.setLabel('bottom', "Time", units="s")
        self.temp_plot.setYRange(TEMP_MIN, TEMP_MAX)
        self.temp_plot.showGrid(x=True, y=True)
        self.temp_curve = self.temp_plot.plot(pen=pg.mkPen('b', width=2))
        self.setpoint_curve = self.temp_plot.plot(pen=pg.mkPen('g', width=2, style=Qt.DashLine))
        self.chart_tabs.addTab(self.temp_plot, "Temperature")

        # PWM Strip Chart (Red = Heating, Blue = Cooling)
        self.pwm_plot = pg.PlotWidget(title="PWM Output vs. Arduino Time")
        self.pwm_plot.setLabel('left', "PWM Magnitude", units="0-255")
        self.pwm_plot.setLabel('bottom', "Time", units="s")
        self.pwm_plot.setYRange(0, 260)
        self.pwm_plot.showGrid(x=True, y=True)

        self.pwm_heat_curve = self.pwm_plot.plot(pen=pg.mkPen('r', width=2.5), connect='finite')
        self.pwm_cool_curve = self.pwm_plot.plot(pen=pg.mkPen('b', width=2.5), connect='finite')
        self.chart_tabs.addTab(self.pwm_plot, "PWM")

        self.direction_plot = pg.PlotWidget(title="Direction vs. Arduino Time")
        self.direction_plot.setLabel('left', "Direction")
        self.direction_plot.setLabel('bottom', "Time", units="s")
        self.direction_plot.setYRange(-0.2, 1.2)
        self.direction_plot.getAxis('left').setTicks([[(0, 'COOL'), (1, 'HEAT')]])
        self.direction_plot.showGrid(x=True, y=True)
        self.direction_curve = self.direction_plot.plot(pen=pg.mkPen('k', width=2), symbol='o', symbolSize=4)
        self.chart_tabs.addTab(self.direction_plot, "Direction")

        self.error_plot = pg.PlotWidget(title="Setpoint Error vs. Arduino Time")
        self.error_plot.setLabel('left', "Error", units="°C")
        self.error_plot.setLabel('bottom', "Time", units="s")
        self.error_plot.showGrid(x=True, y=True)
        self.error_curve = self.error_plot.plot(pen=pg.mkPen('m', width=2))
        self.chart_tabs.addTab(self.error_plot, "Error")
        main_layout.addWidget(self.chart_tabs, 1)

        # Serial check timer
        self.timer = QTimer()
        self.timer.timeout.connect(self.read_serial_data)
        self.timer.start(UPDATE_INTERVAL_MS)

        # Automatic sweep state
        self.auto_sweep_sequence = list(AUTO_SWEEP_SEQUENCE)
        self.auto_sweep_index = 0
        self.auto_sweep_timer = None
        self.auto_sweep_results = []
        self.auto_sweep_step_start = None
        self.auto_sweep_step_temp = None

        if auto_run:
            self.start_auto_sweep()

    def _on_control_mode_changed(self):
        p_only = self.radio_p_only.isChecked()
        self.pwm_slider.setEnabled(not p_only)
        self.pwm_spin.setEnabled(not p_only)
        self.radio_heat.setEnabled(not p_only)
        self.radio_cool.setEnabled(not p_only)
        self.setpoint_spin.setEnabled(p_only)
        self.kp_spin.setEnabled(p_only)
        self.send_command()

    def _on_p_parameter_changed(self):
        if self.radio_p_only.isChecked():
            self.send_command()

    def send_command(self):
        """Send manual or P-controller PWM and direction to the Arduino."""
        if self.radio_p_only.isChecked():
            if self.last_temp_c is None:
                pwm_val, direction = 0, "HEAT"
            else:
                error, direction, pwm_val = calculate_p_control(
                    self.last_temp_c,
                    self.setpoint_spin.value(),
                    self.kp_spin.value(),
                )
                self.lbl_error.setText(f"Error: {error:.2f} °C")
        else:
            pwm_val = self.pwm_slider.value()
            direction = "HEAT" if self.radio_heat.isChecked() else "COOL"

        if not self.shutdown_latched:
            self.saved_pwm_value = pwm_val

        if self.auto_shutdown.isChecked() and self.shutdown_latched:
            pwm_val = 0

        self.lbl_pwm.setText(f"PWM: {pwm_val}")
        self.lbl_dir.setText(f"Dir: {direction}")

        command_str = f"SET PWM {pwm_val} DIR {direction}\n"
        if self.ser and self.ser.is_open:
            self.ser.write(command_str.encode('utf-8'))

    def read_serial_data(self):
        """Parses incoming measurement lines, logs CSV, and updates displays/plots."""
        if not self.ser or not self.ser.is_open:
            return

        while self.ser.in_waiting > 0:
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
            except Exception:
                continue

            match = LINE_PATTERN.match(line)
            if not match:
                continue

            temp_c = float(match.group(1))
            time_s = float(match.group(2))
            pwm = int(match.group(3))
            heat_cool = int(match.group(4))
            self.last_temp_c = temp_c
            self.last_pwm_value = pwm

            error = self.setpoint_spin.value() - temp_c
            self.lbl_error.setText(f"Error: {error:.2f} °C")

            if self.auto_shutdown.isChecked():
                if temp_c >= self.SHUTDOWN_TEMP_C:
                    if not self.shutdown_latched:
                        self.shutdown_latched = True
                        self.saved_pwm_value = self.pwm_slider.value()
                        print(f"Temperature reached {self.SHUTDOWN_TEMP_C}°C; PWM locked to 0 until it drops below {self.RECOVERY_TEMP_C}°C.")
                    self.pwm_slider.setValue(0)
                elif temp_c <= self.RECOVERY_TEMP_C and self.shutdown_latched:
                    self.shutdown_latched = False
                    restore_value = self.saved_pwm_value
                    self.pwm_slider.setValue(restore_value)
                    print(f"Temperature dropped below {self.RECOVERY_TEMP_C}°C; PWM restored to {restore_value}.")

            if self.radio_p_only.isChecked():
                self.send_command()

            # Print exact formatted line to terminal
            print(f"Temperature (C): {temp_c:.2f}, Time (s): {time_s:.2f}, PWM: {pwm}, Heat/Cool: {heat_cool}")

            # Update CSV
            self.csv_writer.writerow([time_s, temp_c, pwm, heat_cool])
            self.csv_file.flush()

            # Update Live Status Labels
            self.lbl_time.setText(f"Time: {time_s:.2f} s")
            self.lbl_temp.setText(f"Temp: {temp_c:.2f} °C")

            # Store Plot Data
            self.time_data.append(time_s)
            self.temp_data.append(temp_c)
            self.setpoint_data.append(self.setpoint_spin.value())
            self.error_data.append(error)
            self.direction_data.append(heat_cool)

            # Split by direction so the graph shows red for heating and blue for cooling.
            if heat_cool == 1:
                self.pwm_heat_data.append(pwm)
                self.pwm_cool_data.append(np.nan)
            else:
                self.pwm_heat_data.append(np.nan)
                self.pwm_cool_data.append(pwm)

            # Apply rolling window
            cutoff = time_s - WINDOW_DURATION
            while self.time_data and self.time_data[0] < cutoff:
                self.time_data.pop(0)
                self.temp_data.pop(0)
                self.setpoint_data.pop(0)
                self.error_data.pop(0)
                self.direction_data.pop(0)
                self.pwm_heat_data.pop(0)
                self.pwm_cool_data.pop(0)

            # Redraw Plots
            self.temp_curve.setData(self.time_data, self.temp_data)
            self.setpoint_curve.setData(self.time_data, self.setpoint_data)
            self.pwm_heat_curve.setData(self.time_data, self.pwm_heat_data)
            self.pwm_cool_curve.setData(self.time_data, self.pwm_cool_data)
            self.direction_curve.setData(self.time_data, self.direction_data)
            self.error_curve.setData(self.time_data, self.error_data)

            self.temp_plot.setXRange(max(0.0, cutoff), max(WINDOW_DURATION, time_s))
            self.pwm_plot.setXRange(max(0.0, cutoff), max(WINDOW_DURATION, time_s))
            self.direction_plot.setXRange(max(0.0, cutoff), max(WINDOW_DURATION, time_s))
            self.error_plot.setXRange(max(0.0, cutoff), max(WINDOW_DURATION, time_s))

    def start_auto_sweep(self):
        """Run the full steady-state sweep automatically while keeping the live chart visible."""
        self.auto_sweep_results = []
        self.auto_sweep_index = 0
        self._run_next_auto_step()

    def _run_next_auto_step(self):
        if self.auto_sweep_index >= len(self.auto_sweep_sequence):
            self._finish_auto_sweep()
            return

        direction, percent = self.auto_sweep_sequence[self.auto_sweep_index]
        requested_pwm = int(round((percent / 100.0) * 255))
        self.radio_heat.setChecked(direction == 'HEAT')
        self.radio_cool.setChecked(direction == 'COOL')
        self.pwm_slider.setValue(requested_pwm)
        self.send_command()

        self.auto_sweep_step_start = time.monotonic()
        self.auto_sweep_step_temp = self.last_temp_c
        self.auto_sweep_timer = QTimer(self)
        self.auto_sweep_timer.setSingleShot(True)
        self.auto_sweep_timer.timeout.connect(self._capture_auto_step_result)
        self.auto_sweep_timer.start(int(AUTO_SWEEP_SECONDS * 1000))

    def _capture_auto_step_result(self):
        direction, percent = self.auto_sweep_sequence[self.auto_sweep_index]
        requested_pwm = int(round((percent / 100.0) * 255))
        actual_pwm = self.last_pwm_value if self.last_pwm_value is not None else self.pwm_slider.value()

        temp_value = self.last_temp_c if self.last_temp_c is not None else float('nan')
        self.auto_sweep_results.append({
            'direction': direction,
            'requested_percent': percent,
            'requested_pwm': requested_pwm,
            'actual_pwm': actual_pwm,
            'steady_temp_c': temp_value,
            'time_s': time.monotonic() - self.auto_sweep_step_start if self.auto_sweep_step_start is not None else 0.0,
        })

        print(f"Auto-sweep step complete: {direction} @ {percent}% -> actual PWM {actual_pwm}, steady temp {temp_value:.2f}C")
        self.auto_sweep_index += 1
        self._run_next_auto_step()

    def _finish_auto_sweep(self):
        if not self.auto_sweep_results:
            return

        with open(CSV_STEADY_FILENAME, 'w', newline='') as csv_file:
            writer = csv.writer(csv_file)
            writer.writerow(['direction', 'requested_percent', 'requested_pwm', 'actual_pwm', 'steady_temp_c', 'time_s'])
            for row in self.auto_sweep_results:
                writer.writerow([
                    row['direction'],
                    row['requested_percent'],
                    row['requested_pwm'],
                    row['actual_pwm'],
                    row['steady_temp_c'],
                    row['time_s'],
                ])

        print(f"Saved automatic sweep results to {CSV_STEADY_FILENAME}")

    def closeEvent(self, event):
        if self.ser and self.ser.is_open:
            self.ser.close()
        if self.csv_file and not self.csv_file.closed:
            self.csv_file.close()
        event.accept()


if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1].lower() == '--steady':
        run_steady_state_scan()
    elif len(sys.argv) > 1 and sys.argv[1].lower() == '--summary':
        summarize_existing_csv()
    elif len(sys.argv) > 1 and sys.argv[1].lower() == '--auto-sweep':
        app = QApplication(sys.argv)
        window = TECControlGUI(auto_run=True)
        window.show()
        sys.exit(app.exec())
    else:
        app = QApplication(sys.argv)
        window = TECControlGUI()
        window.show()
        sys.exit(app.exec())



import glob
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

# Load all 10 run files and plot each trace individually.
file_paths = sorted(glob.glob("run_*.csv"))
if len(file_paths) < 1:
    raise FileNotFoundError("No run_*.csv files found in the current directory.")

runs_data = []
for path in file_paths[:10]:
    df = pd.read_csv(path)
    if "value" not in df.columns:
        raise ValueError(f"Expected a 'value' column in {path}, but it was not found.")
    runs_data.append(df["value"].to_numpy())

traces = np.array(runs_data)
steps = np.arange(traces.shape[1])

plt.figure(figsize=(12, 7))
for i, trace in enumerate(traces):
    plt.plot(steps, trace, alpha=0.5, linewidth=1.5, label=f"Run {i+1}")

mean_trace = np.mean(traces, axis=0)
std_trace = np.std(traces, axis=0)
plt.plot(steps, mean_trace, color="black", linewidth=2.5, label="Mean Trace")
plt.fill_between(
    steps,
    mean_trace - std_trace,
    mean_trace + std_trace,
    color="black",
    alpha=0.15,
    label="±1 Std Dev",
)

plt.xlabel("Step / Time")
plt.ylabel("Value / Metric")
plt.title("All 10 Run Traces with Mean and Std Dev")
plt.legend(loc="best")
plt.grid(True, linestyle="--", alpha=0.5)
plt.tight_layout()
plt.show()