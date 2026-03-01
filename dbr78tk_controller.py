#!/usr/bin/env python3
"""
DBR78TK Laser Controller UI
Communicates with the Thorlabs DBR78TK/DBR79TK via USB Virtual COM Port.

Requirements:
    pip install pyserial matplotlib

Thermistor note:
    The laser's serial interface accepts temperature in °C.  This UI lets you
    enter a thermistor resistance (Ω); it converts to °C using the NTC Beta
    equation.  If your laser package uses a different thermistor, update the
    three THERMISTOR_* constants near the top of this file.
"""

import math
import threading
import time
from collections import deque

import tkinter as tk
from tkinter import ttk, messagebox

import matplotlib
matplotlib.use('TkAgg')
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

import serial
import serial.tools.list_ports

# ── Thermistor parameters (10 kΩ NTC at 25 °C, typical for butterfly packages)
THERMISTOR_R0   = 10_000.0   # Nominal resistance at reference temperature (Ω)
THERMISTOR_T0   = 298.15     # Reference temperature (K) = 25 °C
THERMISTOR_BETA = 3988.0     # Beta coefficient (K)

# ── Setpoint limits
CURRENT_MIN_MA = 30.0
CURRENT_MAX_MA = 200.0
TEMP_MIN_C     = 15.0
TEMP_MAX_C     = 40.0

# ── Polling / plot settings
POLL_INTERVAL_S = 0.2    # seconds between device reads
PLOT_WINDOW_S   = 120    # seconds of history shown in the live plot


# ─────────────────────────────────────────────────────────────────────────────
# Thermistor conversions
# ─────────────────────────────────────────────────────────────────────────────

def resistance_to_celsius(R: float) -> float:
    """Convert NTC thermistor resistance (Ω) to temperature (°C)."""
    T = 1.0 / (1.0 / THERMISTOR_T0 + math.log(R / THERMISTOR_R0) / THERMISTOR_BETA)
    return T - 273.15


def celsius_to_resistance(T_C: float) -> float:
    """Convert temperature (°C) to NTC thermistor resistance (Ω)."""
    T = T_C + 273.15
    return THERMISTOR_R0 * math.exp(THERMISTOR_BETA * (1.0 / T - 1.0 / THERMISTOR_T0))


# Pre-compute resistance bounds for UI hints
_R_AT_TMAX = celsius_to_resistance(TEMP_MAX_C)   # lower R  →  higher T
_R_AT_TMIN = celsius_to_resistance(TEMP_MIN_C)   # higher R →  lower T


# ─────────────────────────────────────────────────────────────────────────────
# Serial wrapper
# ─────────────────────────────────────────────────────────────────────────────

class LaserController:
    """Thread-safe serial interface for the DBR78TK/DBR79TK laser."""

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 2.0):
        self.ser = serial.Serial(port, baudrate=baudrate, timeout=timeout)
        self._lock = threading.Lock()
        time.sleep(0.5)   # let the device settle after port open

    # ── low-level send/receive ────────────────────────────────────────────────

    def _send(self, cmd: str) -> str:
        """Send a command and return the response line."""
        print(f'[TX] {cmd}')
        with self._lock:
            self.ser.reset_input_buffer()
            self.ser.write((cmd + '\r\n').encode())
            # Read until \n first; if nothing arrives, try reading until \r.
            # (Device may terminate with \r\n or \r only.)
            raw = self.ser.read_until(b'\n')
            if not raw.strip():
                raw = self.ser.read_until(b'\r')
            resp = raw.decode(errors='replace').strip()
            print(f'[RX] {repr(resp)}')
            return resp

    @staticmethod
    def _parse_float(response: str):
        """Extract the float value from a '000: OK:<value>,0x...' response."""
        if not response.startswith('000:'):
            return None
        try:
            # Format: '000: OK:<value>,0x0000'
            value_part = response.split('OK:')[1].split(',')[0].strip()
            return float(value_part)
        except (IndexError, ValueError):
            return None

    # ── commands ─────────────────────────────────────────────────────────────

    def laser_on(self) -> str:
        return self._send('laser on')

    def laser_off(self) -> str:
        return self._send('laser off')

    def set_current(self, amps: float) -> str:
        """Set laser current.  amps must be in Amperes (not mA)."""
        return self._send(f'write_param laser.current {amps:.6f}')

    def read_current(self):
        """Return laser current in Amperes, or None on failure."""
        return self._parse_float(self._send('read_param laser.current'))

    def set_temp_setpoint(self, deg_c: float) -> str:
        return self._send(f'write_param laser_tec_ctrl.setpoint {deg_c:.4f}')

    def read_temp(self):
        """Return laser temperature in °C, or None on failure."""
        return self._parse_float(self._send('read_param laser_tec_ctrl.temperature'))

    def read_laser_state(self):
        """Return laser state integer, or None on failure."""
        v = self._parse_float(self._send('read_param laser_state'))
        return int(v) if v is not None else None

    def close(self):
        try:
            self.laser_off()
        finally:
            self.ser.close()


# ─────────────────────────────────────────────────────────────────────────────
# State → label mapping
# ─────────────────────────────────────────────────────────────────────────────

_STATE_INFO = {
    60: ('ON',              '#27ae60'),
    61: ('OFF',             '#7f8c8d'),
    62: ('OFF (Interlock)', '#e67e22'),
    63: ('OFF (Fault)',     '#c0392b'),
    64: ('Unknown',         '#7f8c8d'),
    65: ('Starting…',       '#2980b9'),
}


# ─────────────────────────────────────────────────────────────────────────────
# GUI
# ─────────────────────────────────────────────────────────────────────────────

class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title('DBR78TK Laser Controller')
        self.resizable(True, True)
        self.protocol('WM_DELETE_WINDOW', self._on_close)

        self._ctrl: 'LaserController | None' = None
        self._laser_is_on: bool = False
        self._polling: bool = False

        self._t_data: deque = deque(maxlen=int(PLOT_WINDOW_S / POLL_INTERVAL_S))
        self._i_data: deque = deque(maxlen=int(PLOT_WINDOW_S / POLL_INTERVAL_S))
        self._temp_data: deque = deque(maxlen=int(PLOT_WINDOW_S / POLL_INTERVAL_S))
        self._t0: float = 0.0

        self._build_ui()

    # ── UI construction ───────────────────────────────────────────────────────

    def _build_ui(self):
        PAD = dict(padx=8, pady=4)

        # ── Connection bar ────────────────────────────────────────────────────
        cf = ttk.LabelFrame(self, text='Connection')
        cf.pack(fill='x', **PAD)

        ttk.Label(cf, text='COM Port:').grid(row=0, column=0, padx=6, pady=6)
        self._port_var = tk.StringVar()
        self._port_cb = ttk.Combobox(cf, textvariable=self._port_var, width=14, state='readonly')
        self._port_cb.grid(row=0, column=1, padx=4)
        self._refresh_ports()

        ttk.Button(cf, text='Refresh', command=self._refresh_ports).grid(row=0, column=2, padx=4)

        self._conn_btn = ttk.Button(cf, text='Connect', command=self._toggle_connect)
        self._conn_btn.grid(row=0, column=3, padx=4)

        self._conn_lbl = ttk.Label(cf, text='● Disconnected', foreground='red')
        self._conn_lbl.grid(row=0, column=4, padx=10)

        # ── Live plots ────────────────────────────────────────────────────────
        pf = ttk.LabelFrame(self, text='Live Data')
        pf.pack(fill='both', expand=True, **PAD)

        self._fig = Figure(figsize=(8, 5), dpi=100)

        self._ax_i = self._fig.add_subplot(2, 1, 1)
        self._ax_i.set_ylabel('Current (mA)')
        self._ax_i.set_xticklabels([])
        self._ax_i.grid(True, alpha=0.35)
        (self._line_i,) = self._ax_i.plot([], [], 'steelblue', linewidth=1.8)

        self._ax_t = self._fig.add_subplot(2, 1, 2)
        self._ax_t.set_xlabel('Time (s)')
        self._ax_t.set_ylabel('Temperature (°C)')
        self._ax_t.grid(True, alpha=0.35)
        (self._line_t,) = self._ax_t.plot([], [], 'tomato', linewidth=1.8)

        self._fig.tight_layout(pad=1.2)

        self._canvas = FigureCanvasTkAgg(self._fig, master=pf)
        self._canvas.draw()
        self._canvas.get_tk_widget().pack(fill='both', expand=True)

        # ── Controls ─────────────────────────────────────────────────────────
        ctl = ttk.LabelFrame(self, text='Controls')
        ctl.pack(fill='x', **PAD)

        # Laser toggle button
        lf = ttk.Frame(ctl)
        lf.grid(row=0, column=0, padx=16, pady=10, sticky='n')

        ttk.Label(lf, text='Laser Enable', font=('TkDefaultFont', 9, 'bold')).grid(
            row=0, column=0, columnspan=2, pady=(0, 4))

        self._laser_btn = tk.Button(
            lf, text='OFF', width=10, height=2,
            font=('TkDefaultFont', 12, 'bold'),
            bg='#c0392b', fg='white',
            activebackground='#e74c3c', activeforeground='white',
            command=self._toggle_laser, state='disabled',
            relief='raised', bd=3,
        )
        self._laser_btn.grid(row=1, column=0, columnspan=2, pady=4)

        self._state_lbl = ttk.Label(lf, text='State: —')
        self._state_lbl.grid(row=2, column=0, columnspan=2)

        ttk.Separator(ctl, orient='vertical').grid(row=0, column=1, sticky='ns', padx=8)

        # Current setpoint
        icf = ttk.Frame(ctl)
        icf.grid(row=0, column=2, padx=12, pady=10, sticky='n')

        ttk.Label(icf, text='Current Setpoint',
                  font=('TkDefaultFont', 9, 'bold')).grid(row=0, column=0, columnspan=3, sticky='w')
        ttk.Label(icf,
                  text=f'Range: {CURRENT_MIN_MA:.0f} – {CURRENT_MAX_MA:.0f} mA',
                  foreground='#7f8c8d').grid(row=1, column=0, columnspan=3, sticky='w')

        self._curr_var = tk.StringVar(value='100.0')
        self._curr_entry = ttk.Entry(icf, textvariable=self._curr_var, width=10)
        self._curr_entry.bind('<Return>', lambda e: self._apply_current())
        self._curr_entry.grid(row=2, column=0, padx=4, pady=4)
        ttk.Label(icf, text='mA').grid(row=2, column=1)
        self._curr_btn = ttk.Button(icf, text='Set', command=self._apply_current,
                                    state='disabled', width=6)
        self._curr_btn.grid(row=2, column=2, padx=4)

        self._curr_status = ttk.Label(icf, text='', width=32)
        self._curr_status.grid(row=3, column=0, columnspan=3, sticky='w')

        ttk.Separator(ctl, orient='vertical').grid(row=0, column=3, sticky='ns', padx=8)

        # Thermistor setpoint
        tf = ttk.Frame(ctl)
        tf.grid(row=0, column=4, padx=12, pady=10, sticky='n')

        ttk.Label(tf, text='Thermistor Setpoint',
                  font=('TkDefaultFont', 9, 'bold')).grid(row=0, column=0, columnspan=3, sticky='w')
        ttk.Label(tf,
                  text=(f'Range: {_R_AT_TMAX:.0f} – {_R_AT_TMIN:.0f} Ω'
                        f'  ({TEMP_MAX_C:.0f} – {TEMP_MIN_C:.0f} °C)'),
                  foreground='#7f8c8d').grid(row=1, column=0, columnspan=3, sticky='w')

        default_r = celsius_to_resistance(25.0)
        self._therm_var = tk.StringVar(value=f'{default_r:.0f}')
        self._therm_entry = ttk.Entry(tf, textvariable=self._therm_var, width=10)
        self._therm_entry.bind('<Return>', lambda e: self._apply_thermistor())
        self._therm_entry.grid(row=2, column=0, padx=4, pady=4)
        ttk.Label(tf, text='Ω').grid(row=2, column=1)
        self._therm_btn = ttk.Button(tf, text='Set', command=self._apply_thermistor,
                                     state='disabled', width=6)
        self._therm_btn.grid(row=2, column=2, padx=4)

        self._therm_status = ttk.Label(tf, text='', width=36)
        self._therm_status.grid(row=3, column=0, columnspan=3, sticky='w')

        # ── Status bar ────────────────────────────────────────────────────────
        self._status = ttk.Label(self, text='Not connected.', relief='sunken', anchor='w')
        self._status.pack(fill='x', padx=8, pady=(0, 6))

    # ── helpers ───────────────────────────────────────────────────────────────

    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        # Include COM11 even if not yet visible in the enumerated list
        if 'COM11' not in ports:
            ports = ['COM11'] + ports
        self._port_cb['values'] = ports
        if self._port_var.get() not in ports:
            self._port_var.set('COM11')

    def _set_controls_enabled(self, enabled: bool):
        state = 'normal' if enabled else 'disabled'
        self._laser_btn.config(state=state)
        self._curr_btn.config(state=state)
        self._therm_btn.config(state=state)

    def _update_laser_btn(self):
        if self._laser_is_on:
            self._laser_btn.config(text='ON', bg='#27ae60', activebackground='#2ecc71')
        else:
            self._laser_btn.config(text='OFF', bg='#c0392b', activebackground='#e74c3c')

    # ── connection ────────────────────────────────────────────────────────────

    def _toggle_connect(self):
        if self._ctrl is None:
            self._connect()
        else:
            self._disconnect()

    def _connect(self):
        port = self._port_var.get()
        if not port:
            messagebox.showerror('Error', 'Select a COM port first.')
            return
        try:
            self._ctrl = LaserController(port)
        except Exception as exc:
            messagebox.showerror('Connection failed', str(exc))
            self._ctrl = None
            return

        # Safety: guarantee laser starts OFF whenever the program connects
        self._ctrl.laser_off()
        self._laser_is_on = False
        self._update_laser_btn()

        self._conn_lbl.config(text='● Connected', foreground='green')
        self._conn_btn.config(text='Disconnect')
        self._set_controls_enabled(True)
        self._status.config(text=f'Connected to {port}  |  Laser OFF')

        self._t0 = time.time()
        self._t_data.clear()
        self._i_data.clear()
        self._temp_data.clear()
        self._polling = True
        threading.Thread(target=self._poll_loop, daemon=True).start()

    def _disconnect(self):
        self._polling = False
        if self._ctrl:
            try:
                self._ctrl.close()   # sends 'laser off' internally
            except Exception:
                pass
            self._ctrl = None

        self._laser_is_on = False
        self._update_laser_btn()
        self._conn_lbl.config(text='● Disconnected', foreground='red')
        self._conn_btn.config(text='Connect')
        self._set_controls_enabled(False)
        self._status.config(text='Disconnected.')

    # ── laser on/off ──────────────────────────────────────────────────────────

    def _toggle_laser(self):
        if self._ctrl is None:
            return
        if self._laser_is_on:
            resp = self._ctrl.laser_off()
            self._laser_is_on = False
            msg = 'Laser OFF'
        else:
            resp = self._ctrl.laser_on()
            self._laser_is_on = True
            msg = 'Laser ON'
        self._update_laser_btn()
        self._status.config(text=f'{msg}  |  Response: {resp}')

    # ── setpoints ─────────────────────────────────────────────────────────────

    def _apply_current(self):
        try:
            val_ma = float(self._curr_var.get())
        except ValueError:
            self._curr_status.config(text='Invalid number.', foreground='red')
            return

        clipped = max(CURRENT_MIN_MA, min(CURRENT_MAX_MA, val_ma))
        note = ''
        if clipped != val_ma:
            note = f' (clipped from {val_ma:.1f})'
            self._curr_var.set(f'{clipped:.1f}')

        # Laser expects current in Amperes
        resp = self._ctrl.set_current(clipped / 1000.0)
        if resp.startswith('000:'):
            self._curr_status.config(
                text=f'Set: {clipped:.1f} mA{note}', foreground='green')
        else:
            self._curr_status.config(text=f'Error: {resp}', foreground='red')

    def _apply_thermistor(self):
        try:
            r_val = float(self._therm_var.get())
        except ValueError:
            self._therm_status.config(text='Invalid number.', foreground='red')
            return
        if r_val <= 0:
            self._therm_status.config(text='Resistance must be > 0 Ω.', foreground='red')
            return

        try:
            temp_c = resistance_to_celsius(r_val)
        except Exception:
            self._therm_status.config(text='Conversion error.', foreground='red')
            return

        clipped = max(TEMP_MIN_C, min(TEMP_MAX_C, temp_c))
        note = ''
        if abs(clipped - temp_c) > 0.01:
            r_clipped = celsius_to_resistance(clipped)
            note = f' (clipped from {temp_c:.2f} °C)'
            self._therm_var.set(f'{r_clipped:.0f}')
            temp_c  = clipped
            r_val   = r_clipped

        resp = self._ctrl.set_temp_setpoint(temp_c)
        if resp.startswith('000:'):
            self._therm_status.config(
                text=f'Set: {r_val:.0f} Ω → {temp_c:.2f} °C{note}', foreground='green')
        else:
            self._therm_status.config(text=f'Error: {resp}', foreground='red')

    # ── polling loop (background thread) ─────────────────────────────────────

    def _poll_loop(self):
        while self._polling:
            t = time.time() - self._t0
            current_a = None
            temp_c    = None
            state     = None
            try:
                current_a = self._ctrl.read_current()
                temp_c    = self._ctrl.read_temp()
                state     = self._ctrl.read_laser_state()
            except Exception:
                pass

            if current_a is not None:
                self._t_data.append(t)
                self._i_data.append(current_a * 1000.0)   # A → mA
            if temp_c is not None:
                self._temp_data.append(temp_c)

            # Dispatch UI update on the main thread
            self.after(0, lambda s=state, c=current_a, tp=temp_c: self._update_display(s, c, tp))
            time.sleep(POLL_INTERVAL_S)

    def _update_display(self, state, current_a, temp_c):
        # State label
        if state in _STATE_INFO:
            label, color = _STATE_INFO[state]
        elif state is not None:
            label, color = f'State {state}', '#7f8c8d'
        else:
            label, color = '—', '#7f8c8d'
        self._state_lbl.config(text=f'State: {label}', foreground=color)

        if len(self._t_data) < 2:
            return

        xs = list(self._t_data)
        x_max = xs[-1]
        x_min = max(0.0, x_max - PLOT_WINDOW_S)

        # Current plot
        ys_i = list(self._i_data)
        self._line_i.set_data(xs, ys_i)
        self._ax_i.set_xlim(x_min, x_max + 2)
        y_lo = min(ys_i) - 5
        y_hi = max(ys_i) + 5
        self._ax_i.set_ylim(max(0.0, y_lo), max(y_hi, y_lo + 20))

        # Temperature plot (shares same x range)
        if len(self._temp_data) == len(self._t_data):
            ys_t = list(self._temp_data)
            self._line_t.set_data(xs, ys_t)
            self._ax_t.set_xlim(x_min, x_max + 2)
            t_lo = min(ys_t) - 1
            t_hi = max(ys_t) + 1
            self._ax_t.set_ylim(t_lo, max(t_hi, t_lo + 2))

        self._canvas.draw_idle()

    # ── window close ──────────────────────────────────────────────────────────

    def _on_close(self):
        """Turn the laser off and release the port before exiting."""
        self._polling = False
        if self._ctrl:
            try:
                self._ctrl.laser_off()
                self._ctrl.ser.close()
            except Exception:
                pass
        self.destroy()


# ─────────────────────────────────────────────────────────────────────────────

if __name__ == '__main__':
    app = App()
    app.mainloop()
