"""HIL-bench style user interface for the educational drive simulator."""

import math
import csv
import os
import subprocess
import sys
import time
import tkinter as tk
import tkinter.font as tkfont
from tkinter import filedialog, messagebox, simpledialog, ttk
from pathlib import Path

from vfd_sim.engine.hil_engine import (
    CHANNELS, DRIVE, FAULTS, FEEDBACKS, IM_MOTOR, INDEX, JAM_TORQUE, METHODS, MODES, PM_ALIGN, PMSM_MOTOR,
    PWM_METHODS, SENSOR_OFFSET, STATE_TEXT, VHZ_CURVES, HilEngine,
)
from vfd_sim.models.motor_models import Parameter
from vfd_sim.models.motor_config import read_motor_config
from vfd_sim.ui.inverter_view import InverterView


def enable_dpi_awareness():
    """Render text at native resolution on scaled Windows displays instead of bitmap-stretching it."""
    if sys.platform != "win32":
        return
    try:
        import ctypes
        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(2)
        except (AttributeError, OSError):
            ctypes.windll.user32.SetProcessDPIAware()
    except (AttributeError, OSError):
        pass


# ----- theme ---------------------------------------------------------------
from vfd_sim.ui.theme import (
    ACCENT, AXIS, BG, BLUE, BORDER, CYAN, DISABLED, GREEN, GRID, GROUP_FONT, MONO, MONO_BIG, MUTED, ORANGE, PANEL,
    PANEL2, PINK, PURPLE, RED, SCOPE_BG, TEXT, UI_BOLD, UI_FONT, YELLOW, set_app_icon, set_taskbar_identity,
)

STATE_COLORS = {
    "STOPPED": "#8b949e", "FS_WAIT": ORANGE, "FS_DETECT": ORANGE, "FS_SWEEP": ORANGE, "FS_RECOVER": ORANGE,
    "MAGNETIZING": PURPLE, "RUNNING": GREEN, "STOPPING": "#8b949e", "DC_BRAKE": "#8b949e", "EM_WAIT": ORANGE, "EM_ENGAGING": ORANGE, "EM_RELEASING": ORANGE,
    "EM_BRAKE": ORANGE, "TRIPPED": RED,
}
UNIT_TEXT = {"uF": "µF", "kg.m2": "kg·m²", "N.m": "N·m", "N.m.s": "N·m·s", "N.m.s/rad": "N·m·s/rad",
             "N.m/rad": "N·m/rad", "ohm": "Ω"}
STEPS = {"speed_cmd": 10, "prespin": 10, "pwm_freq": 100, "line_voltage": 1, "line_freq": 1, "line_l": 0.05, "sag_depth": 5, "dc_cap": 10, "oc_level": 1,
         "ov_pct": 0.1, "uv_pct": 0.1, "brake_pct": 0.1, "fs_threshold": 1, "fs_level": 1, "torque_ref": 0.5,
         "position_cmd": 0.5, "run_boost": 1, "start_boost": 1, "break_voltage": 1, "slip_comp_gain": 1,
         "if_current": 1, "if_transition": 1, "if_hysteresis": 0.5, "rotor_angle0": 1, "ipd_current": 1,
         "if_ramp_period": 0.01, "if_align_hold": 0.01, "sim_speed": 0.01}

UI_PARAMS = {
    "sim_speed": Parameter("sim_speed", "Simulation speed", "x real time", 0.5, 0.01, 10,
                           "Target speed: 1 = real time. Actual speed depends on computing capacity; "
                           "see Real-time factor."),
}
TIME_BASES = (0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0)

MOTOR_LABELS = {"IM": "Induction motor (IM)", "PMSM": "PM synchronous motor"}
FAULT_TEXT = {
    "phase_a_open": ("Phase A open", "Opens motor phase A. Expect an output phase-loss trip."),
    "power_loss": ("AC input power loss", "Disconnects the rectifier. The bus discharges, then undervoltage trips."),
    "line_sag": ("Line voltage sag", "Reduces the AC line voltage by the configured sag depth. "
                 "The DC bus drops; expect undervoltage alarm or trip if deep enough."),
    "input_phase_loss": ("Input phase loss", "Opens one AC input phase. The rectifier runs single-phase, "
                         "so DC bus ripple rises at 2x line frequency under load."),
    "load_jam": (f"Load jam (+{JAM_TORQUE:g} N·m)", "Adds a large friction load. Expect current limit or overcurrent."),
    "sensor_offset": (f"Current sensor offset (+{SENSOR_OFFSET:g} A, phase a)",
                      "Adds DC error to the measured phase-a current. Vector control shows torque ripple at 1x "
                      "electrical frequency; sensorless observers drift."),
}
# (attribute, label, description, page)
OPTION_TEXT = (
    ("flying_start", "Flying start", "Detect rotor speed before modulating (IM: frequency sweep, PMSM: back-EMF).", "Operate"),
    ("brake_enabled", "Brake chopper", "Dump regenerative energy into the brake resistor above the on level.", "Operate"),
    ("field_weakening", "Field weakening", "Reduce flux (IM) or inject negative d-axis current (PMSM) at high speed.", "Operate"),
    ("slip_comp", "Slip compensation (estimated)",
     "Frequency methods: add estimated slip, w_sl = Rr Te / (1.5 pp psi_r^2), to the output frequency.", "Freq"),
    ("svc_economizer", "SVC economizer", "Reduce flux at light load during steady SVC operation.", "Freq"),
    ("if_enable", "Enable I/f start (PM sensorless)",
     "Align the rotor, then spin an open-loop current vector until the observer can take over.", "IF"),
    ("dc_brake_auto", "DC brake automatic off", "Stop DC injection at the zero-speed threshold before the time limit.", "DC"),
    ("thermal_protection", "Thermal protection", "Trip at the configured motor or IGBT temperature limit.", "Thermal"),
)


def _param_enabled(e, key):
    """Which drive parameters act in the present control structure."""
    fv, im = e.method == "FV", e.motor_type == "IM"
    rules = {
        "speed_kp": fv or e.method == "DTC", "speed_ki": fv or e.method == "DTC",
        "current_bw": fv or e.stop_mode == "DC_BRAKE",
        "torque_ref": e.mode == "TORQUE", "position_cmd": e.mode == "POSITION", "pos_kp": e.mode == "POSITION",
        "run_boost": e.method == "VHZ", "start_boost": e.method == "VHZ" and e.vhz_curve != "VT",
        "break_voltage": e.method == "VHZ" and e.vhz_curve == "CUSTOM",
        "break_frequency": e.method == "VHZ" and e.vhz_curve == "CUSTOM",
        "slip_comp_gain": not fv and e.method != "DTC", "svc_boost_filter": e.method == "SVC",
        "obs_bw": e.sensorless, "fs_sweep_time": im and e.method != "DTC", "fs_level": im and e.method != "DTC",
        "pwm_freq": e.method != "DTC", "fs_delay": e.method != "DTC",
    }
    pm_start = e.sensorless and not im and e.if_enable
    for key_if in ("if_current", "if_transition", "if_hysteresis"):
        rules[key_if] = pm_start
    rules["if_ramp_period"] = rules["if_align_hold"] = pm_start and e.pm_align == "POLE_ALIGN"
    rules["ipd_current"] = pm_start and e.pm_align == "SIX_POLE"
    rules["rotor_angle0"] = not im
    rules["pm_flux_temp_coeff"] = not im
    return rules.get(key, True)


def _option_enabled(e, key):
    return {"field_weakening": e.method != "VHZ", "slip_comp": e.method not in ("FV", "DTC"),
            "svc_economizer": e.method == "SVC",
            "flying_start": e.method != "DTC",
            "if_enable": e.sensorless and e.motor_type == "PMSM"}.get(key, True)


def flux_traces(motor_type, method=None):
    if method == "DTC":
        return [("flux1", "ψs ref", YELLOW, 1, (4, 3)), ("flux2", "ψs est", CYAN, 2, None),
                ("flux3", "|ψs| plant", GREEN, 2, None)]
    if motor_type == "IM":
        return [("flux1", "ψr ref", YELLOW, 1, (4, 3)), ("flux2", "ψr est", CYAN, 2, None),
                ("flux3", "|ψr| plant", GREEN, 2, None)]
    return [("flux1", "ψd", YELLOW, 2, None), ("flux2", "ψq", CYAN, 2, None), ("flux3", "|ψs|", GREEN, 2, None)]


# (title, unit, traces); a trace is (channel, label, colour, width, dash)
SIGNAL_GROUPS = {
    "Phase currents": ("A", [("ia", "ia", YELLOW, 2, None), ("ib", "ib", CYAN, 2, None), ("ic", "ic", PINK, 2, None)]),
    "Phase A sensor": ("A", [("ia", "Plant ia", GREEN, 2, None), ("ia_measured", "Measured ia", YELLOW, 2, (4, 3))]),
    "Speed": ("rpm", [("speed_ref", "Ramp ref", YELLOW, 1, (4, 3)), ("speed", "Rotor", GREEN, 2, None)]),
    "Torque": ("N·m", [("te_ref", "Te ref", YELLOW, 1, (4, 3)), ("te", "Te", GREEN, 2, None),
                       ("load", "Load", ORANGE, 2, None)]),
    "d/q currents": ("A", [("id_ref", "id ref", YELLOW, 1, (4, 3)), ("id", "id", CYAN, 2, None),
                           ("iq_ref", "iq ref", ORANGE, 1, (4, 3)), ("iq", "iq", GREEN, 2, None)]),
    "d/q voltages": ("V", [("vd", "vd cmd", CYAN, 2, None), ("vq", "vq cmd", GREEN, 2, None),
                           ("vmax", "Voltage vector limit", RED, 1, (4, 3))]),
    "Flux": ("Wb", None),
    "DC bus voltage": ("V", [("v_rect", "Rectifier out", "#8796aa", 1, None), ("vdc", "Vdc", ORANGE, 2, None)]),
    "Input line currents": ("A", [("iin_a", "iL1", YELLOW, 2, None), ("iin_b", "iL2", CYAN, 2, None),
                                  ("iin_c", "iL3", PINK, 2, None)]),
    "Line voltage vab": ("V", [("vab", "vab PWM", "#8796aa", 1, None), ("vab_avg", "vab average", YELLOW, 2, None)]),
    "Back-EMF": ("V", [("ea", "eα", CYAN, 2, None), ("eb", "eβ", PINK, 2, None)]),
    "Power": ("kW", [("p_dc", "Inverter DC", ORANGE, 2, None), ("p_mech", "Te × ω", GREEN, 2, None)]),
    "Efficiency / PF": ("%", [("efficiency", "Conversion efficiency (est.)", GREEN, 2, None),
                               ("power_factor", "Motor PF (est.)", CYAN, 2, None)]),
    "Slip / field angle": ("rpm / deg", [("slip_rpm", "Slip", ORANGE, 2, None), ("angle_err", "Field angle error", PINK, 2, None)]),
    "Thermal": ("C / %", [("igbt_temp", "IGBT", ORANGE, 2, None), ("motor_temp", "Motor", RED, 2, None),
                          ("thermal_load", "Thermal load", YELLOW, 1, (4, 3))]),
    "Brake states": ("state", [("brake", "Brake chopper", ORANGE, 2, None),
                               ("em_brake", "EM brake applied", RED, 2, None)]),
    "Startup phase": ("phase", [("start_phase", "Startup phase code", PURPLE, 2, None)]),
    "Brake energy": ("kW / kWh", [("brake_power", "Brake power", ORANGE, 2, None),
                                  ("brake_energy", "Brake energy", CYAN, 2, None)]),
    "EM brake power": ("W", [("em_brake_power", "Mechanical brake power", ORANGE, 2, None)]),
    "EM brake energy": ("J", [("em_brake_energy", "Mechanical brake energy", CYAN, 2, None)]),
    "Torque limit": ("N·m", [("te_ref", "Te ref", YELLOW, 1, (4, 3)), ("te", "Te", GREEN, 2, None),
                             ("torque_limit", "Torque limit", RED, 1, (4, 3))]),
    "Position": ("rev", [("pos_ref", "Profile ref", YELLOW, 1, (4, 3)), ("pos", "Rotor", GREEN, 2, None)]),
    "Speed observer": ("rpm", [("speed", "Actual", GREEN, 2, None), ("speed_est", "Estimated", CYAN, 2, (6, 3))]),
    "Orientation error": ("deg", [("angle_err", "Control angle - true angle", PINK, 2, None)]),
}
SCOPE_CATEGORIES = {
    "Electrical": (
        "Phase currents", "Phase A sensor", "d/q currents", "d/q voltages", "Flux", "DC bus voltage",
        "Input line currents", "Line voltage vab", "Back-EMF",
    ),
    "Motion & control": (
        "Speed", "Torque", "Torque limit", "Position", "Speed observer", "Slip / field angle",
        "Orientation error", "Startup phase",
    ),
    "Power & energy": ("Power", "Efficiency / PF", "Brake states", "Brake energy", "EM brake power",
                       "EM brake energy"),
    "Diagnostics": ("Thermal",),
}
SCOPE_CATEGORY_BY_GROUP = {
    name: category for category, groups in SCOPE_CATEGORIES.items() for name in groups
}
DEFAULT_SCOPES = ("Phase currents", "Speed", "Torque", "DC bus voltage")
# start_phase code -> (band fill, label colour, label)
PHASE_BANDS = {1: ("#0f2a40", CYAN, "SIX POLE"), 2: ("#3a2a0c", ORANGE, "ALIGN"), 3: ("#1c1830", PURPLE, "I/f")}


def nice_step(span, count=5):
    if not math.isfinite(span) or span <= 0:
        return 1.0
    raw = span / count
    base = 10 ** math.floor(math.log10(raw))
    for mult in (1, 2, 2.5, 5, 10):
        if raw <= mult * base:
            return mult * base
    return 10 * base


def format_value(value):
    if value is None:
        return "    ---"
    if abs(value) < 5e-4:
        value = 0.0
    magnitude = abs(value)
    if magnitude >= 1000:
        return f"{value:7.0f}"
    if magnitude >= 100:
        return f"{value:7.1f}"
    return f"{value:7.2f}" if magnitude >= 1 else f"{value:7.3f}"


def format_tick(value, step):
    decimals = max(0, -int(math.floor(math.log10(step) + 1e-9)))
    scaled = step * 10 ** decimals
    if not math.isclose(scaled, round(scaled), rel_tol=1e-10, abs_tol=1e-10):
        decimals += 1
    return f"{value:.{decimals}f}"


def apply_theme(root):
    style = ttk.Style(root)
    style.theme_use("clam")
    style.configure(".", background=PANEL, foreground=TEXT, font=UI_FONT, bordercolor=BORDER,
                    lightcolor=PANEL2, darkcolor=PANEL2, troughcolor=BG, focuscolor=ACCENT,
                    selectbackground=ACCENT, selectforeground=BG, fieldbackground=BG, insertcolor=TEXT)
    style.configure("TFrame", background=PANEL)
    style.configure("Bg.TFrame", background=BG)
    style.configure("Bar.TFrame", background=PANEL2)
    style.configure("TLabel", background=PANEL, foreground=TEXT)
    style.configure("Bar.TLabel", background=PANEL2, foreground=MUTED, font=UI_BOLD)
    style.configure("Muted.TLabel", background=PANEL, foreground=MUTED)
    style.configure("Group.TLabel", background=PANEL, foreground=ACCENT, font=GROUP_FONT)
    style.configure("Param.TLabel", background=PANEL, foreground=TEXT)
    style.configure("ParamOff.TLabel", background=PANEL, foreground=DISABLED)
    style.configure("Unit.TLabel", background=PANEL, foreground=MUTED)
    style.configure("TButton", background=PANEL2, foreground=TEXT, padding=(12, 5), font=UI_BOLD,
                    bordercolor=BORDER, focusthickness=1)
    style.map("TButton", background=[("disabled", PANEL), ("pressed", BORDER), ("active", "#30363d")],
              foreground=[("disabled", DISABLED)], bordercolor=[("disabled", PANEL2)])
    for name, colour, hover in (("Go", GREEN, "#56d364"), ("Stop", RED, "#ff8a80"), ("Warn", ORANGE, "#ffa657")):
        style.configure(f"{name}.TButton", background=colour, foreground=BG)
        style.map(f"{name}.TButton", background=[("disabled", PANEL), ("pressed", colour), ("active", hover)],
                  foreground=[("disabled", DISABLED)])
    style.configure("TCheckbutton", background=PANEL, foreground=TEXT, indicatorbackground=BG,
                    indicatorforeground=ACCENT, indicatorsize=14, padding=(0, 3))
    style.map("TCheckbutton", background=[("active", PANEL)], foreground=[("disabled", DISABLED)],
              indicatorbackground=[("selected", ACCENT), ("disabled", PANEL)],
              indicatorforeground=[("selected", BG)])
    style.configure("TEntry", fieldbackground=BG, foreground=TEXT, padding=(4, 2))
    style.map("TEntry", fieldbackground=[("disabled", PANEL)], foreground=[("disabled", DISABLED)])
    style.configure("TCombobox", fieldbackground=PANEL2, background=PANEL2, foreground=TEXT, arrowcolor=TEXT,
                    padding=(6, 3))
    style.map("TCombobox", fieldbackground=[("readonly", PANEL2), ("disabled", PANEL)],
              foreground=[("readonly", TEXT), ("disabled", DISABLED)],
              selectbackground=[("readonly", PANEL2)], selectforeground=[("readonly", TEXT)],
              arrowcolor=[("disabled", DISABLED)])
    root.option_add("*TCombobox*Listbox.background", PANEL2)
    root.option_add("*TCombobox*Listbox.foreground", TEXT)
    root.option_add("*TCombobox*Listbox.selectBackground", ACCENT)
    root.option_add("*TCombobox*Listbox.selectForeground", BG)
    root.option_add("*TCombobox*Listbox.font", UI_FONT)
    style.configure("Horizontal.TScale", background=ACCENT, troughcolor=BG, bordercolor=BORDER,
                    lightcolor=ACCENT, darkcolor=ACCENT, sliderthickness=14)
    style.map("Horizontal.TScale", background=[("disabled", BORDER)],
              lightcolor=[("disabled", BORDER)], darkcolor=[("disabled", BORDER)])
    style.configure("TNotebook", background=BG, borderwidth=0, tabmargins=(0, 4, 0, 0))
    style.configure("TNotebook.Tab", background=PANEL2, foreground=MUTED, padding=(12, 6), font=UI_BOLD)
    style.map("TNotebook.Tab", background=[("selected", PANEL)], foreground=[("selected", TEXT)])
    style.configure("Vertical.TScrollbar", background=PANEL2, troughcolor=PANEL, arrowcolor=MUTED,
                    bordercolor=PANEL)
    style.configure("TPanedwindow", background=BG)
    return style


class ScrollFrame(ttk.Frame):
    """Vertically scrolling container; the inner frame tracks the visible width."""

    def __init__(self, parent):
        super().__init__(parent)
        self.canvas = tk.Canvas(self, background=PANEL, highlightthickness=0, borderwidth=0)
        bar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas)
        window = self.canvas.create_window(0, 0, window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=bar.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        bar.pack(side="right", fill="y")
        self.inner.bind("<Configure>", lambda _e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(window, width=e.width))
        self.bind("<Enter>", lambda _e: self.canvas.bind_all("<MouseWheel>", self._wheel))
        self.bind("<Leave>", lambda _e: self.canvas.unbind_all("<MouseWheel>"))

    def _wheel(self, event):
        if self.inner.winfo_height() > self.canvas.winfo_height():
            self.canvas.yview_scroll(int(-event.delta / 120), "units")


class ParamRow:
    """Label, numeric entry and slider for one parameter; wide ranges use a logarithmic slider."""

    def __init__(self, parent, spec, value, on_change, on_hover, logarithmic=True):
        self.spec, self.on_change = spec, on_change
        self.log = logarithmic and spec.minimum > 0 and spec.maximum / spec.minimum >= 100
        self._busy = False
        self.frame = ttk.Frame(parent)
        self.frame.pack(fill="x", padx=12, pady=(8, 0))
        top = ttk.Frame(self.frame)
        top.pack(fill="x")
        self.label = ttk.Label(top, text=spec.label, style="Param.TLabel")
        self.label.pack(side="left")
        unit = UNIT_TEXT.get(spec.unit, spec.unit)
        ttk.Label(top, text=unit, style="Unit.TLabel", width=max(4, len(unit))).pack(side="right", padx=(4, 0))
        self.var = tk.StringVar()
        self.entry = ttk.Entry(top, textvariable=self.var, width=9, justify="right", font=MONO)
        self.entry.pack(side="right")
        self.entry.bind("<Return>", self._on_entry)
        self.entry.bind("<FocusOut>", self._on_entry)
        self.scale = ttk.Scale(self.frame, from_=0, to=1000, orient="horizontal", command=self._on_scale)
        self.scale.pack(fill="x", pady=(3, 0))
        for widget in (self.frame, top, self.label, self.entry, self.scale):
            widget.bind("<Enter>", lambda _e: on_hover(spec), add="+")
        self.value = value
        self.set_value(value)

    def _to_pos(self, value):
        s = self.spec
        if self.log:
            return 1000 * math.log(value / s.minimum) / math.log(s.maximum / s.minimum)
        return 1000 * (value - s.minimum) / (s.maximum - s.minimum)

    def _from_pos(self, pos):
        s = self.spec
        frac = min(1.0, max(0.0, float(pos) / 1000))
        value = s.minimum * (s.maximum / s.minimum) ** frac if self.log else s.minimum + frac * (s.maximum - s.minimum)
        step = STEPS.get(s.key)
        if step:
            return min(s.maximum, max(s.minimum, round(value / step) * step))
        return float(f"{value:.3g}")

    def set_value(self, value):
        self._busy = True
        self.value = value
        self.var.set(f"{value:g}")
        self.scale.set(self._to_pos(value))
        self._busy = False

    def _commit(self, value):
        old = self.value
        if value == old:
            return
        if self.on_change(self.spec.key, value):
            self.value = value
            self.var.set(f"{value:g}")
        else:
            self.set_value(old)

    def _on_scale(self, pos):
        if not self._busy:
            self._busy = True
            self._commit(self._from_pos(pos))
            self._busy = False

    def _on_entry(self, _event=None):
        try:
            value = float(self.var.get())
        except ValueError:
            self.set_value(self.value)
            return
        value = min(self.spec.maximum, max(self.spec.minimum, value))
        self._commit(value)
        self.set_value(self.value)

    def set_enabled(self, enabled):
        flag = ["!disabled"] if enabled else ["disabled"]
        self.scale.state(flag)
        self.entry.state(flag)
        self.label.configure(style="Param.TLabel" if enabled else "ParamOff.TLabel")


class Scope(ttk.Frame):
    """One oscilloscope channel group: selector and live legend above a roll-mode plot."""

    def __init__(self, parent, app, group):
        super().__init__(parent, style="Bg.TFrame")
        self.app = app
        bar = ttk.Frame(self, style="Bar.TFrame", padding=(8, 4))
        bar.pack(fill="x")
        self.group = tk.StringVar(value=group)
        self.category = tk.StringVar(value=SCOPE_CATEGORY_BY_GROUP[group])
        self.category_combo = ttk.Combobox(
            bar, textvariable=self.category, values=tuple(SCOPE_CATEGORIES),
            state="readonly", width=18,
        )
        self.category_combo.pack(side="left", padx=(0, 4))
        self.category_combo.bind("<<ComboboxSelected>>", self._category_changed)
        self.group_combo = ttk.Combobox(
            bar, textvariable=self.group, values=SCOPE_CATEGORIES[self.category.get()],
            state="readonly", width=21,
        )
        self.group_combo.pack(side="left")
        self.group_combo.bind("<<ComboboxSelected>>", lambda _e: self._group_changed())
        self.unit_label = ttk.Label(bar, style="Bar.TLabel")
        self.unit_label.pack(side="left", padx=(8, 0))
        self.legend = tk.Frame(self, background=PANEL2)
        self.legend.pack(fill="x")
        self.canvas = tk.Canvas(self, background=SCOPE_BG, highlightthickness=1, highlightbackground=BORDER,
                                borderwidth=0, height=160)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _e: self.app.mark_dirty())
        self.plot_edges = (0, 1)
        self.drag_origin = None
        self.canvas.bind("<MouseWheel>", self._wheel)
        self.canvas.bind("<ButtonPress-1>", self._press)
        self.canvas.bind("<B1-Motion>", self._drag)
        self.canvas.bind("<ButtonRelease-1>", lambda _e: setattr(self, "drag_origin", None))
        self.font = tkfont.Font(family=MONO[0], size=MONO[1])
        self.range = None
        self._group_changed()

    def _category_changed(self, _event=None):
        groups = SCOPE_CATEGORIES[self.category.get()]
        self.group_combo.configure(values=groups)
        if self.group.get() not in groups:
            self.group.set(groups[0])
            self._group_changed()

    def _wheel(self, event):
        left, right = self.plot_edges
        if event.delta:
            self.app._zoom_scope(1 if event.delta > 0 else -1,
                                 min(1, max(0, (event.x - left) / max(1, right - left))))
        return "break"

    def _press(self, event):
        self.drag_origin = (event.x, self.app._scope_view()[4])

    def _drag(self, event):
        if self.drag_origin:
            x, start = self.drag_origin
            left, right = self.plot_edges
            self.app._seek_scope(start + (x - event.x) * self.app._scope_view()[3] / max(1, right - left))

    def traces(self):
        unit, traces = SIGNAL_GROUPS[self.group.get()]
        return unit, traces if traces is not None else flux_traces(self.app.engine.motor_type, self.app.engine.method)

    def _group_changed(self):
        category = SCOPE_CATEGORY_BY_GROUP[self.group.get()]
        self.category.set(category)
        self.group_combo.configure(values=SCOPE_CATEGORIES[category])
        self.range = None
        for child in self.legend.winfo_children():
            child.destroy()
        unit, traces = self.traces()
        self.unit_label.configure(text=f"[{unit}]")
        self.values = []
        self.canvas.configure(background=SCOPE_BG, highlightbackground=BORDER)
        for _channel, label, colour, _width, _dash in traces:
            tk.Label(self.legend, text="■", fg=colour, bg=PANEL2, font=UI_FONT).pack(side="left", padx=(10, 3), pady=(0, 4))
            tk.Label(self.legend, text=label, fg=TEXT, bg=PANEL2, font=UI_FONT).pack(side="left", pady=(0, 4))
            value = tk.Label(self.legend, text=format_value(None), fg=TEXT, bg=PANEL2, font=MONO, width=8, anchor="e")
            value.pack(side="left", padx=(2, 6), pady=(0, 4))
            self.values.append(value)
        self.app.mark_dirty()

    def _autoscale(self, lo, hi):
        if lo is None:
            lo, hi = -1.0, 1.0
        span = hi - lo
        pad = max(span * 0.08, abs(hi) * 0.02, 1e-3)
        lo, hi = lo - pad, hi + pad
        current = self.range
        if current and lo >= current[0] and hi <= current[1] and (hi - lo) > 0.3 * (current[1] - current[0]):
            return current
        step = nice_step(hi - lo, 5)
        self.range = (math.floor(lo / step) * step, math.ceil(hi / step) * step)
        return self.range

    def _draw_phase_bands(self, times, rows, t_start, left, right, top, bottom, sx):
        """Shade PM start phases (Six Pole, Align, I/f) behind the traces."""
        col = INDEX["start_phase"]
        c = self.canvas
        spans, code, begin = [], 0.0, None
        for t, row in zip(times, rows):
            value = row[col]
            if value != code:
                if code:
                    spans.append((code, begin, t))
                code, begin = value, t
        if code and times:
            spans.append((code, begin, times[-1]))
        for code, t0, t1 in spans:
            fill, text_colour, label = PHASE_BANDS[int(code)]
            x0 = max(left, left + (t0 - t_start) * sx)
            x1 = min(right, left + (t1 - t_start) * sx)
            if x1 - x0 < 1:
                continue
            c.create_rectangle(x0, top, x1, bottom, fill=fill, outline="")
            if x1 - x0 > self.font.measure(label) + 8:
                c.create_text(x0 + 4, top + 2, text=label, anchor="nw", fill=text_colour, font=self.font)

    def draw(self, times, rows, t_start, window, trigger=None):
        c = self.canvas
        c.delete("all")
        width, height = c.winfo_width(), c.winfo_height()
        if width < 60 or height < 50:
            return
        _unit, traces = self.traces()
        columns = [INDEX[t[0]] for t in traces]
        lo = hi = None
        for col in columns:
            for row in rows:
                v = row[col]
                if v is not None and math.isfinite(v):
                    if lo is None:
                        lo = hi = v
                    elif v < lo:
                        lo = v
                    elif v > hi:
                        hi = v
        group = self.group.get()
        if group == "Brake states":
            ymin, ymax = -0.25, 1.25
            y_ticks, labels = (0.0, 1.0), ("OFF", "ON")
        elif group == "Startup phase":
            ymin, ymax = -0.5, 3.5
            y_ticks, labels = (0.0, 1.0, 2.0, 3.0), ("0", "1", "2", "3")
        else:
            ymin, ymax = self._autoscale(lo, hi)
            step = nice_step(ymax - ymin, 5)
            first = math.ceil(ymin / step - 1e-9) * step
            y_ticks = [first + i * step for i in range(int((ymax - first) / step + 1e-9) + 1)]
            labels = [format_tick(v, step) for v in y_ticks]
        line_h = self.font.metrics("linespace")
        left = max(self.font.measure(text) for text in labels) + 14
        top, right, bottom = line_h // 2 + 4, width - 10, height - line_h - line_h // 2 - 8
        self.plot_edges = (left, right)
        sy = (bottom - top) / (ymax - ymin)
        sx = (right - left) / window
        self._draw_phase_bands(times, rows, t_start, left, right, top, bottom, sx)
        for value, text in zip(y_ticks, labels):
            y = bottom - (value - ymin) * sy
            c.create_line(left, y, right, y, fill=AXIS if value == 0 else GRID)
            c.create_text(left - 6, y, text=text, anchor="e", fill=MUTED, font=self.font)
        sx = (right - left) / window
        t_step = nice_step(window, 5)
        tick = math.ceil(t_start / t_step - 1e-9) * t_step
        label_y = bottom + line_h // 2 + 2
        unit_w = self.font.measure("time [s]") + 12
        while tick <= t_start + window + 1e-12:
            x = left + (tick - t_start) * sx
            c.create_line(x, top, x, bottom, fill=GRID)
            text = format_tick(tick, t_step)
            half = self.font.measure(text) / 2 + 4
            if x - half >= left - 4 and x + half <= right - unit_w:
                c.create_text(x, label_y, text=text, anchor="n", fill=MUTED, font=self.font)
            tick += t_step
        c.create_rectangle(left, top, right, bottom, outline=AXIS)
        c.create_text(right, label_y, text="time [s]", anchor="ne", fill=MUTED, font=self.font)
        discrete = group in ("Brake states", "Startup phase")
        stride = 1 if discrete else max(1, len(rows) // max(1, right - left))
        for (channel, _label, colour, line_width, dash), col, value_label in zip(traces, columns, self.values):
            segment = []
            last = None
            last_y = None
            for k in range(0, len(rows), stride):
                v = rows[k][col]
                if v is None:
                    if len(segment) >= 4:
                        c.create_line(*segment, fill=colour, width=line_width, dash=dash)
                    segment, last_y = [], None
                    continue
                last = v
                x, y = left + (times[k] - t_start) * sx, bottom - (v - ymin) * sy
                if discrete and last_y is not None:
                    segment.extend((x, last_y, x, y))
                else:
                    segment.extend((x, y))
                last_y = y
            if len(segment) >= 4:
                c.create_line(*segment, fill=colour, width=line_width, dash=dash)
            if rows:
                last = rows[-1][col]
            value_label.configure(text=format_value(last))
        if lo is None:
            if not rows:
                message = "No samples recorded yet"
            elif group == "Efficiency / PF":
                message = "Requires sufficient operating power and at least 0.1 s of measurement"
            elif group == "Orientation error":
                message = "Unavailable until valid feedback is active and the drive is enabled"
            elif group in ("Flux", "Slip / field angle"):
                message = "These signals are unavailable for the current motor/control mode"
            else:
                message = "No applicable signal data for the current mode"
            c.create_text((left + right) / 2, (top + bottom) / 2, text=message,
                          fill=MUTED, font=self.font, width=max(100, right - left - 16), justify="center")
        if trigger is not None and t_start <= trigger <= t_start + window:
            x = left + (trigger - t_start) * sx
            c.create_line(x, top, x, bottom, fill=RED, dash=(3, 2))
            c.create_text(x + 3, top + 2, text="Trip", anchor="nw", fill=RED, font=self.font)

class ModeChangeDialog(simpledialog.Dialog):
    def body(self, master):
        set_app_icon(self)
        self.configure(bg=PANEL)
        master.configure(bg=PANEL)
        heading = tk.Frame(master, bg=PANEL)
        heading.pack(anchor="w", padx=16, pady=(12, 6))
        size = self.winfo_pixels("24p")
        warning = tk.Canvas(heading, width=size, height=size, bg=PANEL, highlightthickness=0)
        warning.pack(side="left", padx=(0, 10))
        warning.create_polygon(size * .5, 1, size - 1, size - 2, 1, size - 2, fill=YELLOW)
        warning.create_text(size * .5, size * .62, text="!", fill=BG, font=("Segoe UI", 15, "bold"))
        tk.Label(heading, text=self.title(), font=("Segoe UI", 18, "bold"),
                 bg=PANEL, fg=TEXT).pack(side="left")
        tk.Label(master, text="The drive will stop and simulation time will reset.\n"
                 "Waveform history and the trip snapshot will be cleared.",
                 font=("Segoe UI", 15), justify="left", bg=PANEL, fg=TEXT).pack(anchor="w", padx=16)

    def buttonbox(self):
        bar = tk.Frame(self, bg=PANEL)
        bar.pack(anchor="e", padx=18, pady=14)
        for label, action in (("Cancel", self.cancel), ("Switch", self.ok)):
            button = tk.Button(bar, text=label, command=action, width=7, font=("Segoe UI", 14))
            button.pack(side="left", padx=4)
            button.bind("<Return>", lambda event: event.widget.invoke())
            if label == "Cancel":
                self.initial_focus = button
        self.bind("<Escape>", self.cancel)

    def apply(self):
        self.result = True


class HilApp(tk.Tk):
    def __init__(self):
        set_taskbar_identity()
        super().__init__()
        self.title("VFD HIL Bench Simulator")
        set_app_icon(self)
        self.configure(background=BG)
        apply_theme(self)
        dpi = self.winfo_fpixels("1i")
        width = min(int(15.5 * dpi), self.winfo_screenwidth() - 40)
        height = min(int(9.4 * dpi), self.winfo_screenheight() - 80)
        self.geometry(f"{width}x{height}+10+10")
        self.minsize(min(int(12 * dpi), width), min(int(7 * dpi), height))
        self.engine = HilEngine("IM", "VF")
        self.running = True
        self.dirty = True
        self.last_wall = time.perf_counter()
        self.rt_factor = 0.0
        self.sim_speed = UI_PARAMS["sim_speed"].default
        self.time_base = tk.StringVar(value="1 s")
        self.last_state = None
        self.last_if_phase = None
        self.rows = {}
        self.motor_entries = {}
        self._outer_layout_restored = False

        self._build_header()
        self._build_toolbar()
        self.content_split = ttk.PanedWindow(self, orient="vertical")
        self.content_split.pack(fill="both", expand=True, padx=8, pady=(0, 8))
        self.body_split = ttk.PanedWindow(self.content_split, orient="horizontal")
        self.content_split.add(self.body_split, weight=4)
        left = ttk.Frame(self.body_split, width=int(4.5 * dpi))
        self.body_split.add(left, weight=0)
        right = ttk.Frame(self.body_split, style="Bg.TFrame")
        self.body_split.add(right, weight=1)
        self._build_left(left)
        self._build_scopes(right)
        self._build_footer(self.content_split)
        self.content_split.bind("<ButtonRelease-1>", self._on_outer_sash_release, add="+")
        self.body_split.bind("<ButtonRelease-1>", self._on_outer_sash_release, add="+")
        self.bind("<Map>", lambda _event: self.after_idle(self._restore_outer_layout), add="+")
        self._apply_time_base()
        self._refresh_mode()
        self.log("Simulator ready. Press Start to run the drive. Spin Rotor + Start demonstrates flying start.")
        self.after(30, self._tick)

    # ----- layout ----------------------------------------------------------
    def _restore_outer_layout(self):
        if self._outer_layout_restored or not self.winfo_ismapped():
            return
        width, height = self.body_split.winfo_width(), self.content_split.winfo_height()
        if width <= 1 or height <= 1:
            self.after(50, self._restore_outer_layout)
            return
        self.body_split.sashpos(0, int(width * self.inverter_view.layout_ratio("controls")))
        self.content_split.sashpos(0, int(height * self.inverter_view.layout_ratio("content")))
        self._outer_layout_restored = True

    def _on_outer_sash_release(self, _event):
        self.after_idle(self._save_outer_layout)

    def _save_outer_layout(self):
        width, height = self.body_split.winfo_width(), self.content_split.winfo_height()
        if width <= 1 or height <= 1:
            return
        self.inverter_view.save_outer_layout(self.body_split.sashpos(0) / width,
                                             self.content_split.sashpos(0) / height)

    def _build_header(self):
        header = tk.Frame(self, background=BG)
        header.pack(fill="x", padx=8, pady=(8, 6))
        main_row = tk.Frame(header, background=BG)
        main_row.pack(fill="x")
        extra_row = tk.Frame(header, background=BG)
        self.badge = tk.Label(header, text="Stopped", font=("Segoe UI Semibold", 13), fg=BG, bg=STATE_COLORS["STOPPED"],
                              padx=16, pady=8, anchor="w")
        self.badge.pack(in_=main_row, side="left", fill="y")
        self.metrics = {}
        main_cards, extra_cards = [], []
        for key, title in (("t", "Sim time [s]"), ("rt", "Real-time factor"), ("rpm", "Speed [rpm]"),
                           ("te", "Torque [N·m]"), ("i", "Current |i| [A pk]"), ("vdc", "DC bus [V]"),
                           ("temp", "Motor / IGBT [°C]"),
                           ("det", "Drive est. speed [rpm]"), ("flags", "Active functions")):
            card = tk.Frame(header, background=PANEL, highlightthickness=1, highlightbackground=BORDER)
            card.pack(in_=main_row, side="left", fill="y", padx=(6, 0))
            tk.Label(card, text=title, fg=MUTED, bg=PANEL, font=UI_FONT).pack(anchor="w", padx=10, pady=(4, 0))
            value = tk.Label(card, text="---", fg=TEXT, bg=PANEL, font=MONO_BIG, anchor="w",
                             width=22 if key == "flags" else 15 if key == "temp" else 8)
            value.pack(anchor="w", padx=10, pady=(0, 4))
            self.metrics[key] = value
            (extra_cards if key in ("det", "flags") else main_cards).append(card)

        def reflow(_event=None):
            required = self.badge.winfo_reqwidth() + sum(card.winfo_reqwidth() + 6
                                                        for card in main_cards + extra_cards)
            wrap = header.winfo_width() > 1 and required > header.winfo_width()
            if wrap == getattr(self, "_header_wrapped", None):
                return
            self._header_wrapped = wrap
            for card in extra_cards:
                card.pack_forget()
            if wrap:
                extra_row.pack(fill="x", pady=(4, 0))
            else:
                extra_row.pack_forget()
            for card in extra_cards:
                card.pack(in_=extra_row if wrap else main_row, side="left", fill="y", padx=(6, 0))

        header.bind("<Configure>", reflow)
        self.badge.bind("<Configure>", reflow)

    def _build_toolbar(self):
        bar = tk.Frame(self, background=PANEL2, highlightthickness=1, highlightbackground=BORDER)
        bar.pack(fill="x", padx=8, pady=(0, 8))

        def caption(text):
            tk.Label(bar, text=text, fg=MUTED, bg=PANEL2, font=UI_BOLD).pack(side="left", padx=(14, 6), pady=8)

        caption("SIMULATION")
        self.run_button = ttk.Button(bar, text="Pause", width=7, command=self._toggle_run)
        self.run_button.pack(side="left", padx=2)
        ttk.Button(bar, text="Reset", command=self._reset).pack(side="left", padx=2)
        caption("DRIVE")
        self.start_button = ttk.Button(bar, text="Start", style="Go.TButton", command=self._start)
        self.start_button.pack(side="left", padx=2)
        self.stop_button = ttk.Button(bar, text="Stop", style="Stop.TButton", command=self._stop)
        self.stop_button.pack(side="left", padx=2)
        self.fault_button = ttk.Button(bar, text="Fault Reset", style="Warn.TButton", command=self._fault_reset)
        self.fault_button.pack(side="left", padx=2)
        self.spin_button = ttk.Button(bar, text="Spin Rotor", command=self._spin)
        self.spin_button.pack(side="left", padx=2)
        ttk.Button(bar, text="Steady-State Analyzer", command=self._open_analyzer).pack(side="right", padx=8)

        # Second row: control structure (motor -> method -> feedback -> mode), as in the drive object model.
        conf = tk.Frame(self, background=PANEL2, highlightthickness=1, highlightbackground=BORDER)
        conf.pack(fill="x", padx=8, pady=(0, 8))
        self.config_combos = {}

        def selector(key, title, labels, width, hover):
            tk.Label(conf, text=title, fg=MUTED, bg=PANEL2, font=UI_BOLD).pack(side="left", padx=(14, 6), pady=8)
            var = tk.StringVar()
            combo = ttk.Combobox(conf, textvariable=var, values=list(labels.values()), state="readonly", width=width)
            combo.pack(side="left", padx=2)
            combo.bind("<<ComboboxSelected>>", lambda _e: self._change_config(key))
            combo.bind("<Enter>", lambda _e: self._hover_text(title.title(), hover))
            self.config_combos[key] = (var, combo, labels)

        selector("motor", "MOTOR", MOTOR_LABELS, 21, "Motor type (Induction or PM). PM motors support FOC and DTC.")
        selector("method", "METHOD", METHODS, 26,
                 "V/Hz and Sensorless Vector are IM only. SVC supports an optional light-load economizer. "
                 "FOC regulates d/q currents; DTC directly selects inverter states to control flux and torque.")
        selector("feedback", "FEEDBACK", FEEDBACKS, 20,
                 "FOC: encoder or sensorless observer. DTC: encoder.")
        selector("mode", "MODE", MODES, 15,
                 "Control mode. Torque (SLAT with speed limit) and Position (point-to-point) need FOC or DTC; "
                 "Position also needs an encoder.")
        selector("curve", "V/Hz CURVE", VHZ_CURVES, 26, "V/Hz method only: voltage vs. frequency profile.")
        self._sync_config_combos()

    def _section(self, parent, text):
        ttk.Label(parent, text=text, style="Group.TLabel").pack(anchor="w", padx=12, pady=(14, 0))
        tk.Frame(parent, background=BORDER, height=1).pack(fill="x", padx=12, pady=(2, 0))

    def _params(self, parent, keys):
        specs = {p.key: p for p in DRIVE}
        for key in keys:
            self.rows[key] = ParamRow(parent, specs[key], self.engine.drive[key], self._set_drive, self._hover)

    def _option_boxes(self, parent, page):
        for key, label, description, where in OPTION_TEXT:
            if where != page:
                continue
            var = tk.BooleanVar(value=getattr(self.engine, key))
            box = ttk.Checkbutton(parent, text=label, variable=var, command=lambda k=key: self._set_option(k))
            box.pack(anchor="w", padx=12, pady=(6, 0) if where != "Operate" else 0)
            box.bind("<Enter>", lambda _e, t=label, d=description: self._hover_text(t, d))
            self.options[key] = (var, box)

    def _build_left(self, left):
        notebook = ttk.Notebook(left)
        notebook.pack(fill="both", expand=True)
        help_frame = tk.Frame(left, background=PANEL2)
        help_frame.pack(fill="x")
        self.help = tk.Text(help_frame, height=5, wrap="word", bg=PANEL2, fg=TEXT, font=UI_FONT,
                            relief="flat", borderwidth=0, padx=10, pady=8, takefocus=False)
        help_scroll = ttk.Scrollbar(help_frame, orient="vertical", command=self.help.yview)
        self.help.configure(yscrollcommand=help_scroll.set)
        self.help.insert("1.0", "Hover over a parameter to see what it changes.")
        self.help.configure(state="disabled")
        self.help.pack(side="left", fill="both", expand=True)
        help_scroll.pack(side="right", fill="y")
        tabs = {}
        for name in ("Operate", "Control", "Power", "Motor", "Scope"):
            frame = ScrollFrame(notebook)
            notebook.add(frame, text=name)
            tabs[name] = frame.inner

        page = tabs["Operate"]
        self.options = {}
        self._section(page, "Commands")
        self._params(page, ("speed_cmd", "torque_ref", "position_cmd", "load", "accel", "decel", "prespin"))
        self._section(page, "Mechanics")
        self._params(page, ("inertia", "friction", "rotor_angle0", "em_brake_speed", "em_brake_torque",
                            "em_brake_engage_time", "em_brake_release_time"))
        self._section(page, "DC brake")
        self._params(page, ("dc_brake_level", "dc_brake_time"))
        self._option_boxes(page, "DC")
        ttk.Label(page, text="PM: the fixed field may accelerate or align the rotor; it is not a holding brake.",
                  style="Muted.TLabel", wraplength=300).pack(anchor="w", padx=12, pady=(2, 0))
        self._section(page, "Functions")
        self._option_boxes(page, "Operate")
        row = ttk.Frame(page)
        row.pack(fill="x", padx=12, pady=(8, 0))
        ttk.Label(row, text="Stop method").pack(side="left")
        self.stop_mode_var = tk.StringVar(value={
            "RAMP": "Ramp",
            "COAST": "Coast",
            "DC_BRAKE": "DC brake",
            "RAMP_EM_BRAKE": "Ramp + EM brake",
        }[self.engine.stop_mode])
        stop_combo = ttk.Combobox(row, textvariable=self.stop_mode_var, state="readonly", width=20,
                                  values=("Ramp", "Coast", "DC brake", "Ramp + EM brake"))
        self.stop_combo = stop_combo
        stop_combo.pack(side="right")
        stop_combo.bind("<<ComboboxSelected>>", lambda _e: self._set_stop_mode())
        self._section(page, "Fault injection")
        self.fault_vars = {}
        for key in FAULTS:
            label, description = FAULT_TEXT[key]
            var = tk.BooleanVar(value=False)
            box = ttk.Checkbutton(page, text=label, variable=var, command=lambda k=key: self._set_fault(k))
            box.pack(anchor="w", padx=12)
            box.bind("<Enter>", lambda _e, t=label, d=description: self._hover_text(t, d))
            self.fault_vars[key] = var
        ttk.Frame(page, height=12).pack()

        page = tabs["Control"]
        self._section(page, "Control loops")
        self._params(page, ("speed_kp", "speed_ki", "current_bw", "current_limit", "pos_kp"))
        self._section(page, "Sensorless observer")
        self._params(page, ("obs_bw",))
        self._section(page, "PM sensorless start")
        self._option_boxes(page, "IF")
        row = tk.Frame(page, background=PANEL)
        row.pack(fill="x", padx=12, pady=(8, 2))
        tk.Label(row, text="Alignment method", fg=TEXT, bg=PANEL, font=UI_FONT).pack(side="left")
        self.align_var = tk.StringVar(value=PM_ALIGN[self.engine.pm_align])
        self.align_combo = ttk.Combobox(row, textvariable=self.align_var, values=list(PM_ALIGN.values()),
                                        state="readonly", width=30)
        self.align_combo.pack(side="right")
        self.align_combo.bind("<<ComboboxSelected>>", lambda _e: self._set_align())
        self.align_combo.bind("<Enter>", lambda _e: self._hover_text(
            "Motor alignment method",
            "Pole Align: DC current pulls the rotor to 0° (it moves; may stick near 180° under load). "
            "Six Pole: six short voltage pulses; saturation makes the north-pole pulse largest. No movement."))
        self._params(page, ("if_ramp_period", "if_align_hold", "ipd_current", "if_current", "if_transition",
                            "if_hysteresis"))
        self._section(page, "V/Hz curve")
        self._params(page, ("run_boost", "start_boost", "break_voltage", "break_frequency"))
        self._section(page, "Slip compensation and SVC")
        self._option_boxes(page, "Freq")
        self._params(page, ("slip_comp_gain", "svc_boost_filter"))
        self._section(page, "Modulation")
        row = ttk.Frame(page)
        row.pack(fill="x", padx=12, pady=(8, 0))
        ttk.Label(row, text="PWM method").pack(side="left")
        self.pwm_var = tk.StringVar(value=self.engine.pwm_method)
        combo = ttk.Combobox(row, textvariable=self.pwm_var, values=PWM_METHODS, state="readonly", width=20)
        self.pwm_combo = combo
        combo.pack(side="right")
        combo.bind("<<ComboboxSelected>>", self._set_pwm_method)
        combo.bind("<Enter>", lambda _e: self._hover_text("PWM method",
                   "SPWM: sine references. SVPWM: centered duties. DPWM-MIN / MAX: clamp one leg low / high."))
        self._params(page, ("pwm_freq",))
        self._section(page, "Flying start")
        self._params(page, ("fs_delay", "fs_threshold", "fs_sweep_time", "fs_level"))
        ttk.Frame(page, height=12).pack()

        page = tabs["Power"]
        self._section(page, "AC line")
        self._params(page, ("line_voltage", "line_freq", "line_l", "sag_depth"))
        self._section(page, "DC bus")
        self._params(page, ("dc_cap",))
        self._section(page, "Brake chopper")
        self._params(page, ("brake_pct", "brake_r"))
        self._section(page, "Protection")
        self._params(page, ("oc_level", "ov_pct", "uv_pct"))
        self.bus_limits = ttk.Label(page, style="Muted.TLabel", justify="left")
        self.bus_limits.pack(anchor="w", padx=12, pady=6)
        self._update_bus_limits()
        self._section(page, "Thermal model and protection")
        self._option_boxes(page, "Thermal")
        self._params(page, ("ambient_temp", "motor_thermal_r", "motor_thermal_tau", "igbt_thermal_r",
                            "igbt_thermal_tau", "motor_temp_limit", "igbt_temp_limit", "pm_flux_temp_coeff"))
        ttk.Frame(page, height=12).pack()

        self.motor_page = tabs["Motor"]

        page = tabs["Scope"]
        self._section(page, "Time base")
        row = ttk.Frame(page)
        row.pack(fill="x", padx=12, pady=(8, 0))
        ttk.Label(row, text="Scope window").pack(side="left")
        combo = ttk.Combobox(row, textvariable=self.time_base, state="readonly", width=8,
                             values=[self._time_text(t) for t in TIME_BASES])
        combo.pack(side="right")
        combo.bind("<<ComboboxSelected>>", lambda _e: self._apply_time_base())
        combo.bind("<Enter>", lambda _e: self._hover_text(
            "Scope window", "Time span shown by all four scopes. Short windows resolve PWM ripple; long ones show ramps."))
        self._section(page, "Simulation")
        self.rows["sim_speed"] = ParamRow(page, UI_PARAMS["sim_speed"], self.sim_speed, self._set_ui, self._hover,
                                          logarithmic=False)
        self._section(page, "About this model")
        ttk.Label(page, style="Muted.TLabel", justify="left", wraplength=int(3.9 * self.winfo_fpixels("1i")), text=(
            "Switching-level inverter (selectable PWM, 16 substeps per period), dq/αβ motor models, rectifier DC bus "
            "with brake chopper. Not Rockwell firmware; not for tuning or safety "
            "verification.")).pack(anchor="w", padx=12, pady=(6, 12))

    def _build_motor_page(self):
        page = self.motor_page
        for child in page.winfo_children():
            child.destroy()
        engine = self.engine
        specs = IM_MOTOR if engine.motor_type == "IM" else PMSM_MOTOR
        self._section(page, f"{MOTOR_LABELS[engine.motor_type]} nameplate and model")
        grid = ttk.Frame(page)
        grid.pack(fill="x", padx=12, pady=(8, 0))
        grid.columnconfigure(0, weight=1)
        self.motor_entries = {}
        for r, spec in enumerate(specs):
            label = ttk.Label(grid, text=spec.label)
            label.grid(row=r, column=0, sticky="w", pady=3)
            var = tk.StringVar(value=f"{engine.motor[spec.key]:g}")
            entry = ttk.Entry(grid, textvariable=var, width=9, justify="right", font=MONO)
            entry.grid(row=r, column=1, padx=6)
            unit = UNIT_TEXT.get(spec.unit, spec.unit)
            ttk.Label(grid, text=unit, style="Unit.TLabel", width=6).grid(row=r, column=2, sticky="w")
            for widget in (label, entry):
                widget.bind("<Enter>", lambda _e, s=spec: self._hover(s))
            self.motor_entries[spec.key] = (var, entry)
        buttons = ttk.Frame(page)
        buttons.pack(fill="x", padx=12, pady=(10, 0))
        self.apply_motor_button = ttk.Button(buttons, text="Apply", style="Go.TButton", command=self._apply_motor)
        self.apply_motor_button.pack(side="left")
        self.default_motor_button = ttk.Button(buttons, text="Defaults", command=self._default_motor)
        self.default_motor_button.pack(side="left", padx=6)
        self.load_motor_button = ttk.Button(buttons, text="Load config...", command=self._load_motor_config)
        self.load_motor_button.pack(side="left")
        self.load_motor_button.state(["!disabled"] if engine.state == "STOPPED" else ["disabled"])
        ttk.Label(page, style="Muted.TLabel", text="Motor data can be changed only while the drive is stopped.",
                  wraplength=int(3.9 * self.winfo_fpixels("1i"))).pack(anchor="w", padx=12, pady=(6, 0))
        self._section(page, "Derived constants")
        self.derived = tk.Label(page, font=MONO, fg=TEXT, bg=PANEL, justify="left", anchor="w")
        self.derived.pack(fill="x", padx=12, pady=(6, 12))
        self._update_derived()

    def _update_derived(self):
        e, k, m = self.engine, self.engine.k, self.engine.motor
        if e.motor_type == "IM":
            lines = (f"Synchronous speed  {120 * m['rated_frequency'] / m['poles']:8.0f} rpm",
                     f"Rotor time const.  {k['tau_r'] * 1e3:8.1f} ms",
                     f"Leakage factor σ   {k['sig'] / ((m['lm'] + m['lls']) / 1e3):8.3f}",
                     f"Transient σLs      {k['sig'] * 1e3:8.2f} mH",
                     f"Rated rotor flux   {k['psi_rated']:8.3f} Wb",
                     f"Magnetizing curr.  {k['psi_rated'] / k['lm']:8.2f} A pk")
        else:
            pp = k["pp"]
            kt = 1.5 * pp * k["flux"]
            w_rated = m["rated_speed"] * math.pi / 30 * pp
            base_rpm = e.pwm_voltage_limit(math.sqrt(2) * e.drive["line_voltage"]) / k["flux"] / pp * 30 / math.pi
            lines = (f"Torque constant Kt {kt:8.3f} N·m/A",
                     f"Back-EMF @ rated   {math.sqrt(1.5) * w_rated * k['flux']:8.0f} V line RMS",
                     f"Saliency Lq/Ld     {k['lq'] / k['ld']:8.2f}",
                     f"No-load base speed {base_rpm:8.0f} rpm",
                     f"Electrical τ d/q   {k['ld'] / k['rs'] * 1e3:5.1f} / {k['lq'] / k['rs'] * 1e3:.1f} ms")
        self.derived.configure(text="\n".join(lines))

    def _build_scopes(self, right):
        style = ttk.Style(self)
        style.configure("Scope.TNotebook", background=BG, borderwidth=0, tabmargins=(0, 4, 0, 0))
        style.configure("Scope.TNotebook.Tab", padding=(4, 6), font=UI_BOLD)
        self.view_tabs = ttk.Notebook(right, style="Scope.TNotebook")
        self.view_tabs.pack(fill="both", expand=True)
        grid = ttk.Frame(self.view_tabs, style="Bg.TFrame")
        self.view_tabs.add(grid, text="Scopes")
        self.scope_grid = grid
        bar = ttk.Frame(grid, style="Bar.TFrame")
        bar.grid(row=0, column=0, columnspan=2, sticky="ew")
        self.show_trip = tk.BooleanVar(value=False)
        self.scope_layout = tk.IntVar(value=4)
        self.scope_start = self.trip_zoom = None
        self.trip_button = ttk.Checkbutton(bar, text="Last trip", variable=self.show_trip, command=self._select_trip)
        self.trip_button.pack(side="left", padx=6)
        self.scope_run_button = ttk.Button(bar, text="Pause", width=12, command=self._toggle_run)
        self.scope_run_button.pack(side="left", padx=6)
        self.trip_info = ttk.Label(bar, style="Bar.TLabel")
        self.trip_info.pack(side="left", padx=6)
        layout_buttons = ttk.Frame(bar, style="Bar.TFrame")
        layout_buttons.pack(side="right", padx=6)
        layout_style = ttk.Style(self)
        layout_style.configure("Toolbutton", background=PANEL2, bordercolor=BORDER, padding=4)
        layout_style.map("Toolbutton", background=[("selected", ACCENT), ("active", "#30363d")],
                         relief=[("selected", "sunken"), ("!selected", "flat")])
        self.scope_layout_images = []
        for count in (1, 2, 4):
            icon = self._scope_layout_icon(count)
            self.scope_layout_images.append(icon)
            ttk.Radiobutton(layout_buttons, image=icon, value=count, variable=self.scope_layout,
                            command=self._set_scope_layout, style="Toolbutton").pack(side="left", padx=1)
        nav = ttk.Frame(grid, style="Bar.TFrame")
        nav.grid(row=3, column=0, columnspan=2, sticky="ew")
        ttk.Label(nav, text="Time history", style="Bar.TLabel").pack(side="left", padx=6)
        self.history_scroll = ttk.Scrollbar(nav, orient="horizontal", command=self._scroll_scope)
        self.history_scroll.pack(side="left", fill="x", expand=True)
        ttk.Button(nav, text="Export CSV", command=self._export_csv).pack(side="right", padx=(6, 0))
        ttk.Button(nav, text="Live", command=self._resume_live).pack(side="right", padx=6)
        self.inverter_view = InverterView(self.view_tabs, self)
        self.view_tabs.add(self.inverter_view, text="Inverter: IGBT switching / current flow")
        self.view_tabs.bind("<<NotebookTabChanged>>", lambda _e: self._draw())
        self.scopes = []
        for i, group in enumerate(DEFAULT_SCOPES):
            scope = Scope(grid, self, group)
            scope.grid(row=1 + i // 2, column=i % 2, sticky="nsew", padx=(0 if i % 2 == 0 else 4, 0),
                       pady=(0 if i < 2 else 4, 0))
            self.scopes.append(scope)
        self._set_scope_layout()

    def _set_scope_layout(self):
        count = self.scope_layout.get()
        for index, scope in enumerate(self.scopes):
            if index < count:
                scope.grid(row=1 + index // 2, column=index % 2,
                           sticky="nsew", padx=(0 if index % 2 == 0 else 4, 0),
                           pady=(0 if index < 2 else 4, 0))
            else:
                scope.grid_remove()
        self.scope_grid.rowconfigure(1, weight=1)
        self.scope_grid.rowconfigure(2, weight=1 if count == 4 else 0)
        self.scope_grid.columnconfigure(0, weight=1)
        self.scope_grid.columnconfigure(1, weight=1 if count >= 2 else 0)
        self.mark_dirty()

    def _scope_layout_icon(self, count):
        image = tk.PhotoImage(master=self, width=28, height=20)
        image.put(PANEL2, to=(0, 0, 28, 20))
        columns = 1 if count == 1 else 2
        rows = 2 if count == 4 else 1
        margin, gap = 3, 2
        cell_width = (28 - 2 * margin - gap * (columns - 1)) // columns
        cell_height = (20 - 2 * margin - gap * (rows - 1)) // rows
        for row in range(rows):
            for column in range(columns):
                x = margin + column * (cell_width + gap)
                y = margin + row * (cell_height + gap)
                image.put(BORDER, to=(x, y, x + cell_width, y + cell_height))
                image.put(SCOPE_BG, to=(x + 1, y + 1, x + cell_width - 1, y + cell_height - 1))
        return image

    def _build_footer(self, parent):
        footer = tk.Frame(parent, background=BG)
        parent.add(footer, weight=1)
        top = tk.Frame(footer, background=BG)
        top.pack(fill="x")
        tk.Label(top, text="EVENT LOG", fg=MUTED, bg=BG, font=UI_BOLD).pack(side="left")
        tk.Label(top, text="Not Rockwell firmware - not for tuning or safety verification",
                 fg=MUTED, bg=BG, font=UI_FONT).pack(side="right")
        log_frame = tk.Frame(footer, background=BG)
        self.log_text = tk.Text(log_frame, height=4, background=SCOPE_BG, foreground=TEXT, font=MONO, borderwidth=0,
                                highlightthickness=1, highlightbackground=BORDER, wrap="word", padx=8, pady=4)
        log_scroll = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=log_scroll.set)
        log_frame.pack(fill="both", expand=True, pady=(4, 0))
        self.log_text.pack(side="left", fill="both", expand=True)
        log_scroll.pack(side="right", fill="y")
        self.log_text.tag_configure("warn", foreground=ORANGE)
        self.log_text.tag_configure("error", foreground=RED)
        self.log_text.tag_configure("good", foreground=GREEN)
        self.log_text.configure(state="disabled")

    # ----- helpers -----------------------------------------------------------
    @staticmethod
    def _time_text(seconds):
        return f"{seconds * 1e3:g} ms" if seconds < 1 else f"{seconds:g} s"

    def _window(self):
        text = self.time_base.get()
        value = float(text.split()[0])
        return value / 1e3 if text.endswith("ms") else value

    def mark_dirty(self):
        self.dirty = True

    def log(self, text, tag=None):
        follow_tail = self.log_text.yview()[1] >= 0.999
        self.log_text.configure(state="normal")
        self.log_text.insert("end", f"[t={self.engine.t:8.3f} s] {text}\n", tag or ())
        if follow_tail:
            self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _hover(self, spec):
        unit = UNIT_TEXT.get(spec.unit, spec.unit)
        self._hover_text(f"{spec.label} [{unit}]  range {spec.minimum:g} to {spec.maximum:g}", spec.explanation)

    def _hover_text(self, title, description):
        self.help.configure(state="normal")
        self.help.delete("1.0", "end")
        self.help.insert("1.0", f"{title}\n{description}")
        self.help.yview_moveto(0)
        self.help.configure(state="disabled")

    def _guard(self, action, *args):
        try:
            action(*args)
            return True
        except ValueError as error:
            self.log(str(error), "error")
            return False

    # ----- actions -----------------------------------------------------------
    def _update_bus_limits(self):
        k = self.engine.k
        self.bus_limits.configure(text=f"Nominal DC bus: {k['v_nominal']:.1f} V\n"
                                  f"UV: {k['uv_level']:.1f} V   Brake: {k['brake_on']:.1f} V   OV: {k['ov_level']:.1f} V")

    def _set_drive(self, key, value):
        ok = self._guard(self.engine.set_drive, key, value)
        if ok and key == "pwm_freq":
            self._apply_time_base()
        if ok and key == "line_voltage" and self.engine.motor_type == "PMSM":
            self._update_derived()
        if ok and key in ("line_voltage", "uv_pct", "ov_pct", "brake_pct"):
            self._update_bus_limits()
        return ok

    def _set_ui(self, key, value):
        if key == "sim_speed":
            self.sim_speed = value
        return True

    def _set_option(self, key):
        var, _box = self.options[key]
        setattr(self.engine, key, var.get())
        self.log(f"{dict((k, l) for k, l, _d, _p in OPTION_TEXT)[key]}: {'ON' if var.get() else 'OFF'}")
        if key == "if_enable":
            self._refresh_enabled()

    def _set_stop_mode(self):
        label_to_key = {
            "Ramp": "RAMP",
            "Coast": "COAST",
            "DC brake": "DC_BRAKE",
            "Ramp + EM brake": "RAMP_EM_BRAKE",
        }
        self.engine.stop_mode = label_to_key[self.stop_mode_var.get()]
        self.engine.coast_stop = self.engine.stop_mode == "COAST"
        self._refresh_enabled()
        self.log(f"Stop method: {self.stop_mode_var.get()}.")

    def _set_pwm_method(self, _event):
        self.engine.pwm_method = self.pwm_var.get()
        self._update_derived()
        self.log(f"PWM method: {self.engine.pwm_method} (next control period).")
        self.mark_dirty()

    def _set_align(self):
        key = next(k for k, v in PM_ALIGN.items() if v == self.align_var.get())
        self.engine.pm_align = key
        self._refresh_enabled()
        self.log(f"PM alignment method: {PM_ALIGN[key]} (applies at the next start).")

    def _set_fault(self, key):
        on = self.fault_vars[key].get()
        self.engine.faults[key] = on
        self.log(f"Fault injection {'ACTIVE' if on else 'cleared'}: {FAULT_TEXT[key][0]}", "warn" if on else None)

    def _toggle_run(self):
        if self.running:
            self._set_running(False)
        else:
            self._resume_live()

    def _set_running(self, running):
        self.running = running
        self.run_button.configure(text="Pause" if running else "Run")
        self.scope_run_button.configure(text="Pause" if running else "Resume Live",
                                        style="TButton" if running else "Go.TButton")
        self.last_wall = time.perf_counter()
        self.mark_dirty()

    def _reset(self):
        self.engine.reset()
        self._live_scope()
        self.last_state = None
        for scope in self.scopes:
            scope.range = None
        self.log("Simulation reset: rotor at rest, bus charged, drive stopped.")
        self.mark_dirty()

    def _start(self):
        if self._guard(self.engine.start):
            self.log("Start command.", "good")

    def _stop(self):
        if self.engine.state in ("STOPPED", "TRIPPED", "EM_WAIT", "EM_ENGAGING", "EM_BRAKE"):
            return  # the engine ignores Stop here: nothing to stop or already braking to a halt
        if not self._guard(self.engine.stop):
            return
        labels = {
            "RAMP": "ramp",
            "COAST": "coast",
            "DC_BRAKE": "DC brake",
            "RAMP_EM_BRAKE": "ramp + EM brake",
        }
        # The engine coasts instead of the selected method during flying start or magnetizing.
        mode = self.engine.last_stop_mode or self.engine.stop_mode
        self.log("Stop command (" + labels[mode] + ").")
        self.mark_dirty()
        self._update_status()

    def _fault_reset(self):
        self.engine.fault_reset()
        self.log("Fault reset.")

    def _spin(self):
        rpm = self.engine.drive["prespin"]
        if self._guard(self.engine.spin, rpm):
            self.log(f"Rotor spun to {rpm:g} rpm by external drive (inverter off).")

    def _selected(self, key):
        var, _combo, labels = self.config_combos[key]
        return next(k for k, v in labels.items() if v == var.get())

    def _sync_config_combos(self):
        """Show the engine's structure and offer only valid choices."""
        e = self.engine
        fv = e.method == "FV"
        allowed = {
            "motor": list(MOTOR_LABELS),
            "method": list(METHODS) if e.motor_type == "IM" else ["FV", "DTC"],
            "feedback": list(FEEDBACKS) if fv and e.mode != "POSITION" else ["ENCODER"],
            "mode": list(MODES) if fv or e.method == "DTC" else ["VELOCITY"],
            "curve": list(VHZ_CURVES),
        }
        current = {"motor": e.motor_type, "method": e.method, "feedback": e.feedback, "mode": e.mode,
                   "curve": e.vhz_curve}
        for key, (var, combo, labels) in self.config_combos.items():
            combo.configure(values=[labels[k] for k in allowed[key]])
            var.set(labels[current[key]])
            usable = (key != "feedback" or fv) and (key != "curve" or e.method == "VHZ")
            combo.state(["!disabled", "readonly"] if usable else ["disabled"])
        if not fv and e.method != "DTC":
            self.config_combos["feedback"][0].set("n/a (frequency method)")

    def _change_config(self, changed):
        e = self.engine
        if changed == "curve":
            e.vhz_curve = self._selected("curve")
            self._refresh_enabled()
            self.log(f"V/Hz curve: {VHZ_CURVES[e.vhz_curve]}.")
            return
        motor, method, mode = self._selected("motor"), self._selected("method"), self._selected("mode")
        feedback = self._selected("feedback") if e.method == "FV" else "ENCODER"
        notes = []
        if motor == "PMSM" and method not in ("FV", "DTC"):
            method = "FV"
            notes.append("selected FOC for the PM motor")
        if method not in ("FV", "DTC") and mode != "VELOCITY":
            mode = "VELOCITY"
            notes.append("frequency methods support velocity mode only")
        if (mode == "POSITION" or method == "DTC") and feedback != "ENCODER":
            feedback = "ENCODER"
            notes.append("selected encoder feedback")
        new = (motor, method, feedback if method in ("FV", "DTC") else "SENSORLESS", mode)
        if new == (e.motor_type, e.method, e.feedback, e.mode):
            self._sync_config_combos()
            return
        if e.state != "STOPPED" or e.w != 0 or self.scope_start is not None:
            if not ModeChangeDialog(self, title=f"Switch {changed}?").result:
                self._sync_config_combos()
                return
        if self._guard(e.configure, motor, method, feedback, mode):
            if notes:
                self.log("Adjusted: " + "; ".join(notes) + ".", "warn")
            self.last_state = None
            self._refresh_mode()
            fb = f", {FEEDBACKS[e.feedback]}" if e.method in ("FV", "DTC") else ""
            self.log(f"Configured {MOTOR_LABELS[motor]}: {METHODS[method]}{fb}, {MODES[mode]} mode. Simulation reset.")
        self._sync_config_combos()

    def _refresh_enabled(self):
        e = self.engine
        stop_labels = {"RAMP": "Ramp", "COAST": "Coast", "DC_BRAKE": "DC brake",
                       "RAMP_EM_BRAKE": "Ramp + EM brake"}
        choices = ("Ramp", "Coast", "DC brake", "Ramp + EM brake")
        self.stop_combo.configure(values=choices)
        self.stop_mode_var.set(stop_labels[e.stop_mode])
        self.pwm_combo.state(["disabled"] if e.method == "DTC" else ["!disabled", "readonly"])
        self.pwm_var.set("Direct switching" if e.method == "DTC" else e.pwm_method)
        for key, row in self.rows.items():
            row.set_enabled(_param_enabled(e, key))
        for key, (_var, box) in self.options.items():
            box.state(["!disabled"] if _option_enabled(e, key) else ["disabled"])
        pm_start = e.sensorless and e.motor_type == "PMSM" and e.if_enable
        self.align_combo.state(["!disabled", "readonly"] if pm_start else ["disabled"])

    def _refresh_mode(self):
        self._live_scope()
        self._sync_config_combos()
        self._refresh_enabled()
        self._build_motor_page()
        self._apply_time_base()
        for scope in self.scopes:
            scope._group_changed()

    def _apply_motor(self):
        values = {}
        for key, (var, _entry) in self.motor_entries.items():
            try:
                values[key] = float(var.get())
            except ValueError:
                self.log(f"Invalid number for {key}.", "error")
                return
        motor = dict(self.engine.motor)
        for key, value in values.items():
            if not self._guard(self.engine.set_motor, key, value):
                for k, v in motor.items():
                    self.engine.motor[k] = v
                self.engine._derive()
                self._build_motor_page()
                return
        self._update_derived()
        self.log("Motor parameters applied.", "good")

    def _load_motor_config(self):
        folder = Path(__file__).resolve().parents[2] / "motor config"
        filename = filedialog.askopenfilename(parent=self, title="Load motor config", initialdir=str(folder),
                    filetypes=[("Motor configurations", "*.IM *.SPM *.IPM *._SPM"), ("All files", "*.*")])
        if not filename:
            return
        try:
            kind, values, notes = read_motor_config(filename)
            specs = IM_MOTOR if kind == "IM" else PMSM_MOTOR
            lines = [f"{p.label}: {values[p.key]:.6g} {p.unit}" for p in specs]
            details = "\n".join([f"{Path(filename).name} ({kind})", "", *lines, "", *notes,
                                 "Motor electrical data only. Drive settings stay unchanged.",
                                 "Apply and reset the simulation history?"])
            if not messagebox.askokcancel("Load motor config", details, parent=self):
                return
            self.engine.load_motor(kind, values)
        except (OSError, ValueError) as exc:
            messagebox.showerror("Motor config", str(exc), parent=self)
            return
        self.last_state = None
        self._refresh_mode()
        self.log(f"Loaded {kind} motor: {Path(filename).name}. " + " ".join(notes))

    def _default_motor(self):
        specs = IM_MOTOR if self.engine.motor_type == "IM" else PMSM_MOTOR
        for spec in specs:
            self.motor_entries[spec.key][0].set(f"{spec.default:g}")
        self._apply_motor()

    def _reset_scope_view(self):
        self.scope_start = self.trip_zoom = None
        self.mark_dirty()

    def _select_trip(self):
        self._reset_scope_view()
        if self.show_trip.get():
            self._set_running(False)

    def _live_scope(self):
        self.show_trip.set(False)
        self._reset_scope_view()

    def _resume_live(self):
        self._live_scope()
        self._set_running(True)

    def _scope_view(self):
        snap = self.engine.trip_snapshot if self.show_trip.get() else None
        if snap:
            records = snap["rows"]
            low, high = max(0.0, snap["t"] - 0.08), snap["t"] + 0.02
            window = min(self.trip_zoom or (high - low), high - low)
        else:
            records = self.engine.records
            low = records[0][0] if records else 0.0
            high = self.engine.t
            window = self._window()
        latest = max(low, high - window)
        start = latest if self.scope_start is None else min(latest, max(low, self.scope_start))
        return records, low, high, window, start

    def _seek_scope(self, start):
        records, low, high, window, _ = self._scope_view()
        if not records:
            return
        latest = max(low, high - window)
        if not self.show_trip.get() and start >= latest - 1e-9:
            if self.scope_start is not None:
                self._resume_live()
            return
        self.scope_start = min(latest, max(low, start))
        self._set_running(False)

    def _scroll_scope(self, action, amount, unit=None):
        _, low, high, window, start = self._scope_view()
        if action == "moveto":
            self._seek_scope(low + float(amount) * (high - low))
        elif action == "scroll":
            self._seek_scope(start + int(amount) * window * (0.9 if unit == "pages" else 0.1))

    def _zoom_scope(self, direction, fraction):
        _, low, high, window, start = self._scope_view()
        trip = self.show_trip.get() and self.engine.trip_snapshot is not None
        levels = sorted({min(high - low, w) for w in TIME_BASES}) if trip else TIME_BASES
        target = (max((w for w in levels if w < window - 1e-10), default=window) if direction > 0 else
                  min((w for w in levels if w > window + 1e-10), default=window))
        if target == window:
            return
        if trip:
            self.trip_zoom = target
        else:
            self.time_base.set(self._time_text(target))
            self._apply_time_base()
        if trip or self.scope_start is not None or not self.running:
            self.scope_start = start + fraction * (window - target)
        self.mark_dirty()

    def _apply_time_base(self):
        window = self._window()
        self.engine.record_interval = max(window / 1000, self.engine.k["dt"])
        self.mark_dirty()

    def _export_csv(self):
        if not self.engine.records:
            messagebox.showinfo("Export CSV", "No waveform history is available yet.", parent=self)
            return
        path = filedialog.asksaveasfilename(
            parent=self,
            title="Export waveform history",
            defaultextension=".csv",
            filetypes=(("CSV files", "*.csv"), ("All files", "*.*")),
            initialfile="vfd_scope_history.csv",
        )
        if not path:
            return
        try:
            with open(path, "w", newline="", encoding="utf-8-sig") as stream:
                writer = csv.writer(stream)
                writer.writerow(CHANNELS)
                writer.writerows(self.engine.records)
            self.log(f"Exported {len(self.engine.records)} scope samples to {path}")
        except OSError as error:
            messagebox.showerror("Export CSV", f"Could not write the CSV file:\n{error}", parent=self)

    def _open_analyzer(self):
        root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        if getattr(sys, "frozen", False):
            subprocess.Popen([sys.executable, "--steady-state"], cwd=root)
        else:
            subprocess.Popen([sys.executable, "-m", "vfd_sim.ui.steady_state_app"], cwd=root)
        self.log("Opened the steady-state analyzer in a separate window.")

    # ----- periodic update -----------------------------------------------------
    def _tick(self):
        now = time.perf_counter()
        wall = min(0.1, now - self.last_wall)
        self.last_wall = now
        if self.running and wall > 0:
            t0 = self.engine.t
            try:
                self.engine.advance(self.sim_speed * wall, wall_budget=0.025)
            except ValueError as error:
                self._set_running(False)
                self.log(f"Simulation stopped: {error}", "error")
            self.rt_factor += ((self.engine.t - t0) / wall - self.rt_factor) * 0.2
            self.dirty = True
        self._update_status()
        if self.dirty:
            self._draw()
            self.dirty = False
        self.after(30, self._tick)

    def _update_status(self):
        e = self.engine
        s = e.status()
        if s["state"] != self.last_state:
            if self.last_state is not None:
                tag = "error" if s["state"] == "TRIPPED" else ("good" if s["state"] == "RUNNING" else None)
                message = s["text"]
                if s["state"] in ("RUNNING", "FS_RECOVER", "MAGNETIZING") and s["detected"] is not None:
                    message += f" (detected {s['detected']:.0f} rpm)"
                self.log(message, tag)
            self.last_state = s["state"]
            self.badge.configure(text=s["text"], bg=STATE_COLORS[s["state"]])
            stopped = s["state"] in ("STOPPED", "TRIPPED")
            self.start_button.state(["!disabled"] if s["state"] == "STOPPED" else ["disabled"])
            self.stop_button.state(["disabled"] if stopped else ["!disabled"])
            self.fault_button.state(["!disabled"] if s["state"] == "TRIPPED" else ["disabled"])
            self.load_motor_button.state(["!disabled"] if s["state"] == "STOPPED" else ["disabled"])
            self.spin_button.state(["!disabled"] if not e.gates else ["disabled"])
            for widget in (getattr(self, "apply_motor_button", None), getattr(self, "default_motor_button", None)):
                if widget is not None and widget.winfo_exists():
                    widget.state(["!disabled"] if stopped else ["disabled"])
        if self.badge.cget("text") != s["text"]:
            self.badge.configure(text=s["text"])
        self.spin_button.state(["!disabled"] if not e.gates else ["disabled"])
        m = self.metrics
        m["t"].configure(text=f"{s['t']:8.3f}")
        m["rt"].configure(text=f"{self.rt_factor:7.3f}x" if self.running else "  paused")
        m["rpm"].configure(text=f"{s['rpm']:8.1f}")
        m["te"].configure(text=f"{s['te']:8.2f}")
        last = e.records[-1] if e.records else None
        if last:
            ia, ib, ic = last[INDEX["ia"]], last[INDEX["ib"]], last[INDEX["ic"]]
            m["i"].configure(text=f"{math.hypot((2 * ia - ib - ic) / 3, (ib - ic) / math.sqrt(3)):8.2f}")
        vdc_colour = RED if s["vdc"] > e.k["ov_level"] * 0.97 else (ORANGE if s["bus_limited"] or s["brake"] else TEXT)
        m["vdc"].configure(text=f"{s['vdc']:8.1f}", fg=vdc_colour)
        thermal_trip = e.thermal_protection and (e.motor_temp >= e.drive["motor_temp_limit"] or
                                                 e.igbt_temp >= e.drive["igbt_temp_limit"])
        m["temp"].configure(text=f"{e.motor_temp:.1f} / {e.igbt_temp:.1f}", fg=RED if thermal_trip else TEXT)
        est = s["drive_rpm"]
        m["det"].configure(text=f"{est:8.1f}" if est is not None else "     ---")
        flags = [name for name, on in (("BUS REG", s["bus_limited"]), ("CHOPPER", s["brake"]),
                                       ("EM BRAKE", s["em_brake"]),
                                       ("ECON", s["econ"])) if on]
        if s["if_phase"] in ("IPD", "ALIGN", "IF"):
            flags.insert(0, {"IPD": "SIX POLE", "ALIGN": "ALIGN", "IF": "I/f OPEN LOOP"}[s["if_phase"]])
        if s["slip_hz"]:
            flags.append(f"SLIP {s['slip_hz']:+.2f}Hz")
        text = " + ".join(flags) if flags else "none"
        m["flags"].configure(text=text if len(text) <= 22 else text[:21] + "…", fg=ORANGE if flags else MUTED)
        if s["if_phase"] != self.last_if_phase:
            if s["if_phase"] == "ALIGN":
                self.log(f"Pole Align: DC current at 0° (rotor at {math.degrees(e.theta) % 360:.0f}° will be pulled in).")
            elif s["if_phase"] == "IPD":
                self.log("Six Pole: injecting six voltage pulses (0, 180, 60, 240, 120, 300°).")
            elif s["if_phase"] == "IF" and self.last_if_phase == "ALIGN":
                self.log(f"Pole Align done: rotor now at {math.degrees(e.theta) % 360:.0f}°. I/f open loop.")
            elif s["if_phase"] == "IF" and self.last_if_phase == "IPD" and e.ipd_result:
                r = e.ipd_result
                peaks = " ".join(f"{p:.1f}" for p in r["peaks"])
                self.log(f"Six Pole: estimated {r['estimate']:.0f}° (actual {r['actual']:.0f}°); "
                         f"peaks [A] {peaks}. I/f open loop.", "good")
            elif s["if_phase"] == "CLOSED" and self.last_if_phase == "IF":
                self.log("I/f transition: observer closed loop.")
            self.last_if_phase = s["if_phase"]

    def _draw(self):
        if self.view_tabs.index("current") == 1:
            self.inverter_view.step()
            self.inverter_view.redraw()
            return
        records, low, high, window, t_start = self._scope_view()
        span = high - low
        self.history_scroll.set((t_start - low) / span if span > 0 else 0,
                                min(1, (t_start + window - low) / span) if span > 0 else 1)
        snap = self.engine.trip_snapshot
        self.trip_button.state(["!disabled"] if snap else ["disabled"])
        if not snap:
            self.show_trip.set(False)
        trigger = None
        if snap and self.show_trip.get():
            trigger = snap["t"]
            stage = snap["phase"] or snap["state"]
            info = (f"{snap['fault']} at {trigger:.4f} s | {snap['method']} / {stage} | "
                    f"{snap['channel']}: {snap['value']:.2f} {snap['unit']} (threshold {snap['threshold']:.2f})")
        elif not self.running:
            info = f"Paused: {t_start:.3f}–{t_start + window:.3f} s | Resume Live to continue"
        else:
            info = "Live scopes" if not snap else "Live scopes — select Last trip for trigger details"
        self.trip_info.configure(text=info)
        rows = []
        for r in reversed(records):
            if r[0] < t_start:
                break
            if r[0] <= t_start + window:
                rows.append(r)
        rows.reverse()
        times = [r[0] for r in rows]
        for scope in self.scopes:
            scope.draw(times, rows, t_start, window, trigger)


def main():
    enable_dpi_awareness()
    if "--steady-state" in sys.argv:
        from vfd_sim.ui.steady_state_app import MotorApp
        MotorApp().mainloop()
        return
    app = HilApp()
    app.mainloop()


if __name__ == "__main__":
    main()
