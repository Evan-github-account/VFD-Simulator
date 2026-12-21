"""Inverter page: IGBT/diode conduction, current paths, PWM timing and the space-vector hexagon."""

import json
import math
import os
import sys
import tkinter as tk
import tkinter.font as tkfont
from pathlib import Path
from tkinter import ttk

from vfd_sim.ui.theme import (
    AXIS, BG, BORDER, CYAN, GREEN, GRID, MUTED, ORANGE, PANEL, PANEL2, PINK, RED, SCOPE_BG, TEXT, UI_BOLD,
    UI_FONT, YELLOW,
)

PHASES = ("A", "B", "C")
PHASE_COLOURS = (YELLOW, CYAN, PINK)
IDLE = "#6e7681"
IGBT_ON = ORANGE
DIODE_ON = "#7ee787"
GATE_ON = GREEN
GATE_OFF = "#4b5563"
VECTORS = {(1, 0, 0): "V1", (1, 1, 0): "V2", (0, 1, 0): "V3", (0, 1, 1): "V4", (0, 0, 1): "V5", (1, 0, 1): "V6",
           (0, 0, 0): "V0", (1, 1, 1): "V7"}
MIN_CURRENT = 0.05

PATH_TEXT = {
    "T+": "upper IGBT {p}+ conducts: DC+ → motor",
    "D+": "upper diode {p}+ conducts: motor → DC+ (freewheel / regeneration)",
    "D-": "lower diode {p}− conducts: DC− → motor (freewheel)",
    "T-": "lower IGBT {p}− conducts: motor → DC−",
    None: "no current",
}


def carrier(x):
    """Center-aligned triangle used by the engine: 0 at the period edges, 1 in the middle."""
    return 2 * x if x < 0.5 else 2 - 2 * x


def switch_states(duty, x):
    return tuple(1 if d >= 1.0 or d > carrier(x) else 0 for d in duty)


def conduction(gates, states, currents):
    """Which device carries each phase current. Positive current flows from the inverter into the motor."""
    result = []
    for k, i in enumerate(currents):
        if abs(i) < MIN_CURRENT:
            result.append(None)
        elif gates:
            result.append(("T+" if i > 0 else "D+") if states[k] else ("D-" if i > 0 else "T-"))
        else:
            result.append("D-" if i > 0 else "D+")
    return result


class InverterView(tk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, background=BG)
        self.app = app
        self._layout_path = self._settings_path()
        self._layout_ratios = {"main": 0.6, "right": 0.5, "paths": 0.82, "content": 0.8, "controls": 0.3}
        self._layout_error = None
        self._layout_restored = False
        self._load_layout()
        self.font = tkfont.Font(family="Segoe UI", size=10)
        self.bold = tkfont.Font(family="Segoe UI Semibold", size=11)
        self.mono = tkfont.Font(family="Consolas", size=10)
        self.frac = tk.DoubleVar(value=0.1)
        self.animate = tk.BooleanVar(value=True)
        self.sweep_speed = tk.DoubleVar(value=1.0)
        self.active_low = tk.BooleanVar(value=False)

        bar = tk.Frame(self, background=PANEL2, highlightthickness=1, highlightbackground=BORDER)
        bar.pack(side="bottom", fill="x", pady=(4, 0))
        self.diagram_split = ttk.PanedWindow(self, orient="vertical")
        self.diagram_split.pack(side="top", fill="both", expand=True)
        canvases = tk.Frame(self.diagram_split, background=BG)
        paths_panel = tk.Frame(self.diagram_split, background=PANEL, highlightthickness=1,
                               highlightbackground=BORDER)
        self.diagram_split.add(canvases, weight=4)
        self.diagram_split.add(paths_panel, weight=1)
        self.paths = tk.Text(paths_panel, height=4, fg=TEXT, bg=PANEL, font=self.mono, wrap="word",
                             relief="flat", borderwidth=0, padx=12, pady=6)
        paths_scroll = ttk.Scrollbar(paths_panel, orient="vertical", command=self.paths.yview)
        self.paths.configure(yscrollcommand=paths_scroll.set, state="disabled")
        self.paths.pack(side="left", fill="both", expand=True)
        paths_scroll.pack(side="right", fill="y")
        self.main_split = ttk.PanedWindow(canvases, orient="horizontal")
        self.main_split.pack(fill="both", expand=True)
        schematic_panel = tk.Frame(self.main_split, background=BG)
        self.schematic = self._canvas(schematic_panel)
        self.schematic.pack(fill="both", expand=True)
        self.right_split = ttk.PanedWindow(self.main_split, orient="vertical")
        self.hexagon = self._canvas(self.right_split)
        pwm_panel = tk.Frame(self.right_split, bg=PANEL2)
        ttk.Checkbutton(pwm_panel, text="Active low (upper gate ON = 0)", variable=self.active_low,
                        command=self.redraw).pack(anchor="w")
        self.pwm = self._canvas(pwm_panel)
        self.pwm.pack(fill="both", expand=True)
        self.main_split.add(schematic_panel, weight=3)
        self.main_split.add(self.right_split, weight=2)
        self.right_split.add(self.hexagon, weight=1)
        self.right_split.add(pwm_panel, weight=1)
        self.main_split.bind("<ButtonRelease-1>", self._on_sash_release, add="+")
        self.right_split.bind("<ButtonRelease-1>", self._on_sash_release, add="+")
        self.diagram_split.bind("<ButtonRelease-1>", self._on_sash_release, add="+")
        self.bind("<Map>", lambda _event: self.after_idle(self._restore_layout), add="+")

        self.period_label = tk.Label(bar, fg=MUTED, bg=PANEL2, font=UI_BOLD)
        self.period_label.pack(side="left", padx=(12, 8), pady=6)
        ttk.Scale(bar, from_=0.0, to=1.0, variable=self.frac, length=260,
                  command=lambda _v: self.redraw()).pack(side="left")
        self.frac_label = tk.Label(bar, text="", fg=TEXT, bg=PANEL2, font=self.mono, width=20, anchor="w")
        self.frac_label.pack(side="left", padx=8)
        ttk.Checkbutton(bar, text="Animate sweep", variable=self.animate).pack(side="left", padx=8)
        tk.Label(bar, text="Speed", fg=MUTED, bg=PANEL2, font=UI_FONT).pack(side="left", padx=(4, 2))
        ttk.Scale(bar, from_=0.1, to=5.0, variable=self.sweep_speed, length=100,
                  command=self._update_speed_label).pack(side="left")
        self.speed_label = tk.Label(bar, text="1.0x", fg=TEXT, bg=PANEL2, font=self.mono, width=5, anchor="w")
        self.speed_label.pack(side="left", padx=(4, 2))
        tk.Label(bar, text="Orange = conducting IGBT    Green = conducting diode", fg=MUTED, bg=PANEL2,
                 font=UI_FONT).pack(side="left", padx=12)
        for canvas in (self.schematic, self.hexagon, self.pwm):
            canvas.bind("<Configure>", lambda _e: self.after_idle(self.redraw))

    @staticmethod
    def _canvas(parent):
        return tk.Canvas(parent, background=SCOPE_BG, highlightthickness=1, highlightbackground=BORDER)

    @staticmethod
    def _settings_path():
        if sys.platform == "win32":
            base = Path(os.environ.get("LOCALAPPDATA", Path.home() / "AppData" / "Local"))
        else:
            base = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config"))
        return base / "VFD Simulator" / "inverter_layout.json"

    def _load_layout(self):
        try:
            settings = json.loads(self._layout_path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return
        except (OSError, UnicodeDecodeError, json.JSONDecodeError) as error:
            self._layout_error = f"Could not load inverter layout: {error}"
            return
        if not isinstance(settings, dict):
            self._layout_error = "Could not load inverter layout: settings must be a JSON object."
            return
        for key, low, high in (("main", 0.3, 0.8), ("right", 0.25, 0.75), ("paths", 0.55, 0.95),
                               ("content", 0.55, 0.9), ("controls", 0.18, 0.55)):
            ratio = settings.get(f"{key}_ratio", self._layout_ratios[key])
            if not isinstance(ratio, (int, float)) or isinstance(ratio, bool) or not math.isfinite(ratio):
                self._layout_error = f"Could not load inverter layout: invalid {key} pane ratio."
                return
            self._layout_ratios[key] = min(high, max(low, float(ratio)))

    def _restore_layout(self):
        if self._layout_restored or not self.winfo_ismapped():
            return
        width = self.main_split.winfo_width()
        height = self.right_split.winfo_height()
        split_height = self.diagram_split.winfo_height()
        if width <= 1 or height <= 1 or split_height <= 1:
            self.after(50, self._restore_layout)
            return
        self.diagram_split.sashpos(0, int(split_height * self._layout_ratios["paths"]))
        self.main_split.sashpos(0, int(width * self._layout_ratios["main"]))
        self.right_split.sashpos(0, int(height * self._layout_ratios["right"]))
        self._layout_restored = True
        if self._layout_error:
            self.app.log(self._layout_error, "warn")
            self._layout_error = None

    def _on_sash_release(self, _event):
        self.after_idle(self._save_layout)

    def _save_layout(self):
        width, height = self.main_split.winfo_width(), self.right_split.winfo_height()
        split_height = self.diagram_split.winfo_height()
        if width > 1:
            self._layout_ratios["main"] = min(0.8, max(0.3, self.main_split.sashpos(0) / width))
        if height > 1:
            self._layout_ratios["right"] = min(0.75, max(0.25, self.right_split.sashpos(0) / height))
        if split_height > 1:
            self._layout_ratios["paths"] = min(0.95, max(0.55, self.diagram_split.sashpos(0) / split_height))
        self._write_layout()

    def layout_ratio(self, key):
        return self._layout_ratios[key]

    def save_outer_layout(self, controls_ratio, content_ratio):
        self._layout_ratios["controls"] = min(0.55, max(0.18, controls_ratio))
        self._layout_ratios["content"] = min(0.9, max(0.55, content_ratio))
        self._write_layout()

    def _write_layout(self):
        settings = {f"{key}_ratio": ratio for key, ratio in self._layout_ratios.items()}
        temporary_path = self._layout_path.with_suffix(".tmp")
        try:
            self._layout_path.parent.mkdir(parents=True, exist_ok=True)
            temporary_path.write_text(json.dumps(settings, indent=2) + "\n", encoding="utf-8")
            temporary_path.replace(self._layout_path)
        except OSError as error:
            self.app.log(f"Could not save inverter layout: {error}", "error")

    # ----- update -------------------------------------------------------------
    def step(self):
        if self.animate.get():
            self.frac.set((self.frac.get() + 0.006 * self.sweep_speed.get()) % 1.0)

    def _update_speed_label(self, value):
        self.speed_label.configure(text=f"{float(value):.1f}x")

    def redraw(self):
        e = self.app.engine
        snap = e.inverter_state()
        self.period_label.configure(text="INSTANT IN DTC SAMPLE" if e.method == "DTC" else "INSTANT IN PWM PERIOD")
        x = self.frac.get()
        gates = snap["gates"]
        states = switch_states(snap["duty"], x) if gates else (0, 0, 0)
        conds = conduction(gates, states, snap["i"])
        upper = [c in ("T+", "D+") for c in conds]
        i_dc = sum(i for i, up in zip(snap["i"], upper) if up)
        ts_us = 1e6 / snap["pwm_freq"]
        self.frac_label.configure(text=f"{x * 100:5.1f} % = {x * ts_us:5.0f} µs")
        self._draw_schematic(snap, states, conds, i_dc)
        self._draw_hexagon(snap, states, e.drive["current_limit"])
        self._draw_pwm(snap, x)
        lines = []
        for k, p in enumerate(PHASES):
            gate = (f"gate {p}+ {'ON ' if states[k] else 'off'} / {p}− {'off' if states[k] else 'ON '}"
                    if gates else "gates off      ")
            lines.append(f"Phase {p}  {snap['i'][k]:+7.2f} A   {gate}   {PATH_TEXT[conds[k]].format(p=p)}")
        flow = "capacitor → motor (motoring)" if i_dc > MIN_CURRENT else (
            "motor → capacitor (regenerating / freewheel)" if i_dc < -MIN_CURRENT else "no DC-link current")
        lines.append(f"DC link  {i_dc:+7.2f} A   {flow}")
        follow_tail = self.paths.yview()[1] >= 0.999
        self.paths.configure(state="normal")
        self.paths.delete("1.0", "end")
        self.paths.insert("1.0", "\n".join(lines))
        if follow_tail:
            self.paths.see("end")
        self.paths.configure(state="disabled")

    # ----- schematic ------------------------------------------------------------
    def _draw_schematic(self, snap, states, conds, i_dc):
        c = self.schematic
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 200 or h < 150:
            return
        u = max(0.8, min(w / 760, h / 470))
        gates = snap["gates"]
        if gates:
            vec = VECTORS[states]
            title = f"Switching state {''.join(map(str, states))}  ({vec}{', zero vector' if vec in ('V0', 'V7') else ''})"
        else:
            title = "Gates disabled: all IGBTs off, current can only flow through diodes"
        text_width = max(100, w - 24)
        heading = c.create_text(12, 10, text="Three-phase IGBT inverter", anchor="nw", width=text_width,
                                fill=TEXT, font=self.bold)
        heading_bottom = c.bbox(heading)[3]
        state = c.create_text(12, heading_bottom + 3, text=title, anchor="nw", width=text_width,
                              fill=ORANGE if gates else MUTED, font=self.font)
        header_bottom = c.bbox(state)[3]
        y_top = max(0.17 * h, header_bottom + self.font.metrics("linespace") + 14 * u + 6)
        y_bot = 0.86 * h
        if y_bot - y_top < max(70, 140 * u):
            c.create_text(w / 2, h / 2, text="Enlarge this panel to prevent diagram labels from overlapping",
                          width=text_width, justify="center", fill=MUTED, font=self.font)
            return
        y_mid = (y_top + y_bot) / 2
        x_cap, x_brake = 0.07 * w, 0.17 * w
        legs = (0.32 * w, 0.46 * w, 0.60 * w)
        x_motor = 0.87 * w
        y_up = y_top + (y_mid - y_top) * 0.42
        y_lo = y_mid + (y_bot - y_mid) * 0.58
        out_y = (y_mid - 34 * u, y_mid, y_mid + 34 * u)

        up_any = any(cond in ("T+", "D+") for cond in conds)
        lo_any = any(cond in ("T-", "D-") for cond in conds)
        c.create_line(x_cap, y_top, legs[-1], y_top, fill=RED if up_any else IDLE, width=3 if up_any else 2)
        c.create_line(x_cap, y_bot, legs[-1], y_bot, fill="#79c0ff" if lo_any else IDLE, width=3 if lo_any else 2)
        c.create_text(x_cap - 4, y_top - 8, text="DC+", anchor="se", fill=TEXT, font=self.font)
        c.create_text(x_cap - 4, y_bot + 8, text="DC−", anchor="ne", fill=TEXT, font=self.font)

        # DC bus capacitor
        plate = 16 * u
        c.create_line(x_cap, y_top, x_cap, y_mid - 5 * u, fill=IDLE, width=2)
        c.create_line(x_cap, y_mid + 5 * u, x_cap, y_bot, fill=IDLE, width=2)
        c.create_line(x_cap - plate, y_mid - 5 * u, x_cap + plate, y_mid - 5 * u, fill=TEXT, width=3)
        c.create_line(x_cap - plate, y_mid + 5 * u, x_cap + plate, y_mid + 5 * u, fill=TEXT, width=3)
        c.create_text(x_cap + plate + 6, y_mid - 14 * u, text="C", anchor="w", fill=MUTED, font=self.font)
        c.create_text(x_cap + plate + 6, y_mid + 14 * u, text=f"{snap['vdc']:.0f} V", anchor="w", fill=TEXT,
                      font=self.mono)

        # Brake chopper (resistor over a switch)
        brake = snap["brake"]
        col = RED if brake else IDLE
        c.create_line(x_brake, y_top, x_brake, y_bot, fill=col, width=2)
        c.create_rectangle(x_brake - 7 * u, y_top + 0.12 * (y_bot - y_top), x_brake + 7 * u,
                           y_top + 0.36 * (y_bot - y_top), fill=SCOPE_BG, outline=col, width=2)
        c.create_rectangle(x_brake - 12 * u, y_mid + 0.12 * (y_bot - y_top), x_brake + 12 * u,
                           y_mid + 0.26 * (y_bot - y_top), fill="#3a1414" if brake else SCOPE_BG, outline=col, width=2)
        c.create_text(x_brake, y_mid + 0.19 * (y_bot - y_top), text="BR", fill=TEXT, font=self.font)
        c.create_text(x_brake + 10 * u, y_top + 0.24 * (y_bot - y_top), text="R", anchor="w", fill=MUTED, font=self.font)
        c.create_text(x_brake, y_bot + 8, text="Brake " + ("ON" if brake else "off"), anchor="n",
                      fill=RED if brake else MUTED, font=self.font)

        # DC-link current arrow on the + rail
        if abs(i_dc) > MIN_CURRENT:
            xa, xb = x_brake + 18 * u, legs[0] - 26 * u
            if i_dc < 0:
                xa, xb = xb, xa
            c.create_line(xa, y_top - 10 * u, xb, y_top - 10 * u, fill=ORANGE, width=2, arrow="last",
                          arrowshape=(10, 12, 4))
        c.create_text((x_brake + legs[0]) / 2, y_top - 14 * u, text=f"i_dc {i_dc:+.1f} A", anchor="s", fill=ORANGE,
                      font=self.mono)

        for k, x in enumerate(legs):
            p, colour = PHASES[k], PHASE_COLOURS[k]
            cond, i = conds[k], snap["i"][k]
            up_on, lo_on = cond in ("T+", "D+"), cond in ("T-", "D-")
            c.create_line(x, y_top, x, y_up - 26 * u, fill=colour if up_on else IDLE, width=3 if up_on else 2)
            c.create_line(x, y_up + 26 * u, x, y_lo - 26 * u, fill=colour if cond else IDLE, width=3 if cond else 2)
            c.create_line(x, y_lo + 26 * u, x, y_bot, fill=colour if lo_on else IDLE, width=3 if lo_on else 2)
            self._switch(c, x, y_up, f"{p}+", gates and states[k] == 1, cond == "T+", cond == "D+", u)
            self._switch(c, x, y_lo, f"{p}−", gates and states[k] == 0, cond == "T-", cond == "D-", u)

        # Output wires to the motor, with hops where they pass the other legs
        r = 82 * u
        mx = x_motor
        term_x = mx - r
        for k, x in enumerate(legs):
            y, i, colour = out_y[k], snap["i"][k], PHASE_COLOURS[k]
            live = abs(i) >= MIN_CURRENT
            col = colour if live else IDLE
            width = 2 + min(4, abs(i) / 8) if live else 2
            c.create_oval(x - 3, y - 3, x + 3, y + 3, fill=col, outline="")
            start = x
            for xj in legs[k + 1:]:
                c.create_line(start, y, xj - 6 * u, y, fill=col, width=width)
                c.create_arc(xj - 6 * u, y - 6 * u, xj + 6 * u, y + 6 * u, start=0, extent=180, style="arc",
                             outline=col, width=width)
                start = xj + 6 * u
            c.create_line(start, y, term_x, y, fill=col, width=width)
            if live:
                xm = legs[-1] + 34 * u
                dx = 14 * u if i > 0 else -14 * u
                c.create_line(xm - dx, y, xm + dx, y, fill=col, width=width, arrow="last",
                              arrowshape=(10 + width, 12 + width, 4 + width / 2))
            c.create_text(term_x - 6, y - 3, text=f"{i:+.1f} A", anchor="se", fill=col, font=self.mono)

        # Motor: star-connected windings
        c.create_oval(mx - r, y_mid - r, mx + r, y_mid + r, outline=AXIS, width=2)
        star = (mx + 30 * u, y_mid)
        for k in range(3):
            y, i, colour = out_y[k], snap["i"][k], PHASE_COLOURS[k]
            col = colour if abs(i) >= MIN_CURRENT else IDLE
            c.create_line(term_x, y, mx - 56 * u, y, fill=col, width=2)
            for n in range(4):
                x0 = mx - 56 * u + n * 9 * u
                c.create_arc(x0, y - 6 * u, x0 + 9 * u, y + 6 * u, start=0, extent=180, style="arc", outline=col,
                             width=2)
            c.create_line(mx - 20 * u, y, star[0], star[1], fill=col, width=2)
            c.create_text(term_x + 8 * u, y - 3, text=PHASES[k].lower(), anchor="sw", fill=col, font=self.font)
        c.create_oval(star[0] - 3, star[1] - 3, star[0] + 3, star[1] + 3, fill=TEXT, outline="")
        c.create_text(mx, y_mid + r + 6, text="Motor (star)", anchor="n", fill=MUTED, font=self.font)

    def _switch(self, c, x, yc, name, gate_on, igbt_on, diode_on, u):
        col = IGBT_ON if igbt_on else IDLE
        wd = 3 if igbt_on else 2
        c.create_line(x, yc - 26 * u, x, yc - 14 * u, x - 12 * u, yc - 7 * u, fill=col, width=wd)
        c.create_line(x - 12 * u, yc - 14 * u, x - 12 * u, yc + 14 * u, fill=col, width=wd)
        c.create_line(x - 12 * u, yc + 7 * u, x, yc + 14 * u, fill=col, width=wd, arrow="last", arrowshape=(7, 8, 3))
        c.create_line(x, yc + 14 * u, x, yc + 26 * u, fill=col, width=wd)
        g = GATE_ON if gate_on else GATE_OFF
        c.create_line(x - 18 * u, yc - 11 * u, x - 18 * u, yc + 11 * u, fill=g, width=2)
        c.create_line(x - 18 * u, yc, x - 30 * u, yc, fill=g, width=2)
        c.create_text(x - 34 * u, yc - 2, text=name, anchor="se", fill=TEXT, font=self.bold)
        c.create_text(x - 34 * u, yc + 2, text="ON" if gate_on else "off", anchor="ne",
                      fill=GATE_ON if gate_on else MUTED, font=self.font)
        dcol = DIODE_ON if diode_on else IDLE
        dw = 3 if diode_on else 2
        xd = x + 22 * u
        c.create_line(x, yc - 20 * u, xd, yc - 20 * u, xd, yc - 7 * u, fill=dcol, width=dw)
        c.create_polygon(xd - 8 * u, yc + 7 * u, xd + 8 * u, yc + 7 * u, xd, yc - 7 * u,
                         fill=dcol if diode_on else SCOPE_BG, outline=dcol, width=2)
        c.create_line(xd - 9 * u, yc - 7 * u, xd + 9 * u, yc - 7 * u, fill=dcol, width=dw)
        c.create_line(xd, yc + 7 * u, xd, yc + 20 * u, x, yc + 20 * u, fill=dcol, width=dw)

    # ----- space vector -------------------------------------------------------------
    def _draw_hexagon(self, snap, states, i_limit):
        c = self.hexagon
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 120 or h < 120:
            return
        line_h = self.font.metrics("linespace")
        c.create_text(10, 8, text="Space vector (α-β)", anchor="nw", fill=TEXT, font=self.bold)
        cx, cy = w / 2, h / 2 + line_h * 0.6
        rad = min(w * 0.5 - 70, h * 0.5 - 2 * line_h - 6)
        if rad < 30:
            return
        vdc = max(snap["vdc"], 1.0)
        pts = []
        for k in range(6):
            a = math.radians(60 * k)
            pts.append((cx + rad * math.cos(a), cy - rad * math.sin(a)))
        c.create_polygon(*[v for pt in pts for v in pt], outline=AXIS, fill="", width=2)
        r_lin = rad * snap["vmax"] / (2 * vdc / 3)
        c.create_oval(cx - r_lin, cy - r_lin, cx + r_lin, cy + r_lin, outline=GRID, dash=(4, 3))
        names = ("V1 100", "V2 110", "V3 010", "V4 011", "V5 001", "V6 101")
        active = VECTORS[states] if snap["gates"] else None
        for k, (px, py) in enumerate(pts):
            c.create_line(cx, cy, px, py, fill=GRID)
            a = math.radians(60 * k)
            lx, ly = cx + (rad + 10) * math.cos(a), cy - (rad + 10) * math.sin(a)
            anchor = "w" if math.cos(a) > 0.3 else ("e" if math.cos(a) < -0.3 else ("s" if math.sin(a) > 0 else "n"))
            on = active == names[k][:2]
            c.create_text(lx, ly, text=names[k], anchor=anchor, fill=ORANGE if on else MUTED, font=self.font)
            if on:
                c.create_line(cx, cy, px, py, fill=ORANGE, width=4, arrow="last", arrowshape=(12, 14, 5))
        if active in ("V0", "V7"):
            c.create_oval(cx - 6, cy - 6, cx + 6, cy + 6, fill=ORANGE, outline="")
            c.create_text(cx + 9, cy + 4, text=f"{active} {'000' if active == 'V0' else '111'}", anchor="nw",
                          fill=ORANGE, font=self.font)
        scale = rad / (2 * vdc / 3)
        va, vb = snap["v_ref"] if snap["gates"] else (0.0, 0.0)
        if math.hypot(va, vb) * scale > 2:
            c.create_line(cx, cy, cx + va * scale, cy - vb * scale, fill=YELLOW, width=2, arrow="last",
                          arrowshape=(10, 12, 4))
        ia, ib = snap["i_ab"]
        iscale = r_lin / max(i_limit, 1e-3)
        if math.hypot(ia, ib) * iscale > 2:
            c.create_line(cx, cy, cx + ia * iscale, cy - ib * iscale, fill=GREEN, width=2, arrow="last",
                          arrowshape=(10, 12, 4))
        y = h - 6
        for text, colour in (("i (scaled to current limit)", GREEN), ("v* average reference", YELLOW),
                             ("applied vector", ORANGE)):
            c.create_text(10, y, text="■ " + text, anchor="sw", fill=colour, font=self.font)
            y -= line_h

    # ----- PWM period -------------------------------------------------------------
    def _draw_pwm(self, snap, x_now):
        c = self.pwm
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 160 or h < 140:
            return
        line_h = self.font.metrics("linespace")
        ts_us = 1e6 / snap["pwm_freq"]
        c.create_text(10, 8, text=f"{snap['pwm_method']}  (Ts = {ts_us:.0f} µs)", anchor="nw", fill=TEXT, font=self.bold)
        left, right = 44, w - 12
        top = 14 + line_h * 1.6
        car_h = (h - top) * 0.38
        car_bot = top + car_h
        span = right - left
        duty = snap["duty"]
        gates = snap["gates"]
        if self.app.engine.method == "DTC":
            c.create_text(left, top, text="Switch state held for one sample (no carrier)", anchor="nw",
                          width=span, fill=MUTED, font=self.font)
        else:
            c.create_line(left, car_bot, left + span / 2, top, right, car_bot, fill=IDLE, width=2)
            c.create_text(left - 6, top, text="1", anchor="e", fill=MUTED, font=self.font)
            c.create_text(left - 6, car_bot, text="0", anchor="e", fill=MUTED, font=self.font)
            for k, d in enumerate(duty):
                y = car_bot - d * car_h
                c.create_line(left, y, right, y, fill=PHASE_COLOURS[k], dash=(5, 3))
        rows_top = car_bot + 10
        row_h = (h - rows_top - line_h - 10) / 3
        active_low = self.active_low.get()
        for k, d in enumerate(duty):
            y_hi = rows_top + k * row_h + row_h * 0.2
            y_lo = rows_top + (k + 1) * row_h - row_h * 0.15
            c.create_text(left - 6, (y_hi + y_lo) / 2, text=f"S{PHASES[k].lower()}", anchor="e", fill=PHASE_COLOURS[k],
                          font=self.font)
            if active_low:
                y_hi, y_lo = y_lo, y_hi
            if not gates:
                c.create_line(left, y_lo, right, y_lo, fill=IDLE, width=2)
                continue
            xa, xb = left + span * d / 2, right - span * d / 2
            if d <= 0:
                pts = (left, y_lo, right, y_lo)
            elif d >= 1:
                pts = (left, y_hi, right, y_hi)
            else:
                pts = (left, y_hi, xa, y_hi, xa, y_lo, xb, y_lo, xb, y_hi, right, y_hi)
            c.create_line(*pts, fill=PHASE_COLOURS[k], width=2)
        if gates:
            edges = sorted({0.0, 1.0, *[d / 2 for d in duty], *[1 - d / 2 for d in duty]})
            y_lab = h - 6
            for a, b in zip(edges, edges[1:]):
                if b - a < 1e-6:
                    continue
                name = VECTORS[switch_states(duty, (a + b) / 2)]
                x0, x1 = left + a * span, left + b * span
                c.create_line(x0, y_lab - line_h - 2, x0, y_lab, fill=GRID)
                if x1 - x0 > self.font.measure(name) + 4:
                    c.create_text((x0 + x1) / 2, y_lab, text=name, anchor="s",
                                  fill=MUTED if name in ("V0", "V7") else ORANGE, font=self.font)
        else:
            c.create_text((left + right) / 2, h - 6, text="Gates disabled", anchor="s", fill=MUTED, font=self.font)
        xc = left + x_now * span
        c.create_line(xc, top - 4, xc, h - line_h - 8, fill=TEXT, width=1, dash=(2, 2))
