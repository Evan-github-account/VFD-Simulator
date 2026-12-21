"""Interactive motor-parameter explorer using only the Python standard library."""

import csv
import math
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from vfd_sim.models.motor_models import IM_PARAMETERS, PMSM_PARAMETERS, induction_curves, pmsm_curves
from vfd_sim.engine.simulation import SIM_PARAMETERS, simulate
from vfd_sim.ui.theme import (
    ACCENT, AXIS, BORDER, CYAN, GRID, MUTED, ORANGE, PANEL, PURPLE, SCOPE_BG, TEXT, set_app_icon, set_taskbar_identity,
)


BACKGROUND = "#f4f7fb"
COLORS = (CYAN, ORANGE, PURPLE)


class Plot(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, background=SCOPE_BG, highlightthickness=1,
                         highlightbackground=BORDER)
        self.data = None
        self.bind("<Configure>", lambda event: self.draw())

    def set_data(self, title, x_label, y_label, x, series):
        self.data = (title, x_label, y_label, x, series)
        self.draw()

    def draw(self):
        self.delete("all")
        if not self.data or self.winfo_width() < 150 or self.winfo_height() < 150:
            return
        title, x_label, y_label, xs, series = self.data
        width, height = self.winfo_width(), self.winfo_height()
        left, right, top, bottom = 78, width - 25, 55, height - 58
        valid = [v for _, ys in series for v in ys if v is not None and math.isfinite(v)]
        if not valid:
            self.create_text(width / 2, height / 2, text="No feasible operating point in this range", fill=MUTED)
            return
        ymin, ymax = min(0, min(valid)), max(0, max(valid))
        if ymax == ymin:
            ymax = ymin + 1
        padding = (ymax - ymin) * .06
        if ymin < 0:
            ymin -= padding
        if ymax > 0:
            ymax += padding
        xmin, xmax = min(xs), max(xs)
        if xmin == xmax:
            xmax = xmin + 1
        px = lambda x: left + (x - xmin) / (xmax - xmin) * (right - left)
        py = lambda y: bottom - (y - ymin) / (ymax - ymin) * (bottom - top)
        self.create_text(left, 17, text=title, anchor="w", fill=TEXT, font=("Segoe UI", 13, "bold"))
        for i in range(6):
            x = left + (right - left) * i / 5
            y = bottom - (bottom - top) * i / 5
            self.create_line(x, top, x, bottom, fill=GRID)
            self.create_line(left, y, right, y, fill=GRID)
            self.create_text(x, bottom + 12, text=f"{xmin + (xmax - xmin) * i / 5:.4g}", fill=MUTED, font=("Segoe UI", 10))
            self.create_text(left - 8, y, text=f"{ymin + (ymax - ymin) * i / 5:.4g}", anchor="e", fill=MUTED, font=("Segoe UI", 10))
        self.create_line(left, top, left, bottom, right, bottom, fill=AXIS)
        if ymin < 0 < ymax:
            self.create_line(left, py(0), right, py(0), fill=AXIS, dash=(4, 3))
        self.create_text((left + right) / 2, height - 12, text=x_label, fill=MUTED, font=("Segoe UI", 10))
        label_id = self.create_text(8, 38, text=y_label, anchor="w", fill=MUTED, font=("Segoe UI", 10))
        legend_x = max(left, self.bbox(label_id)[2] + 24)
        for index, (name, ys) in enumerate(series):
            color = COLORS[index % len(COLORS)]
            self.create_line(legend_x, 38, legend_x + 18, 38, fill=color, width=3)
            name_id = self.create_text(legend_x + 23, 38, text=name, anchor="w", fill=TEXT, font=("Segoe UI", 10))
            legend_x = self.bbox(name_id)[2] + 22
            segment = []
            for x, y in zip(xs, ys):
                if y is None or not math.isfinite(y):
                    if len(segment) >= 4:
                        self.create_line(*segment, fill=color, width=2)
                    segment = []
                else:
                    segment.extend((px(x), py(y)))
            if len(segment) >= 4:
                self.create_line(*segment, fill=color, width=2)


class MotorApp(tk.Tk):
    def __init__(self):
        set_taskbar_identity()
        super().__init__()
        self.title("Motor Parameters and Drive Control Curves")
        set_app_icon(self)
        w, h = self.winfo_screenwidth() - 40, self.winfo_screenheight() - 80
        self.geometry(f"{min(1320, w)}x{min(820, h)}")
        self.minsize(min(1000, w), min(650, h))
        self.configure(background=BACKGROUND)
        self.values = {}
        self.pending = None
        self.mode = tk.StringVar(value="IM")
        self.status = tk.StringVar()
        self.summary = tk.StringVar()

        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("TRadiobutton", background="white")
        style.configure("Analyzer.TNotebook.Tab", padding=(6, 5))
        style.map("Analyzer.TNotebook.Tab", background=[("selected", PANEL)],
                  foreground=[("selected", "white")])
        header = tk.Frame(self, bg=PANEL, padx=20, pady=10)
        header.pack(fill="x")
        tk.Label(header, text="VFD LAB   /   MOTOR ANALYSIS", bg=PANEL, fg=ACCENT,
                 font=("Segoe UI", 9, "bold")).pack(anchor="w")
        tk.Label(header, text="Steady-State Analyzer", bg=PANEL, fg="white",
                 font=("Segoe UI", 18, "bold")).pack(anchor="w")
        tk.Label(header, text="Not for equipment tuning or safety verification",
                 bg=PANEL, fg=MUTED, font=("Segoe UI", 10)).pack(anchor="w")
        ttk.Button(header, text="Export all plots CSV", command=self.export_csv).pack(anchor="e")
        main = tk.Frame(self, bg=BACKGROUND, padx=14, pady=12)
        main.pack(fill="both", expand=True)
        sidebar = tk.Frame(main, bg="white", width=400, padx=12, pady=10)
        sidebar.pack(side="left", fill="y", padx=(0, 12))
        sidebar.pack_propagate(False)
        tk.Label(sidebar, text="Motor and Parameters", bg="white", fg="#17243a",
                 font=("Segoe UI", 14, "bold")).pack(anchor="w")
        choices = tk.Frame(sidebar, bg="white")
        choices.pack(fill="x", pady=6)
        for label, mode in (("Induction (IM)", "IM"), ("Permanent magnet (PMSM)", "PMSM")):
            ttk.Radiobutton(choices, text=label, value=mode, variable=self.mode,
                            command=self.switch_mode).pack(side="left", padx=(0, 8))
        scenario_row = tk.Frame(sidebar, bg="white")
        scenario_row.pack(fill="x", pady=(0, 8))
        tk.Label(scenario_row, text="Scenario", bg="white", fg="#263c56").pack(side="left")
        self.scenario = tk.StringVar(value="Loaded Start")
        scenario_box = ttk.Combobox(scenario_row, textvariable=self.scenario, state="readonly",
                                   values=("Loaded Start", "Flying Start"), width=16)
        scenario_box.pack(side="right")
        scenario_box.bind("<<ComboboxSelected>>", self.schedule_update)
        self.sim_values = {s.key: tk.StringVar(value=f"{s.default:g}") for s in SIM_PARAMETERS}
        self.slider_values = {}
        for key, var in self.sim_values.items():
            var.trace_add("write", lambda *_args, key=key: self.sim_value_changed(key))
        self.form_canvas = tk.Canvas(sidebar, bg="white", highlightthickness=0)
        scrollbar = ttk.Scrollbar(sidebar, orient="vertical", command=self.form_canvas.yview)
        scrollbar.pack(side="right", fill="y")
        self.form_canvas.pack(fill="both", expand=True)
        self.form_canvas.configure(yscrollcommand=scrollbar.set)
        self.form = tk.Frame(self.form_canvas, bg="white")
        self.form_window = self.form_canvas.create_window((0, 0), window=self.form, anchor="nw")
        self.form.bind("<Configure>", lambda event: self.form_canvas.configure(scrollregion=self.form_canvas.bbox("all")))
        self.form_canvas.bind("<Configure>", lambda event: self.form_canvas.itemconfigure(self.form_window, width=event.width))

        right = tk.Frame(main, bg=BACKGROUND)
        right.pack(side="left", fill="both", expand=True)
        note = tk.Frame(right, bg="#e5eff9", padx=12, pady=6)
        note.pack(fill="x", pady=(0, 8))
        tk.Label(note, text="MODEL NOTES", bg="#e5eff9", fg="#224e78",
                 font=("Segoe UI", 9, "bold")).pack(anchor="w")
        details = tk.Label(note, textvariable=self.summary, bg="#e5eff9", fg="#1c3554", justify="left",
                           wraplength=800, font=("Segoe UI", 10))
        details.pack(anchor="w")
        note.bind("<Configure>", lambda e: details.configure(wraplength=max(200, e.width - 30)))
        self.notebook = ttk.Notebook(right, style="Analyzer.TNotebook")
        self.notebook.pack(fill="both", expand=True)
        self.plots = []
        self.tabs = []
        for _ in range(6):
            plot = Plot(self.notebook)
            self.notebook.add(plot, text="")
            self.plots.append(plot)
            self.tabs.append(plot)
        tk.Label(right, textvariable=self.status, bg=BACKGROUND, fg="#b42318",
                 font=("Segoe UI", 10), wraplength=850, justify="left").pack(fill="x", pady=6)
        tk.Label(right, text="Adjust sliders or type values to recompute the complete time history. Scroll for motor parameters.",
                 bg=BACKGROUND, fg="#53657b", wraplength=850, justify="left",
                 font=("Segoe UI", 10)).pack(anchor="w")
        self.switch_mode()

    def switch_mode(self):
        if self.pending is not None:
            self.after_cancel(self.pending)
            self.pending = None
        for child in self.form.winfo_children():
            child.destroy()
        self.form_canvas.yview_moveto(0)
        specs = IM_PARAMETERS if self.mode.get() == "IM" else PMSM_PARAMETERS
        if self.mode.get() not in self.values:
            self.values[self.mode.get()] = {s.key: tk.StringVar(value=f"{s.default:g}") for s in specs}
        tk.Label(self.form, text="01   Dynamic simulation", bg="#e5eff9", fg="#224e78", anchor="w", padx=8,
                 font=("Segoe UI", 11, "bold")).pack(fill="x", pady=(8, 2))
        self.slider_values = {}
        for spec in SIM_PARAMETERS:
            row = tk.Frame(self.form, bg="white", pady=4)
            row.pack(fill="x")
            line = tk.Frame(row, bg="white")
            line.pack(fill="x")
            tk.Label(line, text=spec.label, bg="white", fg="#263c56",
                     font=("Segoe UI", 10, "bold")).pack(side="left")
            ttk.Entry(line, textvariable=self.sim_values[spec.key], width=8).pack(side="right")
            tk.Label(line, text=spec.unit, bg="white", fg="#66788e",
                     font=("Segoe UI", 10)).pack(side="right", padx=4)
            slider_value = tk.DoubleVar()
            try:
                slider_value.set(float(self.sim_values[spec.key].get()))
            except ValueError:
                slider_value.set(spec.default)
            self.slider_values[spec.key] = slider_value
            ttk.Scale(row, from_=spec.minimum, to=spec.maximum, variable=slider_value,
                      command=lambda value, key=spec.key: self.sim_values[key].set(f"{float(value):.3g}")).pack(fill="x")
            tk.Label(row, text=spec.explanation, bg="white", fg="#65778d", justify="left",
                     wraplength=350, font=("Segoe UI", 10)).pack(anchor="w")
        tk.Label(self.form, text="02   Motor model", bg="#e5eff9", fg="#224e78", anchor="w", padx=8,
                 font=("Segoe UI", 11, "bold")).pack(fill="x", pady=(12, 2))
        for spec in specs:
            row = tk.Frame(self.form, bg="white", pady=5)
            row.pack(fill="x")
            line = tk.Frame(row, bg="white")
            line.pack(fill="x")
            tk.Label(line, text=spec.label, bg="white", fg="#263c56",
                     font=("Segoe UI", 10, "bold")).pack(side="left")
            ttk.Entry(line, textvariable=self.values[self.mode.get()][spec.key], width=10).pack(side="right")
            tk.Label(line, text=spec.unit, bg="white", fg="#66788e",
                     font=("Segoe UI", 10)).pack(side="right", padx=5)
            tk.Label(row, text=spec.explanation, bg="white", fg="#65778d", justify="left",
                     wraplength=350, font=("Segoe UI", 10)).pack(anchor="w", pady=(2, 0))
        # One trace per variable, even after switching modes repeatedly.
        for var in self.values[self.mode.get()].values():
            for trace_id in var.trace_info():
                var.trace_remove(trace_id[0], trace_id[1])
            var.trace_add("write", self.schedule_update)
        self.update_plots()

    def export_csv(self):
        available = [plot.data for plot in self.plots if plot.data is not None]
        if not available:
            messagebox.showinfo("Export CSV", "No plot data is available yet.", parent=self)
            return
        path = filedialog.asksaveasfilename(
            parent=self,
            title="Export analyzer plots",
            defaultextension=".csv",
            filetypes=(("CSV files", "*.csv"), ("All files", "*.*")),
            initialfile="motor_analysis.csv",
        )
        if not path:
            return
        try:
            with open(path, "w", newline="", encoding="utf-8-sig") as stream:
                writer = csv.writer(stream)
                writer.writerow(("chart", "x_label", "x", "series", "y_label", "y"))
                for title, x_label, y_label, xs, series in available:
                    for name, ys in series:
                        for x, y in zip(xs, ys):
                            writer.writerow((title, x_label, x, name, y_label, y))
            messagebox.showinfo("Export CSV", f"Exported analyzer plot data to:\n{path}", parent=self)
        except OSError as error:
            messagebox.showerror("Export CSV", f"Could not write the CSV file:\n{error}", parent=self)

    def sim_value_changed(self, key):
        try:
            value = float(self.sim_values[key].get())
            spec = next(spec for spec in SIM_PARAMETERS if spec.key == key)
            if math.isfinite(value) and spec.minimum <= value <= spec.maximum and key in self.slider_values:
                self.slider_values[key].set(value)
        except ValueError:
            pass
        self.schedule_update()

    def schedule_update(self, *_):
        if self.pending is not None:
            self.after_cancel(self.pending)
        self.pending = self.after(150, self.update_plots)

    def update_plots(self):
        self.pending = None
        try:
            values = {key: float(var.get()) for key, var in self.values[self.mode.get()].items()}
            sim_values = {key: float(var.get()) for key, var in self.sim_values.items()}
            if self.mode.get() == "IM":
                speed, torque, current, freq, voltage = induction_curves(values)
                self.summary.set(
                    f"Induction motor: synchronous speed {speed[-1]:.0f} rpm (120f / poles). "
                    "At fixed output frequency, speeds below synchronous speed have positive slip. "
                    "The torque curve is not an actual load operating point. The per-phase equivalent "
                    "circuit neglects core loss, saturation, temperature and drive current limits.")
                charts = (
                    ("Torque vs Speed", "Speed (rpm)", "Torque (N.m)", speed, [("Electromagnetic torque", torque)]),
                    ("Current vs Speed", "Speed (rpm)", "Line current (A RMS)", speed, [("Stator current", current)]),
                    ("V/f Curve", "Output frequency (Hz)", "Line voltage (V RMS)", freq, [("Voltage command", voltage)]),
                )
            else:
                speed, torque, d, q, voltage = pmsm_curves(values)
                self.summary.set(
                    "PMSM: at each speed, negative d-axis and positive q-axis currents are searched "
                    "to maximize positive torque within current and fundamental voltage limits. "
                    "Field weakening may occur at high speed; curves break when no point is feasible. "
                    "Peak dq currents are converted to RMS. Saturation, thermal limits and control dynamics are neglected.")
                charts = (
                    ("Maximum Torque vs Speed", "Speed (rpm)", "Torque (N.m)", speed, [("Maximum positive torque", torque)]),
                    ("Optimal dq Currents", "Speed (rpm)", "Current (A RMS)", speed, [("id", d), ("iq", q)]),
                    ("Voltage Requirement", "Speed (rpm)", "Line voltage (V RMS)", speed, [("Operating voltage", voltage), ("Voltage limit", [values["voltage"]] * len(speed))]),
                )
            result = simulate(self.mode.get(), values, sim_values, self.scenario.get() == "Flying Start")
            self.summary.set(
                self.summary.get() + " Dynamic plots use an approximate PI speed loop, motor torque envelope "
                "and mechanical inertia. Flying start assumes ideal speed capture, not a modeled search algorithm.")
            charts += (
                ("Speed Response", "Time (s)", "Speed (rpm)", result["time"],
                 [("Actual", result["speed"]), ("Ramped reference", result["reference"])]),
                ("Torque Response", "Time (s)", "Torque (N.m)", result["time"],
                 [("Motor", result["torque"]), ("Opposing load", result["load"]), ("Torque limit", result["limit"])]),
                ("Mechanical Power", "Time (s)", "Power (kW)", result["time"],
                 [("Electromagnetic", result["power"])]),
            )
            tab_names = (("Torque-Speed", "Current-Speed", "V/f") if self.mode.get() == "IM"
                         else ("Torque-Speed", "dq Currents", "Voltage"))
            tab_names += ("Speed-Time", "Torque-Time", "Power-Time")
            for i, chart in enumerate(charts):
                self.notebook.tab(self.tabs[i], text=tab_names[i])
                self.plots[i].set_data(*chart)
            self.status.set("")
        except (ValueError, OverflowError, ZeroDivisionError) as error:
            self.status.set(f"Invalid input: {error} Please correct it. Plots show the last valid result.")


if __name__ == "__main__":
    from vfd_sim.ui.hil_app import enable_dpi_awareness

    enable_dpi_awareness()
    MotorApp().mainloop()
