import tkinter as tk
import unittest
import math
from unittest.mock import patch

from vfd_sim.ui.hil_app import HilApp
from vfd_sim.engine.hil_engine import HilEngine, INDEX


class ScopePlaybackTests(unittest.TestCase):
    def setUp(self):
        try:
            self.app = HilApp()
        except tk.TclError as exc:
            if "display" in str(exc).lower():
                self.skipTest(str(exc))
            raise
        self.addCleanup(self.close_app)
        self.app.update()
        self.app.engine.advance(2, float("inf"))
        self.app._draw()

    def close_app(self):
        for callback in self.app.tk.call("after", "info"):
            self.app.after_cancel(callback)
        self.app.destroy()

    def test_simulation_speed_has_linear_extended_range(self):
        row = self.app.rows["sim_speed"]
        self.assertFalse(row.log)
        for position, expected in ((0, 0.01), (250, 2.51), (500, 5.0), (750, 7.5), (1000, 10.0)):
            self.assertAlmostEqual(row._from_pos(position), expected)
        row.var.set("10")
        row._on_entry()
        self.assertEqual(self.app.sim_speed, 10)
        row.var.set("0.01")
        row._on_entry()
        self.assertEqual(self.app.sim_speed, 0.01)

    def test_drag_pauses_both_controls_and_run_exits_history(self):
        app = self.app
        canvas = app.scopes[0].canvas
        canvas.event_generate("<ButtonPress-1>", x=80, y=30)
        canvas.event_generate("<B1-Motion>", x=150, y=30)
        canvas.event_generate("<ButtonRelease-1>", x=150, y=30)
        self.assertFalse(app.running)
        self.assertIsNotNone(app.scope_start)
        self.assertEqual((app.scope_run_button["text"], app.run_button["text"]), ("Resume Live", "Run"))
        canvas.event_generate("<MouseWheel>", x=120, y=30, delta=120)
        self.assertFalse(app.running)
        app.run_button.invoke()
        self.assertTrue(app.running)
        self.assertIsNone(app.scope_start)
        self.assertEqual(app.scope_run_button["text"], "Pause")
        app.scope_run_button.invoke()
        self.assertFalse(app.running)
        app.scope_run_button.invoke()
        self.assertTrue(app.running)
        app._scroll_scope("moveto", "0")
        self.assertFalse(app.running)
        app._scroll_scope("moveto", "1")
        self.assertTrue(app.running)
        self.assertIsNone(app.scope_start)

    def test_orientation_scope_hides_unavailable_value_after_trip(self):
        app = self.app
        engine = app.engine
        engine.configure("PMSM", "FV")
        engine.flying_start = False
        engine.start()
        engine.advance(1.0, float("inf"))
        scope = app.scopes[0]
        scope.group.set("Orientation error")
        scope._group_changed()
        app._draw()
        self.assertNotEqual(scope.values[0]["text"].strip(), "---")
        engine.set_drive("oc_level", 1)
        engine.advance(0.02, float("inf"))
        app._draw()
        self.assertEqual(scope.values[0]["text"].strip(), "---")
        self.assertIsNone(engine.records[-1][INDEX["angle_err"]])

    def test_brake_energy_scope_switch_and_stop_all_modes(self):
        app = self.app
        app.scopes[0].group.set("Brake energy")
        app.scopes[0]._group_changed()
        # Start from rest without the speed search so the motor is turning when Stop is pressed.
        app.engine.flying_start = False
        for mode in ("RAMP", "COAST", "DC_BRAKE", "RAMP_EM_BRAKE"):
            app.engine.reset()
            app.engine.stop_mode = mode
            app._start()
            app.engine.advance(0.5, float("inf"))
            before_rpm = app.engine.w * 60.0 / math.tau
            app._draw()
            app._stop()
            app.engine.advance(5.0, float("inf"))
            app._draw()
            self.assertIn(app.engine.state, ("STOPPED", "DC_BRAKE"))
            if mode == "DC_BRAKE":
                after_rpm = app.engine.w * 60.0 / math.tau
                self.assertLess(after_rpm, before_rpm)

    def test_dc_brake_stop_decelerates_and_accumulates_energy(self):
        engine = HilEngine("IM", "FV", "ENCODER", "VELOCITY")
        engine.stop_mode = "DC_BRAKE"
        engine.flying_start = False
        engine.start()
        engine.advance(2.0, float("inf"))
        before_rpm = engine.w * 60.0 / math.tau
        engine.stop()
        engine.advance(2.0, float("inf"))
        after_rpm = engine.w * 60.0 / math.tau
        brake_energy = engine.records[-1][INDEX["brake_energy"]] if engine.records else 0.0
        self.assertLess(after_rpm, before_rpm)
        self.assertGreater(brake_energy, 0.0)

    def test_ui_dc_brake_stop_keeps_clock_running(self):
        app = self.app
        app.engine.configure("IM", "FV", "ENCODER", "VELOCITY")
        app.engine.stop_mode = "DC_BRAKE"
        app.engine.flying_start = False
        app._start()
        app.engine.advance(4.0, float("inf"))
        self.assertEqual(app.engine.state, "RUNNING")
        before_rpm = app.engine.w * 60.0 / math.tau
        app._stop()
        app.update_idletasks()
        self.assertEqual(app.engine.state, "DC_BRAKE")
        self.assertTrue(app.running)
        time_before = app.engine.t
        app.engine.advance(1.0, float("inf"))
        self.assertGreater(app.engine.t, time_before)
        app.engine.advance(1.0, float("inf"))
        after_rpm = app.engine.w * 60.0 / math.tau
        self.assertLess(after_rpm, before_rpm)

    def test_pm_dc_brake_controls_are_available(self):
        app = self.app
        app.engine.configure("PMSM", "DTC", "ENCODER")
        app._refresh_mode()
        self.assertIn("DC brake", app.stop_combo["values"])
        self.assertFalse(app.rows["dc_brake_level"].entry.instate(["disabled"]))
        self.assertFalse(app.rows["dc_brake_time"].entry.instate(["disabled"]))
        self.assertFalse(app.options["dc_brake_auto"][1].instate(["disabled"]))
        self.assertTrue(app.rows["current_bw"].entry.instate(["disabled"]))
        app.stop_mode_var.set("DC brake")
        app._set_stop_mode()
        self.assertEqual(app.engine.stop_mode, "DC_BRAKE")
        self.assertFalse(app.rows["current_bw"].entry.instate(["disabled"]))
        app.engine.configure("IM", "DTC", "ENCODER")
        app.engine.configure("PMSM", "DTC", "ENCODER")
        self.assertEqual(app.engine.stop_mode, "DC_BRAKE")

    def test_thermal_protection_controls(self):
        app = self.app
        self.assertTrue(app.options["thermal_protection"][0].get())
        self.assertFalse(app.rows["motor_temp_limit"].entry.instate(["disabled"]))
        self.assertTrue(app.rows["pm_flux_temp_coeff"].entry.instate(["disabled"]))
        app.engine.configure("PMSM", "FV", "ENCODER")
        app._refresh_mode()
        self.assertFalse(app.rows["pm_flux_temp_coeff"].entry.instate(["disabled"]))
        app.options["thermal_protection"][0].set(False)
        app._set_option("thermal_protection")
        self.assertFalse(app.engine.thermal_protection)

    def test_header_shows_temperatures_and_wraps_at_minimum_width(self):
        app = self.app
        app.engine.motor_temp = 90.2
        app.engine.igbt_temp = 45.4
        app._update_status()
        self.assertEqual(app.metrics["temp"]["text"], "90.2 / 45.4")
        min_width, min_height = app.minsize()
        app.geometry(f"{min_width}x{min_height}")
        app.update()
        for key in ("temp", "det", "flags"):
            label = app.metrics[key]
            self.assertLessEqual(label.winfo_rootx() + label.winfo_width(),
                                 app.winfo_rootx() + app.winfo_width())

    def test_stop_states_show_stop_method(self):
        app = self.app
        app.engine.configure("IM", "FV", "ENCODER", "VELOCITY")
        app.engine.stop_mode = "RAMP"
        app.engine.flying_start = False
        app._start()
        app.engine.advance(4.0, float("inf"))
        for mode, expected_state, expected_text in (
            ("RAMP", "STOPPING", "Stopping (Ramp)"),
            ("DC_BRAKE", "DC_BRAKE", "Stopping (DC brake)"),
            ("COAST", "STOPPED", "Stopped"),
        ):
            app.engine.reset()
            app.engine.configure("IM", "FV", "ENCODER", "VELOCITY")
            app.engine.stop_mode = mode
            app.engine.flying_start = False
            app._start()
            app.engine.advance(4.0, float("inf"))
            app._stop()
            app._update_status()
            self.assertEqual(app.engine.state, expected_state)
            self.assertEqual(app.engine.status()["text"], expected_text)
            self.assertEqual(app.badge["text"], expected_text)
            if mode != "COAST":
                app.engine.advance(3.0, float("inf"))
                app._update_status()
                self.assertEqual(app.badge["text"], "Stopped")

    def test_confirm_or_cancel_mode_change_while_driving(self):
        app = self.app
        app.engine.configure("IM", "FV")
        app._refresh_mode()
        app._start()
        app.engine.advance(0.01, float("inf"))
        var, _, labels = app.config_combos["mode"]
        before = app.engine.t
        with patch("vfd_sim.ui.hil_app.ModeChangeDialog") as dialog:
            dialog.return_value.result = None
            var.set(labels["POSITION"])
            app._change_config("mode")
            dialog.assert_called_once()
        self.assertEqual((app.engine.mode, var.get(), app.engine.t), ("VELOCITY", labels["VELOCITY"], before))
        self.assertTrue(app.running)
        with patch("vfd_sim.ui.hil_app.ModeChangeDialog") as dialog:
            dialog.return_value.result = True
            var.set(labels["POSITION"])
            app._change_config("mode")
        self.assertEqual((app.engine.mode, app.engine.state, app.engine.t), ("POSITION", "STOPPED", 0))
        self.assertTrue(app.running)
        self.assertEqual((app.run_button["text"], app.scope_run_button["text"]), ("Pause", "Pause"))
