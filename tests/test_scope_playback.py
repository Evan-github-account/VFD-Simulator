import tkinter as tk
import unittest
from unittest.mock import patch

from vfd_sim.ui.hil_app import HilApp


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
