import math
import unittest

from vfd_sim.engine.hil_engine import CHANNELS, INDEX, HilEngine
from vfd_sim.ui.hil_app import SIGNAL_GROUPS, SCOPE_CATEGORIES, SCOPE_CATEGORY_BY_GROUP, flux_traces, format_tick


class ScopeDataTests(unittest.TestCase):
    def test_tick_labels_preserve_fractional_steps(self):
        for value, step, expected in ((2.5, 2.5, "2.5"), (7.5, 2.5, "7.5"),
                                      (0.25, 0.25, "0.25"), (-0.025, 0.025, "-0.025"),
                                      (25, 25, "25")):
            with self.subTest(value=value, step=step):
                self.assertEqual(format_tick(value, step), expected)

    def test_disabled_flux_reference_and_estimate_are_unavailable(self):
        for motor, method in (("IM", "SVC"), ("IM", "FV"), ("IM", "DTC"), ("PMSM", "DTC")):
            with self.subTest(motor=motor, method=method):
                engine = HilEngine(motor, method, "ENCODER")
                engine.flying_start = False
                engine.set_drive("speed_cmd", 300)
                engine.start()
                engine.advance(0.7, float("inf"))
                self.assertIsNotNone(engine.records[-1][INDEX["flux1"]])
                engine.stop_mode = "COAST"
                engine.stop()
                engine.advance(0.05, float("inf"))
                row = engine.records[-1]
                self.assertIsNone(row[INDEX["flux1"]])
                self.assertIsNone(row[INDEX["flux2"]])
                self.assertGreater(row[INDEX["flux3"]], 0)

    def test_flying_start_detection_is_not_a_stopped_speed_estimate(self):
        engine = HilEngine("PMSM", "FV", "ENCODER")
        engine.spin(300)
        engine.start()
        engine.advance(0.5, float("inf"))
        self.assertIsNotNone(engine.detected_rpm)
        engine.stop_mode = "COAST"
        engine.stop()
        engine.advance(0.1, float("inf"))
        self.assertIsNone(engine.records[-1][INDEX["speed_est"]])
        self.assertIsNotNone(engine.detected_rpm)

    def test_disabled_line_voltage_average_tracks_actual_terminal_voltage(self):
        for motor, residual_current in (("IM", False), ("IM", True), ("PMSM", False), ("PMSM", True)):
            with self.subTest(motor=motor, residual_current=residual_current):
                engine = HilEngine(motor, "FV", "ENCODER")
                engine.record_interval = 0
                engine.spin(300)
                if motor == "IM":
                    engine.p1, engine.p2 = 0.5, 0.2
                if residual_current:
                    engine.i1, engine.i2 = 2.0, 1.0
                    engine.open_circuit = False
                engine._period()
                total = 0.0
                for count, row in enumerate(engine.records, 1):
                    total += row[INDEX["vab"]]
                    self.assertAlmostEqual(row[INDEX["vab_avg"]], total / count)
                self.assertGreater(abs(engine.records[-1][INDEX["vab_avg"]]), 0.1)

    def test_scope_catalog_uses_recorded_channels_and_categories(self):
        self.assertEqual(set(SCOPE_CATEGORY_BY_GROUP), set(SIGNAL_GROUPS))
        self.assertEqual(
            {name for groups in SCOPE_CATEGORIES.values() for name in groups},
            set(SIGNAL_GROUPS),
        )
        self.assertNotIn("Harmonic distortion", SIGNAL_GROUPS)

        for _name, (_unit, traces) in SIGNAL_GROUPS.items():
            groups = (traces,) if traces is not None else (
                flux_traces("IM", "FV"), flux_traces("PMSM", "FV"),
            )
            for trace_group in groups:
                for channel, *_ in trace_group:
                    self.assertIn(channel, INDEX)
                    self.assertIn(channel, CHANNELS)

    def test_every_scope_group_has_data_in_a_loaded_sensorless_run(self):
        engine = HilEngine("IM", "FV", "SENSORLESS")
        engine.flying_start = False
        engine.set_drive("speed_cmd", 300)
        engine.set_drive("load", 5)
        engine.start()
        engine.advance(1.0, float("inf"))
        rows = list(engine.records)
        self.assertTrue(rows)

        for name, (_unit, traces) in SIGNAL_GROUPS.items():
            if traces is None:
                traces = flux_traces(engine.motor_type, engine.method)
            has_data = any(
                row[INDEX[channel]] is not None and math.isfinite(row[INDEX[channel]])
                for channel, *_ in traces
                for row in rows
            )
            self.assertTrue(has_data, f"{name} has no data in an active loaded run")


if __name__ == "__main__":
    unittest.main()
