import math
import unittest

from vfd_sim.engine.hil_engine import HilEngine


class BusProtectionTests(unittest.TestCase):
    def test_sag_does_not_move_nominal_trip_points(self):
        for key, factor in (("uv_pct", 0.79), ("ov_pct", 1.21)):
            with self.subTest(key=key):
                e = HilEngine()
                e.set_drive(key, 20)
                e.set_drive("line_voltage", 220)
                e.reset()
                e.flying_start = False
                e.start()
                e.faults["line_sag"] = True
                e._control()
                self.assertIsNone(e.trip_snapshot)
                e.vdc = 220 * math.sqrt(2) * factor
                e._control()
                self.assertAlmostEqual(e.trip_snapshot["threshold"], 220 * math.sqrt(2) * (0.8 if factor < 1 else 1.2))

    def test_brake_switches_at_scaled_voltages(self):
        e = HilEngine()
        e.set_drive("line_voltage", 220)
        e.set_drive("brake_pct", 10)
        e.reset()
        threshold = e.vdc * 1.1
        args = e._env()[3:]
        for volts, active, expected in ((threshold - 1, False, False), (threshold + 1, False, True),
                                        (threshold - 1, True, True), (threshold - 10, True, False)):
            _, brake = e._bus(volts, 0, active, *args, e.k["dt"])
            self.assertEqual(brake, expected)
