import math
import unittest

from vfd_sim.engine.hil_engine import HilEngine, INDEX


class BusProtectionTests(unittest.TestCase):
    def test_pm_open_inverter_diodes_charge_bus_above_back_emf_threshold(self):
        for rpm in (3000, -3000):
            with self.subTest(rpm=rpm):
                e = HilEngine("PMSM", "FV")
                e.set_drive("line_voltage", 100)
                e.set_drive("ov_pct", 100)
                e.reset()
                e.brake_enabled = False
                initial_vdc = e.vdc
                e.spin(rpm)
                e.advance(0.02, float("inf"))
                self.assertFalse(e.gates)
                self.assertGreater(e.vdc, initial_vdc + 10)
                self.assertLess(min(row[INDEX["p_dc"]] for row in e.records), -0.1)
                self.assertGreater(max(abs(row[INDEX["ia"]]) for row in e.records), 0.1)
                self.assertLess(abs(e.w), abs(rpm * math.tau / 60))

    def test_pm_open_inverter_stays_open_below_back_emf_threshold(self):
        e = HilEngine("PMSM", "FV")
        e.set_drive("line_voltage", 100)
        e.reset()
        e.spin(500)
        e.advance(0.02, float("inf"))
        self.assertTrue(e.open_circuit)
        self.assertEqual(e.i1, 0)
        self.assertEqual(e.i2, 0)
        self.assertTrue(all(row[INDEX["p_dc"]] == 0 for row in e.records))

    def test_pm_diodes_stop_conducting_after_speed_drops(self):
        e = HilEngine("PMSM", "FV")
        e.set_drive("line_voltage", 100)
        e.set_drive("ov_pct", 100)
        e.reset()
        e.brake_enabled = False
        e.spin(3000)
        e.advance(0.01, float("inf"))
        self.assertLess(min(row[INDEX["p_dc"]] for row in e.records), -0.1)
        e.spin(300)
        e.advance(0.05, float("inf"))
        self.assertTrue(e.open_circuit)
        self.assertAlmostEqual(e.records[-1][INDEX["p_dc"]], 0.0)

    def test_pm_passive_regeneration_trips_overvoltage_with_gates_off(self):
        e = HilEngine("PMSM", "FV")
        e.set_drive("line_voltage", 100)
        e.reset()
        e.brake_enabled = False
        e.spin(3000)
        e.advance(0.02, float("inf"))
        self.assertEqual(e.state, "TRIPPED")
        self.assertEqual(e.fault, "DC bus overvoltage")
        self.assertFalse(e.gates)
        self.assertGreater(e.vdc, e.k["ov_level"])

    def test_pm_passive_bridge_respects_open_phase(self):
        e = HilEngine("PMSM", "FV")
        e.set_drive("line_voltage", 100)
        e.set_drive("ov_pct", 100)
        e.reset()
        e.faults["phase_a_open"] = True
        e.spin(3000)
        e.advance(0.02, float("inf"))
        self.assertTrue(all(abs(row[INDEX["ia"]]) < 1e-6 for row in e.records))
        self.assertLess(min(row[INDEX["p_dc"]] for row in e.records), -0.1)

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
