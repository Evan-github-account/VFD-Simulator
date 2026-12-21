import math
import unittest

from vfd_sim.engine.hil_engine import HilEngine


class ThermalModelTests(unittest.TestCase):
    def test_loss_driven_heating_and_cooling(self):
        e = HilEngine("PMSM", "FV")
        e.set_drive("motor_thermal_tau", 0.1)
        e.set_drive("igbt_thermal_tau", 0.1)
        e.gates = True
        for _ in range(1000):
            e._maybe_record(20, -10, -10, 0, 0, 0, e.vdc, 0, 0, 0, 0, 0, 0, 0, 0)
        hot_motor, hot_igbt = e.motor_temp, e.igbt_temp
        self.assertGreater(hot_motor, 25.0)
        self.assertGreater(hot_igbt, 25.0)
        e.gates = False
        for _ in range(1000):
            e._maybe_record(0, 0, 0, 0, 0, 0, e.vdc, 0, 0, 0, 0, 0, 0, 0, 0)
        self.assertLess(e.motor_temp, hot_motor)
        self.assertLess(e.igbt_temp, hot_igbt)
        self.assertGreater(e.motor_temp, e.drive["ambient_temp"])

    def test_hot_im_rotor_flux_decays_faster(self):
        results = []
        for temperature in (25, 125):
            e = HilEngine("IM", "FV")
            e.motor_temp = temperature
            e.p1 = 1.0
            e._plant_im()
            results.append(e.p1)
        self.assertLess(results[1], results[0])

    def test_hot_pm_has_more_copper_resistance_and_less_back_emf(self):
        currents, emfs = [], []
        for temperature in (25, 125):
            e = HilEngine("PMSM", "FV")
            e.set_drive("rotor_angle0", 0)
            e.motor_temp = temperature
            e.i1 = 10.0
            e.gates = True
            e.duty = (0.0, 0.0, 0.0)
            e._plant_pmsm()
            currents.append(e.i1)

            e = HilEngine("PMSM", "FV")
            e.set_drive("rotor_angle0", 0)
            e.motor_temp = temperature
            e.spin(1000)
            e._plant_pmsm()
            emfs.append(math.hypot(e.ea, e.eb))
        self.assertLess(currents[1], currents[0])
        self.assertAlmostEqual(emfs[1] / emfs[0], 0.9, delta=0.001)

    def test_overtemperature_trip_is_enabled_by_default_and_retrips_while_hot(self):
        for motor in ("IM", "PMSM"):
            for temperature, limit, fault in (
                ("motor_temp", "motor_temp_limit", "Motor overtemperature"),
                ("igbt_temp", "igbt_temp_limit", "IGBT overtemperature"),
            ):
                with self.subTest(motor=motor, temperature=temperature):
                    e = HilEngine(motor, "FV")
                    e.flying_start = False
                    setattr(e, temperature, e.drive[limit] + 1)
                    e.start()
                    e.advance(0.001, float("inf"))
                    self.assertEqual(e.fault, fault)
                    self.assertEqual(e.trip_snapshot["threshold"], e.drive[limit])
                    self.assertFalse(e.gates)
                    e.fault_reset()
                    e.advance(0.001, float("inf"))
                    self.assertEqual(e.state, "TRIPPED")
                    setattr(e, temperature, e.drive[limit] - 1)
                    e.fault_reset()
                    e.advance(0.001, float("inf"))
                    self.assertEqual(e.state, "STOPPED")

    def test_running_losses_can_trigger_each_thermal_protection(self):
        for motor in ("IM", "PMSM"):
            for limit, fault in (("motor_temp_limit", "Motor overtemperature"),
                                 ("igbt_temp_limit", "IGBT overtemperature")):
                with self.subTest(motor=motor, limit=limit):
                    e = HilEngine(motor, "FV")
                    e.flying_start = False
                    e.set_drive("motor_thermal_tau", 0.1)
                    e.set_drive("igbt_thermal_tau", 0.1)
                    e.set_drive("motor_temp_limit", 250)
                    e.set_drive("igbt_temp_limit", 190)
                    e.set_drive(limit, 26)
                    e.start()
                    e.advance(0.5, float("inf"))
                    self.assertEqual(e.fault, fault)
                    self.assertGreaterEqual(e.trip_snapshot["value"], 26)
                    self.assertFalse(e.gates)

    def test_thermal_trip_can_be_disabled_and_reset_uses_ambient(self):
        e = HilEngine("IM", "FV")
        e.flying_start = False
        e.thermal_protection = False
        e.motor_temp = e.drive["motor_temp_limit"] + 1
        e.start()
        e.advance(0.001, float("inf"))
        self.assertNotEqual(e.state, "TRIPPED")
        e.set_drive("ambient_temp", 40)
        e.reset()
        self.assertEqual(e.motor_temp, 40)
        self.assertEqual(e.igbt_temp, 40)


if __name__ == "__main__":
    unittest.main()
