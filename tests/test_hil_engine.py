import unittest

from vfd_sim.engine.hil_engine import HilEngine


def run(engine, seconds):
    engine.advance(seconds, wall_budget=float("inf"))
    return engine.status()


class ConfigureTests(unittest.TestCase):
    def test_invalid_structures_are_rejected(self):
        e = HilEngine("IM")
        for args in (("PMSM", "VHZ"), ("PMSM", "SVC"), ("IM", "VHZ", "ENCODER", "TORQUE"),
                     ("IM", "FV", "SENSORLESS", "POSITION"), ("IM", "DTC", "SENSORLESS", "VELOCITY")):
            with self.assertRaises(ValueError):
                e.configure(*args)

    def test_aliases(self):
        e = HilEngine("IM", "FOC")
        self.assertEqual(e.method, "FV")
        self.assertEqual(e.control, "FOC")


class ControlModeTests(unittest.TestCase):
    def test_dtc_tracks_speed_with_discrete_switch_states(self):
        for motor in ("IM", "PMSM"):
            with self.subTest(motor=motor):
                e = HilEngine(motor, "DTC")
                e.set_drive("speed_cmd", 300)
                e.start()
                s = run(e, 1.2)
                self.assertEqual(s["state"], "RUNNING")
                self.assertAlmostEqual(s["rpm"], 300, delta=12)
                states = set()
                for _ in range(120):
                    e._period()
                    states.add(e.duty)
                    self.assertTrue(all(g in (0, 1) for g in e.duty))
                self.assertGreater(len(states), 1)

    def test_vhz_with_slip_compensation_reaches_speed(self):
        e = HilEngine("IM", "VHZ")
        e.flying_start = False
        e.start()
        s = run(e, 4.0)
        self.assertEqual(s["state"], "RUNNING")
        self.assertAlmostEqual(s["rpm"], 1200, delta=15)

    def test_svc_reaches_speed_after_flux_up(self):
        e = HilEngine("IM", "SVC")
        e.flying_start = False
        e.start()
        s = run(e, 4.0)
        self.assertFalse(e.fault)
        self.assertAlmostEqual(s["rpm"], 1200, delta=20)

    def test_sensorless_flux_vector_estimate_tracks_speed(self):
        e = HilEngine("IM", "FV", "SENSORLESS")
        e.flying_start = False
        e.start()
        s = run(e, 4.0)
        self.assertAlmostEqual(s["rpm"], 1200, delta=15)
        self.assertAlmostEqual(s["est_rpm"], s["rpm"], delta=15)

    def test_only_svc_eco_reduces_flux_at_light_load(self):
        for enabled in (False, True):
            with self.subTest(enabled=enabled):
                e = HilEngine("IM", "SVC")
                if enabled:
                    e.svc_economizer = True
                e.flying_start = False
                e.set_drive("load", 0)
                e.start()
                s = run(e, 4)
                self.assertEqual(s["state"], "RUNNING")
                self.assertEqual(s["econ"], enabled)
                self.assertEqual(e.econ < 0.99, enabled)

    def test_torque_mode_respects_speed_limit(self):
        e = HilEngine("IM", "FV", "ENCODER", "TORQUE")
        e.flying_start = False
        e.set_drive("torque_ref", 10)
        e.set_drive("load", 0)
        e.start()
        s = run(e, 4.0)
        self.assertLessEqual(s["rpm"], 1200 + 30)
        self.assertGreater(s["rpm"], 1100)

    def test_position_mode_settles_on_target(self):
        e = HilEngine("PMSM", "FV", "ENCODER", "POSITION")
        e.flying_start = False
        e.set_drive("position_cmd", 5)
        e.start()
        s = run(e, 5.0)
        self.assertAlmostEqual(s["pos"], 5, delta=0.02)

    def test_pm_sensorless_if_start_closes_loop(self):
        e = HilEngine("PMSM", "FV", "SENSORLESS")
        e.flying_start = False
        e.start()
        s = run(e, 4.0)
        self.assertEqual(s["if_phase"], "CLOSED")
        self.assertAlmostEqual(s["rpm"], 1200, delta=15)


if __name__ == "__main__":
    unittest.main()

class PmStartTests(unittest.TestCase):
    def _engine(self, method, angle):
        e = HilEngine("PMSM", "FV", "SENSORLESS")
        e.pm_align = method
        e.set_drive("rotor_angle0", angle)
        e.start()
        return e

    def test_six_pole_finds_rotor_angle_without_moving_it(self):
        for angle in (20, 160, 300):
            e = self._engine("SIX_POLE", angle)
            run(e, 0.4)
            self.assertIsNotNone(e.ipd_result)
            err = (e.ipd_result["estimate"] - angle + 180) % 360 - 180
            self.assertLess(abs(err), 15, f"angle {angle}")
            self.assertLess(abs(e.ipd_result["actual"] - angle), 1)
            s = run(e, 2.5)
            self.assertAlmostEqual(s["rpm"], 1200, delta=20)

    def test_pole_align_holds_dc_current_and_pulls_rotor_to_zero(self):
        import math
        e = self._engine("POLE_ALIGN", 75)
        run(e, 0.5)
        self.assertEqual(e.if_phase, "ALIGN")
        ia, ib, ic = e.inverter_state()["i"]
        self.assertGreater(ia, 5)
        self.assertAlmostEqual(ib, ic, delta=0.5)
        run(e, 0.12)
        self.assertLess(abs(math.remainder(e.theta, 2 * math.pi)), math.radians(15))


class InverterViewTests(unittest.TestCase):
    def test_conduction_paths(self):
        from vfd_sim.ui.inverter_view import conduction, switch_states
        self.assertEqual(switch_states((0.9, 0.5, 0.1), 0.5), (0, 0, 0))
        self.assertEqual(switch_states((0.9, 0.5, 0.1), 0.0), (1, 1, 1))
        self.assertEqual(conduction(True, (1, 1, 0, ), (5, -2, -3)), ["T+", "D+", "T-"])
        self.assertEqual(conduction(True, (0, 0, 0), (5, -2, -3)), ["D-", "T-", "T-"])
        self.assertEqual(conduction(False, (0, 0, 0), (5, -2, 0)), ["D-", "D+", None])
