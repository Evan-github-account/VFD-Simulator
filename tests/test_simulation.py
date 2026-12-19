import math
import unittest

from vfd_sim.models.motor_models import IM_PARAMETERS, PMSM_PARAMETERS
from vfd_sim.engine.simulation import SIM_PARAMETERS, simulate


def defaults(specs):
    return {p.key: p.default for p in specs}


class SimulationTests(unittest.TestCase):
    def test_loaded_response_and_load_step_for_both_motors(self):
        settings = defaults(SIM_PARAMETERS)
        for mode, specs in (("IM", IM_PARAMETERS), ("PMSM", PMSM_PARAMETERS)):
            with self.subTest(mode=mode):
                result = simulate(mode, defaults(specs), settings)
                self.assertEqual(result["speed"][0], 0)
                self.assertGreater(result["speed"][-1], 1000)
                self.assertLess(abs(result["speed"][-1] - settings["target"]), 80)
                self.assertGreater(result["load"][int(settings["step_time"] / .005)],
                                   result["load"][0])
                self.assertTrue(all(math.isfinite(speed) and speed >= 0 for speed in result["speed"]))
                self.assertTrue(all(abs(torque) <= limit + 1e-8 for torque, limit
                                    in zip(result["torque"], result["limit"])))

    def test_flying_start_coasts_and_captures_speed(self):
        settings = defaults(SIM_PARAMETERS)
        result = simulate("IM", defaults(IM_PARAMETERS), settings, flying=True)
        capture = int(settings["delay"] / .005)
        self.assertEqual(result["speed"][0], settings["initial"])
        self.assertIsNone(result["reference"][capture - 1])
        self.assertTrue(all(t == 0 for t in result["torque"][:capture + 1]))
        self.assertLess(result["speed"][capture], settings["initial"])
        self.assertAlmostEqual(result["reference"][capture], result["speed"][capture])
        settings["threshold"] = 500
        settings["initial"] = 100
        result = simulate("IM", defaults(IM_PARAMETERS), settings, flying=True)
        self.assertEqual(result["reference"][capture], 0)

    def test_flying_start_ramps_to_zero(self):
        settings = dict(defaults(SIM_PARAMETERS), target=0)
        result = simulate("IM", defaults(IM_PARAMETERS), settings, flying=True)
        self.assertAlmostEqual(result["reference"][-1], 0)

    def test_inertia_load_and_torque_limit_affect_motion(self):
        motor = defaults(IM_PARAMETERS)
        settings = defaults(SIM_PARAMETERS)
        baseline = simulate("IM", motor, settings)
        heavier = simulate("IM", motor, dict(settings, inertia=3))
        limited = simulate("IM", motor, dict(settings, torque_limit=3))
        self.assertLess(heavier["speed"][200], baseline["speed"][200])
        self.assertEqual(limited["speed"][-1], 0)

    def test_invalid_settings_rejected(self):
        settings = defaults(SIM_PARAMETERS)
        for key, value in (("inertia", 0), ("target", float("nan")), ("duration", 21)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                simulate("IM", defaults(IM_PARAMETERS), dict(settings, **{key: value}))


if __name__ == "__main__":
    unittest.main()
