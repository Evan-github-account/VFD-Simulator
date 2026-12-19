import math
import unittest

from vfd_sim.models.motor_models import (IM_PARAMETERS, PMSM_PARAMETERS, induction_curves,
                                         induction_point, pmsm_point, pmsm_curves, validate,
                                         vf_voltage)


def defaults(specs):
    return {p.key: p.default for p in specs}


class MotorModelTests(unittest.TestCase):
    def test_induction_synchronous_speed_and_vf_clamp(self):
        v = defaults(IM_PARAMETERS)
        speeds, torque, current, freq, voltage = induction_curves(v)
        self.assertAlmostEqual(speeds[-1], 1500)
        self.assertAlmostEqual(torque[-1], 0)
        self.assertGreater(torque[0], 0)
        self.assertGreater(current[-1], 0)
        self.assertEqual(vf_voltage(0, v), v["boost"])
        self.assertAlmostEqual(vf_voltage(v["frequency"], v), v["voltage"])
        self.assertEqual(voltage[-1], v["voltage"])

    def test_induction_rotor_resistance_changes_peak_slip(self):
        v = defaults(IM_PARAMETERS)
        speeds, torque, *_ = induction_curves(v, 1001)
        first = speeds[torque.index(max(torque))]
        v["rr"] *= 2
        speeds, torque, *_ = induction_curves(v, 1001)
        self.assertLess(speeds[torque.index(max(torque))], first)

    def test_pmsm_limits_and_no_feasible_point(self):
        v = defaults(PMSM_PARAMETERS)
        for speed in (0, 1500, 3000, 6000):
            point = pmsm_point(speed, v)
            self.assertIsNotNone(point)
            torque, d, q, voltage = point
            self.assertGreaterEqual(torque, 0)
            self.assertLessEqual(math.hypot(d, q), v["current"] + 1e-8)
            self.assertLessEqual(voltage, v["voltage"] + 1e-8)
        v["flux"] = 1.0
        self.assertIsNone(pmsm_point(6000, v))
        self.assertIsNone(pmsm_curves(v, 3)[1][-1])

    def test_bad_values_are_rejected(self):
        v = defaults(IM_PARAMETERS)
        for key, value in (("poles", 3), ("rs", float("nan")), ("boost", 401)):
            invalid = dict(v, **{key: value})
            with self.assertRaises(ValueError):
                validate(invalid, IM_PARAMETERS)


if __name__ == "__main__":
    unittest.main()
