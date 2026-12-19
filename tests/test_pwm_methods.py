import math
import unittest

from vfd_sim.engine.hil_engine import HilEngine, PWM_METHODS
from vfd_sim.ui.inverter_view import switch_states


class PwmTests(unittest.TestCase):
    def test_linear_voltage_and_zero_vector_allocation(self):
        engine = HilEngine()
        for method in PWM_METHODS:
            engine.pwm_method = method
            bus = 600
            limit = bus / (2 if method.startswith("Sine") else math.sqrt(3))
            self.assertAlmostEqual(engine.pwm_voltage_limit(bus), limit)
            for degrees in range(0, 360, 5):
                angle = math.radians(degrees)
                with self.subTest(method=method, degrees=degrees):
                    for amplitude in (0, 120, limit):
                        alpha, beta = amplitude * math.cos(angle), amplitude * math.sin(angle)
                        engine._set_duties(alpha, beta, bus)
                        self.assertAlmostEqual(engine.v_app[0], alpha)
                        self.assertAlmostEqual(engine.v_app[1], beta)
                        duties = engine.duty
                        if method == "DPWM-MIN":
                            self.assertEqual(min(duties), 0)
                        elif method == "DPWM-MAX":
                            self.assertEqual(max(duties), 1)
                        elif method == "SVPWM":
                            self.assertAlmostEqual(min(duties) + max(duties), 1)
                        else:
                            self.assertAlmostEqual(duties[0], 0.5 + alpha / bus)

    def test_clamped_gate_has_no_glitch_at_carrier_extrema(self):
        for instant in (0, 0.25, 0.5, 0.75, 1):
            self.assertEqual(switch_states((1, 0, 1), instant), (1, 0, 1))
