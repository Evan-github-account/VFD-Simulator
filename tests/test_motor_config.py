import math
from pathlib import Path
import unittest

from vfd_sim.engine.hil_engine import HilEngine
from vfd_sim.models.motor_config import read_motor_config


CONFIG = Path(__file__).resolve().parents[1] / "motor config"


class MotorConfigTests(unittest.TestCase):
    def test_im_uses_motor_nameplate_and_leakage_not_total_inductance(self):
        kind, values, _ = read_motor_config(CONFIG / "NG2_IM5Hp.IM")
        self.assertEqual(kind, "IM")
        self.assertEqual(values["rated_frequency"], 60)
        self.assertAlmostEqual(values["lls"], 26.966)
        self.assertAlmostEqual(values["llr"], 7.097)

    def test_pm_flux_sources_and_pole_conflict(self):
        _, pm, _ = read_motor_config(CONFIG / "Delta_3KW.SPM")
        self.assertAlmostEqual(pm["flux"] * math.sqrt(1.5) * 5 * math.tau * 1000 / 60, 313)
        kind, values, notes = read_motor_config(CONFIG / "FORTEC_M1300_13p9kw.SPM")
        self.assertEqual(values["poles"], 32)
        self.assertAlmostEqual(1.5 * 16 * values["flux"] * math.sqrt(2) * 29.5, 789)
        self.assertTrue(any("Pole counts differ" in note for note in notes))
        e = HilEngine()
        e.load_motor(kind, values)
        self.assertEqual((e.motor_type, e.method), ("PMSM", "FV"))

    def test_rejected_import_keeps_previous_model_and_history(self):
        e = HilEngine()
        kind, values, _ = read_motor_config(CONFIG / "Delta_3KW.SPM")
        e.advance(0.01)
        before = (e.t, e.motor.copy(), e.k.copy())
        with self.assertRaises(ValueError):
            e.load_motor(kind, dict(values, poles=3))
        self.assertEqual((e.t, e.motor, e.k), before)
        e.start()
        with self.assertRaises(ValueError):
            e.load_motor(kind, values)
