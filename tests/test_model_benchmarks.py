"""Analytical motor benchmarks; reference values never call a simulator."""

import math
import unittest

from vfd_sim.engine.hil_engine import HilEngine, INDEX
from vfd_sim.models.motor_models import IM_PARAMETERS, PMSM_PARAMETERS, induction_point, pmsm_point


def im_reference(voltage, slip):
    # Lipo, sec. 4.4.2: solve the referred per-phase circuit at the air-gap node.
    w = 2 * math.pi * 50
    phase = voltage / math.sqrt(3)
    zs = 0.6 + 1j * w * 0.003
    y = 1 / (1j * w * 0.1) + 1 / (0.4 / slip + 1j * w * 0.003)
    current = phase * y / (1 + zs * y)
    airgap_power = 3 * (phase * current.real - abs(current)**2 * zs.real)
    return abs(current), airgap_power / (w / 2)


class PhysicalBenchmarks(unittest.TestCase):
    def test_im_steady_state_against_airgap_power(self):
        motor = {s.key: s.default for s in IM_PARAMETERS}
        for rpm in (0, 1440):
            with self.subTest(rpm=rpm):
                amps, nm = im_reference(400, 1 - rpm / 1500)
                torque, current = induction_point(rpm, motor)
                self.assertAlmostEqual(current, amps, places=7)
                self.assertAlmostEqual(torque, nm, places=7)

    def test_surface_pm_steady_state_against_dq_solution(self):
        # Liu, eqs. 2.93-2.94: nonsalient motor, below voltage limit -> id = 0.
        motor = dict({s.key: s.default for s in PMSM_PARAMETERS}, ld=6, lq=6)
        iq = 20 * math.sqrt(2)
        w = 4 * 1500 * math.tau / 60
        torque, d, q, voltage = pmsm_point(1500, motor)
        self.assertAlmostEqual(d, 0)
        self.assertAlmostEqual(q, 20)
        self.assertAlmostEqual(torque, 1.5 * 4 * 0.12 * iq)
        self.assertAlmostEqual(voltage, math.sqrt(1.5) * math.hypot(w * 0.006 * iq, 0.3 * iq + w * 0.12))

    def test_im_pwm_locked_rotor_against_phasor(self):
        e = HilEngine("IM")
        e.set_drive("pwm_freq", 8000)
        e.faults["load_jam"] = True
        e.gates = True
        # Fundamental: 60 V line-line RMS at 50 Hz. Sample a full settled cycle.
        e.record_interval = 0
        for n in range(4000):
            if n == 3840:
                e.records.clear()
            angle = math.tau * (n + 0.5) / 160
            pk = 60 * math.sqrt(2 / 3)
            e._set_duties(pk * math.cos(angle), pk * math.sin(angle), e.vdc)
            e._plant_im()
        self.assertEqual(e.w, 0)
        current = math.sqrt(sum(r[INDEX["ia"]]**2 for r in e.records) / len(e.records))
        torque = sum(r[INDEX["te"]] for r in e.records) / len(e.records)
        amps, nm = im_reference(60, 1)
        self.assertAlmostEqual(current, amps, delta=0.01 * amps)
        self.assertAlmostEqual(torque, nm, delta=0.01 * nm)

    def test_pm_pwm_locked_rotor_against_q_axis_step_response(self):
        e = HilEngine("PMSM", "FV")
        e.set_drive("rotor_angle0", 0)
        e.set_drive("pwm_freq", 8000)
        e.faults["load_jam"] = True
        e.gates = True
        # At zero speed the q-axis is an RL circuit: 3 V, 0.3 ohm, 6 mH.
        for n in range(1, 481):
            e._set_duties(0, 3, e.vdc)
            e._plant_pmsm()
            if n in (160, 480):
                with self.subTest(ms=n / 8):
                    self.assertEqual(e.w, 0)
                    amps = 10 * (1 - math.exp(-n / 160))
                    self.assertAlmostEqual(e.i2, amps, delta=0.01 * amps)
                    expected = 1.5 * 4 * 0.12 * amps
                    self.assertAlmostEqual(e.te, expected, delta=0.01 * expected)
