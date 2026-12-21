import math
import unittest

from vfd_sim.engine.hil_engine import HilEngine, INDEX


class TeachingDiagnosticsTests(unittest.TestCase):
    def test_brake_energy_is_independent_of_scope_sampling(self):
        energies = []
        for interval in (0.00002, 0.0005, 0.01):
            e = HilEngine("IM", "FV")
            e.set_drive("ov_pct", 100)
            e.set_drive("brake_pct", 0)
            e.vdc = e.k["v_nominal"] + 60
            e.record_interval = max(interval, e.k["dt"])
            e.advance(0.1, float("inf"))
            energies.append(e.brake_energy)
        self.assertGreater(energies[0], 0)
        self.assertEqual(energies[0], energies[1])
        self.assertEqual(energies[0], energies[2])

    def test_im_slip_uses_rotor_flux_in_all_methods(self):
        for method in ("VHZ", "SVC", "FV", "DTC"):
            with self.subTest(method=method):
                e = HilEngine("IM", method)
                e.flying_start = False
                e.start()
                e.advance(3, float("inf"))
                slip = e.records[-1][INDEX["slip_rpm"]]
                self.assertIsNotNone(slip)
                self.assertGreater(slip, -20)
                self.assertLess(slip, 30)

    def test_unavailable_harmonics_are_not_fabricated(self):
        e = HilEngine("IM", "FV")
        e.flying_start = False
        e.start()
        e.advance(0.2, float("inf"))
        row = e.records[-1]
        self.assertIsNone(row[INDEX["current_thd_est"]])
        self.assertIsNone(row[INDEX["voltage_thd_est"]])

    def test_dc_brake_injects_current_and_respects_time(self):
        e = HilEngine("IM", "FV")
        e.flying_start = False
        e.start()
        e.advance(3, float("inf"))
        initial_speed = e.w
        e.stop_mode = "DC_BRAKE"
        e.set_drive("dc_brake_time", 0.5)
        e.stop()
        e.advance(0.35, float("inf"))
        self.assertEqual(e.state, "DC_BRAKE")
        self.assertTrue(e.gates)
        self.assertGreater(e.i1, 0.5)
        self.assertLess(abs(e.w), abs(initial_speed))
        e.advance(0.2, float("inf"))
        self.assertEqual(e.state, "STOPPED")
        self.assertFalse(e.gates)
        self.assertEqual(e.status()["text"], "Stopped")

    def test_pm_dc_injection_and_energy(self):
        for method in ("FV", "DTC"):
            with self.subTest(method=method):
                e = HilEngine("PMSM", method, "ENCODER")
                e.flying_start = False
                e.set_drive("speed_cmd", 300)
                e.set_drive("dc_brake_time", 0.5)
                e.start()
                e.advance(1.0, float("inf"))
                e.stop_mode = "DC_BRAKE"
                e.stop()
                self.assertEqual(e.state, "DC_BRAKE")
                e.advance(0.35, float("inf"))
                self.assertEqual(e.state, "DC_BRAKE")
                self.assertTrue(e.gates)
                ia, _, _, ial, ibe = e._measure()
                self.assertAlmostEqual(ial, e.drive["current_limit"] * 0.1, delta=0.5)
                self.assertAlmostEqual(ibe, 0.0, delta=0.5)
                self.assertAlmostEqual(ia, ial, delta=1e-9)
                self.assertGreater(e.brake_energy, 0.0)
                self.assertAlmostEqual(e.records[-1][INDEX["brake_energy"]], e.brake_energy, delta=1e-7)
                e.advance(0.2, float("inf"))
                self.assertEqual(e.state, "STOPPED")
                self.assertFalse(e.gates)

    def test_pm_dc_injection_from_align_and_automatic_off(self):
        e = HilEngine("PMSM", "FV", "SENSORLESS")
        e.flying_start = False
        e.set_drive("rotor_angle0", 0)
        e.set_drive("dc_brake_time", 5)
        e.dc_brake_auto = True
        e.start()
        self.assertEqual(e.if_phase, "ALIGN")
        e.stop_mode = "DC_BRAKE"
        e.stop()
        self.assertEqual(e.state, "DC_BRAKE")
        self.assertEqual(e.if_phase, "CLOSED")
        e.advance(0.05, float("inf"))
        self.assertEqual(e.records[-1][INDEX["start_phase"]], 0)
        e.advance(0.2, float("inf"))
        self.assertEqual(e.state, "STOPPED")
        self.assertLess(e.dc_brake_timer, 5)
        self.assertFalse(e.gates)

    def test_dc_brake_automatic_off_releases_injection_at_zero_speed(self):
        e = HilEngine("IM", "FV")
        e.flying_start = False
        e.set_drive("speed_cmd", 300)
        e.start()
        e.advance(2, float("inf"))
        e.stop_mode = "DC_BRAKE"
        e.set_drive("dc_brake_time", 5)
        e.dc_brake_auto = True
        e.stop()
        e.advance(1, float("inf"))
        self.assertEqual(e.state, "STOPPED")
        self.assertLess(e.dc_brake_timer, 5)
        self.assertFalse(e.gates)

    def test_power_factor_uses_motor_voltage_and_current(self):
        e = HilEngine("IM", "FV")
        e.record_interval = 0.01
        dt = e.k["dt"]
        for n in range(round(0.3 / dt)):
            angle = math.tau * 50 * n * dt
            va, vb = 100 * math.cos(angle), 100 * math.sin(angle)
            ial, ibe = 10 * math.cos(angle - math.pi / 3), 10 * math.sin(angle - math.pi / 3)
            ia, ib, ic = ial, -0.5 * ial + math.sqrt(3) / 2 * ibe, -0.5 * ial - math.sqrt(3) / 2 * ibe
            e._maybe_record(ia, ib, ic, 10, 37.5, 0, e.vdc, 0, 0, 0, 0, 0, 0, va, vb)
        row = e.records[-1]
        self.assertAlmostEqual(row[INDEX["power_factor"]], 50, delta=0.1)
        self.assertAlmostEqual(row[INDEX["efficiency"]], 50, delta=0.1)

    def test_trip_coasts_and_orientation_error_becomes_unavailable(self):
        for motor in ("IM", "PMSM"):
            with self.subTest(motor=motor):
                e = HilEngine(motor, "FV")
                e.flying_start = False
                e.start()
                e.advance(3.0, float("inf"))
                self.assertEqual(e.state, "RUNNING")
                self.assertIsNotNone(e.records[-1][INDEX["angle_err"]])
                before = e.w * 60 / math.tau
                e.set_drive("oc_level", 1)
                e.advance(0.02, float("inf"))
                self.assertEqual(e.state, "TRIPPED")
                self.assertFalse(e.gates)
                self.assertIsNone(e.records[-1][INDEX["angle_err"]])
                self.assertGreater(e.w * 60 / math.tau, before * 0.9)
                e.advance(0.5, float("inf"))
                self.assertGreater(e.w, 0)
                self.assertLess(e.w * 60 / math.tau, before)

    def test_svc_flying_start_handoff(self):
        for prespin in (0, 1000):
            with self.subTest(prespin=prespin):
                e = HilEngine("IM", "SVC")
                e.spin(prespin)
                e.start()
                e.advance(4.5, float("inf"))
                self.assertIsNotNone(e.detected_rpm)
                self.assertEqual(e.state, "RUNNING")
                self.assertAlmostEqual(e.status()["rpm"], 1200, delta=20)
                self.assertIsNone(e.trip_snapshot)

    def test_open_pm_phase_is_zero_while_rotating(self):
        e = HilEngine("PMSM", "FV")
        e.flying_start = False
        e.start()
        e.advance(3, float("inf"))
        e.faults["phase_a_open"] = True
        for _ in range(300):
            e._period()
            self.assertAlmostEqual(e.inverter_state()["i"][0], 0, places=10)
        self.assertGreater(abs(e.i2) + abs(e.i1), 0.1)
        e.advance(0.3, float("inf"))
        self.assertEqual(e.fault, "Output phase loss")

    def test_measured_overcurrent_snapshot_survives_reset_of_fault(self):
        e = HilEngine("IM", "SVC")
        e.flying_start = False
        e.start()
        e.advance(0.2, float("inf"))
        e.faults["sensor_offset"] = True
        measured = e._measure()[0]
        e.set_drive("oc_level", 1)
        e.advance(0.1, float("inf"))
        snap = e.trip_snapshot
        self.assertEqual((snap["state"], snap["channel"], snap["threshold"]), ("MAGNETIZING", "|ia| measured", 1))
        self.assertAlmostEqual(snap["value"], abs(measured))
        self.assertLess(snap["rows"][0][0], snap["t"])
        self.assertGreater(snap["rows"][-1][0], snap["t"])
        for r in snap["rows"]:
            self.assertAlmostEqual(r[INDEX["ia_measured"]] - r[INDEX["ia"]], 3 if r[0] >= snap["t"] else 0)
        saved = list(snap["rows"])
        e.fault_reset()
        e.advance(1.0, float("inf"))
        self.assertEqual(e.trip_snapshot["rows"], saved)
        e.reset()
        self.assertIsNone(e.trip_snapshot)
