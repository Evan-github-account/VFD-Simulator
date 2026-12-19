import unittest

from vfd_sim.engine.hil_engine import HilEngine, INDEX


class TeachingDiagnosticsTests(unittest.TestCase):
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
