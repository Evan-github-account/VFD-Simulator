import math
import unittest

from vfd_sim.engine.hil_engine import HilEngine, INDEX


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
    def test_disabled_dq_currents_do_not_retain_running_values(self):
        for motor in ("IM", "PMSM"):
            for stop_mode in ("COAST", "RAMP"):
                with self.subTest(motor=motor, stop_mode=stop_mode):
                    e = HilEngine(motor, "FV", "ENCODER")
                    e.flying_start = False
                    e.set_drive("speed_cmd", 300)
                    e.set_drive("load", 5)
                    e.start()
                    run(e, 1.0)
                    self.assertGreater(math.hypot(e.sig["id"], e.sig["iq"]), 0.1)
                    e.stop_mode = stop_mode
                    e.stop()
                    run(e, 3.0)
                    self.assertEqual(e.state, "STOPPED")
                    self.assertFalse(e.gates)
                    row = e.records[-1]
                    self.assertAlmostEqual(row[INDEX["ia"]], 0.0)
                    self.assertEqual(row[INDEX["id"]], 0.0)
                    self.assertEqual(row[INDEX["iq"]], 0.0)
                    self.assertIsNone(row[INDEX["id_ref"]])
                    self.assertIsNone(row[INDEX["iq_ref"]])

    def test_disabled_dq_frame_is_unavailable_for_nonzero_measured_current(self):
        e = HilEngine("IM", "FV")
        e.i1 = 2.0
        e._control()
        self.assertIsNone(e.sig["id"])
        self.assertIsNone(e.sig["iq"])
        e.i1 = 0.0
        e._control()
        self.assertEqual(e.sig["id"], 0.0)
        self.assertEqual(e.sig["iq"], 0.0)
        e.faults["sensor_offset"] = True
        e._control()
        self.assertIsNone(e.sig["id"])
        self.assertIsNone(e.sig["iq"])

    def test_ramp_em_brake_engages_and_releases_for_all_methods(self):
        for motor, method in (("IM", "VHZ"), ("IM", "SVC"), ("IM", "FV"), ("IM", "DTC"),
                              ("PMSM", "FV"), ("PMSM", "DTC")):
            with self.subTest(motor=motor, method=method):
                e = HilEngine(motor, method)
                e.flying_start = False
                e.set_drive("speed_cmd", 300)
                e.set_drive("em_brake_speed", 100)
                e.set_drive("em_brake_engage_time", 0)
                e.set_drive("em_brake_release_time", 0)
                e.stop_mode = "RAMP_EM_BRAKE"
                e.start()
                run(e, 2.0)
                self.assertEqual(e.state, "RUNNING")
                self.assertGreater(abs(e.w / (math.tau / 60)), 100)
                e.stop()
                self.assertEqual(e.state, "STOPPING")
                self.assertFalse(e.em_brake_applied)
                for _ in range(40000):
                    e._period()
                    if e.em_brake_applied:
                        break
                self.assertTrue(e.em_brake_applied)
                self.assertLessEqual(abs(e.w / (math.tau / 60)), 100.1)
                self.assertFalse(e.gates)
                self.assertNotEqual(e.state, "DC_BRAKE")
                run(e, 0.5)
                self.assertEqual(e.state, "STOPPED")
                self.assertEqual(e.status()["text"], "Stopped")
                self.assertEqual(e.w, 0.0)
                self.assertGreaterEqual(e.em_brake_energy, 0.0)
                self.assertAlmostEqual(e.records[-1][INDEX["em_brake_energy"]], e.em_brake_energy * 3.6e6)
                with self.assertRaises(ValueError):
                    e.spin(100)
                e.start()
                self.assertFalse(e.em_brake_applied)

    def test_em_brake_waits_for_safe_speed_after_interrupted_start(self):
        e = HilEngine("PMSM", "FV")
        e.stop_mode = "RAMP_EM_BRAKE"
        e.set_drive("em_brake_engage_time", 0)
        e.spin(200)
        e.start()
        e.stop()
        self.assertEqual(e.state, "EM_WAIT")
        self.assertFalse(e.em_brake_applied)
        run(e, 0.1)
        self.assertEqual(e.state, "EM_WAIT")
        self.assertFalse(e.em_brake_applied)
        run(e, 1.0)
        self.assertTrue(e.em_brake_applied)
        self.assertEqual(e.state, "STOPPED")
        energy = e.em_brake_energy
        self.assertGreater(energy, 0.0)
        self.assertGreater(e.records[-1][INDEX["em_brake_energy"]], 0.0)
        run(e, 0.1)
        self.assertEqual(e.em_brake_energy, energy)
        e.reset()
        self.assertFalse(e.em_brake_applied)
        self.assertEqual(e.em_brake_energy, 0.0)

    def test_em_brake_engage_and_release_delays(self):
        e = HilEngine("IM", "FV")
        e.stop_mode = "RAMP_EM_BRAKE"
        e.set_drive("em_brake_engage_time", 0.2)
        e.set_drive("em_brake_release_time", 0.3)
        e.start()
        e.stop()
        self.assertEqual(e.state, "EM_ENGAGING")
        self.assertEqual(e.status()["text"], "Stopping (Ramp + EM brake)")
        self.assertFalse(e.em_brake_applied)
        run(e, 0.1)
        self.assertFalse(e.em_brake_applied)
        run(e, 0.15)
        self.assertTrue(e.em_brake_applied)
        self.assertEqual(e.state, "STOPPED")
        e.start()
        self.assertEqual(e.state, "EM_RELEASING")
        self.assertTrue(e.em_brake_applied)
        self.assertFalse(e.gates)
        run(e, 0.15)
        self.assertTrue(e.em_brake_applied)
        run(e, 0.2)
        self.assertFalse(e.em_brake_applied)
        self.assertEqual(e.state, "FS_WAIT")

    def test_running_drive_holds_zero_command_until_em_brake_engages(self):
        e = HilEngine("IM", "FV")
        e.flying_start = False
        e.set_drive("speed_cmd", 300)
        e.set_drive("em_brake_engage_time", 0.3)
        e.stop_mode = "RAMP_EM_BRAKE"
        e.start()
        run(e, 2.0)
        e.stop()
        for _ in range(10000):
            e._period()
            if e.state == "EM_ENGAGING":
                break
        self.assertEqual(e.state, "EM_ENGAGING")
        self.assertTrue(e.gates)
        self.assertFalse(e.em_brake_applied)
        run(e, 0.15)
        self.assertEqual(e.state, "EM_ENGAGING")
        self.assertTrue(e.gates)
        run(e, 0.2)
        self.assertTrue(e.em_brake_applied)
        self.assertFalse(e.gates)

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

    def test_im_speed_search_neither_drags_nor_misreads_the_rotor(self):
        # The search must find the speed the rotor had, not one its own current accelerated it to.
        for method in ("VHZ", "SVC"):
            for spin in (0, 600, 1500):
                with self.subTest(method=method, spin=spin):
                    e = HilEngine("IM", method)
                    e.set_drive("load", 0)
                    e.spin(spin)
                    e.start()
                    peak = 0.0
                    while e.detected_rpm is None and e.t < 3.0:
                        run(e, 0.005)
                        peak = max(peak, e.i_filt)
                    self.assertIsNotNone(e.detected_rpm)
                    actual = e.w * 60 / (2 * math.pi)
                    if spin == 0:
                        self.assertLess(abs(e.detected_rpm), e.drive["fs_threshold"])
                        self.assertLess(abs(actual), e.drive["fs_threshold"])
                    else:
                        self.assertAlmostEqual(e.detected_rpm, spin, delta=0.05 * spin)
                        self.assertAlmostEqual(actual, spin, delta=0.05 * spin)
                    self.assertLess(peak, 0.5 * e.drive["current_limit"])
                    s = run(e, 5.0)
                    self.assertFalse(e.fault)
                    self.assertAlmostEqual(s["rpm"], 1200, delta=20)

    def test_drive_speed_is_live_and_cleared_with_gates_off(self):
        # The header card shows the drive's own speed, not the one-off flying-start detection.
        for method, sensor in (("VHZ", None), ("SVC", None), ("FV", "ENCODER"), ("FV", "SENSORLESS")):
            with self.subTest(method=method, sensor=sensor):
                e = HilEngine("IM", method, sensor) if sensor else HilEngine("IM", method)
                e.flying_start = True
                e.start()
                s = run(e, 5.0)
                self.assertFalse(e.fault)
                self.assertAlmostEqual(s["drive_rpm"], s["rpm"], delta=40)
                e.stop_mode = "COAST"
                e.stop()
                s = run(e, 0.1)
                self.assertIsNone(s["drive_rpm"])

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
