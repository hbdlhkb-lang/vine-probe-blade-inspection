import unittest

from r71_recovery_hardware import build_recovery_hardware_manifest
from r71_full_recovery_runner import build_full_recovery_report
from r71_retraction_coupled import simulate_coupled_retraction
from r71_full_recovery_runner import _base_config


class R71FullRecoveryTests(unittest.TestCase):
    def test_catalog_parts_are_separated_from_measurements(self):
        m = build_recovery_hardware_manifest()
        c = m["components"]
        self.assertEqual(c["motor"]["model"], "maxon DCX22L")
        self.assertAlmostEqual(c["motor"]["params"]["kt_nm_a"]["value"], 0.00973)
        self.assertAlmostEqual(c["motor"]["params"]["terminal_resistance_ohm"]["value"], 0.335)
        self.assertAlmostEqual(c["motor"]["params"]["rotor_inertia_kg_m2"]["value"], 9.06e-7)
        self.assertEqual(c["motor"]["params"]["kt_nm_a"]["source_type"], "CATALOG_MANUAL")
        self.assertEqual(c["gearbox"]["params"]["ratio"]["value"], 111.0)
        self.assertEqual(c["gearbox"]["params"]["efficiency"]["value"], 0.65)
        self.assertEqual(c["gearbox"]["params"]["continuous_output_torque_nm"]["value"], 3.3)
        self.assertEqual(c["gearbox"]["params"]["backlash_rad"]["source_type"], "MISSING")
        self.assertEqual(c["bearing"]["model"], "SKF 625-2Z")
        self.assertEqual((c["bearing"]["params"]["bore_mm"]["value"],
                          c["bearing"]["params"]["outer_diameter_mm"]["value"],
                          c["bearing"]["params"]["width_mm"]["value"]), (5.0, 16.0, 5.0))
        self.assertEqual(c["bearing"]["params"]["dynamic_load_rating_n"]["value"], 1140.0)
        self.assertEqual(c["bearing"]["params"]["static_load_rating_n"]["value"], 380.0)
        self.assertEqual(c["driver"]["model"], "TI DRV8871")
        self.assertEqual(c["driver"]["params"]["peak_output_current_a"]["value"], 3.6)
        self.assertEqual(c["driver"]["params"]["supply_voltage_range_v"]["value"], [6.5, 45.0])
        self.assertEqual(c["driver"]["params"]["continuous_board_current_a"]["source_type"], "MISSING")
        self.assertEqual(c["controller"]["model"], "NodeMCU-32S")
        self.assertEqual(c["controller"]["params"]["board_dimensions_mm"]["value"], [51.4, 25.4])
        self.assertEqual(m["evidence_level"], "L1-CATALOG")
        self.assertEqual(m["status"], "BLOCKED")

    def test_custom_printed_parts_are_parametric_but_non_certified(self):
        m = build_recovery_hardware_manifest()
        c = m["components"]
        for name in ("reel_core", "end_flange", "bearing_carrier", "guide_pulley", "pinch_roller",
                     "pinch_roller_bracket", "anti_jam_guide", "anti_jam_finger",
                     "timing_pulley_drive", "timing_pulley_reel", "timing_belt"):
            self.assertIn("params", c[name])
            self.assertEqual(c[name]["source_type"], "MISSING")
            self.assertIn("non-certified", " ".join(c[name]["limitations"]))
        self.assertIsNone(c["pinch_roller"]["params"]["preload_n"]["value"])
        self.assertIsNone(c["anti_jam_guide"]["params"]["spring_rate_n_mm"]["value"])
        self.assertIsNone(c["timing_belt"]["params"]["pitch_length_mm"]["value"])
        self.assertEqual(c["timing_pulley_drive"]["params"]["pitch_mm"]["value"], 2.0)
        self.assertEqual(c["timing_pulley_drive"]["params"]["tooth_count"]["value"],
                         c["timing_pulley_reel"]["params"]["tooth_count"]["value"])

    def test_custom_part_overrides_are_parameterized(self):
        m = build_recovery_hardware_manifest({"custom_parts": {"reel_core": {"core_diameter_mm": 88.0}}})
        self.assertEqual(m["components"]["reel_core"]["params"]["core_diameter_mm"]["value"], 88.0)

    def test_r11_direct_drive_replay_is_preserved(self):
        c = _base_config()
        r = simulate_coupled_retraction(c)
        self.assertEqual(r["dynamic_status"], "STALLED")
        self.assertEqual(r["telemetry_rows"], 289)
        self.assertAlmostEqual(r["recovered_m"], 0.01925827, delta=2e-4)
        self.assertAlmostEqual(r["telemetry"][-1]["time_s"], 0.578, places=9)
        self.assertLess(abs(r["ledger_conservation_residual_m"]), 1e-12)
        self.assertEqual(r["parameter_evidence"]["line_resistance_n"]["source_type"],
                         "MODEL_DERIVED_FROM_PRIOR_RUN")
        self.assertEqual(r["status"], "BLOCKED")

    def test_111_to_1_gearbox_runs_same_physics_and_completes_screening_motion(self):
        report = build_full_recovery_report()
        g = report["dcx22l_gpx22hp_111_1"]
        s = g["summary"]
        self.assertEqual(g["dynamic_status"], "COMPLETE")
        self.assertTrue(g["recovery_complete"])
        self.assertGreaterEqual(g["recovered_m"], 0.0499)
        self.assertLessEqual(g["recovered_m"], 0.0502)
        self.assertGreater(s["time_s"], 0.0)
        self.assertGreater(s["telemetry_rows"], 0)
        self.assertLess(abs(g["ledger_conservation_residual_m"]), 1e-12)
        self.assertTrue(all(row["gearbox_output_torque_margin_nm"] >= 0.0
                            for row in g["telemetry"]))
        self.assertEqual(g["gearbox"]["source_type"], "CATALOG_MANUAL")
        self.assertAlmostEqual(g["current_limited_reel_output_capacity_nm"], 1.404039, places=5)
        self.assertAlmostEqual(g["motor_continuous_gearbox_output_capacity_nm"], 2.200575, places=5)
        self.assertLess(g["current_limited_reel_output_capacity_nm"], 3.3)
        self.assertEqual(g["status"], "BLOCKED")
        self.assertEqual(g["parameter_evidence"]["line_resistance_n"]["source_type"],
                         "MODEL_DERIVED_FROM_PRIOR_RUN")
        self.assertEqual(g["parameter_evidence"]["belt_ratio"]["source_type"], "MISSING")
        self.assertEqual(g["parameter_evidence"]["belt_efficiency"]["source_type"], "MISSING")
        self.assertIn("backlash", " ".join(g["missing_measured_evidence"]))

    def test_missing_contact_resistance_blocks_without_fabricated_motion(self):
        c = _base_config()
        c.pop("line_resistance_n")
        r = simulate_coupled_retraction(c)
        self.assertEqual(r["status"], "BLOCKED")
        self.assertEqual(r["recovered_m"], 0.0)
        self.assertEqual(r["telemetry_rows"], 0)

    def test_report_never_promotes_catalog_to_pass_or_l2(self):
        report = build_full_recovery_report()
        self.assertEqual(report["status"], "BLOCKED")
        self.assertEqual(report["evidence_level"], "L1-CATALOG")
        self.assertEqual(report["hardware_manifest"]["status"], "BLOCKED")
        self.assertTrue(all("L2" in x or "L3" in x or "bench" in x.lower()
                            for x in report["limitations"] if "L2/L3" in x))
        self.assertNotEqual(report["status"], "PASS")
        self.assertTrue(all(x.get("gate_status") != "PASS"
                            for x in report["hardware_manifest"]["components"].values()))


if __name__ == "__main__":
    unittest.main(verbosity=2)
