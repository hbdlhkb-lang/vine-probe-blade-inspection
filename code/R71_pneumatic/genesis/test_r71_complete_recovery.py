import unittest
from r71_recovery_mechanism import build_complete_mechanism_report, simulate_recovery_pair
from r71_retraction_coupled import simulate_coupled_retraction

class R71CompleteRecoveryTests(unittest.TestCase):
    def config(self):
        return {
            "motor_model":"maxon_dcx22l","current_limit_a":2.0,"voltage_limit_v":12.0,
            "target_take_up_m":0.05,"duration_s":30.0,"dt_s":0.002,"pressure_pa":0.0,
            "pressure_area_m2":0.00196,"initial_wound_length_m":1.0,
            "spool_calibration":{
                "core_radius_m":0.0425,"width_m":0.085,"k_pack":0.8,"mu":0.25,
                "capstan_wrap_angle_rad":1.2,"plastic_yield_pa":2e6,
                "film_width_m":0.0762,"film_thickness_m":0.00046,
                "spool_inertia_kg_m2":0.002,"motor_torque_limit_nm":0.0195,
                "viscous_drag_nms":0.0
            },
            "line_resistance_n":0.249,
            "parameter_provenance":{
                "line_resistance_n":"MODEL_DERIVED_FROM_PRIOR_RUN",
                "line_resistance_n_doc_ref":"Prior R11 model telemetry estimate; not a bench measurement",
                "k_pack":"MISSING","mu":"MISSING","plastic_yield_pa":"MISSING",
                "film_thickness_m":"MISSING","spool_inertia_kg_m2":"MISSING",
                "gearbox_ratio":"MISSING","gearbox_efficiency":"MISSING",
                "gearbox_backlash":"MISSING"
            }
        }

    def test_every_part_has_source_ledger_gate_and_limitations(self):
        report=build_complete_mechanism_report()
        self.assertEqual(report["status"],"BLOCKED")
        self.assertEqual(report["evidence_level"],"L1-CATALOG")
        self.assertIn("motor",report["components"])
        self.assertIn("gearbox",report["components"])
        self.assertIn("bearing",report["components"])
        self.assertIn("bearing_carrier",report["components"])
        self.assertIn("driver",report["components"])
        self.assertIn("mcu",report["components"])
        self.assertIn("reel_core",report["components"])
        self.assertIn("end_flanges",report["components"])
        self.assertIn("guide_pulley",report["components"])
        self.assertIn("pressure_roller",report["components"])
        self.assertIn("anti_jam",report["components"])
        self.assertIn("timing_drive",report["components"])
        self.assertIn("controller",report["components"])
        for part in report["components"].values():
            self.assertIn(part["source_type"],("CATALOG_MANUAL","MEASURED","MODEL_DERIVED_FROM_PRIOR_RUN","MISSING"))
            self.assertIn("doc_ref",part)
            self.assertIn("ledger",part)
            self.assertIn("gate",part)
            self.assertIn("limitations",part)
            self.assertIn("parameter_ledger",part)
        self.assertEqual(report["components"]["motor"]["source_type"],"CATALOG_MANUAL")
        self.assertEqual(report["components"]["gearbox"]["source_type"],"CATALOG_MANUAL")
        self.assertEqual(report["components"]["bearing"]["parameters"]["outer_diameter_mm"],16.0)
        self.assertEqual(report["components"]["driver"]["parameters"]["continuous_current_limit_a"],None)
        self.assertEqual(report["components"]["timing_drive"]["source_type"],"MISSING")

    def test_direct_drive_r11_replay_is_preserved(self):
        report=simulate_recovery_pair(self.config())
        direct=report["scenarios"]["direct_drive_r11"]
        self.assertEqual(direct["telemetry_rows"],289)
        self.assertAlmostEqual(direct["recovered_m"],0.01931483856079086,delta=2e-4)
        self.assertAlmostEqual(direct["telemetry"][-1]["time_s"],0.578,places=9)
        self.assertEqual(direct["status"],"BLOCKED")

    def test_gearbox_candidate_uses_coupled_equations_and_reaches_target(self):
        report=simulate_recovery_pair(self.config())
        geared=report["scenarios"]["gpx22hp_111_1"]
        self.assertTrue(report["gearbox_recovery_complete"],geared.get("blocked_reason"))
        self.assertGreaterEqual(geared["recovered_m"],0.05)
        self.assertGreater(len(geared["telemetry"]),0)
        self.assertLessEqual(max(x["current_a"] for x in geared["telemetry"]),2.0+1e-12)
        self.assertLessEqual(max(x["gearbox_output_torque_nm"] for x in geared["telemetry"]),3.3+1e-12)
        self.assertTrue(all(x["gearbox_ratio"]==111.0 for x in geared["telemetry"]))
        self.assertTrue(all(x["gearbox_efficiency"]==0.65 for x in geared["telemetry"]))
        self.assertLess(abs(geared["ledger_conservation_residual_m"]),1e-12)
        self.assertEqual(geared["status"],"BLOCKED")
        self.assertEqual(geared["controller"]["motor_substeps_per_step"],100)
        self.assertEqual(geared["controller"]["source_type"],"MISSING")
        self.assertGreater(geared["telemetry"][-1]["tau_margin_motor_nm"],0.0)
        self.assertIsNone(geared["blocked_reason"])

    def test_gearbox_motor_substep_convergence(self):
        base=self.config()
        base.update({"gearbox_model":"maxon_gpx22hp_111_1","kp_v_per_m":0.1,
                     "ki_v_per_m_s":50.0,"kd_v_s_per_m":0.0})
        coarse=dict(base);coarse["motor_substeps_per_step"]=50
        fine=dict(base);fine["motor_substeps_per_step"]=100
        a=simulate_coupled_retraction(coarse)
        b=simulate_coupled_retraction(fine)
        self.assertTrue(a["recovery_complete"],a.get("blocked_reason"))
        self.assertTrue(b["recovery_complete"],b.get("blocked_reason"))
        self.assertLess(abs(a["recovered_m"]-b["recovered_m"]),2e-6)

    def test_gearbox_catalog_is_not_measured_and_missing_backlash_blocks(self):
        report=simulate_recovery_pair(self.config())
        geared=report["scenarios"]["gpx22hp_111_1"]
        self.assertEqual(geared["gearbox"]["source_type"],"CATALOG_MANUAL")
        self.assertEqual(geared["parameter_evidence"]["gearbox_ratio"]["source_type"],"CATALOG_MANUAL")
        self.assertEqual(geared["parameter_evidence"]["gearbox_efficiency"]["source_type"],"CATALOG_MANUAL")
        self.assertEqual(geared["parameter_evidence"]["gearbox_backlash"]["source_type"],"MISSING")
        self.assertEqual(geared["parameter_evidence"]["current_limit_a"]["source_type"],"MISSING")
        self.assertEqual(geared["parameter_evidence"]["voltage_limit_v"]["source_type"],"MISSING")
        self.assertIn("gearbox_backlash",geared["missing_measured_evidence"])
        self.assertIn("current_limit_a",geared["missing_measured_evidence"])
        self.assertEqual(report["status"],"BLOCKED")

    def test_missing_contact_resistance_blocks_both_scenarios_without_motion(self):
        cfg=self.config()
        cfg.pop("line_resistance_n")
        report=simulate_recovery_pair(cfg)
        self.assertEqual(report["status"],"BLOCKED")
        for scenario in report["scenarios"].values():
            self.assertEqual(scenario["status"],"BLOCKED")
            self.assertEqual(scenario["recovered_m"],0.0)
            self.assertEqual(scenario["telemetry"],[])

    def test_winding_radius_changes_and_ledger_conservation_holds(self):
        report=simulate_recovery_pair(self.config())
        geared=report["scenarios"]["gpx22hp_111_1"]
        rows=geared["telemetry"]
        self.assertGreater(rows[-1]["radius_m"],rows[0]["radius_m"])
        self.assertAlmostEqual(
            geared["ledger_conservation_residual_m"],0.0,places=12)
        self.assertTrue(all(rows[i+1]["wound_length_m"]>=rows[i]["wound_length_m"]
                            for i in range(len(rows)-1)))

if __name__=="__main__":
    unittest.main(verbosity=2)
