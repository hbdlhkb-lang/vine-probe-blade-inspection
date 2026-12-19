import unittest
from r71_retraction_coupled import simulate_coupled_retraction
from r71_pyelastica_benchmark import run_benchmark

class R71Round12Tests(unittest.TestCase):
    def cfg(self):
        return {"motor_model":"maxon_dcx22l","current_limit_a":2.0,"voltage_limit_v":12.0,
          "target_take_up_m":0.05,"duration_s":30.0,"dt_s":0.002,"pressure_pa":0.0,
          "pressure_area_m2":0.00196,"initial_wound_length_m":1.0,
          "spool_calibration":{"core_radius_m":0.0425,"width_m":0.085,"k_pack":0.8,
           "mu":0.25,"capstan_wrap_angle_rad":1.2,"plastic_yield_pa":2e6,
           "film_width_m":0.0762,"film_thickness_m":0.00046,
           "spool_inertia_kg_m2":0.002,"motor_torque_limit_nm":0.0195,"viscous_drag_nms":0.0},
          "line_resistance_n":0.249,
          "parameter_provenance":{"line_resistance_n":"MODEL_DERIVED_FROM_PRIOR_RUN",
           "line_resistance_n_doc_ref":"Prior R11 model telemetry estimate; not a bench measurement (0.248-0.249 N)",
           "line_resistance_n_calibration_run_id":"R11-TELEMETRY-SAMPLE",
           "k_pack":"ASSUMPTION","mu":"ASSUMPTION","plastic_yield_pa":"ASSUMPTION",
           "film_thickness_m":"CATALOG_MANUAL","spool_inertia_kg_m2":"ASSUMPTION",
           "gearbox_ratio":"MISSING","gearbox_efficiency":"MISSING","gearbox_backlash":"MISSING"}}
    def test_missing_feedback_blocks_without_motion(self):
        c=self.cfg();c.pop("line_resistance_n")
        r=simulate_coupled_retraction(c)
        self.assertEqual(r["status"],"BLOCKED");self.assertEqual(r["recovered_m"],0.0)
    def test_coupled_motor_and_reel_are_finite_and_conserve_ledger(self):
        r=simulate_coupled_retraction(self.cfg())
        self.assertGreater(r["recovered_m"],0.0)
        self.assertLess(abs(r["ledger_conservation_residual_m"]),1e-12)
        self.assertTrue(all(__import__("math").isfinite(x["current_a"]) for x in r["telemetry"]))
        self.assertTrue(all("motor_torque_nm" in x and "tau_line_load_nm" in x for x in r["telemetry"]))
        self.assertEqual(r["status"],"BLOCKED")
        self.assertEqual(r["evidence_level"],"L1-CATALOG")
        self.assertEqual(r["parameter_evidence"]["line_resistance_n"]["source_type"],"MODEL_DERIVED_FROM_PRIOR_RUN")
        self.assertEqual(r["telemetry_rows"],289)
        self.assertAlmostEqual(r["telemetry"][-1]["time_s"],0.578,places=9)
        self.assertAlmostEqual(r["recovered_m"],0.01931483856079086,delta=2e-4)
        self.assertAlmostEqual(r["telemetry"][-1]["current_a"],1.119,delta=0.01)
        self.assertAlmostEqual(r["telemetry"][-1]["motor_torque_nm"],0.01089,delta=2e-4)
        self.assertAlmostEqual(r["telemetry"][-1]["tau_line_load_nm"],0.01088,delta=2e-4)
    def test_back_emf_reduces_current_as_speed_rises(self):
        r=simulate_coupled_retraction(self.cfg());rows=r["telemetry"]
        self.assertGreater(len(rows),2)
        self.assertLess(rows[-1]["current_a"],rows[0]["current_a"])
        self.assertLess(rows[-1]["tau_margin_motor_nm"],rows[0]["tau_margin_motor_nm"])
    def test_catalog_gearbox_does_not_clear_evidence_gate(self):
        c=self.cfg();c["gearbox_model"]="maxon_gpx22hp_111_1"
        r=simulate_coupled_retraction(c)
        self.assertEqual(r["gearbox"]["source_type"],"CATALOG_MANUAL")
        self.assertEqual(r["status"],"BLOCKED")
    def test_pyelastica_real_reference_and_comparison(self):
        r=run_benchmark(steps=20,dt_s=1e-7,n_elements=8)
        self.assertEqual(r["library"],"PyElastica")
        self.assertEqual(r["evidence_level"],"L1-BENCHMARKED")
        self.assertGreater(abs(r["pyelastica"]["tip_transverse_deflection_m"]),0.0)
        self.assertGreater(abs(r["r71_l1"]["tip_transverse_deflection_m"]),0.0)
        self.assertGreater(r["pyelastica"]["max_curvature_1_m"],0.0)
        self.assertGreater(r["r71_l1"]["max_curvature_1_m"],0.0)
        print("R71 transverse benchmark: PyElastica tip_y=%.12e m max_kappa=%.12e 1/m; L1 tip_y=%.12e m max_kappa=%.12e 1/m" % (r["pyelastica"]["tip_transverse_deflection_m"],r["pyelastica"]["max_curvature_1_m"],r["r71_l1"]["tip_transverse_deflection_m"],r["r71_l1"]["max_curvature_1_m"]))
        self.assertTrue(r["blind_spots"])

if __name__=="__main__":unittest.main(verbosity=2)
