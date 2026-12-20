#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Deterministic unit tests; not Genesis or physical validation."""
import unittest
from r71_spool_mechanism import (
    SpoolCalibration,SpoolState,wound_radius_m,pay_out,take_up,tension_ledger,calibration_template)
from r71_centerline_dynamics import CenterlineParameters,CenterlineState
from r71_engineering_verdict import evaluate
from r71_l1_coupled_runner import release_insertable_feed,assess_run_status
from r71_retraction_catalog import CATALOG, catalog_motor, build_part_parameters, retraction_template, simulate_catalog_retraction
from r71_l1_working_mechanism import (
    working_mechanism_template,build_working_mechanism_report,
    recovery_assessment,obstacle_assessment,imaging_assessment,cavity_assessment,
    architecture_comparison,
)

class T(unittest.TestCase):
    def cal(self):
        return SpoolCalibration(width_m=.04,k_pack=.8,mu=.25,
            capstan_wrap_angle_rad=1.2,plastic_yield_pa=2e6,
            film_width_m=.04,film_thickness_m=.00046,
            spool_inertia_kg_m2=.002,motor_torque_limit_nm=1.5)
    def test_missing_blocks(self):
        c=SpoolCalibration();s=SpoolState(1)
        self.assertIsNone(wound_radius_m(s,c))
        self.assertEqual(tension_ledger(12000,.001,s,c)["status"],"BLOCKED")
        s2,r=pay_out(s,.1,c)
        self.assertEqual(r["status"],"BLOCKED")
        self.assertEqual(s2.wound_length_m,1)
    def test_radius_grows_with_wound_length(self):
        c=self.cal()
        self.assertGreater(wound_radius_m(SpoolState(2),c),wound_radius_m(SpoolState(0),c))
    def test_payout_changes_wound_length(self):
        c=self.cal();s,r=pay_out(SpoolState(2),.2,c)
        self.assertAlmostEqual(s.wound_length_m,1.8,places=7)
        self.assertAlmostEqual(s.total_paid_out_m,.2)
    def test_feed_inserts_nodes(self):
        p=CenterlineParameters(.0518,30,1e-4,.03,100,.2)
        s=CenterlineState.straight(.3,4)
        self.assertGreater(s.insert_material(.04,p),0)
        self.assertGreater(len(s.positions_m),4)
    def test_dynamic_step_finite(self):
        p=CenterlineParameters(.0518,30,1e-4,.03,100,.2)
        s=CenterlineState.straight(.3,8)
        s.set_line_density(p.line_density_kg_per_m)
        pending=0.0
        for _ in range(200):
            pending,inserted=release_insertable_feed(pending,5e-4*.01/1.96e-3,s,p)
            dyn=s.step(.01,12000,1.96e-3,p)
            self.assertTrue(__import__("numpy").isfinite(s.positions_m).all())
            self.assertTrue(__import__("numpy").isfinite(s.velocities_m_s).all())
            self.assertTrue(__import__("math").isfinite(dyn["max_speed_m_s"]))
        self.assertGreater(len(s.positions_m),8)
        self.assertEqual(assess_run_status(True,0),"SCREENING")
        self.assertEqual(assess_run_status(True,1),"BLOCKED")
    def test_cli_template_contains_centerline(self):
        cfg=calibration_template()
        self.assertIn("centerline",cfg)
        self.assertIsNone(cfg["centerline"]["line_density_kg_per_m"])
        self.assertIn("parameter_provenance",cfg["centerline"])
        self.assertIn("REQUIRED_MEASUREMENT",cfg["centerline"]["parameter_provenance"]["line_density_kg_per_m"])
    def test_subsegment_feed_is_accumulated_without_loss(self):
        p=CenterlineParameters(.0518,30,1e-4,.03,100,.2,
            min_segment_m=.005,max_segment_m=.025)
        line=CenterlineState.straight(.3,8)
        pending,inserted=release_insertable_feed(0.0,.00255,line,p)
        self.assertAlmostEqual(inserted,0.0)
        self.assertAlmostEqual(pending,.00255)
        pending,inserted=release_insertable_feed(pending,.00255,line,p)
        self.assertAlmostEqual(inserted,.005,places=9)
        self.assertAlmostEqual(pending,.0001,places=9)
        self.assertGreater(len(line.positions_m),8)
    def test_eight_gates_never_pass(self):
        r=evaluate({})
        self.assertEqual(len(r["criteria"]),8)
        self.assertEqual(r["overall_status"],"BLOCKED")
        self.assertFalse(any(x["status"]=="PASS" for x in r["criteria"]))
    def test_mass_is_line_density_times_rest_length(self):
        p=CenterlineParameters(.0518,30,1e-4,.03,100,.2)
        s=CenterlineState.straight(.30,8);s.set_line_density(p.line_density_kg_per_m)
        self.assertAlmostEqual(float(sum(s.lumped_node_masses_kg)),.0518*.30,places=10)
        s.insert_material(.05,p)
        self.assertAlmostEqual(float(sum(s.lumped_node_masses_kg)),.0518*(.30+.05),places=10)
    def test_template_marks_unmeasured_line_density(self):
        cfg=calibration_template()
        self.assertIsNone(cfg["centerline"]["line_density_kg_per_m"])
        self.assertIn("REQUIRED_MEASUREMENT",cfg["centerline"]["parameter_provenance"]["line_density_kg_per_m"])
    def test_verdict_distinguishes_fail_from_missing(self):
        d={"measured":{"evidence_id":"E1","onset_pressure_pa":100.0}, "onset":{"available_gauge_pa":50.0,"measured_onset_pa":100.0}}
        r=evaluate(d)
        self.assertEqual(r["criteria"][0]["status"],"FAIL")
        self.assertEqual(r["criteria"][1]["status"],"BLOCKED")
    def test_zero_clearance_fails_and_positive_clearance_screens(self):
        base={"measured":{"evidence_id":"E1","cad_revision":"C1","clearance_measurement_id":"M1"}, "evidence":{"test_plan_id":"PLAN-C","required_clearance_margin_m":0.001}, "clearance":{"minimum_measured_clearance_m":0.0}}
        self.assertEqual(evaluate(base)["criteria"][4]["status"],"FAIL")
        base["clearance"]["minimum_measured_clearance_m"]=0.0001
        self.assertEqual(evaluate(base)["criteria"][4]["status"],"FAIL")
        base["clearance"]["minimum_measured_clearance_m"]=0.002
        self.assertEqual(evaluate(base)["criteria"][4]["status"],"SCREENING")
        base["evidence"]["required_clearance_margin_m"]=0.0
        self.assertEqual(evaluate(base)["criteria"][4]["status"],"BLOCKED")
    def test_leak_gate_requires_evidence_test_plan_id(self):
        d={"measured":{"evidence_id":"E1","leak_test_id":"L1"},"leak":{"initial_pressure_pa":100,"final_pressure_pa":100,"minimum_retention_ratio":.9}}
        self.assertEqual(evaluate(d)["criteria"][7]["status"],"BLOCKED")
        d["evidence"]={"test_plan_id":"PLAN-1"}
        self.assertEqual(evaluate(d)["criteria"][7]["status"],"SCREENING")


    def mark_measured(self, section, keys):
        section["evidence"] = {k: {"status": "MEASURED", "id": "TEST-" + k} for k in keys}

    def complete_recovery_fixture(self):
        cfg=working_mechanism_template()["recovery"]
        cfg["spool_calibration"].update(self.cal().__dict__)
        cfg["spool_state"]={"wound_length_m":1.0,"alpha_rad_s2":0.0}
        cfg.update({"pressure_pa":12000.0,"pressure_area_m2":0.001,
                    "min_tension_n":0.1,"max_line_resistance_n":50.0,
                    "motor_torque_constant_nm_per_a":0.05,"max_motor_current_a":10.0,
                    "cycle_dt_s":0.01,"requested_payout_m":0.005})
        self.mark_measured(cfg,("reel_geometry","film_bending","friction",
            "motor_characterization","tension_limits"))
        return cfg

    def test_shared_reel_ledger_round_trip_conserves_wound_length(self):
        c=self.cal()
        initial=2.0
        state=SpoolState(wound_length_m=initial)
        state,payout=pay_out(state,0.2,c)
        self.assertEqual(payout["status"],"SCREENING")
        radius_before=wound_radius_m(state,c)
        state,winding=take_up(state,0.01,12000.0,0.001,c)
        self.assertEqual(winding["status"],"SCREENING")
        self.assertGreater(state.wound_length_m,1.8)
        self.assertGreater(wound_radius_m(state,c),radius_before)
        self.assertAlmostEqual(state.wound_length_m,
            initial+state.total_taken_up_m-state.total_paid_out_m,places=7)

    def test_recovery_gate_screens_only_with_measured_evidence(self):
        result=recovery_assessment(self.complete_recovery_fixture())
        self.assertEqual(result["status"],"SCREENING")
        self.assertGreater(result["values"]["torque_margin_Nm"],0)
        self.assertEqual(result["values"]["cycle_take_up_status"],"SCREENING")
        self.assertAlmostEqual(result["values"]["cycle_ledger_conservation_residual_m"],0.0,places=8)
        self.assertIn("J*alpha",result["values"]["torque_criterion"])
        self.assertNotEqual(result["status"],"PASS")

    def test_recovery_slack_and_jam_limits_fail_closed(self):
        slack=self.complete_recovery_fixture()
        slack["min_tension_n"]=100.0
        self.assertEqual(recovery_assessment(slack)["status"],"FAIL")
        jam=self.complete_recovery_fixture()
        jam["max_motor_current_a"]=0.01
        self.assertEqual(recovery_assessment(jam)["status"],"FAIL")

    def test_numeric_obstacle_inputs_without_mu_wrinkle_evidence_block(self):
        cfg=working_mechanism_template()["obstacle"]
        cfg.update({"probe_diameter_mm":48.5,"step_height_mm":3.0,"wall_gap_mm":52.0,
                    "pressure_pa":12000.0,"tip_area_m2":0.001,
                    "stiffness_proxy_n_per_m":100.0,"mu_contact":0.2,"wrinkle_height_mm":0.5})
        self.mark_measured(cfg,("step_and_gap_measurement","pressure_thrust_test"))
        result=obstacle_assessment(cfg)
        self.assertEqual(result["status"],"BLOCKED")
        self.assertIsNotNone(result["values"]["tip_thrust_n"])
        self.assertTrue(any("contact_friction" in x or "wrinkle_profile" in x
                            for x in result["missing_evidence"]))

    def test_imaging_proxy_requires_camera_pose_and_tether_calibration(self):
        cfg=working_mechanism_template()["imaging"]
        cfg.update({"tip_angle_deg":2.0,"tip_angular_velocity_deg_s":1.0,
                    "feed_speed_m_s":0.01,"camera_fov_deg":70.0,"exposure_s":0.01,
                    "working_distance_m":0.2,"max_blur_fraction":0.02,
                    "measured_tether_drag_n":1.0,"allowable_tether_tension_n":5.0})
        result=imaging_assessment(cfg)
        self.assertEqual(result["status"],"BLOCKED")
        self.assertIsNotNone(result["values"]["motion_blur_fraction_of_fov"])

    def test_cavity_proxy_blocks_without_seal_and_weld_measurements(self):
        cfg=working_mechanism_template()["cavity"]
        cfg.update({"probe_diameter_mm":48.5,"cross_section_width_mm":55.0,
                    "cross_section_height_mm":60.0,"working_pressure_pa":12000.0,
                    "wall_thickness_mm":0.12,"required_clearance_mm":1.0,
                    "leak_initial_pressure_pa":12000.0,"leak_final_pressure_pa":11800.0,
                    "minimum_retention_ratio":0.95})
        self.mark_measured(cfg,("cross_section_survey","wall_thickness_measurement","leak_test"))
        result=cavity_assessment(cfg)
        self.assertEqual(result["status"],"BLOCKED")
        self.assertGreater(result["values"]["nominal_hoop_stress_pa"],0)
        self.assertTrue(any("seal_measurement" in x or "weld_measurement" in x
                            for x in result["missing_evidence"]))

    def test_cart_comparison_is_explicitly_assumption_level(self):
        result=architecture_comparison({})
        self.assertEqual(result["status"],"SCREENING")
        self.assertEqual(result["disclaimer"],"架构与包络级半定量对比，非同场台架实测")
        self.assertTrue(all(x["vine_ratio"] is None and x["cart_ratio"] is None
                            for x in result["rows"]))

    def test_five_working_gates_integrate_without_pass_branch(self):
        report=build_working_mechanism_report(working_mechanism_template())
        self.assertEqual(len(report["criteria"]),5)
        self.assertEqual(report["overall_status"],"BLOCKED")
        self.assertEqual(report["criteria"][4]["status"],"SCREENING")
        from r71_engineering_verdict import evaluate
        verdict=evaluate({"working_mechanism":report})
        self.assertEqual(len(verdict["criteria"]),13)
        self.assertEqual(verdict["overall_status"],"BLOCKED")
        self.assertFalse(any(x["status"]=="PASS" for x in verdict["criteria"]))


    def retraction_fixture(self):
        c=retraction_template()
        c.update({"current_limit_a":1.5,"target_take_up_m":0.01,"duration_s":2.0,
                  "dt_s":0.002,"pressure_pa":0.0,"pressure_area_m2":0.001,
                  "min_tension_n":0.001,"max_line_resistance_n":10.0,
                  "parameter_provenance":{
                      "current_limit_a":"ASSUMPTION; driver current limit not verified",
                      "k_pack":"ASSUMPTION; not measured",
                      "mu":"ASSUMPTION; not measured",
                      "plastic_yield_pa":"ASSUMPTION; not measured",
                      "film_thickness_m":"ASSUMPTION; nominal film thickness",
                      "spool_inertia_kg_m2":"ASSUMPTION; motor rotor inertia only",
                      "pressure_area_m2":"ASSUMPTION; no pressurized validation"
                  }})
        c["spool_calibration"].update({"core_radius_m":0.0425,"width_m":0.085,
            "k_pack":0.8,"mu":0.25,"capstan_wrap_angle_rad":0.5,
            "plastic_yield_pa":2.0e6,"film_width_m":0.0762,
            "film_thickness_m":0.00012,"spool_inertia_kg_m2":9.06e-7,
            "motor_torque_limit_nm":0.02})
        c["kp_v_per_m"] = 60.0  # this legacy 1 cm fixture needs >0.01 Nm starting torque
        c["line_resistance_n"] = 0.249
        c["parameter_provenance"]["line_resistance_n"] = "MODEL_DERIVED_FROM_PRIOR_RUN"
        c["parameter_provenance"]["line_resistance_n_doc_ref"] = "Prior R11 model telemetry estimate; not bench measured"
        return c

    def test_catalog_motor_values_are_labeled_not_measured(self):
        m=catalog_motor()
        self.assertEqual(m["classification"],"CATALOG_MANUAL")
        self.assertAlmostEqual(m["kt_nm_a"],0.00973)
        self.assertAlmostEqual(m["terminal_resistance_ohm"],0.335)
        self.assertAlmostEqual(m["rotor_inertia_kg_m2"],9.06e-7)
        self.assertEqual(CATALOG["maxon_4888"]["diameter_mm"],25.0)
        self.assertEqual(CATALOG["maxon_4868"]["stall_torque_nm"],1.77)

    def test_retraction_missing_pack_and_friction_blocks(self):
        r=simulate_catalog_retraction(retraction_template())
        self.assertEqual(r["status"],"BLOCKED")
        self.assertEqual(r["recovered_m"],0.0)
        self.assertTrue(any("k_pack" in x for x in r["missing_inputs"]))

    def test_retraction_pi_uses_catalog_motor_and_shared_takeup_ledger(self):
        r=simulate_catalog_retraction(self.retraction_fixture())
        self.assertEqual(r["status"],"BLOCKED")
        self.assertGreater(r["recovered_m"],0.0)
        self.assertAlmostEqual(r["ledger_conservation_residual_m"],0.0,places=12)
        self.assertGreater(r["telemetry_rows"],0)
        self.assertEqual(r["parameter_evidence"]["line_resistance_n"]["source_type"],"MODEL_DERIVED_FROM_PRIOR_RUN")
        self.assertIn("current_a",r["motor_equations"])
        print("R71 catalog retraction screening recovered_m=%.9f ledger_residual_m=%.9f status=%s" % (r["recovered_m"], r["ledger_conservation_residual_m"], r["status"]))

    def test_reel_part_dimension_chain_and_length_gate(self):
        p=build_part_parameters()
        self.assertEqual(p["reel"]["core_diameter"],85.0)
        self.assertEqual(p["reel"]["max_outer_diameter"],140.0)
        self.assertAlmostEqual(p["reel"]["overall_width"],84.2)
        self.assertEqual(p["guide_pulley"]["diameter"],20.0)
        self.assertEqual(p["layout"]["length_gate"],"BLOCKED_PENDING_CAD")
        self.assertEqual(p["layout"]["package_target_100mm"],"NOT_CLAIMED")
        self.assertEqual(p["layout"]["coaxial_series"],"BLOCKED; expected 115-140 mm lower-bound band from supplied Gemini review")


    def test_retract_cli_does_not_require_growth_arguments(self):
        import json, subprocess, sys, tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            cfg=root/"retract.json"
            cfg.write_text(json.dumps(retraction_template()),encoding="utf-8")
            out=root/"out"
            result=subprocess.run([sys.executable,"r71_l1_coupled_runner.py",
                "--retract","--retract-config",str(cfg),"--out",str(out)],
                cwd=Path(__file__).resolve().parent,capture_output=True,text=True,timeout=30)
            self.assertEqual(result.returncode,0,result.stderr)
            report=json.loads((out/"r71_retraction_report.json").read_text(encoding="utf-8"))
            self.assertEqual(report["status"],"BLOCKED")
            self.assertEqual(report["engineering_verdict_status"],"BLOCKED")
            parts=json.loads((out/"r71_retraction_parts.json").read_text(encoding="utf-8"))
            self.assertEqual(parts["layout"]["package_target_100mm"],"NOT_CLAIMED")

    def test_catalog_electrical_model_rejects_4888_and_4868_mixing(self):
        for model in ("maxon_4888","maxon_4868"):
            with self.subTest(model=model):
                with self.assertRaises(ValueError):
                    catalog_motor(model)

if __name__=="__main__":
    unittest.main(verbosity=2)
