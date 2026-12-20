import unittest
import tempfile
from pathlib import Path

from r71_physical_layer import (
    FROZEN_BLOB_SHA1,
    build_physical_layer_report,
    catalog_screening,
    load_frozen_truth,
    screen_recovery_inputs,
    simulate_pressure_driven_growth,
)


class R71PhysicalLayerTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(__file__).resolve().parent
        self.frozen_path = self.root.parent / "r71_params_v0_3.json"
        self.frozen = load_frozen_truth(self.frozen_path)

    def test_frozen_truth_hash_is_pinned_and_unchanged(self):
        self.assertEqual(FROZEN_BLOB_SHA1, "d3459cfa9a649675849704ffa32e688bb6f2bdf5")
        self.assertEqual(self.frozen["meta"]["version"], "v0.3")
        # Exercise both checkout representations while keeping the same pinned content.
        canonical = self.frozen_path.read_bytes().replace(b"\r\n", b"\n")
        with tempfile.TemporaryDirectory() as tmp:
            lf_path = Path(tmp) / "frozen_lf.json"
            crlf_path = Path(tmp) / "frozen_crlf.json"
            lf_path.write_bytes(canonical)
            crlf_path.write_bytes(canonical.replace(b"\n", b"\r\n"))
            self.assertEqual(load_frozen_truth(lf_path)["meta"]["version"], "v0.3")
            self.assertEqual(load_frozen_truth(crlf_path)["meta"]["version"], "v0.3")

    def test_growth_is_pressure_driven_not_a_prescribed_speed_curve(self):
        result = simulate_pressure_driven_growth(self.frozen, dt_s=0.002)
        self.assertEqual(result["status"], "SCREENING")
        self.assertFalse(result["prescribed_speed_curve_used"])
        self.assertFalse(result["trajectory_interpolation_used"])
        self.assertGreater(result["growth_length_m"], 0.0)
        speeds = [row["growth_speed_m_s"] for row in result["telemetry"]]
        self.assertGreater(len(set(round(x, 12) for x in speeds)), 2)
        self.assertTrue(all(x >= 0.0 for x in speeds))
        self.assertGreater(result["telemetry_rows"], 100)

    def test_length_and_proxy_mass_ledgers_conserve(self):
        result = simulate_pressure_driven_growth(self.frozen, dt_s=0.002)
        ledger = result["mass_length_ledger"]
        self.assertAlmostEqual(ledger["length_residual_m"], 0.0, delta=1e-12)
        self.assertAlmostEqual(ledger["mass_residual_kg"], 0.0, delta=1e-12)
        self.assertGreater(ledger["material_mass_proxy_kg"], 0.0)
        self.assertIn("not a measured Suly TPU density", ledger["mass_basis"])

    def test_recovery_fails_closed_without_frozen_spool_and_inertia(self):
        result = screen_recovery_inputs(self.frozen)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["dynamic_status"], "BLOCKED_INPUTS")
        self.assertFalse(result["recovery_simulation_executed"])
        self.assertEqual(result["recovered_m"], 0.0)
        self.assertIn("spool_core_radius_m", result["missing_inputs"])
        self.assertIn("motor_output_inertia_kg_m2", result["missing_inputs"])

    def test_catalog_items_are_metadata_not_generated_geometry(self):
        result = catalog_screening()
        self.assertEqual(result["evidence_level"], "L1-CATALOG")
        self.assertFalse(result["geometry_policy"]["standard_part_geometry_generated"])
        self.assertFalse(result["geometry_policy"]["vendor_STEP_substituted_by_community_model"])
        self.assertFalse(result["geometry_policy"]["login_performed"])
        self.assertFalse(result["geometry_policy"]["camera_extension_geometry_generated"])
        self.assertFalse(result["geometry_policy"]["TPU_in_rigid_assembly_tree"])
        self.assertEqual(result["catalog_items"]["motor"]["source_type"], "CATALOG_MANUAL")
        self.assertEqual(result["catalog_items"]["flexible_body_proxy"]["role"], "external_L1_proxy")
        self.assertTrue(result["source_conflicts"])

    def test_full_report_never_promotes_to_pass_or_assembly(self):
        report = build_physical_layer_report(self.frozen_path, dt_s=0.002)
        self.assertEqual(report["status"], "BLOCKED")
        self.assertEqual(report["overall_gate"], "BLOCKED")
        self.assertFalse(report["pass_claim"])
        self.assertFalse(report["L2_or_L3_claim"])
        self.assertFalse(report["assembly_layer_touched"])
        self.assertEqual(report["recovery"]["status"], "BLOCKED")


if __name__ == "__main__":
    unittest.main(verbosity=2)
