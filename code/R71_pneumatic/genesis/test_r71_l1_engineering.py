#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Deterministic unit tests; not Genesis or physical validation."""
import unittest
from r71_spool_mechanism import (
    SpoolCalibration,SpoolState,wound_radius_m,pay_out,tension_ledger,calibration_template)
from r71_centerline_dynamics import CenterlineParameters,CenterlineState
from r71_engineering_verdict import evaluate
from r71_l1_coupled_runner import release_insertable_feed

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
        p=CenterlineParameters(.02,30,1e-4,.03,100,.2)
        s=CenterlineState.straight(.3,4)
        self.assertGreater(s.insert_material(.04,p),0)
        self.assertGreater(len(s.positions_m),4)
    def test_dynamic_step_finite(self):
        p=CenterlineParameters(.02,30,1e-4,.03,100,.2)
        s=CenterlineState.straight(.3,5)
        s.step(.001,12000,.001,p)
        self.assertTrue(__import__("numpy").isfinite(s.positions_m).all())
    def test_cli_template_contains_centerline(self):
        self.assertIn("centerline",calibration_template())
    def test_subsegment_feed_is_accumulated_without_loss(self):
        p=CenterlineParameters(.02,30,1e-4,.03,100,.2,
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

if __name__=="__main__":
    unittest.main(verbosity=2)
