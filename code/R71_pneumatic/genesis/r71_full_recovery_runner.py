#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Run the R11 direct-drive baseline and DCX22L + GPX22HP recovery scenario."""
from __future__ import annotations
import argparse
import json
import os
import subprocess
from pathlib import Path

from r71_retraction_coupled import simulate_coupled_retraction
from r71_recovery_hardware import build_recovery_hardware_manifest

def _git_sha():
    if os.environ.get("GITHUB_SHA"):
        return os.environ["GITHUB_SHA"]
    try:
        return subprocess.run(["git", "rev-parse", "HEAD"], check=True,
            capture_output=True, text=True).stdout.strip()
    except Exception:
        return "UNAVAILABLE_OUTSIDE_GIT_CHECKOUT"

def _base_config():
    return {
        "motor_model": "maxon_dcx22l",
        "current_limit_a": 2.0,
        "voltage_limit_v": 12.0,
        "target_take_up_m": 0.05,
        "duration_s": 30.0,
        "dt_s": 0.002,
        "pressure_pa": 0.0,
        "pressure_area_m2": 0.00196,
        "initial_wound_length_m": 1.0,
        "line_resistance_n": 0.249,
        "belt_ratio": 1.0,
        "belt_efficiency": 1.0,
        "parameter_provenance": {
            "line_resistance_n": "MODEL_DERIVED_FROM_PRIOR_RUN",
            "line_resistance_n_doc_ref": "R11 prior model telemetry estimate; not bench measured",
            "line_resistance_n_calibration_run_id": "R11-PRIOR-MODEL-REPLAY",
            "current_limit_a": "MISSING",
            "pressure_area_m2": "MISSING",
            "belt_ratio": "MISSING",
            "belt_efficiency": "MISSING",
            "gearbox_input_inertia_kg_m2": "MISSING",
            "bearing_drag_torque_nm": "MISSING",
            "belt_tension_n": "MISSING",
            "pinch_preload_n": "MISSING",
            "anti_jam_spring_rate_n_mm": "MISSING",
            "anti_jam_clearance_mm": "MISSING",
            "driver_continuous_current_a": "MISSING",
            "controller_fault_validation": "MISSING",
            "k_pack": "ASSUMPTION",
            "mu": "ASSUMPTION",
            "plastic_yield_pa": "ASSUMPTION",
            "film_thickness_m": "CATALOG_MANUAL",
            "spool_inertia_kg_m2": "ASSUMPTION",
            "gearbox_ratio": "CATALOG_MANUAL",
            "gearbox_efficiency": "CATALOG_MANUAL",
            "gearbox_backlash": "MISSING"
        },
        "spool_calibration": {
            "core_radius_m": 0.0425,
            "width_m": 0.085,
            "k_pack": 0.8,
            "mu": 0.25,
            "capstan_wrap_angle_rad": 1.2,
            "plastic_yield_pa": 2.0e6,
            "film_width_m": 0.0762,
            "film_thickness_m": 0.00046,
            "spool_inertia_kg_m2": 0.002,
            "motor_torque_limit_nm": 0.0195,
            "viscous_drag_nms": 0.0
        },
        "kp_v_per_m": 12.0,
        "ki_v_per_m_s": 1.0,
        "kd_v_s_per_m": 0.15,
        "controller_back_emf_feedforward": False
    }

def _series_summary(result):
    rows = result.get("telemetry", [])
    def values(key):
        return [float(row[key]) for row in rows if row.get(key) is not None]
    return {
        "dynamic_status": result.get("dynamic_status"),
        "status": result.get("status"),
        "recovered_m": result.get("recovered_m", 0.0),
        "target_take_up_m": result.get("target_take_up_m"),
        "recovery_complete": result.get("recovery_complete", False),
        "time_s": rows[-1]["time_s"] if rows else 0.0,
        "telemetry_rows": len(rows),
        "ledger_conservation_residual_m": result.get("ledger_conservation_residual_m"),
        "blocked_reason": result.get("blocked_reason"),
        "radius_curve_m": values("radius_m"),
        "current_curve_a": values("current_a"),
        "motor_torque_curve_nm": values("motor_torque_nm"),
        "line_tension_curve_n": values("line_tension_n"),
        "line_speed_curve_m_s": values("line_speed_m_s"),
        "gearbox_output_torque_margin_curve_nm": values("gearbox_output_torque_margin_nm"),
        "peak_current_a": max(values("current_a"), default=0.0),
        "peak_motor_torque_nm": max(values("motor_torque_nm"), default=0.0),
        "minimum_motor_torque_margin_nm": min(values("tau_margin_motor_nm"), default=None)
    }

def build_full_recovery_report():
    base = _base_config()
    direct = simulate_coupled_retraction(dict(base))
    geared_cfg = dict(base)
    geared_cfg.update({
        "gearbox_model": "maxon_gpx22hp_111_1",
        # A slower voltage PI tuning is used for the high-ratio case. It is a
        # controller assumption, not a fitted speed or time-distance schedule.
        "kp_v_per_m": 0.2,
        "ki_v_per_m_s": 1.0,
        "kd_v_s_per_m": 0.15,
        "controller_back_emf_feedforward": True
    })
    geared = simulate_coupled_retraction(geared_cfg)
    hardware = build_recovery_hardware_manifest()
    direct_summary = _series_summary(direct)
    geared_summary = _series_summary(geared)
    report = {
        "git_sha": _git_sha(),
        "evidence_level": "L1-CATALOG",
        "status": "BLOCKED",
        "direct_drive": {**direct, "summary": direct_summary},
        "dcx22l_gpx22hp_111_1": {**geared, "summary": geared_summary},
        "hardware_manifest": hardware,
        "comparison": {
            "direct_drive_recovered_m": direct_summary["recovered_m"],
            "direct_drive_time_s": direct_summary["time_s"],
            "gearbox_recovered_m": geared_summary["recovered_m"],
            "gearbox_time_s": geared_summary["time_s"],
            "gearbox_dynamic_complete": geared_summary["recovery_complete"],
            "direct_drive_ledger_residual_m": direct_summary["ledger_conservation_residual_m"],
            "gearbox_ledger_residual_m": geared_summary["ledger_conservation_residual_m"],
            "controller_difference": "Gearbox case enables back-EMF feedforward and uses kp=0.2; direct-drive case preserves the R11 replay controller kp=12.0. Both use the same electrical, torque, inertia, variable-radius and resistance-feedback equations.",
            "interpretation": "Dynamic completion is a model result only. Both scenarios remain BLOCKED because catalog/assumption inputs and unmeasured hardware evidence do not satisfy the MEASURED gate."
        },
        "limitations": [
            "R11 line resistance 0.249 N is MODEL_DERIVED_FROM_PRIOR_RUN, not a bench measurement; it is retained as a feedback term and is not deleted.",
            "The gearbox case uses a PI/back-EMF-feedforward controller tuning assumption; gains have not been identified on hardware.",
            "J_eq includes J_rotor + J_spool/ratio^2 as specified; gearbox input inertia is missing and omitted.",
            "The GPX22HP ratio and efficiency are CATALOG_MANUAL; backlash and load-dependent efficiency are missing.",
            "The 3.3 Nm gearbox catalog output rating is not treated as measured capacity; actual system output is also bounded by the DCX22L continuous torque.",
            "Bearing drag, belt tension/length, roller preload, anti-jam spring/clearance, current-sense calibration and board thermal limits are missing.",
            "Custom printed parts are non-standard, non-certified and have unmeasured print tolerances and material properties.",
            "No CAD interference validation or bench recovery test is represented; no L2/L3 evidence."
        ]
    }
    return report

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default="r71_full_recovery_report.json")
    args = parser.parse_args()
    report = build_full_recovery_report()
    Path(args.out).write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps({
        "git_sha": report["git_sha"],
        "status": report["status"],
        "evidence_level": report["evidence_level"],
        "direct_drive": report["direct_drive"]["summary"],
        "dcx22l_gpx22hp_111_1": report["dcx22l_gpx22hp_111_1"]["summary"],
        "hardware_gate": report["hardware_manifest"]["status"]
    }, ensure_ascii=False))

if __name__ == "__main__":
    main()
