#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""L1 working-mechanism proxies for recovery, obstacle, imaging, cavity fit and architecture comparison.

These are parameterized engineering-screening equations, not material eversion, FEM,
or physical acceptance. Every physical gate requires explicit MEASURED evidence records.
Literature basis: Coad et al. 2020 review (reel retraction and tip retraction limits),
Wu & Mintchev 2024 (retraction mandrel/belt/capstan concepts), Stanford vine robot
work (tip extension while the body remains stationary), and camera-path management
work (IEEE RA-L 2021). Project screening factors are not standards.
"""
from __future__ import annotations

import math
from typing import Any

from r71_spool_mechanism import (
    SpoolCalibration, SpoolState, wound_radius_m, tension_ledger, pay_out, take_up,
)

EVIDENCE_LEVEL = "L1"
PROBE_DIAMETER_NOMINAL_MM = 48.5
OBSTACLE_SCREENING_FACTOR = 1.20
HOOP_STRESS_MODEL = "thin-wall nominal proxy: sigma_hoop = p*D/(2*t)"
DISCLAIMER = "架构与包络级半定量对比，非同场台架实测"


def _finite(value: Any) -> bool:
    try:
        return value is not None and math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def _number(section: dict, key: str, missing: list, *, positive: bool = False):
    value = section.get(key)
    if not _finite(value):
        missing.append(key)
        return None
    value = float(value)
    if positive and value <= 0:
        missing.append(key + "(must_be_positive)")
        return None
    return value


def _evidence_missing(section: dict, required: tuple[str, ...]) -> list[str]:
    evidence = section.get("evidence", {})
    missing = []
    for key in required:
        item = evidence.get(key) if isinstance(evidence, dict) else None
        if not isinstance(item, dict) or item.get("status") != "MEASURED" or not item.get("id"):
            missing.append("evidence." + key + " (requires status=MEASURED and id)")
    return missing


def _gate(name: str, missing: list[str], failed: bool, values: dict, formulas: dict) -> dict:
    if missing:
        status = "BLOCKED"
    elif failed:
        status = "FAIL"
    else:
        status = "SCREENING"
    return {
        "criterion": name,
        "status": status,
        "evidence_level": EVIDENCE_LEVEL,
        "values": values,
        "formulas": formulas,
        "missing_evidence": sorted(set(missing)),
        "rule": "SCREENING is not PASS; missing measured inputs/evidence are BLOCKED",
    }


def recovery_assessment(section: dict) -> dict:
    """Shared variable-radius spool ledger for payout and take-up.

    T_line = p*A/2 + M_bend/r + capstan_increment.
    tau_required = r*T_line + J*alpha; motor torque must be >= tau_required.
    Slack and jam limits are explicit measured thresholds.
    """
    missing = _evidence_missing(section, (
        "reel_geometry", "film_bending", "friction", "motor_characterization",
        "tension_limits",
    ))
    raw = dict(section.get("spool_calibration", {}))
    cal_keys = set(SpoolCalibration.__dataclass_fields__)
    cal = SpoolCalibration(**{k: v for k, v in raw.items() if k in cal_keys})
    missing.extend("spool_calibration." + x for x in cal.missing())
    state_cfg = section.get("spool_state", {})
    state_values = {}
    for key in ("wound_length_m", "alpha_rad_s2"):
        value = _number(state_cfg, key, missing)
        state_values[key] = value
    p = _number(section, "pressure_pa", missing, positive=True)
    area = _number(section, "pressure_area_m2", missing, positive=True)
    min_tension = _number(section, "min_tension_n", missing, positive=True)
    max_resistance = _number(section, "max_line_resistance_n", missing, positive=True)
    kt = _number(section, "motor_torque_constant_nm_per_a", missing, positive=True)
    max_current = _number(section, "max_motor_current_a", missing, positive=True)
    cycle_dt = _number(section, "cycle_dt_s", missing, positive=True)
    requested_payout = _number(section, "requested_payout_m", missing)

    values = {
        "shared_ledger": "SpoolState.wound_length_m; pay_out decreases it; take_up increases it",
        "radius_model": "sqrt(r_core^2 + k_pack*L*A_wound/(pi*width))",
        "tension_terms": ["p*A/2", "M_bend/r", "capstan friction increment"],
        "torque_criterion": "tau_motor >= r(L)*T_line + J*alpha",
        "anti_slack_criterion": "T_line >= min_tension_n",
        "jam_criteria": [
            "T_line <= max_line_resistance_n",
            "I_required=(r*T_line+J*alpha)/motor_torque_constant <= max_motor_current_a",
        ],
    }
    formulas = {}
    failed = False
    if not missing and p is not None and area is not None:
        state = SpoolState(wound_length_m=state_values["wound_length_m"],
                           alpha_rad_s2=state_values["alpha_rad_s2"])
        ledger = tension_ledger(p, area, state, cal)
        radius = ledger.get("radius_m")
        t_line = ledger.get("T_line_N")
        tau = ledger.get("tau_required_Nm")
        current = tau / kt if tau is not None else None
        torque_margin = cal.motor_torque_limit_nm - tau if tau is not None else None
        slack = t_line < min_tension if t_line is not None else None
        jam_resistance = t_line > max_resistance if t_line is not None else None
        jam_current = abs(current) > max_current if current is not None else None
        # Exercise payout and take-up through the same SpoolState/r(L) ledger.
        cycle_state = SpoolState(wound_length_m=state.wound_length_m,
                                 theta_rad=state.theta_rad, omega_rad_s=state.omega_rad_s,
                                 alpha_rad_s2=state.alpha_rad_s2,
                                 total_paid_out_m=state.total_paid_out_m,
                                 total_taken_up_m=state.total_taken_up_m)
        cycle_paid, payout_result = pay_out(cycle_state, max(0.0, requested_payout), cal)
        cycle_closed, takeup_result = take_up(cycle_paid, cycle_dt, p, area, cal)
        ledger_expected = (state.wound_length_m
            + cycle_closed.total_taken_up_m - state.total_taken_up_m
            - cycle_closed.total_paid_out_m + state.total_paid_out_m)
        ledger_residual = cycle_closed.wound_length_m - ledger_expected
        cycle_blocked = payout_result.get("status") == "BLOCKED" or takeup_result.get("status") == "BLOCKED"
        cycle_failed = abs(ledger_residual) > 1e-8
        failed = bool(slack or jam_resistance or jam_current or
                      (torque_margin is not None and torque_margin < 0) or cycle_failed)
        if cycle_blocked:
            missing.append("shared payout/take-up cycle blocked by calibration or torque limit")
        values.update({
            "radius_m": radius, "T_line_N": t_line,
            "tau_required_Nm": tau, "tau_motor_available_Nm": cal.motor_torque_limit_nm,
            "torque_margin_Nm": torque_margin, "I_required_A": current,
            "anti_slack_trigger": slack,
            "jam_resistance_trigger": jam_resistance,
            "jam_current_trigger": jam_current,
            "take_up_and_pay_out_share_same_state": True,
            "cycle_paid_out_m": payout_result.get("paid_out_m", 0.0),
            "cycle_taken_up_m": takeup_result.get("taken_up_m", 0.0),
            "cycle_wound_length_after_m": cycle_closed.wound_length_m,
            "cycle_ledger_conservation_residual_m": ledger_residual,
            "cycle_take_up_status": takeup_result.get("status"),
        })
        formulas.update({
            "pressure_residual_N": "p*A/2",
            "bending_tension_N": "M_bend/r(L)",
            "capstan_increment_N": "(T_residual+T_bend)*(exp(mu*theta)-1)",
            "tau_required_Nm": "r(L)*T_line + J*alpha",
        })
    else:
        values.update({"radius_m": None, "T_line_N": None, "tau_required_Nm": None,
                       "torque_margin_Nm": None, "I_required_A": None,
                       "anti_slack_trigger": None, "jam_resistance_trigger": None,
                       "jam_current_trigger": None, "cycle_paid_out_m": None,
            "cycle_taken_up_m": None, "cycle_wound_length_after_m": None,
            "cycle_ledger_conservation_residual_m": None, "cycle_take_up_status": None})
    return _gate("recovery_closed_loop", missing, failed, values, formulas)


def obstacle_assessment(section: dict) -> dict:
    """2-D step/clearance envelope proxy; no wrinkle/contact constitutive model."""
    missing = _evidence_missing(section, (
        "step_and_gap_measurement", "contact_friction", "wrinkle_profile",
        "pressure_thrust_test",
    ))
    vals = {}
    diameter = _number(section, "probe_diameter_mm", missing, positive=True)
    step = _number(section, "step_height_mm", missing)
    gap = _number(section, "wall_gap_mm", missing, positive=True)
    pressure = _number(section, "pressure_pa", missing, positive=True)
    area = _number(section, "tip_area_m2", missing, positive=True)
    stiffness = _number(section, "stiffness_proxy_n_per_m", missing, positive=True)
    mu = _number(section, "mu_contact", missing)
    wrinkle = _number(section, "wrinkle_height_mm", missing)
    vals["screening_factor"] = OBSTACLE_SCREENING_FACTOR
    vals["screening_factor_note"] = "project-defined screening coefficient, not a standard"
    failed = False
    if all(x is not None for x in (diameter, step, gap, pressure, area, stiffness, mu, wrinkle)):
        envelope = diameter + 2.0 * max(wrinkle, 0.0)
        interference_mm = max(0.0, envelope - gap)
        interference_ratio = interference_mm / max(envelope, 1e-12)
        radial_deflection_m = 0.5 * interference_mm / 1000.0
        obstacle_deflection_m = max(step, 0.0) / 1000.0 + radial_deflection_m
        resistance_n = stiffness * obstacle_deflection_m * (1.0 + max(mu, 0.0))
        thrust_n = pressure * area
        margin_n = thrust_n - OBSTACLE_SCREENING_FACTOR * resistance_n
        jam = interference_ratio > 0.0 or margin_n < 0.0
        failed = jam
        vals.update({
            "envelope_diameter_mm": envelope,
            "tip_thrust_n": thrust_n,
            "obstacle_resistance_proxy_n": resistance_n,
            "tip_thrust_margin_n": margin_n,
            "interference_mm": interference_mm,
            "envelope_interference_rate": interference_ratio,
            "jam_trigger": jam,
        })
    else:
        vals.update({"tip_thrust_n": None, "tip_thrust_margin_n": None,
                     "envelope_interference_rate": None, "jam_trigger": None})
    return _gate("obstacle_envelope", missing, failed, vals, {
        "tip_thrust_n": "p*A_tip",
        "resistance_proxy_n": "k_proxy*(step_height+radial_interference)*(1+mu)",
        "thrust_margin_n": "p*A_tip - 1.20*resistance_proxy_n",
        "interference_rate": "max(0,D+2*h_wrinkle-wall_gap)/(D+2*h_wrinkle)",
    })


def imaging_assessment(section: dict) -> dict:
    """Rigid-body angular/translation blur proxy plus tether pull margin."""
    missing = _evidence_missing(section, (
        "camera_calibration", "tip_pose_calibration", "tether_pull_test",
    ))
    angle = _number(section, "tip_angle_deg", missing)
    omega = _number(section, "tip_angular_velocity_deg_s", missing)
    speed = _number(section, "feed_speed_m_s", missing)
    fov = _number(section, "camera_fov_deg", missing, positive=True)
    exposure = _number(section, "exposure_s", missing, positive=True)
    distance = _number(section, "working_distance_m", missing, positive=True)
    blur_limit = _number(section, "max_blur_fraction", missing, positive=True)
    drag = _number(section, "measured_tether_drag_n", missing)
    allowable = _number(section, "allowable_tether_tension_n", missing, positive=True)
    vals = {}
    failed = False
    if all(x is not None for x in (angle, omega, speed, fov, exposure, distance,
                                    blur_limit, drag, allowable)):
        pose_envelope = abs(angle) + abs(omega) * exposure
        angular_blur_deg = abs(omega) * exposure
        translation_blur_deg = math.degrees(math.atan(abs(speed) * exposure / distance))
        blur_fraction = (angular_blur_deg + translation_blur_deg) / fov
        pull_margin = allowable - drag
        blur_risk = blur_fraction > blur_limit
        pull_risk = pull_margin < 0.0
        failed = blur_risk or pull_risk
        vals = {
            "pose_fluctuation_envelope_deg": pose_envelope,
            "angular_blur_deg": angular_blur_deg,
            "translation_blur_deg": translation_blur_deg,
            "motion_blur_fraction_of_fov": blur_fraction,
            "motion_blur_risk": blur_risk,
            "cable_airway_pull_margin_n": pull_margin,
            "cable_airway_pull_risk": pull_risk,
        }
    else:
        vals = {"pose_fluctuation_envelope_deg": None, "motion_blur_fraction_of_fov": None,
                "motion_blur_risk": None, "cable_airway_pull_margin_n": None}
    return _gate("imaging_stability_proxy", missing, failed, vals, {
        "pose_envelope_deg": "|theta|+|omega|*exposure",
        "blur_fraction": "(|omega|*exposure + atan(v*exposure/distance))/FOV",
        "pull_margin_n": "allowable_tether_tension - measured_tether_drag",
    })


def cavity_assessment(section: dict) -> dict:
    """Clearance and thin-wall nominal hoop-stress proxy, plus measured leak retention."""
    missing = _evidence_missing(section, (
        "cross_section_survey", "wall_thickness_measurement", "seal_measurement",
        "weld_measurement", "leak_test",
    ))
    width = _number(section, "cross_section_width_mm", missing, positive=True)
    height = _number(section, "cross_section_height_mm", missing, positive=True)
    diameter = _number(section, "probe_diameter_mm", missing, positive=True)
    pressure = _number(section, "working_pressure_pa", missing, positive=True)
    thickness = _number(section, "wall_thickness_mm", missing, positive=True)
    clearance_required = _number(section, "required_clearance_mm", missing, positive=True)
    p0 = _number(section, "leak_initial_pressure_pa", missing, positive=True)
    p1 = _number(section, "leak_final_pressure_pa", missing, positive=True)
    retention_min = _number(section, "minimum_retention_ratio", missing, positive=True)
    vals = {}
    failed = False
    if all(x is not None for x in (width, height, diameter, pressure, thickness,
                                    clearance_required, p0, p1, retention_min)):
        clearance = min(width, height) - diameter
        hoop = pressure * (diameter / 1000.0) / (2.0 * thickness / 1000.0)
        retention = p1 / p0
        leak_fail = retention < retention_min
        clearance_fail = clearance < clearance_required
        failed = leak_fail or clearance_fail
        vals = {
            "through_clearance_mm": clearance,
            "clearance_margin_mm": clearance - clearance_required,
            "nominal_hoop_stress_pa": hoop,
            "leak_pressure_retention_ratio": retention,
            "leak_hold_trigger": leak_fail,
            "clearance_fail_trigger": clearance_fail,
        }
    else:
        vals = {"through_clearance_mm": None, "nominal_hoop_stress_pa": None,
                "leak_pressure_retention_ratio": None, "leak_hold_trigger": None}
    return _gate("cavity_adaptation", missing, failed, vals, {
        "through_clearance_mm": "min(cross_section_width,height)-probe_diameter",
        "nominal_hoop_stress_pa": HOOP_STRESS_MODEL,
        "leak_retention": "final_pressure/initial_pressure >= measured minimum_retention_ratio",
    })


def architecture_comparison(section: dict | None = None) -> dict:
    """Assumption-labelled, semi-quantitative comparison; never a measured winner."""
    section = section or {}
    dimensions = section.get("dimensions", {})
    def ratio(numerator, denominator):
        if _finite(numerator) and _finite(denominator) and float(denominator) > 0:
            return float(numerator) / float(denominator)
        return None
    rows = [
        {
            "dimension": "窄缝可达性",
            "vine_hypothesis": "探头/软体包络可小于承载小车整体包络；仅在入口与连续通道净空允许时成立",
            "cart_hypothesis": "受车体宽高、轮组和悬挂包络约束",
            "semi_quant_metric": "probe_diameter_mm / minimum_passage_mm vs cart_width_mm / minimum_passage_mm",
            "vine_ratio": ratio(dimensions.get("probe_diameter_mm"), dimensions.get("minimum_passage_mm")),
            "cart_ratio": ratio(dimensions.get("cart_width_mm"), dimensions.get("minimum_passage_mm")),
        },
        {
            "dimension": "局部避障回退成本",
            "vine_hypothesis": "尖端继续生长而基座可保持；回收长度与缠绕/卡滞风险仍需实测",
            "cart_hypothesis": "局部受阻通常需要车体重新规划或倒车；具体代价取决于路径与轮地接触",
            "semi_quant_metric": "vine_retrieval_length_m vs cart_reverse_distance_m",
            "vine_ratio": ratio(dimensions.get("vine_retrieval_length_m"), dimensions.get("reference_distance_m")),
            "cart_ratio": ratio(dimensions.get("cart_reverse_distance_m"), dimensions.get("reference_distance_m")),
        },
        {
            "dimension": "质量/前伸代价",
            "vine_hypothesis": "末端前伸由连续柔性体承担，基座质量与软体/气路拖曳需分别计入",
            "cart_hypothesis": "质量与刚性车体、驱动和悬挂随前端一起进入通道",
            "semi_quant_metric": "host_mass_kg and front_extension_m; compare normalized to common reference",
            "vine_ratio": ratio(dimensions.get("vine_host_mass_kg"), dimensions.get("reference_mass_kg")),
            "cart_ratio": ratio(dimensions.get("cart_mass_kg"), dimensions.get("reference_mass_kg")),
        },
    ]
    return {
        "criterion": "cart_architecture_comparison",
        "status": "SCREENING",
        "evidence_level": EVIDENCE_LEVEL,
        "evidence_class": "ARCHITECTURE_ASSUMPTION_NOT_BENCH_TESTED",
        "disclaimer": DISCLAIMER,
        "rows": rows,
        "rule": "ratios are emitted only when dimensions are supplied; no ordinal win score or measured superiority is inferred",
    }


def build_working_mechanism_report(config: dict | None) -> dict:
    config = config if isinstance(config, dict) else {}
    criteria = [
        recovery_assessment(config.get("recovery", {})),
        obstacle_assessment(config.get("obstacle", {})),
        imaging_assessment(config.get("imaging", {})),
        cavity_assessment(config.get("cavity", {})),
        architecture_comparison(config.get("comparison", {})),
    ]
    overall = ("FAIL" if any(x["status"] == "FAIL" for x in criteria)
               else "BLOCKED" if any(x["status"] == "BLOCKED" for x in criteria)
               else "SCREENING")
    return {
        "model": "L1 parameterized working-mechanism proxy bundle",
        "evidence_level": EVIDENCE_LEVEL,
        "overall_status": overall,
        "criteria": criteria,
        "spool_ledger_api": {
            "state": "SpoolState",
            "payout": "pay_out",
            "take_up": "take_up",
            "radius": "wound_radius_m",
            "conservation": "wound_length = initial + cumulative_taken_up - cumulative_paid_out",
        },
        "limitations": [
            "all physical gate inputs require explicit evidence.status=MEASURED and evidence.id; numeric values alone remain BLOCKED",
            "obstacle, imaging and cavity equations are L1 proxies and require independent calibration/bench validation",
            "architecture comparison is an assumption-labelled envelope comparison, not same-course experimental superiority",
            "no material-level eversion, shell FEM, wrinkle/contact constitutive model, or L2/L3 evidence",
        ],
    }


def working_mechanism_template() -> dict:
    """Null-first input template. Fill values and attach traceable MEASURED evidence records."""
    return {
        "recovery": {
            "spool_calibration": {
                "core_radius_m": 0.03, "width_m": None, "k_pack": None, "mu": None,
                "capstan_wrap_angle_rad": None, "plastic_yield_pa": None,
                "film_width_m": None, "film_thickness_m": None,
                "spool_inertia_kg_m2": None, "motor_torque_limit_nm": None,
            },
            "spool_state": {"wound_length_m": None, "alpha_rad_s2": None},
            "pressure_pa": None, "pressure_area_m2": None,
            "min_tension_n": None, "max_line_resistance_n": None,
            "motor_torque_constant_nm_per_a": None, "max_motor_current_a": None,
            "cycle_dt_s": None, "requested_payout_m": None,
            "evidence": {k: {"status": "MISSING", "id": None} for k in (
                "reel_geometry", "film_bending", "friction", "motor_characterization", "tension_limits")},
        },
        "obstacle": {
            "probe_diameter_mm": PROBE_DIAMETER_NOMINAL_MM,
            "step_height_mm": None, "wall_gap_mm": None, "pressure_pa": None,
            "tip_area_m2": None, "stiffness_proxy_n_per_m": None,
            "mu_contact": None, "wrinkle_height_mm": None,
            "evidence": {k: {"status": "MISSING", "id": None} for k in (
                "step_and_gap_measurement", "contact_friction", "wrinkle_profile", "pressure_thrust_test")},
        },
        "imaging": {
            "tip_angle_deg": None, "tip_angular_velocity_deg_s": None,
            "feed_speed_m_s": None, "camera_fov_deg": None, "exposure_s": None,
            "working_distance_m": None, "max_blur_fraction": None,
            "measured_tether_drag_n": None, "allowable_tether_tension_n": None,
            "evidence": {k: {"status": "MISSING", "id": None} for k in (
                "camera_calibration", "tip_pose_calibration", "tether_pull_test")},
        },
        "cavity": {
            "probe_diameter_mm": PROBE_DIAMETER_NOMINAL_MM,
            "cross_section_width_mm": None, "cross_section_height_mm": None,
            "working_pressure_pa": None, "wall_thickness_mm": None,
            "required_clearance_mm": None, "leak_initial_pressure_pa": None,
            "leak_final_pressure_pa": None, "minimum_retention_ratio": None,
            "evidence": {k: {"status": "MISSING", "id": None} for k in (
                "cross_section_survey", "wall_thickness_measurement", "seal_measurement",
                "weld_measurement", "leak_test")},
        },
        "comparison": {
            "dimensions": {
                "minimum_passage_mm": None, "cart_width_mm": None,
                "probe_diameter_mm": PROBE_DIAMETER_NOMINAL_MM,
                "vine_retrieval_length_m": None, "cart_reverse_distance_m": None,
                "reference_distance_m": None, "vine_host_mass_kg": None,
                "cart_mass_kg": None, "reference_mass_kg": None,
            }
        },
    }


if __name__ == "__main__":
    import argparse
    import json
    from pathlib import Path
    parser = argparse.ArgumentParser()
    parser.add_argument("--template", action="store_true")
    parser.add_argument("--out", default="r71_working_mechanism_template.json")
    args = parser.parse_args()
    if args.template:
        Path(args.out).write_text(json.dumps(working_mechanism_template(), indent=2, ensure_ascii=False) + "\n",
                                  encoding="utf-8")
        print(args.out)
