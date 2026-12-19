#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Catalog-driven L1 retraction motor, spool and printable-part envelope.

Catalog values are not measurements. Missing pack/friction/yield evidence blocks
the engineering gate even when an assumption-driven numerical trajectory exists.
"""
from __future__ import annotations
from dataclasses import asdict, dataclass, replace
import json, math
from pathlib import Path
from r71_spool_mechanism import SpoolCalibration, SpoolState, wound_radius_m, take_up

CATALOG = {
    "maxon_dcx22l": {
        "manufacturer": "maxon", "model": "DCX22L",
        "kt_nm_a": 9.73e-3, "ke_vs_rad": 9.73e-3,
        "terminal_resistance_ohm": 0.335, "rotor_inertia_kg_m2": 9.06e-7,
        "rated_continuous_torque_nm": 0.0305,
        "classification": "CATALOG_MANUAL",
        "source": "maxon motor catalog, p.114 (DCX22L; values supplied in the Muse catalog-check receipt)",
        "ke_basis": "SI motor-constant reciprocity ke=kt; derived, not a separately quoted measurement",
        "catalog_completeness": "Electrical constants and rotor inertia available; allowable current/thermal duty not supplied here."
    },
    "maxon_4888": {
        "manufacturer": "maxon", "model": "#4888",
        "diameter_mm": 25.0, "length_mm": 71.0,
        "classification": "CATALOG_MANUAL",
        "source": "maxon catalog dimensions supplied in the Muse catalog-check receipt",
        "catalog_completeness": "Envelope only; not mixed with DCX22L electrical constants."
    },
    "maxon_4868": {
        "manufacturer": "maxon", "model": "#4868",
        "stall_torque_nm": 1.77,
        "classification": "CATALOG_MANUAL",
        "source": "maxon catalog stall-torque entry supplied in the Muse catalog-check receipt",
        "catalog_completeness": "Stall-torque entry only; not mixed with DCX22L electrical constants."
    }
}

PARTS_DEFAULTS = {
    "film_width_mm": 76.2,
    "edge_clearance_each_side_mm": 1.0,
    "flange_thickness_mm": 3.0,
    "core_diameter_mm": 85.0,
    "max_outer_diameter_mm": 140.0,
    "guide_pulley_diameter_mm": 20.0,
    "bearing_standard": "625-2Z (5x16x5 mm; standard bearing envelope)",
    "bearing_outer_diameter_mm": 16.0,
    "bearing_width_mm": 5.0,
    "bearing_seat_clearance_mm": 0.2,
    "timing_belt_pitch_mm": 2.0,
    "timing_pulley_teeth": 20,
    "timing_pulley_face_width_mm": 6.0,
    "shaft_bore_mm": None,
    "classification": "ASSUMPTION_OR_CATALOG_PART"
}

def catalog_motor(model="maxon_dcx22l"):
    if model not in CATALOG or model != "maxon_dcx22l":
        raise ValueError("Electrical simulation requires maxon_dcx22l; #4888/#4868 are separate envelope/torque references")
    return dict(CATALOG[model])

def build_part_parameters(overrides=None):
    p = dict(PARTS_DEFAULTS)
    p.update(overrides or {})
    film = float(p["film_width_mm"])
    edge = float(p["edge_clearance_each_side_mm"])
    flange = float(p["flange_thickness_mm"])
    winding_width = film + 2.0 * edge
    overall_width = winding_width + 2.0 * flange
    if p["core_diameter_mm"] <= 0 or p["max_outer_diameter_mm"] < p["core_diameter_mm"]:
        raise ValueError("invalid reel diameter envelope")
    if p["max_outer_diameter_mm"] > 140.0 + 1e-9:
        raise ValueError("reel outer diameter exceeds 140 mm envelope")
    if overall_width > 85.0 + 1e-9:
        raise ValueError("reel overall width exceeds 85 mm target")
    return {
        "units": "mm",
        "reel": {
            "core_diameter": p["core_diameter_mm"],
            "max_outer_diameter": p["max_outer_diameter_mm"],
            "film_width": film, "winding_width": winding_width,
            "flange_thickness_each": flange, "overall_width": overall_width,
            "radial_build_available": (p["max_outer_diameter_mm"]-p["core_diameter_mm"])/2.0,
            "classification": "ASSUMPTION; dimensions are parametric envelope, CAD fit pending"
        },
        "end_flange": {"outer_diameter": p["max_outer_diameter_mm"],
                       "thickness": flange, "quantity": 2,
                       "classification": "ASSUMPTION; printable part"},
        "bearing_seat": {"bearing_standard": p["bearing_standard"],
                         "seat_diameter": p["bearing_outer_diameter_mm"]+p["bearing_seat_clearance_mm"],
                         "seat_depth": p["bearing_width_mm"]+0.2,
                         "shaft_bore": p["shaft_bore_mm"],
                         "classification": "ASSUMPTION; shaft and fit require CAD/print calibration"},
        "guide_pulley": {"diameter": p["guide_pulley_diameter_mm"],
                         "face_width": winding_width,
                         "classification": "ASSUMPTION; printable pulley"},
        "timing_pulley": {"pitch": p["timing_belt_pitch_mm"],
                          "teeth": p["timing_pulley_teeth"],
                          "face_width": p["timing_pulley_face_width_mm"],
                          "pitch_diameter": p["timing_belt_pitch_mm"]*p["timing_pulley_teeth"]/math.pi,
                          "shaft_bore": p["shaft_bore_mm"],
                          "classification": "ASSUMPTION; tooth profile and bore require CAD/fit check"},
        "layout": {
            "concept": "side-mounted / vertical motor, not coaxial-series",
            "length_estimate_mm": [92.0, 97.0],
            "engineering_lower_bound_mm": 92.0,
            "theoretical_lower_bound_mm": 85.0,
            "length_gate": "BLOCKED_PENDING_CAD",
            "basis": "CATALOG_MANUAL motor envelope plus layout assumption; not a verified assembled dimension",
            "coaxial_series": "BLOCKED; expected 115-140 mm lower-bound band from supplied Gemini review",
            "package_target_100mm": "NOT_CLAIMED"
        },
        "blade_context": {"blade_reference": "Gurit 98 m blade", "2SW_middle_cell_clear_width_mm": [539.0, 569.0], "classification": "CATALOG_MANUAL / supplied INP geometry extraction; station CAD confirmation still required"},
        "provenance": {
            "motor_envelope": "CATALOG_MANUAL",
            "film_width_76_2mm": "CATALOG_MANUAL / user-supplied Muse-Gemini review input",
            "clearance_and_print_fits": "ASSUMPTION",
            "actual_assembled_length": "BLOCKED_PENDING_CAD"
        }
    }

def retraction_template():
    return {
        "motor_model": "maxon_dcx22l",
        "current_limit_a": None,
        "kp_v_per_m": 12.0,
        "ki_v_per_m_s": 1.0,
        "kd_v_s_per_m": 0.15,
        "voltage_limit_v": 12.0,
        "target_take_up_m": 0.05,
        "duration_s": 5.0,
        "dt_s": 0.002,
        "pressure_pa": 0.0,
        "pressure_area_m2": None,
        "min_tension_n": None,
        "max_line_resistance_n": None,
        "spool_calibration": {
            "core_radius_m": 0.0425, "width_m": 0.085,
            "k_pack": None, "mu": None, "capstan_wrap_angle_rad": None,
            "plastic_yield_pa": None, "film_width_m": 0.0762,
            "film_thickness_m": None, "spool_inertia_kg_m2": None,
            "motor_torque_limit_nm": None, "viscous_drag_nms": 0.0
        },
        "parameter_provenance": {
            "current_limit_a": "REQUIRED_CATALOG_OR_DRIVER_LIMIT; null blocks",
            "k_pack": "REQUIRED_MEASUREMENT; null blocks",
            "mu": "REQUIRED_MEASUREMENT; null blocks",
            "plastic_yield_pa": "REQUIRED_MEASUREMENT; null blocks",
            "film_thickness_m": "REQUIRED_CATALOG_OR_MEASUREMENT; null blocks",
            "spool_inertia_kg_m2": "ASSUMPTION_OR_MEASUREMENT; must be justified",
            "pressure_area_m2": "REQUIRED_GEOMETRY_MEASUREMENT; null blocks"
        },
        "parts": {}
    }

def _finite(v):
    return v is not None and math.isfinite(float(v))

def simulate_catalog_retraction(cfg):
    """Delegate to the coupled electromechanical reel model; catalog inputs remain screening-only."""
    from r71_retraction_coupled import simulate_coupled_retraction
    return simulate_coupled_retraction(cfg)

def main():
    import argparse
    p=argparse.ArgumentParser()
    p.add_argument("--template",action="store_true")
    p.add_argument("--input")
    p.add_argument("--out",default="r71_retraction_catalog_report.json")
    p.add_argument("--parts-out",default="r71_retraction_parts.json")
    a=p.parse_args()
    if a.template:
        Path(a.out).write_text(json.dumps(retraction_template(),indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
        return
    cfg=json.loads(Path(a.input).read_text(encoding="utf-8"))
    report=simulate_catalog_retraction(cfg)
    parts=build_part_parameters(cfg.get("parts",{}))
    report["parts"]=parts
    Path(a.out).write_text(json.dumps(report,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    Path(a.parts_out).write_text(json.dumps(parts,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    print(json.dumps({"status":report["status"],"recovered_m":report["recovered_m"],
                      "ledger_conservation_residual_m":report.get("ledger_conservation_residual_m"),
                      "blocked_reason":report.get("blocked_reason")},ensure_ascii=False))

if __name__=="__main__":
    main()
