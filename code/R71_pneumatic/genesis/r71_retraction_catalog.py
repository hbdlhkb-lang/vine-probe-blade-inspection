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
    """PI-controlled DC motor + shared variable-radius take_up ledger.

    The motor electrical state solves I=(V-ke*w)/R, tau=kt*I, alpha from
    take_up's torque balance, and line speed v=r*w. No prescribed speed.
    Assumption-driven runs remain BLOCKED at the evidence gate.
    """
    motor = catalog_motor(cfg.get("motor_model", "maxon_dcx22l"))
    cal_cfg = dict(cfg.get("spool_calibration", {}))
    cal = SpoolCalibration(**{k:v for k,v in cal_cfg.items()
                              if k in SpoolCalibration.__dataclass_fields__})
    required = ["current_limit_a", "target_take_up_m", "duration_s", "dt_s",
                "pressure_pa", "pressure_area_m2", "min_tension_n", "max_line_resistance_n"]
    missing = [k for k in required if not _finite(cfg.get(k))]
    missing += ["spool_calibration."+k for k in cal.missing()]
    if missing:
        return {"status":"BLOCKED","evidence_level":"L1",
                "missing_inputs":sorted(set(missing)), "recovered_m":0.0,
                "motor_catalog":motor, "telemetry":[]}
    dt=float(cfg["dt_s"]); duration=float(cfg["duration_s"])
    if dt<=0 or duration<=0 or cfg["current_limit_a"]<=0 or cfg["target_take_up_m"]<0:
        raise ValueError("invalid retraction simulation controls")
    if cal.spool_inertia_kg_m2 is None:
        raise ValueError("spool inertia is required for torque dynamics")
    initial=SpoolState(wound_length_m=float(cfg.get("initial_wound_length_m",0.0)))
    target_wound=initial.wound_length_m+float(cfg["target_take_up_m"])
    integral=0.0; rows=[]; blocked_reason=None
    for k in range(int(duration/dt)):
        r=wound_radius_m(initial,cal)
        if r is None:
            blocked_reason="variable-radius geometry unavailable"
            break
        error=target_wound-initial.wound_length_m
        integral=max(-2.0,min(2.0,integral+error*dt))
        omega=initial.omega_rad_s
        v=r*omega
        voltage=max(0.0,min(float(cfg.get("voltage_limit_v",12.0)),
            float(cfg.get("kp_v_per_m",12.0))*error+
            float(cfg.get("ki_v_per_m_s",1.0))*integral-
            float(cfg.get("kd_v_s_per_m",0.15))*v))
        current=max(-float(cfg["current_limit_a"]),min(float(cfg["current_limit_a"]),
            (voltage-motor["ke_vs_rad"]*omega)/motor["terminal_resistance_ohm"]))
        torque=motor["kt_nm_a"]*current
        dynamic_cal=replace(cal,motor_torque_limit_nm=max(0.0,torque))
        new_state, tel=take_up(initial,dt,float(cfg["pressure_pa"]),
                               float(cfg["pressure_area_m2"]),dynamic_cal)
        if tel.get("status")=="BLOCKED":
            blocked_reason=tel.get("block_reason","take_up blocked")
            break
        line_tension=tel.get("T_line_N")
        if line_tension is None or line_tension<float(cfg["min_tension_n"]):
            blocked_reason="anti-slack threshold"
            break
        if line_tension>float(cfg["max_line_resistance_n"]):
            blocked_reason="jam resistance threshold"
            break
        rows.append({
            "time_s":(k+1)*dt,"voltage_v":voltage,"current_a":current,
            "motor_torque_nm":torque,"omega_rad_s":new_state.omega_rad_s,
            "radius_m":tel.get("radius_after_m",r),
            "line_speed_m_s":r*new_state.omega_rad_s,
            "taken_up_step_m":tel.get("taken_up_m",0.0),
            "wound_length_m":new_state.wound_length_m,
            "line_tension_n":line_tension,"tau_load_nm":tel.get("tau_load_Nm"),
            "tau_margin_nm":torque-tel.get("tau_load_Nm",0.0)
        })
        initial=new_state
        if initial.wound_length_m>=target_wound-1e-9:
            break
    recovered=initial.wound_length_m-float(cfg.get("initial_wound_length_m",0.0))
    ledger_residual=initial.wound_length_m-(float(cfg.get("initial_wound_length_m",0.0))+
        initial.total_taken_up_m-initial.total_paid_out_m)
    prov=cfg.get("parameter_provenance",{})
    assumed=[k for k,v in prov.items() if str(v).startswith("ASSUMPTION")]
    # Catalog values alone never satisfy the required physical measurement gate.
    missing_evidence=[k for k,v in prov.items()
                      if str(v).startswith("REQUIRED") and
                      (cfg.get(k) is None and cal_cfg.get(k) is None)]
    status="BLOCKED" if assumed or missing_evidence or blocked_reason else "SCREENING"
    return {
        "status":status,"evidence_level":"L1","motor_model":motor["model"],
        "motor_catalog":motor,"recovered_m":recovered,
        "target_take_up_m":float(cfg["target_take_up_m"]),
        "recovery_complete":recovered>=float(cfg["target_take_up_m"])-1e-8,
        "telemetry_rows":len(rows),"telemetry":rows,
        "ledger_conservation_residual_m":ledger_residual,
        "blocked_reason":blocked_reason,"assumption_parameters":assumed,
        "missing_evidence":missing_evidence,
        "speed_model":"v=r(L)*omega; omega integrated from electrical current and torque balance",
        "motor_equations":{
            "current_a":"clip((V-ke*omega)/R, +/- current_limit)",
            "torque_nm":"kt*current",
            "angular_acceleration":"(motor_torque - r*T_line - viscous_drag*omega)/J",
            "line_speed":"r(L)*omega",
            "position_controller":"PI position loop with velocity damping and voltage/current saturation"
        },
        "classification":"catalog-driven L1 simulation; not a physical motor or pressurized recovery test"
    }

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
