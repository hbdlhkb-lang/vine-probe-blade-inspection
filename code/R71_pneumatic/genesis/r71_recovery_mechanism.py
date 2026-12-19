#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Parametric L1 recovery mechanism parts, provenance gates and paired motor simulations."""
from __future__ import annotations
from copy import deepcopy
from r71_retraction_coupled import simulate_coupled_retraction

PARTS = {
    "motor": {
        "model": "maxon DCX22L",
        "source_type": "CATALOG_MANUAL",
        "doc_ref": "maxon motor catalog p.114; values supplied in Muse R71 catalog-check receipt",
        "parameters": {
            "kt_nm_a": 0.00973, "ke_vs_rad": 0.00973,
            "terminal_resistance_ohm": 0.335, "rotor_inertia_kg_m2": 9.06e-7,
            "rated_continuous_torque_nm": 0.0305
        },
        "ledger": "electrical current, electromagnetic torque, rotor inertia and continuous torque limit",
        "gate": "SCREENING_CATALOG_ONLY",
        "limitations": ["ke is derived from SI reciprocity ke=kt, not an independently measured value",
                        "thermal operating point, winding temperature and actual motor curve are not bench validated"]
    },
    "gearbox": {
        "model": "maxon GPX22HP 111:1",
        "source_type": "CATALOG_MANUAL",
        "doc_ref": "User-provided Muse catalog-check receipt; 111:1, efficiency 65%, continuous output rating about 3.3 Nm",
        "parameters": {"ratio": 111.0, "efficiency": 0.65, "catalog_continuous_output_torque_nm": 3.3,
                       "backlash_rad": None, "load_dependent_efficiency": None},
        "ledger": "ratio-reflected inertia, efficiency-reflected load torque and output torque cap",
        "gate": "SCREENING_CATALOG_ONLY",
        "limitations": ["ratio and efficiency are catalog inputs, not measured",
                        "backlash and load-dependent efficiency are missing",
                        "motor continuous torque can limit output below the gearbox 3.3 Nm rating"]
    },
    "bearing": {
        "model": "SKF 625-2Z",
        "source_type": "CATALOG_MANUAL",
        "doc_ref": "SKF 625-2Z bearing designation/catalog envelope; standard dimensions 5x16x5 mm",
        "parameters": {"bore_mm": 5.0, "outer_diameter_mm": 16.0, "width_mm": 5.0,
                       "seal_type": "2Z metal shields", "dynamic_load_rating_n": None,
                       "static_load_rating_n": None, "limiting_speed_rpm": None},
        "ledger": "bearing-seat envelope; load rating, speed and friction remain unverified",
        "gate": "BLOCKED_PENDING_LOAD_AND_FIT_CHECK",
        "limitations": ["standard envelope only; exact SKF suffix and rating must be checked against purchased part",
                        "shaft fit, housing fit, axial retention and actual bearing loads are not measured"]
    },
    "driver": {
        "model": "TI DRV8871",
        "source_type": "CATALOG_MANUAL",
        "doc_ref": "Texas Instruments DRV8871 datasheet; user-specified driver model",
        "parameters": {"bridge_type": "H-bridge", "continuous_current_limit_a": None,
                       "peak_current_limit_a": None, "thermal_board_limit_a": None,
                       "supply_voltage_range_v": None},
        "ledger": "motor current command, current regulation and thermal dissipation",
        "gate": "BLOCKED_PENDING_DRIVER_LIMITS",
        "limitations": ["IC peak current is not a continuous PCB current rating",
                        "current-sense setting, PCB copper, cooling and thermal derating are not supplied"]
    },
    "mcu": {
        "model": "NodeMCU-32S",
        "source_type": "CATALOG_MANUAL",
        "doc_ref": "NodeMCU-32S / ESP32 development-board specification; exact board revision to be checked",
        "parameters": {"logic_voltage_v": 3.3, "pwm_frequency_hz": None,
                       "encoder_input_assignment": None, "watchdog_and_fault_policy": None},
        "ledger": "PWM command, encoder feedback, current/voltage acquisition and fault interlock",
        "gate": "BLOCKED_PENDING_IO_AND_SAFETY_VALIDATION",
        "limitations": ["board revision and pin mapping are not frozen",
                        "no verified encoder, current-sense, emergency-stop or fault-latch wiring"]
    },
    "reel_core": {
        "model": "custom printable reel core",
        "source_type": "MISSING",
        "doc_ref": "Parametric design proposal only; no released CAD revision or printed-part measurement",
        "parameters": {"outer_diameter_mm": 85.0, "width_mm": 85.0, "shaft_bore_mm": None,
                       "hub_wall_mm": 4.0, "key_or_clamp_interface": "TBD"},
        "ledger": "wound-length-to-radius map and reel inertia; shaft interface is a separate missing fit gate",
        "gate": "BLOCKED_PENDING_CAD_AND_PRINT_MEASUREMENT",
        "limitations": ["non-standard, non-certified 3D-printed part",
                        "material, infill, anisotropy, shaft fit and dimensional tolerance are unmeasured"]
    },
    "end_flanges": {
        "model": "custom printable reel end flanges x2",
        "source_type": "MISSING",
        "doc_ref": "Parametric design proposal only; no released CAD revision or printed-part measurement",
        "parameters": {"outer_diameter_mm": 140.0, "thickness_mm": 3.0,
                       "hub_bore_mm": None, "winding_width_mm": 78.2},
        "ledger": "axial film containment and winding-width envelope; strength and runout not validated",
        "gate": "BLOCKED_PENDING_CAD_AND_PRINT_MEASUREMENT",
        "limitations": ["non-standard, non-certified 3D-printed parts",
                        "flange bending, hub attachment, runout and edge rubbing require measurement"]
    },
    "bearing_carrier": {
        "model": "custom printable 625-2Z bearing carrier",
        "source_type": "MISSING",
        "doc_ref": "Parametric housing proposal only; bearing-seat fit and printed tolerance not measured",
        "parameters": {"bearing_seat_diameter_mm": 16.2, "bearing_seat_depth_mm": 5.2,
                       "carrier_outer_diameter_mm": 28.0, "carrier_thickness_mm": 8.0,
                       "shaft_clearance_bore_mm": 5.2},
        "ledger": "bearing outer-ring support and axial location; fit/interference and load path unvalidated",
        "gate": "BLOCKED_PENDING_BEARING_FIT_AND_LOAD_TEST",
        "limitations": ["non-standard, non-certified 3D-printed part",
                        "seat clearance, creep, bearing retention and print shrinkage require measurement"]
    },
    "guide_pulley": {
        "model": "custom printable guide pulley",
        "source_type": "MISSING",
        "doc_ref": "Parametric design proposal only; no released CAD revision or measured groove profile",
        "parameters": {"outer_diameter_mm": 20.0, "face_width_mm": 80.2,
                       "groove_radius_mm": None, "shaft_bore_mm": None},
        "ledger": "film path direction, bend radius and bearing reaction; groove contact is uncalibrated",
        "gate": "BLOCKED_PENDING_GROOVE_AND_BEARING_FIT",
        "limitations": ["non-standard, non-certified 3D-printed part",
                        "groove profile, wrap angle, shaft and bearing seats are not measured"]
    },
    "pressure_roller": {
        "model": "custom printable pressure roller",
        "source_type": "MISSING",
        "doc_ref": "Parametric design proposal only; spring/preload and roller coating not specified",
        "parameters": {"outer_diameter_mm": 20.0, "face_width_mm": 80.2,
                       "shaft_bore_mm": None, "preload_n": None, "surface_material": None},
        "ledger": "nip force, traction and film compression; no preload is assumed by the dynamic model",
        "gate": "BLOCKED_PENDING_PRELOAD_AND_SLIP_TEST",
        "limitations": ["non-standard, non-certified 3D-printed part",
                        "roller preload, friction, compression damage and slip require bench measurements"]
    },
    "anti_jam": {
        "model": "custom printable anti-loose / anti-jam guide",
        "source_type": "MISSING",
        "doc_ref": "Parametric design proposal only; clearance and retention geometry await CAD review",
        "parameters": {"guide_clearance_mm": 1.0, "retainer_gap_mm": 0.5,
                       "edge_radius_mm": 1.0, "adjustment_range_mm": None},
        "ledger": "film-edge clearance and escape-path prevention; no jam probability model is claimed",
        "gate": "BLOCKED_PENDING_CLEARANCE_AND_CYCLE_TEST",
        "limitations": ["non-standard, non-certified 3D-printed part",
                        "film edge damage, debris tolerance, misalignment and long-cycle jam behavior are untested"]
    },
    "controller": {
        "model": "PI position controller candidate for 111:1 gearbox",
        "source_type": "MISSING",
        "doc_ref": "Simulation tuning candidate only; no hardware tuning or encoder feedback test",
        "parameters": {"kp_v_per_m": 0.1, "ki_v_per_m_s": 50.0, "kd_v_s_per_m": 0.0,
                       "motor_substeps_per_step": 100},
        "ledger": "position error -> voltage command; motor substeps resolve high-ratio electromechanical acceleration",
        "gate": "BLOCKED_PENDING_HARDWARE_TUNING_AND_ENCODER_VALIDATION",
        "limitations": ["controller gains are numerical candidates, not measured/tuned on hardware",
                        "motor_substeps_per_step is a numerical integration setting, not a physical component parameter",
                        "no encoder quantization, PWM deadtime, current-sense filtering or fault response model"]
    },
    "timing_drive": {
        "model": "custom parametric synchronous pulley/belt prototype; MISUMI CAD alternative unavailable",
        "source_type": "MISSING",
        "doc_ref": "MISUMI downloadable CAD requires account access per user; custom replacement is a prototype envelope, not a verified standard profile",
        "parameters": {"pitch_mm": 2.0, "pulley_teeth": 20, "face_width_mm": 6.0,
                       "belt_width_mm": 6.0, "center_distance_mm": None,
                       "custom_tooth_height_mm": 0.7, "custom_tooth_root_width_mm": 1.3,
                       "custom_tooth_tip_width_mm": 0.8,
                       "tooth_profile": "CUSTOM_TRAPEZOIDAL_PROTOTYPE_NOT_STANDARD",
                       "belt_material": None},
        "ledger": "transmission ratio and belt tension; no tooth geometry or slip capacity is credited",
        "gate": "BLOCKED_PENDING_TOOTH_PROFILE_AND_BELT_SELECTION",
        "limitations": ["custom trapezoidal tooth dimensions are unvalidated prototype assumptions, not a standard profile",
                        "prototype is not declared compatible with a commercial belt",
                        "belt tension, wrap, tooth shear and pulley runout are not modeled"]
    }
}

def _part_gate(part):
    if part["source_type"] == "MISSING":
        return "BLOCKED"
    if any(v is None for v in part["parameters"].values()):
        return "BLOCKED"
    return "SCREENING"

def build_complete_mechanism_report():
    components = {}
    for key, part in PARTS.items():
        item = deepcopy(part)
        item["status"] = _part_gate(item)
        item["parameter_ledger"] = {
            "parameter_count": len(item["parameters"]),
            "known_count": sum(v is not None for v in item["parameters"].values()),
            "missing_parameters": [k for k,v in item["parameters"].items() if v is None],
            "source_type": item["source_type"],
            "doc_ref": item["doc_ref"]
        }
        components[key] = item
    blocked = [k for k,v in components.items() if v["status"] == "BLOCKED"]
    return {
        "status": "BLOCKED" if blocked else "SCREENING",
        "evidence_level": "L1-CATALOG",
        "components": components,
        "blocked_components": blocked,
        "limitations": [
            "Catalog values and design-envelope assumptions are not bench measurements.",
            "Custom printed components are non-standard and non-certified; print tolerances and material properties are unmeasured.",
            "MISUMI CAD was not available; no commercial timing-pulley geometry has been fabricated or claimed.",
            "No CAD interference, shaft fit, belt tension, bearing load, thermal, jam-cycle or recovery bench test is represented.",
            "No PASS, L2 shell FEM or L3 bench acceptance is available from this report."
        ]
    }

def simulate_recovery_pair(base_cfg):
    """Run direct-drive R11 baseline and GPX22HP 111:1 with identical base inputs."""
    direct_cfg = deepcopy(base_cfg)
    direct_cfg.pop("gearbox_model", None)
    gearbox_cfg = deepcopy(base_cfg)
    gearbox_cfg["gearbox_model"] = "maxon_gpx22hp_111_1"
    # Explicitly unvalidated PI tuning candidate for the high-ratio drive; same PI law and coupled plant equations.
    gearbox_cfg.update(PARTS["controller"]["parameters"])
    direct = simulate_coupled_retraction(direct_cfg)
    geared = simulate_coupled_retraction(gearbox_cfg)
    parts = build_complete_mechanism_report()
    complete = bool(geared.get("recovery_complete"))
    blocked = bool(parts["blocked_components"]) or direct["status"] == "BLOCKED" or geared["status"] == "BLOCKED"
    return {
        "status": "BLOCKED" if blocked else "SCREENING",
        "evidence_level": "L1-CATALOG",
        "scenarios": {"direct_drive_r11": direct, "gpx22hp_111_1": geared},
        "gearbox_recovery_complete": complete,
        "components": parts["components"],
        "component_gate": parts["status"],
        "blocked_components": parts["blocked_components"],
        "limitations": parts["limitations"] + [
            "The paired simulation uses the same coupled plant equations and base current, voltage, reel and contact-resistance inputs; the gearbox scenario uses a separately disclosed, unvalidated PI tuning candidate and 100 internal motor substeps.",
            "The 0.249 N line resistance used for R11 replay is MODEL_DERIVED_FROM_PRIOR_RUN, not MEASURED; it cannot clear the evidence gate.",
            "Gearbox backlash and load-dependent efficiency are omitted because no measured values were supplied.",
            "The motor/driver continuous-current limit is not validated as an assembled thermal system.",
            "A numerically completed take-up trajectory is not a physical acceptance or a PASS verdict."
        ]
    }
