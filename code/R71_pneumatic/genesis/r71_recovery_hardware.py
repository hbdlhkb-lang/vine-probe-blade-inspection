#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Parametric R71 recovery hardware manifest and fail-closed evidence ledger.

Catalog references are user-supplied Muse catalog-check records. Custom printable
parts are geometry envelopes only: no strength, fit, fatigue, or safety certification.
"""
from __future__ import annotations
from copy import deepcopy
import math

ALLOWED_SOURCE_TYPES = {
    "CATALOG_MANUAL", "MEASURED", "MODEL_DERIVED_FROM_PRIOR_RUN", "MISSING"
}

CATALOG_COMPONENTS = {
    "motor": {
        "model": "maxon DCX22L",
        "source_type": "CATALOG_MANUAL",
        "doc_ref": "maxon motor catalog p.114; values in user-provided Muse catalog-check receipt",
        "params": {
            "kt_nm_a": {"value": 0.00973, "unit": "Nm/A", "source_type": "CATALOG_MANUAL"},
            "ke_vs_rad": {"value": 0.00973, "unit": "V/(rad/s)", "source_type": "MODEL_DERIVED_FROM_PRIOR_RUN",
                "doc_ref": "SI reciprocity ke=kt; not separately quoted as a measurement"},
            "terminal_resistance_ohm": {"value": 0.335, "unit": "ohm", "source_type": "CATALOG_MANUAL"},
            "rotor_inertia_kg_m2": {"value": 9.06e-7, "unit": "kg*m^2", "source_type": "CATALOG_MANUAL"},
            "continuous_torque_nm": {"value": 0.0305, "unit": "Nm", "source_type": "CATALOG_MANUAL"},
            "continuous_current_a": {"value": 0.0305 / 0.00973, "unit": "A",
                "source_type": "MODEL_DERIVED_FROM_PRIOR_RUN",
                "doc_ref": "Derived as continuous torque / kt; thermal operating point still requires verification"}
        },
        "ledger": {"drive_path": "DRV8871 -> DCX22L shaft -> GPX22HP input (if fitted)",
            "required_checks": ["motor temperature/current duty", "shaft coupling alignment", "measured torque-speed curve"]},
        "limitations": ["motor winding thermal duty and actual installed current limit are not measured"]
    },
    "gearbox": {
        "model": "maxon GPX22HP 111:1",
        "source_type": "CATALOG_MANUAL",
        "doc_ref": "User-provided Muse catalog-check receipt: 111:1, efficiency 65%, continuous output torque about 3.3 Nm",
        "params": {
            "ratio": {"value": 111.0, "unit": "1", "source_type": "CATALOG_MANUAL"},
            "efficiency": {"value": 0.65, "unit": "1", "source_type": "CATALOG_MANUAL"},
            "continuous_output_torque_nm": {"value": 3.3, "unit": "Nm", "source_type": "CATALOG_MANUAL"},
            "backlash_rad": {"value": None, "unit": "rad", "source_type": "MISSING",
                "doc_ref": "No gearbox backlash measurement supplied"},
            "input_inertia_kg_m2": {"value": None, "unit": "kg*m^2", "source_type": "MISSING",
                "doc_ref": "Gearbox input inertia not supplied; omitted from current J_eq"}
        },
        "ledger": {"drive_path": "DCX22L -> GPX22HP 111:1 -> reel drive pulley",
            "required_checks": ["backlash", "load-dependent efficiency", "input inertia", "continuous thermal duty"]},
        "limitations": ["catalog efficiency treated as constant", "gearbox inertia and backlash are missing"]
    },
    "bearing": {
        "model": "SKF 625-2Z",
        "source_type": "CATALOG_MANUAL",
        "doc_ref": "SKF official 625-2Z product page: https://www.skf.com/uk/products/rolling-bearings/ball-bearings/deep-groove-ball-bearings/productid-625-2Z",
        "params": {
            "bore_mm": {"value": 5.0, "unit": "mm", "source_type": "CATALOG_MANUAL"},
            "outer_diameter_mm": {"value": 16.0, "unit": "mm", "source_type": "CATALOG_MANUAL"},
            "width_mm": {"value": 5.0, "unit": "mm", "source_type": "CATALOG_MANUAL"},
            "dynamic_load_rating_n": {"value": 1140.0, "unit": "N", "source_type": "CATALOG_MANUAL",
                "doc_ref": "SKF official 625-2Z product page; basic dynamic load rating 1.14 kN"},
            "static_load_rating_n": {"value": 380.0, "unit": "N", "source_type": "CATALOG_MANUAL",
                "doc_ref": "SKF official 625-2Z product page; basic static load rating 0.38 kN"},
            "friction_torque_nm": {"value": None, "unit": "Nm", "source_type": "MISSING",
                "doc_ref": "Bearing drag not measured"}
        },
        "ledger": {"quantity": 2, "support": "reel shaft; bearing drag feeds motor load after measurement"},
        "limitations": ["standard envelope only; seat fit, axial retention, load rating and drag require verification"]
    },
    "driver": {
        "model": "TI DRV8871",
        "source_type": "CATALOG_MANUAL",
        "doc_ref": "Texas Instruments official DRV8871 product page and datasheet: https://www.ti.com/product/DRV8871",
        "params": {
            "device": {"value": "DRV8871", "unit": "part", "source_type": "CATALOG_MANUAL"},
            "peak_output_current_a": {"value": 3.6, "unit": "A", "source_type": "CATALOG_MANUAL",
                "doc_ref": "TI DRV8871 datasheet; peak current drive, not continuous breakout-board current"},
            "supply_voltage_range_v": {"value": [6.5, 45.0], "unit": "V", "source_type": "CATALOG_MANUAL",
                "doc_ref": "TI DRV8871 datasheet recommended operating range"},
            "continuous_board_current_a": {"value": None, "unit": "A", "source_type": "MISSING",
                "doc_ref": "Board copper, thermal resistance and cooling are unknown"},
            "current_sense_calibration": {"value": None, "unit": "A/count", "source_type": "MISSING",
                "doc_ref": "Installed current-sense calibration not supplied"}
        },
        "ledger": {"function": "H-bridge motor drive; peak silicon rating is not a continuous board rating"},
        "limitations": ["do not use 3.6 A peak as a continuous current limit"]
    },
    "controller": {
        "model": "NodeMCU-32S",
        "source_type": "CATALOG_MANUAL",
        "doc_ref": "Waveshare NodeMCU-32S product page: https://www.waveshare.com/nodemcu-32s.htm; board-variant specifications",
        "params": {
            "model": {"value": "NodeMCU-32S", "unit": "part", "source_type": "CATALOG_MANUAL"},
            "logic_voltage_v": {"value": 3.3, "unit": "V", "source_type": "CATALOG_MANUAL"},
            "power_input_v": {"value": 5.0, "unit": "V", "source_type": "CATALOG_MANUAL"},
            "board_dimensions_mm": {"value": [51.4, 25.4], "unit": "mm", "source_type": "CATALOG_MANUAL"},
            "flash_mbit": {"value": 32, "unit": "Mbit", "source_type": "CATALOG_MANUAL"},
            "pin_map": {"value": None, "unit": "mapping", "source_type": "MISSING",
                "doc_ref": "Actual board revision and pin assignment not supplied"},
            "watchdog_and_fault_policy": {"value": None, "unit": "specification", "source_type": "MISSING",
                "doc_ref": "Firmware safety and fault-latch implementation not validated"}
        },
        "ledger": {"function": "PI position loop, fault latch and telemetry; GPIO is not a motor power stage"},
        "limitations": ["board revision, pin map, power integrity and firmware fault handling are unverified"]
    }
}

DEFAULT_CUSTOM_PARTS = {
    "reel_core": {
        "params": {"core_diameter_mm": 85.0, "winding_width_mm": 78.2,
                   "bore_mm": 5.0, "hub_length_mm": 12.0},
        "design_basis": "Parametric prototype dimensions; 85 mm core follows current R11 calibration input, not a measured production part."
    },
    "end_flange": {
        "params": {"outer_diameter_mm": 140.0, "thickness_mm": 3.0,
                   "quantity": 2, "bore_mm": 5.0, "hub_register_diameter_mm": 85.0},
        "design_basis": "Printable non-standard flange envelope; strength and retention are not certified."
    },
    "bearing_carrier": {
        "params": {"block_length_mm": 24.0, "block_width_mm": 24.0,
                   "block_height_mm": 8.0, "bearing_pocket_diameter_mm": 16.2,
                   "bearing_pocket_depth_mm": 5.2, "mount_hole_diameter_mm": 3.2},
        "design_basis": "Self-made 625-2Z bearing carrier; 0.2 mm pocket clearance and mounting geometry are prototype assumptions."
    },
    "guide_pulley": {
        "params": {"outer_diameter_mm": 20.0, "face_width_mm": 78.2,
                   "bore_mm": 5.0, "edge_radius_mm": 1.0},
        "design_basis": "Self-made parametric guide roller; bearing/shaft fit and groove profile require calibration."
    },
    "pinch_roller": {
        "params": {"outer_diameter_mm": 20.0, "face_width_mm": 78.2,
                   "bore_mm": 5.0, "preload_n": None, "gap_mm": None},
        "design_basis": "Self-made adjustable pressure roller; preload and gap are intentionally missing until measured."
    },
    "pinch_roller_bracket": {
        "params": {"side_plate_thickness_mm": 3.0, "side_plate_height_mm": 30.0,
                   "slot_length_mm": 8.0, "slot_width_mm": 5.2, "quantity": 2},
        "design_basis": "Self-made adjustable two-plate bracket; slots and plate dimensions are prototype assumptions."
    },
    "anti_jam_guide": {
        "params": {"body_length_mm": 24.0, "body_width_mm": 12.0,
                   "body_thickness_mm": 3.0, "edge_clearance_mm": None,
                   "spring_rate_n_mm": None, "preload_n": None},
        "design_basis": "Self-made anti-snag/anti-loosening guide; clearances and spring properties require test."
    },
    "anti_jam_finger": {
        "params": {"finger_length_mm": 24.0, "finger_width_mm": 8.0,
                   "finger_thickness_mm": 2.0, "pivot_bore_mm": 3.0,
                   "spring_rate_n_mm": None, "preload_n": None, "running_clearance_mm": None},
        "design_basis": "Self-made pivoting slack-retention finger; spring and running clearance remain unmeasured."
    },
    "timing_pulley_drive": {
        "params": {"pitch_mm": 2.0, "tooth_count": 20, "face_width_mm": 6.0,
                   "bore_mm": 5.0, "tooth_profile": "schematic parametric substitute"},
        "design_basis": "Misumi CAD download was not available in the supplied record; this is not a Misumi part or certified GT2 profile."
    },
    "timing_pulley_reel": {
        "params": {"pitch_mm": 2.0, "tooth_count": 20, "face_width_mm": 6.0,
                   "bore_mm": 5.0, "tooth_profile": "schematic parametric substitute"},
        "design_basis": "Self-made parametric substitute; tooth profile and ratio are design assumptions pending belt selection."
    },
    "timing_belt": {
        "params": {"pitch_mm": 2.0, "width_mm": 6.0,
                   "center_distance_mm": 55.0, "pitch_length_mm": None,
                   "tooth_count": None, "installation_tension_n": None,
                   "tensile_rating_n": None},
        "design_basis": "Belt length and tensile rating cannot be selected without center distance and load data."
    }
}

def _param(value, unit, source_type="MISSING", doc_ref=None):
    return {"value": value, "unit": unit, "source_type": source_type, "doc_ref": doc_ref}

def build_recovery_hardware_manifest(overrides=None):
    """Return per-component parametric parts, provenance, force path and fail-closed gate."""
    overrides = overrides or {}
    catalog = deepcopy(CATALOG_COMPONENTS)
    custom = deepcopy(DEFAULT_CUSTOM_PARTS)
    for name, values in overrides.get("custom_parts", {}).items():
        if name not in custom:
            raise ValueError("unknown custom part: " + name)
        if set(values) - set(custom[name]["params"]):
            raise ValueError("unknown parameter in custom part: " + name)
        custom[name]["params"].update(values)
    components = {}
    missing = []
    for name, item in catalog.items():
        item_missing = []
        for key, param in item["params"].items():
            if param["source_type"] == "MISSING" or param["value"] is None:
                item_missing.append(key)
            if param["source_type"] not in ALLOWED_SOURCE_TYPES:
                raise ValueError("invalid source_type for %s.%s" % (name, key))
        components[name] = {**item, "gate_status": "BLOCKED" if item_missing else "SCREENING",
                            "missing_parameters": item_missing}
        missing.extend(name + "." + key for key in item_missing)
    custom_ledgers = {
        "reel_core": {"function": "wound film storage; torque enters through shaft/hub",
            "accounting": "wound_length -> variable radius r(L) -> spool torque r*T; ledger conservation is shared with SpoolState"},
        "end_flange": {"function": "axial containment of wound film pack",
            "accounting": "flange bending/retention loads are not calculated until material and fastener data exist"},
        "bearing_carrier": {"function": "locates the two SKF 625-2Z outer races",
            "accounting": "bearing seat fit and housing reaction require CAD and fit measurement"},
        "guide_pulley": {"function": "redirects tether path into reel",
            "accounting": "bearing reaction and wrap friction feed line tension; groove and drag are unmeasured"},
        "pinch_roller": {"function": "maintains tether contact and prevents slack",
            "accounting": "normal preload and traction force are missing; no traction credit is taken in motor model"},
        "pinch_roller_bracket": {"function": "supports pinch roller and provides adjustment travel",
            "accounting": "slot reaction, fastener preload and bracket stiffness are unmeasured"},
        "anti_jam_guide": {"function": "restrains slack loop and prevents edge snag",
            "accounting": "spring preload, contact friction and jam threshold are missing; no jam-clearance pass is claimed"},
        "anti_jam_finger": {"function": "pivoting retention finger restrains loose tether loops",
            "accounting": "spring moment, pivot friction and release threshold are missing"},
        "timing_pulley_drive": {"function": "transfers gearbox output torque to belt",
            "accounting": "belt tangential force = shaft torque / pitch radius; tooth profile and bore fit are schematic"},
        "timing_pulley_reel": {"function": "transfers belt torque to reel shaft",
            "accounting": "belt tangential force and shaft reaction require measured belt tension and alignment"},
        "timing_belt": {"function": "synchronous torque transfer between drive and reel pulleys",
            "accounting": "tight-side/slack-side tension difference equals transmitted torque / pitch radius; belt length and rating missing"}
    }
    custom_limitations = {
        "reel_core": ["core wall stress, hub torque capacity and winding pack pressure are not validated"],
        "end_flange": ["flange retention, bending strength and fastener pull-out are not validated"],
        "bearing_carrier": ["625-2Z pocket fit, retention and printed housing stiffness are untested"],
        "guide_pulley": ["groove profile, bearing drag, shaft retention and tether wear are untested"],
        "pinch_roller": ["roller preload, friction coefficient, compression set and slip threshold are unmeasured"],
        "pinch_roller_bracket": ["slot adjustment, fastener retention and bracket stiffness are untested"],
        "anti_jam_guide": ["spring rate, preload, clearance and jam-release behavior are unmeasured"],
        "anti_jam_finger": ["pivot friction, spring rate, preload, clearance and release behavior are unmeasured"],
        "timing_pulley_drive": ["tooth form, pitch accuracy, hub retention and torque rating are unverified"],
        "timing_pulley_reel": ["tooth form, pitch accuracy, hub retention and torque rating are unverified"],
        "timing_belt": ["belt length, tooth compatibility, tensile rating and installation tension are missing"]
    }
    for name, item in custom.items():
        params = {}
        item_missing = []
        for key, value in item["params"].items():
            unit = "mm" if key.endswith("_mm") else ("N" if key.endswith("_n") else "parameter")
            params[key] = _param(value, unit, "MISSING",
                "Custom prototype parameter; design assumption only, not measured")
            if value is None:
                item_missing.append(key)
        components[name] = {
            "model": "self-made parametric 3D-printable prototype",
            "source_type": "MISSING",
            "doc_ref": "Generated R71 parametric CAD envelope; not a standard/catalog part",
            "params": params,
            "design_basis": item["design_basis"],
            "ledger": custom_ledgers[name],
            "gate_status": "BLOCKED",
            "missing_parameters": item_missing or ["physical_validation"],
            "limitations": ["non-standard, non-certified printed part",
                "printer tolerance and material properties not measured"] + custom_limitations[name]
        }
        missing.extend(name + "." + key for key in (item_missing or ["physical_validation"]))
    return {
        "status": "BLOCKED" if missing else "SCREENING",
        "evidence_level": "L1-CATALOG",
        "components": components,
        "missing_evidence": sorted(set(missing)),
        "force_path": [
            "NodeMCU-32S control -> DRV8871 H-bridge -> maxon DCX22L",
            "DCX22L -> GPX22HP 111:1 -> drive timing pulley and belt -> reel shaft",
            "reel shaft -> two SKF 625-2Z supports -> reel core and end flanges",
            "reel -> pinch roller -> guide pulley -> blade inspection tether",
            "anti-jam guide restrains slack and edge snag; spring preload/clearance remain unmeasured"
        ],
        "global_limitations": [
            "catalog values and user-provided Muse receipt are not physical measurements",
            "custom printed parts are not certified; print tolerances, material, fatigue and retention are untested",
            "625-2Z load rating and drag, gearbox backlash/inertia/efficiency under load, belt length/tension and roller preload are missing",
            "DRV8871 3.6 A is a peak device rating, not a continuous breakout-board rating",
            "NodeMCU pin map, current sensing, watchdog, emergency stop and fault-latch behavior are not validated",
            "no CAD interference/assembly validation, no physical recovery bench test, no L2/L3 evidence"
        ]
    }
