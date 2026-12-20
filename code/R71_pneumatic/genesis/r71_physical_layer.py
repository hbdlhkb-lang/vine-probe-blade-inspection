#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R71 physical-layer L1 chain: pressure-driven growth, material ledger and fail-closed recovery.

This module consumes the frozen R71 parameter file and catalog metadata only.
It deliberately creates no CAD geometry and does not import or modify xacro/URDF.
The TPU is an external_L1_proxy only; its proxy density is inherited from the frozen
effective-film model and is NOT asserted to be a TPU material property.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

FROZEN_PATH = Path(__file__).with_name("r71_params_v0_3.json")
FROZEN_BLOB_SHA1 = "d3459cfa9a649675849704ffa32e688bb6f2bdf5"
ALLOWED_SOURCE_TYPES = {
    "CATALOG_MANUAL", "MEASURED", "MODEL_DERIVED_FROM_PRIOR_RUN", "MISSING"
}

# Catalog BOM metadata only. No geometry, CAD solids, meshes or assembly transforms.
BOM = {
    "motor": {
        "model": "DFRobot FIT0492-A",
        "source_type": "CATALOG_MANUAL",
        "source": "Muse国产化BOM用户定版；公开交叉核对见DFRobot数据表与DigiKey/Farnell条目",
        "params": {
            "rated_output_torque_nm": 0.883,
            "stall_output_torque_nm": 2.55,
            "rated_output_speed_rpm": 45.0,
            "no_load_output_speed_rpm": 50.0,
            "rated_voltage_v": 12.0,
            "diameter_mm": 37.0,
            "mass_kg": 0.210,
            "shaft_diameter_mm": 6.0,
            "gear_ratio_internal": 100.0,
        },
        "source_conflicts": [
            "User BOM stall torque 2.55 N*m conflicts with DFRobot datasheet wording '50 kg.cm' (~4.90 N*m); distributor listings confirm 0.883 N*m rated torque but do not establish 2.55 N*m stall torque. Keep both claims visible; do not silently reconcile."
        ],
        "dynamic_effects": ["torque_speed_envelope", "available_output_speed", "motor_mass_proxy"],
        "missing_for_dynamics": ["output_side_rotor_geartrain_inertia_kg_m2", "validated_torque_speed_curve"],
    },
    "bearing": {
        "model": "HRB 625-2Z",
        "source_type": "CATALOG_MANUAL",
        "source": "Muse国产化BOM用户定版；625 series nominal envelope",
        "params": {"bore_mm": 5.0, "outer_diameter_mm": 16.0, "width_mm": 5.0},
        "dynamic_effects": ["bearing_drag_if_measured"],
        "missing_for_dynamics": ["installed_drag_torque_nm", "fit_and_preload"],
    },
    "driver": {
        "model": "AT8236 Lite dual-channel driver",
        "source_type": "CATALOG_MANUAL",
        "source": "Muse国产化BOM用户定版",
        "params": {"vm_min_v": 5.0, "vm_max_v": 17.0},
        "dynamic_effects": ["voltage_and_current_limit"],
        "missing_for_dynamics": ["continuous_current_per_channel_a", "thermal_derating", "current_limit_behavior"],
    },
    "controller": {
        "model": "ESP32-S3-Zero-M",
        "source_type": "CATALOG_MANUAL",
        "source": "Muse国产化BOM用户定版; Waveshare board identity",
        "params": {"logic_voltage_v": 3.3, "flash_mb": 4, "psram_mb": 2},
        "dynamic_effects": [],
        "missing_for_dynamics": ["firmware_timing_and_fault_validation"],
    },
    "timing_pulley": {
        "model": "2GT 20T, 6 mm bore",
        "source_type": "CATALOG_MANUAL",
        "source": "Muse国产化BOM用户定版",
        "params": {"pitch_mm": 2.0, "tooth_count": 20, "bore_mm": 6.0, "paired_ratio": 1.0},
        "dynamic_effects": ["ratio_if_tooth_counts_differ", "pulley_inertia_if_measured"],
        "missing_for_dynamics": ["pulley_inertia_kg_m2", "belt_efficiency", "belt_tension_n", "belt_length_mm"],
    },
    "flexible_body_proxy": {
        "model": "Suly TPU film 0.12 mm",
        "source_type": "CATALOG_MANUAL",
        "source": "Muse国产化BOM用户定版",
        "role": "external_L1_proxy",
        "params": {"thickness_m": 0.00012},
        "dynamic_effects": ["wound_cross_section_and_radius_r_of_L", "proxy_mass_per_length"],
        "missing_for_dynamics": ["TPU_density_kg_m3", "TPU_film_friction", "TPU_tensile_and_bending_properties"],
        "prohibition": "Not a standard part CAD model, not a rigid assembly-tree member, not material-level FEM."
    },
    "camera_board": {
        "model": "Seeed XIAO ESP32S3 Sense",
        "source_type": "CATALOG_MANUAL",
        "source": "Muse国产化BOM用户定版",
        "params": {},
        "dynamic_effects": [],
        "missing_for_dynamics": ["camera_extension_vendor_STEP"],
        "prohibition": "No camera-extension geometry is generated; vendor STEP remains user-download BLOCKED."
    },
}

def _git_blob_sha1(raw: bytes) -> str:
    return hashlib.sha1(b"blob " + str(len(raw)).encode("ascii") + b"\0" + raw).hexdigest()

def load_frozen_truth(path: str | Path = FROZEN_PATH) -> dict:
    p = Path(path)
    raw = p.read_bytes()
    actual = _git_blob_sha1(raw)
    if actual != FROZEN_BLOB_SHA1:
        raise ValueError(f"frozen parameter source hash mismatch: {actual}")
    data = json.loads(raw.decode("utf-8"))
    if data.get("meta", {}).get("version") != "v0.3":
        raise ValueError("unexpected frozen parameter version")
    return data

def catalog_screening() -> dict:
    dynamic = []
    controls = []
    missing = []
    for name, item in BOM.items():
        if item["source_type"] not in ALLOWED_SOURCE_TYPES:
            raise ValueError(f"invalid source type: {name}")
        for field in item.get("dynamic_effects", []):
            dynamic.append({"component": name, "trigger": field})
        for field in item.get("missing_for_dynamics", []):
            missing.append(f"{name}.{field}")
        if not item.get("dynamic_effects"):
            controls.append(name)
    return {
        "status": "BLOCKED" if missing else "SCREENING",
        "evidence_level": "L1-CATALOG",
        "catalog_items": BOM,
        "L1_recompute_triggers": dynamic,
        "control_or_fit_only_unless_measurement_changes_plant": controls,
        "missing_dynamic_evidence": sorted(missing),
        "source_conflicts": BOM["motor"]["source_conflicts"],
        "geometry_policy": {
            "standard_part_geometry_generated": False,
            "vendor_STEP_substituted_by_community_model": False,
            "login_performed": False,
            "camera_extension_geometry_generated": False,
            "TPU_role": "external_L1_proxy_only",
            "TPU_in_rigid_assembly_tree": False,
        },
    }

def simulate_pressure_driven_growth(frozen: dict, dt_s: float = 0.002) -> dict:
    """Integrate chamber pressure and growth jointly; no prescribed speed/time-distance trace."""
    if not math.isfinite(dt_s) or dt_s <= 0:
        raise ValueError("dt_s must be positive and finite")
    gas = frozen["gas"]
    solver = frozen["solver"]
    tube = frozen["tube"]
    film = frozen["film"]
    pressure = frozen["pressure"]
    ambient = float(pressure["ambient_absolute_kPa"]) * 1000.0
    p_abs = float(pressure["working_absolute_kPa"]) * 1000.0
    p_start = float(gas["pStartGauge_Pa"])
    mobility = float(gas["growth_mobility_m_s_Pa"])
    chamber_v = float(gas["chamber_L"]) * 1e-3
    tube_d = float(gas["D_nominal_m"])
    tube_area = math.pi * tube_d * tube_d / 4.0
    duration = float(solver["duration_s"])
    steps = int(math.ceil(duration / dt_s))
    thickness = float(film["film_thickness_m"])
    density_proxy = float(film["density_kg_m3"])
    membrane_area_per_length = math.pi * tube_d * thickness
    linear_mass_proxy = density_proxy * membrane_area_per_length
    length = 0.0
    rows = []
    for i in range(steps):
        p_gauge = max(0.0, p_abs - ambient)
        # The frozen pump curve is evaluated at current gauge pressure, not at a fixed schedule.
        p_bar = p_gauge / 100000.0
        q_l_min = max(0.0, 16.5 - 11.25 * p_bar)
        q_in = q_l_min * 1e-3 / 60.0
        speed = mobility * max(0.0, p_gauge - p_start)
        q_growth = tube_area * speed
        # Isothermal ideal-gas chamber balance with changing chamber volume.
        dp_dt = (ambient * q_in - p_abs * q_growth) / chamber_v
        p_next = max(ambient, p_abs + dp_dt * dt_s)
        length_step = speed * dt_s
        length_next = length + length_step
        rows.append({
            "time_s": min((i + 1) * dt_s, duration),
            "pressure_abs_pa": p_abs,
            "pressure_gauge_pa": p_gauge,
            "pump_flow_l_min": q_l_min,
            "growth_speed_m_s": speed,
            "growth_length_m": length_next,
            "chamber_dp_dt_pa_s": dp_dt,
        })
        p_abs = p_next
        length = length_next
        if p_abs <= ambient + 1e-9 and q_l_min <= 0.0:
            break
    mass_proxy = linear_mass_proxy * length
    # Exact material ledger split: no material disappears between grown, in-cavity and recovered bins.
    recovered = 0.0
    in_cavity = length - recovered
    length_residual = length - (in_cavity + recovered)
    mass_in_cavity = linear_mass_proxy * in_cavity
    mass_recovered = linear_mass_proxy * recovered
    mass_residual = mass_proxy - (mass_in_cavity + mass_recovered)
    return {
        "status": "SCREENING",
        "evidence_level": "L1-CATALOG",
        "dynamic_model": "coupled pressure/pump-flow/volume-growth ODE",
        "prescribed_speed_curve_used": False,
        "trajectory_interpolation_used": False,
        "duration_s": duration,
        "dt_s": dt_s,
        "telemetry_rows": len(rows),
        "growth_length_m": length,
        "final_pressure_abs_pa": p_abs,
        "peak_growth_speed_m_s": max((r["growth_speed_m_s"] for r in rows), default=0.0),
        "mass_length_ledger": {
            "material_length_available_m": length,
            "in_cavity_length_m": in_cavity,
            "recovered_length_m": recovered,
            "length_residual_m": length_residual,
            "linear_mass_proxy_kg_m": linear_mass_proxy,
            "material_mass_proxy_kg": mass_proxy,
            "in_cavity_mass_proxy_kg": mass_in_cavity,
            "recovered_mass_proxy_kg": mass_recovered,
            "mass_residual_kg": mass_residual,
            "mass_basis": "FROZEN_EFFECTIVE_FILM_PROXY_DENSITY; not a measured Suly TPU density",
        },
        "telemetry": rows,
        "limitations": [
            "growth_mobility is the frozen first-order system estimate, not a measured constitutive law",
            "pump flow curve and chamber model are L1 lumped approximations",
            "film density is inherited effective proxy density, not a measured TPU property",
            "no blade-wall contact, wrinkling, local buckling, material-level FEM or L2/L3 claim",
        ],
    }

def screen_recovery_inputs(frozen: dict) -> dict:
    """Fail closed: the frozen truth has no recovery-spool or output-inertia calibration."""
    required = [
        "spool_core_radius_m", "spool_width_m", "spool_pack_factor",
        "spool_inertia_kg_m2", "wound_cross_section_m2",
        "motor_output_inertia_kg_m2", "line_resistance_n",
        "bearing_drag_torque_nm", "belt_efficiency", "belt_tension_n",
        "pinch_preload_n", "TPU_density_kg_m3", "TPU_film_friction",
        "driver_continuous_current_a",
    ]
    present = {
        "film_thickness_m": frozen["film"]["film_thickness_m"],
        "tube_diameter_m": frozen["gas"]["D_nominal_m"],
        "pressure_pa": frozen["pressure"]["working_gauge_kPa"] * 1000.0,
        "motor_rated_torque_nm": BOM["motor"]["params"]["rated_output_torque_nm"],
        "motor_stall_torque_nm": BOM["motor"]["params"]["stall_output_torque_nm"],
        "motor_no_load_speed_rpm": BOM["motor"]["params"]["no_load_output_speed_rpm"],
        "belt_ratio": BOM["timing_pulley"]["params"]["paired_ratio"],
    }
    missing = sorted(required)
    return {
        "status": "BLOCKED",
        "dynamic_status": "BLOCKED_INPUTS",
        "evidence_level": "L1-CATALOG",
        "recovery_simulation_executed": False,
        "recovered_m": 0.0,
        "present_frozen_or_catalog_inputs": present,
        "missing_inputs": missing,
        "reason": "No recovery spool geometry, wound cross-section, drivetrain inertia, line resistance or installed friction/current limits exist in the frozen truth source. No values are borrowed from pre-freeze assumptions or CAD.",
    }

def build_physical_layer_report(frozen_path: str | Path = FROZEN_PATH, dt_s: float = 0.002) -> dict:
    frozen = load_frozen_truth(frozen_path)
    growth = simulate_pressure_driven_growth(frozen, dt_s=dt_s)
    recovery = screen_recovery_inputs(frozen)
    catalog = catalog_screening()
    return {
        "status": "BLOCKED",
        "evidence_level": "L1-CATALOG",
        "frozen_source_blob_sha1": FROZEN_BLOB_SHA1,
        "growth": growth,
        "recovery": recovery,
        "catalog_screening": catalog,
        "overall_gate": "BLOCKED",
        "pass_claim": False,
        "L2_or_L3_claim": False,
        "assembly_layer_touched": False,
    }

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frozen", default=str(FROZEN_PATH))
    parser.add_argument("--dt-s", type=float, default=0.002)
    parser.add_argument("--out", default="r71_physical_layer_report.json")
    args = parser.parse_args()
    report = build_physical_layer_report(args.frozen, args.dt_s)
    Path(args.out).write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps({
        "status": report["status"],
        "evidence_level": report["evidence_level"],
        "growth_length_m": report["growth"]["growth_length_m"],
        "growth_rows": report["growth"]["telemetry_rows"],
        "length_residual_m": report["growth"]["mass_length_ledger"]["length_residual_m"],
        "mass_residual_kg": report["growth"]["mass_length_ledger"]["mass_residual_kg"],
        "recovery_status": report["recovery"]["status"],
        "recovery_missing_inputs": len(report["recovery"]["missing_inputs"]),
        "catalog_missing_dynamic_evidence": len(report["catalog_screening"]["missing_dynamic_evidence"]),
        "pass_claim": report["pass_claim"],
    }, ensure_ascii=False))

if __name__ == "__main__":
    main()
