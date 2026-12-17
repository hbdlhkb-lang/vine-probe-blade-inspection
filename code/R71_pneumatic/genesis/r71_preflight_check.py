#!/usr/bin/env python3
"""Static audit for the R71 hollow-vine Genesis preflight.

This checker validates Python syntax, required model guards, parameter consistency,
and (when present) the locally generated OpenModelica gas-history CSV. It does not
run Genesis or certify physical eversion.
"""
from __future__ import annotations

import ast
import csv
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
MAIN = HERE / "r71_genesis_preflight.py"
R71 = HERE.parent
ROOT = R71.parents[1]
OUT = ROOT / "out" / "genesis_preflight"
GAS = R71 / "openmodelica" / "R71_gas_boundary.csv"
PARAMS = R71 / "r71_params_v0_3.json"


def main() -> int:
    errors: list[str] = []
    source = MAIN.read_text(encoding="utf-8")
    try:
        ast.parse(source, filename=str(MAIN))
        print("PASS  main Python syntax")
    except SyntaxError as exc:
        print(f"FAIL  main Python syntax: {exc}")
        errors.append("main Python syntax")

    try:
        ast.parse(Path(__file__).read_text(encoding="utf-8"), filename=__file__)
        print("PASS  checker Python syntax")
    except SyntaxError as exc:
        print(f"FAIL  checker Python syntax: {exc}")
        errors.append("checker Python syntax")

    params = json.loads(PARAMS.read_text(encoding="utf-8"))
    required = (
        "def read_gas_history(", "def pressure_front_history(",
        "def hollow_tube_surface(", "def kinematic_eversion_map(",
        "def cloth_route(", "gs.materials", "IPCCouplerOptions()",
        "scene.build(n_envs=0)", "scene.step()",
        "report[\"geometry_gate\"]", "write_obj(mapped_path,mapped_final,base_faces)",
        "v = min(v_raw, v_flow)", "x += 0.5*(last_v+v)*dt",
        "gas[\"pStartGauge_Pa\"]", "friction=mu",
        "tuple(reversed(face))",
    )
    for token in required:
        ok = token in source
        print(("PASS" if ok else "FAIL") + "  source guard: " + token)
        if not ok:
            errors.append("missing source guard: " + token)

    forbidden = (".add_emitter(", ".emit(", "np.clip(", "get_state(")
    for token in forbidden:
        ok = token not in source
        print(("PASS" if ok else "FAIL") + "  forbidden API absent: " + token)
        if not ok:
            errors.append("forbidden API present: " + token)

    # Geometry is intentionally checked as a hard runtime gate, not silently repaired.
    tube = params["tube"]
    od_radius_mm = float(tube["nominal_diameter_mm"]) / 2.0
    lower_skin_mm = -(float(tube["R_mm"]) + 0.30)
    tube_bottom_mm = -od_radius_mm
    clearance_mm = tube_bottom_mm - lower_skin_mm
    expected_block = clearance_mm < -1e-6
    gate_guard_ok = '"pass":clearance_mm>=-1e-6' in source and "Geometry gate blocked Genesis run" in source
    print(("PASS" if gate_guard_ok and expected_block else "FAIL")
          + f"  initial wall-clearance gate (clearance={clearance_mm:.3f} mm; blocked={expected_block})")
    if not gate_guard_ok or not expected_block:
        errors.append("geometry gate does not correctly block current OD/R/lower-skin overlap")

    implied_wall_mm = (float(tube["nominal_diameter_mm"]) - float(tube["natural_diameter_mm"])) / 2.0
    declared_wall_mm = float(tube["film_thickness_mm"])
    wall_mismatch = abs(implied_wall_mm - declared_wall_mm)
    print(f"INFO  natural wall mismatch retained explicitly: OD/ID imply {implied_wall_mm:.3f} mm; parameter says {declared_wall_mm:.3f} mm")
    if "Do not silently reconcile" not in source:
        errors.append("geometry inconsistency warning missing")

    if GAS.is_file():
        required_columns = {"time_s", "p_gauge_Pa", "p_absolute_Pa", "mdot_kg_s", "Tgas_K"}
        with GAS.open("r", newline="", encoding="utf-8-sig") as stream:
            reader = csv.DictReader(stream)
            missing = required_columns.difference(reader.fieldnames or [])
            times = [float(row["time_s"]) for row in reader] if not missing else []
        valid = not missing and len(times) >= 2 and times[0] <= 1e-9 and times[-1] >= 20.69
        valid = valid and all(b > a for a, b in zip(times, times[1:]))
        print(("PASS" if valid else "FAIL") + f"  gas CSV schema/time history ({len(times)} rows)")
        if missing:
            print("FAIL  gas CSV missing columns:", ", ".join(sorted(missing)))
        if not valid:
            errors.append("gas CSV schema or time history")
    else:
        print("WARN  gas CSV not present; generate it with openmodelica/export_gas_boundary.py before runtime")

    OUT.mkdir(parents=True, exist_ok=True)
    print(f"\nStatic audit: {len(required) + len(forbidden) + 4 - len(errors)} checks passed; {len(errors)} errors")
    if errors:
        for item in errors:
            print("ERROR:", item)
        return 1
    print("NOTE  Genesis GPU/IPC execution and physical eversion are not tested by this static audit.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
