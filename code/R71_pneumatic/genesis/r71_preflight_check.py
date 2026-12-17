#!/usr/bin/env python3
"""Static preflight audit for the R71 Genesis screening surrogate."""
from __future__ import annotations
import ast
import csv
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
MAIN = HERE / "r71_genesis_preflight.py"
R71_ROOT = HERE.parent
REPO_ROOT = R71_ROOT.parents[1]
OUT = REPO_ROOT / "out" / "genesis_preflight"
GAS = R71_ROOT / "openmodelica" / "R71_gas_boundary.csv"
PARAMS = R71_ROOT / "r71_params_v0_3.json"


def emitter_is_fixed(tree: ast.AST) -> bool:
    found = False
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Attribute):
            continue
        if node.func.attr != "emit" or not isinstance(node.func.value, ast.Name) or node.func.value.id != "emitter":
            continue
        found = True
        pos = next((kw.value for kw in node.keywords if kw.arg == "pos"), None)
        if not isinstance(pos, ast.Tuple) or not pos.elts:
            return False
        if not isinstance(pos.elts[0], ast.Name) or pos.elts[0].id != "NOZZLE_X_M":
            return False
        if any(isinstance(n, ast.Name) and ("front" in n.id.lower() or "tip" in n.id.lower())
               for n in ast.walk(pos)):
            return False
    return found


def main() -> int:
    errors = []
    warnings = []
    OUT.mkdir(parents=True, exist_ok=True)
    source = MAIN.read_text(encoding="utf-8")
    try:
        tree = ast.parse(source)
    except SyntaxError as exc:
        tree = ast.Module(body=[], type_ignores=[])
        errors.append(f"Python syntax: {exc}")
    try:
        params = json.loads(PARAMS.read_text(encoding="utf-8"))
    except Exception as exc:
        params = {}
        errors.append(f"R71 params JSON invalid: {exc}")
    checks = {
        "fixed emitter nozzle; no measured-front feedback": emitter_is_fixed(tree) and "pos=(front_x_proxy_m" not in source and "pos=(x_front" not in source,
        "front proxy is independent particle-X 99th percentile": "np.quantile(x, 0.99)" in source and "front_x_proxy_m = material_density_front(positions" in source,
        "progress CSV uses front_x_proxy_mm, not tip_x_mm": "front_x_proxy_mm" in source and "tip_x_mm" not in source,
        "gas history uses linear np.interp": "np.interp(source_t, t, history[k])" in source and "gas_history_method" in source,
        "pStart sourced from R71 JSON gas key": 'params["gas"]["pStartGauge_Pa"]' in source and params.get("gas", {}).get("pStartGauge_Pa") == 13790,
        "time compression factor recorded": "time_compression_factor" in source and "SOURCE_HISTORY_S / args.duration_s" in source,
        "MPM dt integer divisor": "MPM_DT_S = 1.0e-5" in source and "ratio = sim_dt / MPM_DT_S" in source and "math.isclose" in source,
        "no np.clip growth-speed guard": "np.clip" not in source,
        "no deleted get_state API": "get_state(" not in source,
        "no PASS status vocabulary": "PASS_SCREENING_RUN" not in source and "SCREENING_COMPLETE_NO_FATAL_ERROR" in source,
        "unexpected exceptions recorded as SCREENING_ABORTED": \"SCREENING_ABORTED\" in source and \"fatal_error\" in source,
        "physical verdict explicitly not assessed": '"physical_verdict": "NOT_ASSESSED"' in source,
        "runtime gates include finite/steps/recycle/CSV/front": all(s in source for s in ("finite_positions", "steps_complete", "no_recycle", "csv_nonempty", "front_finite")),
        "front monotonic fraction diagnostic only": "front_monotonic_fraction" in source and "diagnostic only" in source,
        "allowed/prohibited claims explicit": '"allowed_use": [' in source and '"prohibited_claims": [' in source,
        "Abaqus coordinate and cavity checks included": "Coordinate-frame consistency" in source and "Fluid cavity topology / pressure coupling" in source and "SNEG" in source and "exactly one inflator" in source,
        "Genesis GPU/32-bit init": 'gs.init(backend=gs.gpu, precision="32", logging_level="warning")' in source,
        "C3 coordinate/gravity preserved": "gravity=(0.0, -9.81, 0.0)" in source and "lower_skin_Y" in source,
    }
    for name, ok in checks.items():
        print(("PASS" if ok else "FAIL") + "  " + name)
        if not ok:
            errors.append(name)
    if GAS.is_file():
        with GAS.open("r", newline="", encoding="utf-8-sig") as f:
            reader = csv.DictReader(f)
            times = [float(row["time_s"]) for row in reader]
        mono = len(times) >= 2 and all(times[i + 1] > times[i] for i in range(len(times) - 1))
        print(("PASS" if mono else "FAIL") + "  gas CSV time monotonic (runtime file)")
        if not mono:
            errors.append("gas CSV time is not strictly increasing")
    else:
        warnings.append("R71_gas_boundary.csv absent; CSV checks deferred until OpenModelica export")
        print("WARN  gas CSV not present yet; monotonicity check deferred until WorkBuddy exports it")
    report_path = OUT / "r71_preflight_report.json"
    if report_path.exists():
        try:
            report = json.loads(report_path.read_text(encoding="utf-8"))
            count = report.get("runtime", {}).get("active_particles_final")
            if count is not None and int(count) <= 50:
                errors.append("runtime particle count <=50")
                print(f"FAIL  runtime particle count >50 ({count})")
            else:
                print("INFO  runtime particle count gate evaluated from report when available")
        except Exception as exc:
            errors.append(f"existing report JSON invalid: {exc}")
    else:
        print("INFO  runtime gates will be evaluated after Genesis execution")
    print(f"\nStatic audit: {len(checks) - len([e for e in errors if e in checks])} checks passed; {len(errors)} errors; {len(warnings)} warnings")
    for warning in warnings:
        print("WARN:", warning)
    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
