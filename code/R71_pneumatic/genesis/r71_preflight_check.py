#!/usr/bin/env python3
"""Static preflight audit for the R71 Genesis screening surrogate."""
from __future__ import annotations
import ast
import csv
import json
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
MAIN = HERE / "r71_genesis_preflight.py"
R71_ROOT = HERE.parent
REPO_ROOT = R71_ROOT.parents[1]
OUT = REPO_ROOT / "out" / "genesis_preflight"
GAS = R71_ROOT / "openmodelica" / "R71_gas_boundary.csv"


def main() -> int:
    errors = []
    warnings = []
    OUT.mkdir(parents=True, exist_ok=True)
    source = MAIN.read_text(encoding="utf-8")
    try:
        ast.parse(source)
    except SyntaxError as exc:
        errors.append(f"Python syntax: {exc}")
    checks = {
        "MPM dt integer divisor": "MPM_DT_S = 1.0e-5" in source and "ratio = sim_dt / MPM_DT_S" in source and "math.isclose" in source,
        "gas CSV monotonic validation implemented": "np.diff(arr[\"time_s\"]) <= 0" in source,
        "time compression factor recorded": "time_compression_factor" in source and "SOURCE_HISTORY_S / args.duration_s" in source,
        "no np.clip growth-speed guard": "np.clip" not in source,
        "no deleted get_state API": "get_state(" not in source,
        "no hard-coded eversion success": not re.search(r"(?i)(eversion|everting).{0,50}(success|passed|validated)", source),
        "particle count >50 gate": "len(final_positions) > 50" in source,
        "x_front from observed material gradient": "def material_density_front(" in source and "material_density_front(positions" in source,
        "output directory created": OUT.is_dir(),
        "get_particles_pos used without [0]": "get_particles_pos()" in source and "get_particles_pos()[0]" not in source,
        "Genesis GPU/32-bit init": "gs.init(backend=gs.gpu, precision=\"32\", logging_level=\"warning\")" in source,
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
        warnings.append("R71_gas_boundary.csv absent from repository; monotonicity will be checked at runtime after OpenModelica export")
        print("WARN  gas CSV not present yet; monotonicity check deferred until WorkBuddy exports it")
    report_path = OUT / "r71_preflight_report.json"
    if report_path.exists():
        try:
            report = json.loads(report_path.read_text(encoding="utf-8"))
            count = report.get("runtime", {}).get("active_particles_final")
            if count is not None:
                ok = int(count) > 50
                print(("PASS" if ok else "FAIL") + f"  runtime particle count >50 ({count})")
                if not ok:
                    errors.append("runtime particle count <=50")
        except Exception as exc:
            errors.append(f"existing report JSON invalid: {exc}")
    else:
        print("INFO  runtime particle count gate will be evaluated after Genesis execution")
    print(f"\nStatic audit: {len(checks) - len(errors)} checks passed; {len(errors)} errors; {len(warnings)} warnings")
    for w in warnings:
        print("WARN:", w)
    return 1 if errors else 0

if __name__ == "__main__":
    raise SystemExit(main())
