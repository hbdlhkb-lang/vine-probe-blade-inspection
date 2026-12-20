#!/usr/bin/env python3
"""Export four R71 sweep families as SI Abaqus boundary histories.

Audits finite values, increasing time, and p_abs - p_gauge == 101325 Pa.
Every output is MODEL_DERIVED / numerical assumption, not MEASURED.
"""
from __future__ import annotations
import csv
import math
import sys
from pathlib import Path

PAMB_PA = 101325.0
EXPECTED = {"friction": 5, "pressure": 4, "thickness": 3, "unwind": 3}
FIELDS = (
    "time", "pAbs", "pGauge", "Tgas", "mDotIn_kg_s", "mDotNet_kg_s",
    "pumpQ_Lmin", "loadLeakQ_Lmin", "vGrowth_m_s", "growthLength_m",
    "tailSpeedMismatch_m_s",
)
OUTPUT_FIELDS = (
    "sweep_parameter", "sweep_value", "time_s", "p_absolute_Pa", "p_gauge_Pa",
    "Tgas_K", "mdot_in_kg_s", "mdot_net_kg_s", "mdot_in_tonne_s",
    "mdot_net_tonne_s", "pump_flow_L_min", "load_leak_flow_L_min",
    "growth_velocity_m_s", "growth_length_m", "tail_unwind_speed_m_s",
    "tail_speed_mismatch_m_s",
)

def parse_sweep(path: Path) -> tuple[str, str]:
    stem = path.stem.removesuffix("_res")
    if stem.startswith("friction_mu_"):
        return "mu", stem.removeprefix("friction_mu_").replace("p", ".")
    if stem.startswith("pressure_"):
        return "working_pressure_kPa", stem.removeprefix("pressure_").removesuffix("kPa").replace("p", ".")
    if stem.startswith("thickness_"):
        return "film_thickness_mm", stem.removeprefix("thickness_").removesuffix("mm").replace("p", ".")
    if stem.startswith("unwind_"):
        return "tail_unwind_speed_m_s", stem.removeprefix("unwind_").removesuffix("mps").replace("p", ".")
    raise ValueError(f"Unrecognized sweep filename: {path.name}")

def read_run(path: Path) -> tuple[list[dict[str, float]], dict[str, float]]:
    parameter, value_text = parse_sweep(path)
    value = float(value_text)
    with path.open("r", newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        missing = [name for name in FIELDS if name not in (reader.fieldnames or [])]
        if missing:
            raise ValueError(f"{path.name}: missing columns {missing}; got {reader.fieldnames}")
        rows: list[dict[str, float]] = []
        for line, raw in enumerate(reader, 2):
            row = {name: float(raw[name]) for name in FIELDS}
            if not all(math.isfinite(v) for v in row.values()):
                raise ValueError(f"{path.name}:{line}: non-finite result")
            if row["time"] < 0 or row["pAbs"] <= 0 or row["Tgas"] <= 0:
                raise ValueError(f"{path.name}:{line}: invalid time / absolute pressure / temperature")
            if row["mDotIn_kg_s"] < 0 or row["mDotNet_kg_s"] < 0 or row["vGrowth_m_s"] < 0:
                raise ValueError(f"{path.name}:{line}: negative flow or growth speed")
            if abs(row["pAbs"] - row["pGauge"] - PAMB_PA) > 1e-6:
                raise ValueError(f"{path.name}:{line}: p_abs - p_gauge != 101325 Pa")
            rows.append(row)
    # OpenModelica 1.27 may emit the stopTime sample twice. Drop exactly one
    # terminal duplicate before enforcing strict monotonicity.
    if len(rows) >= 2 and rows[-1]["time"] == rows[-2]["time"]:
        rows.pop()
    if len(rows) < 2 or abs(rows[0]["time"]) > 1e-9 or rows[-1]["time"] < 20.7 - 1e-9:
        raise ValueError(f"{path.name}: expected complete 0..20.7 s history")
    if any(b["time"] <= a["time"] for a, b in zip(rows, rows[1:])):
        raise ValueError(f"{path.name}: time is not strictly increasing")
    terminal = rows[-1]
    # Final 10% window average is a steady-state candidate, not an automatic
    # steady-state claim. A 1% spread check labels pressure, flow and velocity.
    window = rows[max(0, int(len(rows) * 0.90)):]
    def mean(key: str) -> float:
        return sum(row[key] for row in window) / len(window)
    def stable(key: str) -> bool:
        values = [row[key] for row in window]
        scale = max(abs(mean(key)), 1e-9)
        return (max(values) - min(values)) <= 0.01 * scale
    p_mean = mean("pGauge") / 1000.0
    return rows, {
        "sweep_value": value,
        "p_gauge_kPa": p_mean,
        "pump_flow_L_min": mean("pumpQ_Lmin"),
        "growth_velocity_m_s": mean("vGrowth_m_s"),
        "growth_length_m": terminal["growthLength_m"],
        # OpenModelica CSV omits parameters: recover payout from the sweep filename.
        # Non-unwind families explicitly override this parameter to 0.000 in the .mos.
        "tail_unwind_speed_m_s": value if parameter == "tail_unwind_speed_m_s" else 0.0,
        "in_literature_range": float(11.5 <= p_mean <= 23.7),
        "steady_window_1pct": float(stable("pGauge") and stable("pumpQ_Lmin") and stable("vGrowth_m_s")),
    }

def main() -> int:
    source = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("results")
    destination = Path(sys.argv[2]) if len(sys.argv) > 2 else source
    destination.mkdir(parents=True, exist_ok=True)
    groups = {"friction": [], "pressure": [], "thickness": [], "unwind": []}
    for path in sorted(source.glob("*_res.csv")):
        parameter, value = parse_sweep(path)
        family = {"mu": "friction", "working_pressure_kPa": "pressure",
                  "film_thickness_mm": "thickness", "tail_unwind_speed_m_s": "unwind"}[parameter]
        rows, summary = read_run(path)
        groups[family].append((parameter, value, rows, summary))
    summaries = []
    for family, runs in groups.items():
        if len(runs) != EXPECTED[family]:
            raise SystemExit(f"{family}: expected {EXPECTED[family]} runs, found {len(runs)}")
        output = destination / f"R71_{family}_Abaqus_boundary.csv"
        with output.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=OUTPUT_FIELDS)
            writer.writeheader()
            for parameter, value, rows, summary in runs:
                for row in rows:
                    mdot_in, mdot_net = row["mDotIn_kg_s"], row["mDotNet_kg_s"]
                    writer.writerow({
                        "sweep_parameter": parameter, "sweep_value": value,
                        "time_s": row["time"], "p_absolute_Pa": row["pAbs"],
                        "p_gauge_Pa": row["pGauge"], "Tgas_K": row["Tgas"],
                        "mdot_in_kg_s": mdot_in, "mdot_net_kg_s": mdot_net,
                        "mdot_in_tonne_s": mdot_in / 1000.0,
                        "mdot_net_tonne_s": mdot_net / 1000.0,
                        "pump_flow_L_min": row["pumpQ_Lmin"],
                        "load_leak_flow_L_min": row["loadLeakQ_Lmin"],
                        "growth_velocity_m_s": row["vGrowth_m_s"],
                        "growth_length_m": row["growthLength_m"],
                        "tail_unwind_speed_m_s": summary["tail_unwind_speed_m_s"],
                        "tail_speed_mismatch_m_s": row["tailSpeedMismatch_m_s"],
                    })
                summaries.append((family, value, summary))
        print(f"WROTE {output} ({sum(len(run[2]) for run in runs)} rows)")
    print("\nTERMINAL SUMMARY (MODEL_DERIVED; not measured):")
    print("family,value,final10pct_mean_p_gauge_kPa,mean_pump_L_min,mean_v_m_s,final_length_m,in_11.5_23.7_kPa,steady_window_1pct")
    for family, value, s in summaries:
        print(f"{family},{value},{s['p_gauge_kPa']:.6f},{s['pump_flow_L_min']:.6f},"
              f"{s['growth_velocity_m_s']:.9f},{s['growth_length_m']:.9f},"
              f"{'YES' if s['in_literature_range'] else 'NO'},{'YES' if s['steady_window_1pct'] else 'NO'}")
    print("\nSI AUDIT OK: pressure Pa abs/gauge; Tgas K; mass flow kg/s and tonne/s; "
          "p_abs - p_gauge = 101325 Pa; finite values; strictly increasing time.")
    print("Verification only. No physical validation, no MEASURED/PASS claim.")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
