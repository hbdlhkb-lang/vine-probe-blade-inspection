#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Run paired R11 direct-drive and GPX22HP 111:1 recovery screening."""
from __future__ import annotations
import argparse, csv, json, os, subprocess
from pathlib import Path
from r71_recovery_mechanism import simulate_recovery_pair

def _scenario_summary(result):
    rows=result.get("telemetry",[])
    if not rows:
        return {"status":result.get("status"),"recovered_m":result.get("recovered_m",0.0),
                "elapsed_s":0.0,"telemetry_rows":0,"blocked_reason":result.get("blocked_reason"),
                "ledger_conservation_residual_m":result.get("ledger_conservation_residual_m")}
    return {
        "status":result.get("status"),
        "recovered_m":result.get("recovered_m",0.0),
        "target_take_up_m":result.get("target_take_up_m"),
        "recovery_complete":result.get("recovery_complete"),
        "elapsed_s":rows[-1]["time_s"],
        "telemetry_rows":len(rows),
        "initial_radius_m":result.get("initial_radius_m",rows[0]["radius_m"]),
        "final_radius_m":result.get("final_radius_m",rows[-1]["radius_m"]),
        "final_wound_length_m":result.get("final_wound_length_m",rows[-1]["wound_length_m"]),
        "final_spool_omega_rad_s":result.get("final_spool_omega_rad_s"),
        "max_current_a":max(x["current_a"] for x in rows),
        "final_current_a":rows[-1]["current_a"],
        "max_motor_torque_nm":max(x["motor_torque_nm"] for x in rows),
        "max_transmitted_motor_torque_nm":max(x["transmitted_motor_torque_nm"] for x in rows),
        "max_gearbox_output_torque_nm":max(x["gearbox_output_torque_nm"] for x in rows),
        "minimum_torque_margin_nm":min(x["tau_margin_motor_nm"] for x in rows),
        "final_torque_margin_nm":rows[-1]["tau_margin_motor_nm"],
        "ledger_conservation_residual_m":result.get("ledger_conservation_residual_m"),
        "blocked_reason":result.get("blocked_reason")
    }

def _write_telemetry(path, rows):
    if not rows:
        path.write_text("no_telemetry\n",encoding="utf-8")
        return
    fields=list(rows[0].keys())
    with path.open("w",newline="",encoding="utf-8") as stream:
        writer=csv.DictWriter(stream,fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--config",required=True,help="R11-style JSON config with explicit line_resistance_n and provenance")
    parser.add_argument("--out",default="r71_complete_recovery_out")
    args=parser.parse_args()
    cfg=json.loads(Path(args.config).read_text(encoding="utf-8"))
    report=simulate_recovery_pair(cfg)
    try:
        sha=subprocess.run(["git","rev-parse","HEAD"],check=True,capture_output=True,text=True).stdout.strip()
    except Exception:
        sha=os.environ.get("GITHUB_SHA","UNAVAILABLE_OUTSIDE_GIT_CHECKOUT")
    report["git_sha"]=sha
    direct=report["scenarios"]["direct_drive_r11"]
    geared=report["scenarios"]["gpx22hp_111_1"]
    report["scenario_summary"]={
        "direct_drive_r11":_scenario_summary(direct),
        "gpx22hp_111_1":_scenario_summary(geared)
    }
    report["controller_candidate"]={
        "source_type":"MISSING",
        "doc_ref":"Simulation tuning candidate only; no hardware encoder/PI tuning validation",
        "kp_v_per_m":0.1,"ki_v_per_m_s":50.0,"kd_v_s_per_m":0.0,
        "motor_substeps_per_step":100
    }
    report["evidence_gate"]={
        "overall":"BLOCKED",
        "reason":"Catalog-only motor/gearbox plus missing measured contact resistance, reel pack/friction/yield, backlash, bearing loads/fits, driver thermal limit and controller validation.",
        "no_pass_branch":True,
        "maximum_evidence_level":"L1-CATALOG"
    }
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    (out/"r71_complete_recovery_report.json").write_text(
        json.dumps(report,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    _write_telemetry(out/"direct_drive_r11_telemetry.csv",direct.get("telemetry",[]))
    _write_telemetry(out/"gpx22hp_111_1_telemetry.csv",geared.get("telemetry",[]))
    print(json.dumps({
        "status":report["status"],"evidence_level":report["evidence_level"],
        "git_sha":sha,"gearbox_recovery_complete":report["gearbox_recovery_complete"],
        "direct_drive":report["scenario_summary"]["direct_drive_r11"],
        "gearbox":report["scenario_summary"]["gpx22hp_111_1"],
        "blocked_components":report["blocked_components"],
        "report":str(out/"r71_complete_recovery_report.json")
    },ensure_ascii=False))

if __name__=="__main__":
    main()
