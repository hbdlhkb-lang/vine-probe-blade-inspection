#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""L1 headless coupling: pressure/flow -> calibrated reel payout -> buffered material insertion -> dynamics."""
from __future__ import annotations
import argparse,csv,json,math
from r71_retraction_catalog import simulate_catalog_retraction, build_part_parameters
from pathlib import Path
from r71_centerline_dynamics import CenterlineParameters,CenterlineState
from r71_spool_mechanism import SpoolCalibration,SpoolState,pay_out
from r71_engineering_verdict import evaluate
from r71_l1_working_mechanism import build_working_mechanism_report

def release_insertable_feed(pending_feed_m, feed_m, line, params):
    """Accumulate paid-out film; insert only whole min-segment quanta, preserving remainder."""
    if pending_feed_m < 0 or feed_m < 0:
        raise ValueError("feed lengths must be non-negative")
    pending=pending_feed_m+feed_m
    quantum=params.min_segment_m
    count=int(math.floor((pending+1e-12)/quantum))
    insertable=count*quantum
    if insertable <= 0:
        return pending,0.0
    inserted=line.insert_material(insertable,params)
    remainder=max(0.0,pending-inserted)
    return remainder,inserted

def assess_run_status(spool_calibrated, nonfinite_count):
    """Numerical failure always blocks the run; calibration alone cannot override it."""
    if nonfinite_count:
        return "BLOCKED"
    return "SCREENING" if spool_calibrated else "BLOCKED"

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--calibration")
    p.add_argument("--pressure-pa",type=float)
    p.add_argument("--flow-m3-s",type=float)
    p.add_argument("--onset-pa",type=float)
    p.add_argument("--duration-s",type=float,default=2)
    p.add_argument("--dt-s",type=float,default=.002)
    p.add_argument("--tip-area-m2",type=float)
    p.add_argument("--initial-wound-length-m",type=float,default=0)
    p.add_argument("--out",default="r71_l1_run")
    p.add_argument("--retract",action="store_true",help="run catalog-driven L1 take-up closed loop")
    p.add_argument("--retract-config",default=None)
    a=p.parse_args()
    if a.retract:
        if not a.retract_config:
            raise SystemExit("--retract requires --retract-config JSON; generate a null-first template with r71_retraction_catalog.py --template")
        rcfg=json.loads(Path(a.retract_config).read_text(encoding="utf-8"))
        retract_report=simulate_catalog_retraction(rcfg)
        import os, subprocess
        retract_report["git_sha"] = os.environ.get("GITHUB_SHA")
        if not retract_report["git_sha"]:
            try:
                retract_report["git_sha"] = subprocess.run(
                    ["git", "rev-parse", "HEAD"], check=True, capture_output=True,
                    text=True).stdout.strip()
            except Exception:
                retract_report["git_sha"] = "UNAVAILABLE_OUTSIDE_GIT_CHECKOUT"
        retract_report.setdefault("limitations", []).extend([
            "PyElastica comparison is an independent straight-rod benchmark; it does not validate eversion or blade contact",
            "catalog and assumed reel/contact parameters cannot establish measured recovery performance",
            "gearbox backlash and load-dependent efficiency remain unmeasured; overall recovery gate remains BLOCKED"
        ])
        retract_report["parts"]=build_part_parameters(rcfg.get("parts",{}))
        wm=build_working_mechanism_report(rcfg.get("working_mechanism",{}))
        retract_report["working_mechanism"]=wm
        retract_report["engineering_verdict"]=evaluate({"working_mechanism":wm})
        retract_report["engineering_verdict_status"]=retract_report["engineering_verdict"]["overall_status"]
        out=Path(a.out);out.mkdir(parents=True,exist_ok=True)
        (out/"r71_retraction_report.json").write_text(json.dumps(retract_report,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
        (out/"r71_retraction_parts.json").write_text(json.dumps(retract_report["parts"],indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
        print(json.dumps({"retraction_status":retract_report["status"],"recovered_m":retract_report["recovered_m"],"ledger_conservation_residual_m":retract_report.get("ledger_conservation_residual_m"),"blocked_reason":retract_report.get("blocked_reason")},ensure_ascii=False))
        return
    missing_cli=[name for name,value in (("--calibration",a.calibration),("--pressure-pa",a.pressure_pa),("--flow-m3-s",a.flow_m3_s),("--onset-pa",a.onset_pa),("--tip-area-m2",a.tip_area_m2)) if value is None]
    if missing_cli:
        raise SystemExit("normal growth mode requires: "+", ".join(missing_cli))
    cfg=json.loads(Path(a.calibration).read_text(encoding="utf-8"))
    if "centerline" not in cfg:
        raise SystemExit(
            "Calibration file is missing required 'centerline' section. "
            "Use code/R71_pneumatic/genesis/r71_l1_calibration_template.json, "
            "or generate a complete file with: python r71_spool_mechanism.py "
            "--template --out r71_l1_calibration_template.json")
    reel=SpoolCalibration.from_json(a.calibration)
    center_cfg=dict(cfg["centerline"])
    provenance=center_cfg.pop("parameter_provenance",{})
    if "node_mass_kg" in center_cfg:
        raise SystemExit("Legacy centerline.node_mass_kg is no longer supported; replace it with measured line_density_kg_per_m.")
    if center_cfg.get("line_density_kg_per_m") is None:
        raise SystemExit("centerline.line_density_kg_per_m is required from a measured specimen; template assumptions are not calibration")
    cp=CenterlineParameters(**center_cfg)
    cp.validate()
    if a.duration_s<=0 or a.dt_s<=0 or a.flow_m3_s<0 or a.initial_wound_length_m<0:
        raise SystemExit("duration/dt must be positive; flow and initial wound length must be non-negative")
    spool=SpoolState(wound_length_m=a.initial_wound_length_m)
    line=CenterlineState.straight(.30,8)
    line.set_line_density(cp.line_density_kg_per_m)
    pending_feed_m=0.0;cumulative_inserted_m=0.0;cumulative_paid_out_m=0.0
    rows=[];nonfinite_count=0;integration_error=None
    for k in range(int(a.duration_s/a.dt_s)):
        requested=a.flow_m3_s*a.dt_s/a.tip_area_m2 if a.pressure_pa>=a.onset_pa else 0.0
        spool,sp=pay_out(spool,requested,reel)
        feed=sp.get("paid_out_m",0.0)
        pending_feed_m,step_inserted_m=release_insertable_feed(pending_feed_m,feed,line,cp)
        cumulative_inserted_m+=step_inserted_m;cumulative_paid_out_m+=feed
        try:
            dyn=line.step(a.dt_s,a.pressure_pa,a.tip_area_m2,cp,
                          wall_y_m=cfg.get("wall_y_m"),wall_z_m=cfg.get("wall_z_m"))
            numeric_values=(dyn["max_speed_m_s"],dyn["max_curvature_1_m"],*line.positions_m.ravel(),*line.velocities_m_s.ravel())
            if not all(math.isfinite(float(value)) for value in numeric_values):
                raise FloatingPointError("non-finite value detected in state or telemetry")
        except (FloatingPointError,OverflowError,ValueError) as exc:
            nonfinite_count+=1
            integration_error=f"{type(exc).__name__}: {exc}"
            rows.append({"time_s":k*a.dt_s,"pressure_pa":a.pressure_pa,
                "requested_feed_m":requested,"paid_out_m":feed,
                "step_inserted_m":step_inserted_m,"cumulative_inserted_m":cumulative_inserted_m,
                "pending_feed_m":pending_feed_m,"node_count":len(line.positions_m),
                "max_speed_m_s":None,"max_curvature_1_m":None,"contact_count":None,
                "spool_radius_m":sp.get("radius_m"),"spool_status":sp["status"],
                "integration_substeps":None,"numerical_status":"BLOCKED",
                "nonfinite_count":nonfinite_count,"error":integration_error,"evidence_level":"L1"})
            break
        rows.append({"time_s":k*a.dt_s,"pressure_pa":a.pressure_pa,
            "requested_feed_m":requested,"paid_out_m":feed,
            "step_inserted_m":step_inserted_m,"cumulative_inserted_m":cumulative_inserted_m,
            "pending_feed_m":pending_feed_m,"node_count":dyn["node_count"],
            "max_speed_m_s":dyn["max_speed_m_s"],"max_curvature_1_m":dyn["max_curvature_1_m"],
            "contact_count":dyn["contact_count"],"spool_radius_m":sp.get("radius_m"),
            "spool_status":sp["status"],"integration_substeps":dyn["integration_substeps"],
            "numerical_status":"FINITE","nonfinite_count":nonfinite_count,
            "error":None,"evidence_level":"L1"})
    out=Path(a.out);out.mkdir(parents=True,exist_ok=True)
    fieldnames=["time_s","pressure_pa","requested_feed_m","paid_out_m","step_inserted_m",
        "cumulative_inserted_m","pending_feed_m","node_count","max_speed_m_s",
        "max_curvature_1_m","contact_count","spool_radius_m","spool_status",
        "integration_substeps","numerical_status","nonfinite_count","error","evidence_level"]
    with (out/"r71_l1_telemetry.csv").open("w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=fieldnames);w.writeheader();w.writerows(rows)
    status=assess_run_status(reel.calibrated,nonfinite_count)
    working_mechanism=build_working_mechanism_report(cfg.get("working_mechanism",{}))
    engineering_verdict=evaluate({"working_mechanism":working_mechanism})
    report={
        "model":"reduced-order centerline physical representation",
        "working_mechanism":working_mechanism,
        "engineering_verdict":engineering_verdict,
        "engineering_verdict_status":engineering_verdict["overall_status"],"evidence_level":"L1",
        "material_level_eversion":False,"spool_calibrated":reel.calibrated,
        "spool_missing_calibration":reel.missing(),"run_status":status,
        "nonfinite_count":nonfinite_count,"integration_error":integration_error,
        "telemetry_rows":len(rows),
        "finite_telemetry_rows":sum(1 for row in rows if row.get("numerical_status")=="FINITE"),
        "final_node_count":len(line.positions_m),
        "cumulative_inserted_m":cumulative_inserted_m,
        "cumulative_paid_out_m":cumulative_paid_out_m,"pending_feed_m":pending_feed_m,
        "line_density_kg_per_m":cp.line_density_kg_per_m,
        "initial_centerline_mass_kg":cp.line_density_kg_per_m*0.30,
        "final_centerline_mass_kg":float(sum(line.lumped_node_masses_kg)),
        "mass_accounting":"lumped node masses are derived from measured line density times tributary rest length; not a fixed per-node mass",
        "payout_assumption":"PASSIVE_UNWIND: pay_out limits payout by available wound length but does not solve reel tension, holding torque, brake torque, or transient slip; payout dynamics are not validated",
        "centerline_parameter_provenance":provenance,
        "integrator":"semi-implicit Euler with adaptive internal substeps from axial/bending stiffness and minimum lumped mass; finite-state guard",
        "contact_law":"penalty normal force + tanh(v/v0) regularized friction","v0_m_s":cp.friction_v0_m_s,
        "limitations":["clean-room node chain, no full Cosserat directors",
            "no membrane shell FEM or layer contact","wall envelope is not imported blade CAD",
            "no measurement is inferred from defaults","adaptive substepping is a numerical stability measure, not material validation",
            "_stable_substep_count uses average segment length h rather than h_min; on nonuniform meshes, the bending-stiffness upper bound is therefore not strictly conservative",
            "k_bound does not include wall-contact penalty stiffness or the damping stability contribution c*dt/m; instability under strong contact or high damping is not explicitly protected",
            "stability substep demand exceeds max_substeps is counted in nonfinite_count as a fail-closed blocking event; this count does not mean an IEEE NaN or Inf was actually observed",
            "0.0518 kg/m, k_pack, friction coefficient mu, plastic_yield, membrane constitutive behavior, and motor inertia still require measurement; SCREENING is not evidence for L2/L3 or engineering acceptance",
            "working-mechanism recovery, obstacle, imaging and cavity outputs are L1 parameterized proxies; physical gates remain BLOCKED without explicit MEASURED evidence records",
            "recovery uses the shared variable-radius spool ledger and lumped tension/torque terms; it does not model belt compression, pressure-chamber collapse, tip retraction hardware, or validated transient slip",
            "obstacle envelope is a 2-D step/clearance proxy; contact friction and wrinkle profile require project measurements; no wall-contact constitutive validation is claimed",
            "imaging stability is a rigid-body angular/translation blur proxy; camera, pose and tether-pull calibration are not supplied by defaults",
            "cavity adaptation uses a thin-wall nominal hoop-stress proxy; seal, weld, wall-thickness and leak-retention evidence remain required",
            "cart comparison is an assumption-labelled architecture/envelope comparison, not same-course bench evidence or measured superiority"]}
    (out/"r71_l1_report.json").write_text(json.dumps(report,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    print(json.dumps({"run_status":status,"nonfinite_count":nonfinite_count,
        "finite_telemetry_rows":report["finite_telemetry_rows"],"telemetry_rows":len(rows),
        "final_node_count":report["final_node_count"],
        "cumulative_inserted_m":report["cumulative_inserted_m"],
        "cumulative_paid_out_m":report["cumulative_paid_out_m"],
        "pending_feed_m":report["pending_feed_m"],"integration_error":integration_error,
        "missing_calibration":report["spool_missing_calibration"],
        "working_mechanism_status":working_mechanism["overall_status"],
        "engineering_verdict_status":engineering_verdict["overall_status"]},ensure_ascii=False))

if __name__=="__main__":
    main()
