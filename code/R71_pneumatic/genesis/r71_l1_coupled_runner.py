#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""L1 headless coupling: pressure/flow -> calibrated reel payout -> buffered material insertion -> dynamics."""
from __future__ import annotations
import argparse,csv,json,math
from pathlib import Path
from r71_centerline_dynamics import CenterlineParameters,CenterlineState
from r71_spool_mechanism import SpoolCalibration,SpoolState,pay_out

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

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--calibration",required=True)
    p.add_argument("--pressure-pa",type=float,required=True)
    p.add_argument("--flow-m3-s",type=float,required=True)
    p.add_argument("--onset-pa",type=float,required=True)
    p.add_argument("--duration-s",type=float,default=2)
    p.add_argument("--dt-s",type=float,default=.002)
    p.add_argument("--tip-area-m2",type=float,required=True)
    p.add_argument("--initial-wound-length-m",type=float,default=0)
    p.add_argument("--out",default="r71_l1_run")
    a=p.parse_args()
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
    pending_feed_m=0.0
    cumulative_inserted_m=0.0
    cumulative_paid_out_m=0.0
    rows=[]
    for k in range(int(a.duration_s/a.dt_s)):
        requested=a.flow_m3_s*a.dt_s/a.tip_area_m2 if a.pressure_pa>=a.onset_pa else 0.0
        spool,sp=pay_out(spool,requested,reel)
        feed=sp.get("paid_out_m",0.0)
        pending_feed_m,step_inserted_m=release_insertable_feed(pending_feed_m,feed,line,cp)
        cumulative_inserted_m+=step_inserted_m
        cumulative_paid_out_m+=feed
        dyn=line.step(a.dt_s,a.pressure_pa,a.tip_area_m2,cp,
                      wall_y_m=cfg.get("wall_y_m"),wall_z_m=cfg.get("wall_z_m"))
        rows.append({
            "time_s":k*a.dt_s,"pressure_pa":a.pressure_pa,
            "requested_feed_m":requested,"paid_out_m":feed,
            "step_inserted_m":step_inserted_m,
            "cumulative_inserted_m":cumulative_inserted_m,
            "pending_feed_m":pending_feed_m,
            "node_count":dyn["node_count"],
            "max_speed_m_s":dyn["max_speed_m_s"],
            "max_curvature_1_m":dyn["max_curvature_1_m"],
            "contact_count":dyn["contact_count"],
            "spool_radius_m":sp.get("radius_m"),
            "spool_status":sp["status"],"evidence_level":"L1"})
    out=Path(a.out)
    out.mkdir(parents=True,exist_ok=True)
    with (out/"r71_l1_telemetry.csv").open("w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    report={
        "model":"reduced-order centerline physical representation",
        "evidence_level":"L1","material_level_eversion":False,
        "spool_calibrated":reel.calibrated,
        "spool_missing_calibration":reel.missing(),
        "run_status":"SCREENING" if reel.calibrated else "BLOCKED",
        "final_node_count":len(line.positions_m),
        "cumulative_inserted_m":cumulative_inserted_m,
        "cumulative_paid_out_m":cumulative_paid_out_m,
        "pending_feed_m":pending_feed_m,
        "line_density_kg_per_m":cp.line_density_kg_per_m,
        "initial_centerline_mass_kg":cp.line_density_kg_per_m*0.30,
        "final_centerline_mass_kg":float(sum(line.lumped_node_masses_kg)),
        "mass_accounting":"lumped node masses are derived from measured line density times tributary rest length; not a fixed per-node mass",
        "payout_assumption":"PASSIVE_UNWIND: pay_out limits payout by available wound length but does not solve reel tension, holding torque, brake torque, or transient slip; payout dynamics are not validated",
        "centerline_parameter_provenance":provenance,
        "length_source":"pressure-gated flow request, limited by variable-radius reel payout",
        "integrator":"semi-implicit Euler; axial/bending/gravity/contact/friction forces",
        "contact_law":"penalty normal force + tanh(v/v0) regularized friction",
        "v0_m_s":cp.friction_v0_m_s,
        "limitations":["clean-room node chain, no full Cosserat directors",
                       "no membrane shell FEM or layer contact",
                       "wall envelope is not imported blade CAD",
                       "no measurement is inferred from defaults"]}
    (out/"r71_l1_report.json").write_text(
        json.dumps(report,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    print(json.dumps({
        "run_status":report["run_status"],
        "final_node_count":report["final_node_count"],
        "cumulative_inserted_m":report["cumulative_inserted_m"],
        "cumulative_paid_out_m":report["cumulative_paid_out_m"],
        "pending_feed_m":report["pending_feed_m"],
        "missing_calibration":report["spool_missing_calibration"]},
        ensure_ascii=False))

if __name__=="__main__":
    main()
