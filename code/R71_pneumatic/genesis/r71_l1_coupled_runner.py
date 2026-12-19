#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""L1 headless coupling: pressure/flow -> calibrated reel payout -> inserted nodes -> force integration."""
from __future__ import annotations
import argparse,csv,json
from pathlib import Path
from r71_centerline_dynamics import CenterlineParameters,CenterlineState
from r71_spool_mechanism import SpoolCalibration,SpoolState,pay_out
def main():
 p=argparse.ArgumentParser()
 p.add_argument("--calibration",required=True);p.add_argument("--pressure-pa",type=float,required=True)
 p.add_argument("--flow-m3-s",type=float,required=True);p.add_argument("--onset-pa",type=float,required=True)
 p.add_argument("--duration-s",type=float,default=2);p.add_argument("--dt-s",type=float,default=.002)
 p.add_argument("--tip-area-m2",type=float,required=True);p.add_argument("--initial-wound-length-m",type=float,default=0)
 p.add_argument("--out",default="r71_l1_run");a=p.parse_args()
 cfg=json.loads(Path(a.calibration).read_text(encoding="utf-8"));reel=SpoolCalibration.from_json(a.calibration)
 cp=CenterlineParameters(**cfg["centerline"]);cp.validate()
 spool=SpoolState(wound_length_m=a.initial_wound_length_m);line=CenterlineState.straight(.30,8)
 rows=[]
 for k in range(int(a.duration_s/a.dt_s)):
  requested=a.flow_m3_s*a.dt_s/a.tip_area_m2 if a.pressure_pa>=a.onset_pa else 0.0
  spool,sp=pay_out(spool,requested,reel);feed=sp.get("paid_out_m",0.0)
  inserted=line.insert_material(feed,cp) if feed>0 else 0.0
  dyn=line.step(a.dt_s,a.pressure_pa,a.tip_area_m2,cp,wall_y_m=cfg.get("wall_y_m"),wall_z_m=cfg.get("wall_z_m"))
  rows.append({"time_s":k*a.dt_s,"pressure_pa":a.pressure_pa,"requested_feed_m":requested,
   "paid_out_m":feed,"inserted_m":inserted,"node_count":dyn["node_count"],
   "max_speed_m_s":dyn["max_speed_m_s"],"max_curvature_1_m":dyn["max_curvature_1_m"],
   "contact_count":dyn["contact_count"],"spool_radius_m":sp.get("radius_m"),
   "spool_status":sp["status"],"evidence_level":"L1"})
 out=Path(a.out);out.mkdir(parents=True,exist_ok=True)
 with (out/"r71_l1_telemetry.csv").open("w",newline="",encoding="utf-8") as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 report={"model":"reduced-order centerline physical representation","evidence_level":"L1",
  "material_level_eversion":False,"spool_calibrated":reel.calibrated,
  "spool_missing_calibration":reel.missing(),"run_status":"SCREENING" if reel.calibrated else "BLOCKED",
  "final_node_count":len(line.positions_m),"inserted_material_m":line.inserted_length_m,
  "length_source":"pressure-gated flow request, limited by variable-radius reel payout",
  "integrator":"semi-implicit Euler; axial/bending/gravity/contact/friction forces",
  "contact_law":"penalty normal force + tanh(v/v0) regularized friction","v0_m_s":cp.friction_v0_m_s,
  "limitations":["clean-room node chain, no full Cosserat directors","no membrane shell FEM or layer contact",
   "wall envelope is not imported blade CAD","no measurement is inferred from defaults"]}
 (out/"r71_l1_report.json").write_text(json.dumps(report,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
 print(json.dumps({"run_status":report["run_status"],"inserted_material_m":report["inserted_material_m"],
  "missing_calibration":report["spool_missing_calibration"]},ensure_ascii=False))
if __name__=="__main__":main()
