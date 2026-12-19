#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""H1 AABB broad-phase clearance screen; not a CAD-native interference solver."""
import argparse,json,os
import numpy as np

def main():
 p=argparse.ArgumentParser();p.add_argument("--input",required=True,help="JSON following r71_h1_geometry_contract.json");p.add_argument("--out",default="r71_h1_clearance_report.json");a=p.parse_args()
 with open(a.input,encoding="utf-8") as f:data=json.load(f)
 comps=data.get("components",[]);tol=float(data.get("required_clearance_m",0.0));errors=[];boxes=[]
 if data.get("units")!="m":errors.append("units must be metres (m)")
 if not np.isfinite(tol) or tol<0:errors.append("required_clearance_m must be finite and non-negative")
 for c in comps:
  lo=np.asarray(c.get("bbox_min_m"),float);hi=np.asarray(c.get("bbox_max_m"),float)
  if lo.shape!=(3,) or hi.shape!=(3,) or not np.isfinite(lo).all() or not np.isfinite(hi).all() or np.any(hi<=lo):
   errors.append("invalid bounding box: "+str(c.get("component_id")));continue
  boxes.append((c,lo,hi))
 if len(boxes)<2:errors.append("at least two valid component bounding boxes are required")
 pairs=[]
 for i,(ca,la,ha) in enumerate(boxes):
  for cb,lb,hb in boxes[i+1:]:
   overlap=np.minimum(ha,hb)-np.maximum(la,lb)
   if np.all(overlap>0):
    pairs.append({"component_a":ca["component_id"],"component_b":cb["component_id"],
      "aabb_overlap_m":overlap.tolist(),"status":"AABB_OVERLAP"})
   else:
    gap_vec=np.maximum(np.maximum(lb-ha,la-hb),0.0)
    gap=float(np.linalg.norm(gap_vec))
    if gap<tol:pairs.append({"component_a":ca["component_id"],"component_b":cb["component_id"],
      "aabb_gap_m":gap,"status":"CLEARANCE_BELOW_TOLERANCE"})
 report={"track":"H1","method":"world-frame axis-aligned bounding-box broad phase",
  "required_clearance_m":tol,"component_count":len(boxes),"pair_flags":pairs,
  "input_errors":errors,"screen_pass":not errors and not pairs,
  "final_cad_interference_verified":False,
  "limitations":["AABB false positives are possible.","AABB clearance does not certify rotated or detailed CAD surfaces unless transformed bounds are conservative.",
   "This is a screening interface, not final CAD/B-rep interference validation."]}
 with open(a.out,"w",encoding="utf-8") as f:json.dump(report,f,indent=2,ensure_ascii=False)
 print(json.dumps({"screen_pass":report["screen_pass"],"flags":len(pairs),"errors":len(errors),"out":a.out}))
 if errors:raise SystemExit(2)
if __name__=="__main__":main()
