#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""H1 AABB broad-phase plus whole-assembly envelope screening; not CAD-native validation."""
import argparse,json,os
import numpy as np
def vec3(value):
 try:
  arr=np.asarray(value,dtype=float)
  return arr if arr.shape==(3,) and np.isfinite(arr).all() else None
 except (TypeError,ValueError):
  return None
def main():
 p=argparse.ArgumentParser();p.add_argument("--input",required=True);p.add_argument("--out",default="r71_h1_clearance_report.json");a=p.parse_args()
 with open(a.input,encoding="utf-8") as f:data=json.load(f)
 comps=data.get("components",[]);tol=float(data.get("required_clearance_m",0.0));errors=[];boxes=[];missing=[]
 if data.get("units")!="m":errors.append("units must be metres (m)")
 if not np.isfinite(tol) or tol<0:errors.append("required_clearance_m must be finite and non-negative")
 for c in comps:
  pid=str(c.get("part_id",c.get("component_id",""))).strip()
  if not pid or "REPLACE" in pid:errors.append("real part_id required")
  if not c.get("bom_source") or "REPLACE" in str(c.get("bom_source")):errors.append(pid+": BOM source/revision required")
  mass=c.get("mass_kg"); com=c.get("com_world_m")
  if not isinstance(mass,(int,float)) or isinstance(mass,bool) or not np.isfinite(mass) or mass<=0:errors.append(pid+": measured/verified mass_kg required")
  if vec3(com) is None:errors.append(pid+": COM world coordinate required")
  lo=vec3(c.get("bbox_min_m"));hi=vec3(c.get("bbox_max_m"))
  if lo is None or hi is None or np.any(hi<=lo):
   errors.append("invalid bounding box: "+pid);continue
  boxes.append((pid,lo,hi))
 if len(boxes)<1:errors.append("at least one valid component bounding box is required")
 pairs=[]
 for i,(pa,la,ha) in enumerate(boxes):
  for pb,lb,hb in boxes[i+1:]:
   overlap=np.minimum(ha,hb)-np.maximum(la,lb)
   if np.all(overlap>0):pairs.append({"part_a":pa,"part_b":pb,"aabb_overlap_m":overlap.tolist(),"status":"AABB_OVERLAP"})
   else:
    gap_vec=np.maximum(np.maximum(lb-ha,la-hb),0.0);gap=float(np.linalg.norm(gap_vec))
    if gap<tol:pairs.append({"part_a":pa,"part_b":pb,"aabb_gap_m":gap,"status":"CLEARANCE_BELOW_TOLERANCE"})
 target=data.get("target_envelope_m",{});envelope={"status":"NOT_EVALUABLE","extent_xyz_m":None,"limit_xyz_m":None,"pass":False}
 if boxes and all(k in target for k in ("x_length","y_height","z_width")):
  lo=np.min(np.asarray([b[1] for b in boxes]),axis=0);hi=np.max(np.asarray([b[2] for b in boxes]),axis=0);extent=hi-lo
  limit=np.array([target["x_length"],target["y_height"],target["z_width"]],float)
  ok=bool(np.isfinite(limit).all() and np.all(limit>0) and np.all(extent<=limit))
  envelope={"status":"PASS" if ok else "FAIL","extent_xyz_m":extent.tolist(),"limit_xyz_m":limit.tolist(),"pass":ok}
 else:errors.append("target_envelope_m and valid components required for whole-assembly envelope decision")
 hc=data.get("height_chain",{});height={"status":"NOT_EVALUABLE","actual_height_m":None,"available_height_m":hc.get("available_height_m"),"margin_m":None,"required_margin_m":hc.get("required_margin_m"),"pass":False}
 if boxes and isinstance(hc.get("available_height_m"),(int,float)) and isinstance(hc.get("required_margin_m"),(int,float)):
  actual=float(np.max([b[2][1] for b in boxes])-np.min([b[1][1] for b in boxes]));margin=float(hc["available_height_m"])-actual
  ok=margin>=float(hc["required_margin_m"]);height={"status":"PASS" if ok else "FAIL","actual_height_m":actual,"available_height_m":hc["available_height_m"],"margin_m":margin,"required_margin_m":hc["required_margin_m"],"pass":ok}
 procurement=data.get("procurement",{});proc_ok=procurement.get("selected_path") in ("QC-104","3D_printed_substitute")
 if not proc_ok:errors.append("procurement.selected_path must be QC-104 or 3D_printed_substitute")
 pair_ok=not pairs;screen_pass=not errors and pair_ok and envelope["pass"] and height["pass"]
 report={"track":"H1","method":"world-frame AABB broad phase and union-envelope screen","required_clearance_m":tol,"component_count":len(boxes),"pair_flags":pairs,
  "whole_assembly_envelope":envelope,"height_chain":height,"procurement_path":procurement.get("selected_path"),
  "input_errors":errors,"screen_pass":screen_pass,"final_cad_interference_verified":False,
  "limitations":["AABB flags are not CAD-native interference checks.","Envelope decision covers only supplied components and supplied world-frame bounds.","Missing BOM, mass, COM or procurement selection prevents PASS.","Final acceptance requires CAD-native interference and verified assembly stack-up."]}
 with open(a.out,"w",encoding="utf-8") as f:json.dump(report,f,indent=2,ensure_ascii=False)
 print(json.dumps({"screen_pass":screen_pass,"envelope":envelope["status"],"height_chain":height["status"],"flags":len(pairs),"errors":len(errors),"out":a.out},ensure_ascii=False))
 if not screen_pass:raise SystemExit(2)
if __name__=="__main__":main()
