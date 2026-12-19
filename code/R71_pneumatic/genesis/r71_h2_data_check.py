#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Validate filled H2 material data without silently injecting it into the solver."""
import argparse,json,math,os
FIELDS=("film_thickness_mm","onset_pressure_kPa_gauge","burst_pressure_kPa_gauge","static_friction","dynamic_friction","leakage_rate_L_min")
def main():
 p=argparse.ArgumentParser();p.add_argument("--input",required=True,help="filled copy of r71_h2_param_schema.json");p.add_argument("--out",default="r71_h2_validation.json");a=p.parse_args()
 with open(a.input,encoding="utf-8") as f:data=json.load(f)
 errors=[];filled=0
 for material in ("LDPE","TPU"):
  values=data.get("materials",{}).get(material,{})
  for key in FIELDS:
   v=values.get(key)
   if v is None:continue
   filled+=1
   if not isinstance(v,(int,float)) or not math.isfinite(v) or v<0:errors.append(material+"."+key+" must be finite and non-negative")
   if key in ("static_friction","dynamic_friction") and isinstance(v,(int,float)) and v>2:errors.append(material+"."+key+" outside schema range [0,2]")
  onset=values.get("onset_pressure_kPa_gauge");burst=values.get("burst_pressure_kPa_gauge")
  if onset is not None and burst is not None and onset>=burst:errors.append(material+" onset pressure must be below burst pressure")
 record=data.get("measurement_record",{})
 if filled and not all(record.get(k) not in (None,"") for k in ("sample_id","test_date","method","raw_data_uri")):
  errors.append("filled measurements require sample_id, test_date, method and raw_data_uri")
 report={"track":"H2","input":os.path.abspath(a.input),"filled_numeric_fields":filled,
  "valid":not errors,"errors":errors,
  "solver_rerun_ready":False,
  "solver_rerun_status":"BLOCKED_NO_VERIFIED_MATERIAL_ADAPTER",
  "reason":"The current S-v2 solver has no validated mapping for film thickness, burst pressure, static/dynamic friction and leakage. Do not claim measured data were consumed by a rerun.",
  "next_step":"Implement and independently review a unit-tested adapter for each field before enabling automatic solver rerun.",
  "frozen_input_modified":False}
 with open(a.out,"w",encoding="utf-8") as f:json.dump(report,f,indent=2,ensure_ascii=False)
 print(json.dumps(report,ensure_ascii=False))
 if errors:raise SystemExit(2)
if __name__=="__main__":main()
