#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Validate H2 measurement records; never inject measurements into the S-v2 solver."""
import argparse,json,math,os
FIELDS=("film_thickness_mm","onset_pressure_kPa_gauge","burst_pressure_kPa_gauge","static_friction","dynamic_friction","leakage_rate_L_min","areal_density_g_m2")
ENUMS={"counterface":{"film_film","film_GFRP"},"leakage_method":{"pressure_decay","volumetric_flow","bubble_count","other"},"burst_location":{"seam","body","fitting"},"onset_method":{"first_everting","prewrinkle_then_everting"}}
def finite_nonnegative(v):return isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) and v>=0
def main():
 p=argparse.ArgumentParser();p.add_argument("--input",required=True,help="filled copy of r71_h2_param_schema.json");p.add_argument("--out",default="r71_h2_validation.json");a=p.parse_args()
 with open(a.input,encoding="utf-8") as f:data=json.load(f)
 errors=[];filled=0
 for material in ("LDPE","TPU"):
  values=data.get("materials",{}).get(material,{})
  if not isinstance(values,dict):errors.append(material+" must be an object");continue
  for key in FIELDS:
   v=values.get(key)
   if v is None:continue
   filled+=1
   if not finite_nonnegative(v):errors.append(material+"."+key+" must be finite and non-negative")
   if key in ("static_friction","dynamic_friction") and finite_nonnegative(v) and v>2:errors.append(material+"."+key+" outside schema range [0,2]")
  onset=values.get("onset_pressure_kPa_gauge");burst=values.get("burst_pressure_kPa_gauge")
  if finite_nonnegative(onset) and finite_nonnegative(burst) and onset>=burst:errors.append(material+" onset pressure must be below burst pressure")
  friction=values.get("static_friction") is not None or values.get("dynamic_friction") is not None
  ft=values.get("friction_test") or {}
  if not isinstance(ft,dict):errors.append(material+".friction_test must be an object");ft={}
  if friction:
   if ft.get("counterface") not in ENUMS["counterface"]:errors.append(material+".friction_test.counterface must be one of "+str(sorted(ENUMS["counterface"])))
   if not isinstance(ft.get("orientation"),str) or not ft.get("orientation","").strip():errors.append(material+".friction_test.orientation is required")
   if not finite_nonnegative(ft.get("normal_load_N")):errors.append(material+".friction_test.normal_load_N must be finite and non-negative")
  if values.get("leakage_rate_L_min") is not None:
   lt=values.get("leakage_test") or {}
   if not isinstance(lt,dict):errors.append(material+".leakage_test must be an object");lt={}
   if not finite_nonnegative(lt.get("test_pressure_kPa")):errors.append(material+".leakage_test.test_pressure_kPa is required and non-negative")
   if lt.get("method") not in ENUMS["leakage_method"]:errors.append(material+".leakage_test.method is invalid")
  if values.get("burst_pressure_kPa_gauge") is not None and values.get("burst_location") not in ENUMS["burst_location"]:
   errors.append(material+".burst_location must be seam/body/fitting when burst pressure is measured")
  if values.get("onset_pressure_kPa_gauge") is not None and values.get("onset_method") not in ENUMS["onset_method"]:
   errors.append(material+".onset_method must identify first-everting or prewrinkle-then-everting")
 record=data.get("measurement_record",{})
 if not isinstance(record,dict):errors.append("measurement_record must be an object");record={}
 if filled and not all(record.get(k) not in (None,"") for k in ("sample_id","test_date","method","raw_data_uri")):
  errors.append("filled measurements require sample_id, test_date, method and raw_data_uri")
 report={"track":"H2","input":os.path.abspath(a.input),"filled_numeric_fields":filled,"valid":not errors,"errors":errors,
  "solver_rerun_ready":False,"solver_rerun_status":"BLOCKED_NO_VERIFIED_MATERIAL_ADAPTER",
  "reason":"Schema validation is not solver integration; no calibrated adapter maps these measured values into the S-v2 model.",
  "next_step":"Implement and independently review unit-tested adapters before any rerun may claim to consume measured data.",
  "frozen_input_modified":False}
 with open(a.out,"w",encoding="utf-8") as f:json.dump(report,f,indent=2,ensure_ascii=False)
 print(json.dumps(report,ensure_ascii=False))
 if errors:raise SystemExit(2)
if __name__=="__main__":main()
