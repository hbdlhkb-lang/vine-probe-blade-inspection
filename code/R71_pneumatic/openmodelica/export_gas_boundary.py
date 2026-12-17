#!/usr/bin/env python3
# R71 v0.3. Normalize OpenModelica output; no missing columns are inferred.
import csv,sys
src=sys.argv[1] if len(sys.argv)>1 else "R71GasCircuit_res.csv"
dst=sys.argv[2] if len(sys.argv)>2 else "R71_gas_boundary.csv"
aliases={"time_s":"time","p_gauge_Pa":"pGauge","p_absolute_Pa":"pAbs","mdot_kg_s":"mDot","v_growth_m_s":"vGrowth"}
with open(src,"r",newline="",encoding="utf-8-sig") as f:
 r=csv.DictReader(f)
 if not r.fieldnames: raise SystemExit("Missing OpenModelica CSV header")
 for k,v in aliases.items():
  if v not in r.fieldnames: raise SystemExit("Missing column %s; got %s"%(v,r.fieldnames))
 rows=[tuple(float(x[v]) for v in aliases.values()) for x in r]
if len(rows)<2 or rows[0][0]>1e-9 or rows[-1][0]<20.69: raise SystemExit("Expected 0..20.7s history")
with open(dst,"w",newline="",encoding="utf-8") as f:
 w=csv.writer(f); w.writerow(aliases.keys()); w.writerows(rows)
print("Wrote",dst,len(rows),"samples; one-way transfer only.")