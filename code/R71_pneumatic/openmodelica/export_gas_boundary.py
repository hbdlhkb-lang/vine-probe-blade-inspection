#!/usr/bin/env python3
# Normalize OpenModelica SI output and explicitly audit unit conversions.
import csv, math, sys
src=sys.argv[1] if len(sys.argv)>1 else "R71GasCircuit_res.csv"
dst=sys.argv[2] if len(sys.argv)>2 else "R71_gas_boundary.csv"
aliases={"time_s":"time","p_gauge_Pa":"pGauge","p_absolute_Pa":"pAbs",
         "mdot_kg_s":"mDot","v_growth_m_s":"vGrowth","Tgas_K":"Tgas"}
with open(src,"r",newline="",encoding="utf-8-sig") as f:
    r=csv.DictReader(f)
    if not r.fieldnames: raise SystemExit("Missing OpenModelica CSV header")
    for k,v in aliases.items():
        if v not in r.fieldnames: raise SystemExit("Missing column %s; got %s"%(v,r.fieldnames))
    rows=[]
    for line,row in enumerate(r,2):
        vals={k:float(row[v]) for k,v in aliases.items()}
        if not all(math.isfinite(x) for x in vals.values()): raise SystemExit("Non-finite value at CSV line %d"%line)
        if vals["time_s"]<0 or vals["p_absolute_Pa"]<=0 or vals["Tgas_K"]<=0 or vals["mdot_kg_s"]<0 or vals["v_growth_m_s"]<0:
            raise SystemExit("Out-of-range SI value at CSV line %d"%line)
        if abs(vals["p_absolute_Pa"]-vals["p_gauge_Pa"]-101325.0)>max(5.0,1e-4*vals["p_absolute_Pa"]):
            raise SystemExit("Absolute/gauge pressure mismatch at CSV line %d"%line)
        vals["mdot_tonne_s"]=vals["mdot_kg_s"]/1000.0
        rows.append(vals)
if len(rows)<2 or rows[0]["time_s"]>1e-9 or rows[-1]["time_s"]<20.69:
    raise SystemExit("Expected 0..20.7s history")
if any(rows[i+1]["time_s"]<=rows[i]["time_s"] for i in range(len(rows)-1)):
    raise SystemExit("Time column must be strictly increasing")
with open(dst,"w",newline="",encoding="utf-8") as f:
    cols=list(aliases.keys())+["mdot_tonne_s"]
    w=csv.DictWriter(f,fieldnames=cols); w.writeheader()
    for row in rows: w.writerow({k:row[k] for k in cols})
print("Wrote",dst,len(rows),"samples; SI pressure [Pa abs/gauge], Tgas [K], mdot [kg/s and tonne/s].")
print("Abaqus N-mm-tonne-s uses mass flow in tonne/s; inlet temperature remains the explicit 293.15 K assumption.")
