#!/usr/bin/env python
# R71 v0.3. Abaqus odbAccess post-processor; signed axial displacement retained.
from __future__ import print_function
import os,sys,csv,json
from odbAccess import openOdb
def main():
 if len(sys.argv)<2: raise RuntimeError("Usage: abaqus python extract_r71_odb.py job.odb")
 path=sys.argv[1]; odb=openOdb(path=path,readOnly=True); step=odb.steps[list(odb.steps.keys())[-1]]
 rows=[]; hist={}\n tipset=odb.rootAssembly.nodeSets["TIP"]
 for rn,reg in step.historyRegions.items():
  for k,h in reg.historyOutputs.items():
   if k.upper() in ("ALLIE","ALLAE","ALLKE","ALLWK","PCAV","CVOL","CMASS","MINFL"):
    hist[k]=[(float(t),float(v)) for t,v in h.data]
 for i,fr in enumerate(step.frames):
  row={"frame":i,"time_s":float(fr.frameValue)}
  for key in ("S","LE","PEEQ","CPRESS","CDISP","U"):
   if key not in fr.fieldOutputs: row[key+"_available"]=False; continue
   vals=fr.fieldOutputs[key].values; row[key+"_available"]=True
   if key=="S":
    q=[float(v.minPrincipal) for v in vals if hasattr(v,"minPrincipal")]; row["S_min_principal_min_MPa"]=min(q) if q else None
   elif key=="PEEQ":
    q=[float(v.data) for v in vals]; row["PEEQ_max"]=max(q) if q else None
   elif key=="CPRESS":
    q=[float(v.data) for v in vals]; row["CPRESS_max_MPa"]=max(q) if q else None
   elif key=="U":
    q=[float(v.data[0]) for v in vals]; row["U1_min_signed_mm"]=min(q) if q else None; row["U1_max_signed_mm"]=max(q) if q else None
  rows.append(row)
 def ratio(num,den):
  if num not in hist or den not in hist: return None
  d=dict(hist[den]); q=[abs(v)/abs(d[t]) for t,v in hist[num] if t in d and abs(d[t])>1e-12]
  return max(q) if q else None
 ke=ratio("ALLKE","ALLIE"); ae=ratio("ALLAE","ALLIE")\n positive=[r for r in rows if r.get("tip_U1_max_signed_mm") is not None and r["tip_U1_max_signed_mm"]>0]\n first_positive=positive[0] if positive else None\n pcav=hist.get("PCAV",[])\n onset_p=None\n if first_positive and pcav:\n  tt=first_positive["time_s"]; onset_p=min(pcav,key=lambda z:abs(z[0]-tt))[1]*1000.0
 result={"parameter_version":"v0.3","odb":os.path.basename(path),"frames":len(rows),
  "max_ALLKE_ALLIE":ke,"max_ALLAE_ALLIE":ae,
  "quasi_static_pass":bool(ke is not None and ae is not None and ke<.05 and ae<.05),
  "preferred_below_2pct":bool(ke is not None and ae is not None and ke<.02 and ae<.02),
  "energy_missing_means_fail":True,"tip_progression_mm":(positive[-1]["tip_U1_max_signed_mm"] if positive else 0.0),"first_positive_tip_time_s":(first_positive["time_s"] if first_positive else None),"onset_pressure_kPa_gauge":onset_p,"history":hist,"field_rows":rows}
 stem=os.path.splitext(path)[0]
 with open(stem+"_R71_post.json","w") as f: json.dump(result,f,indent=2)
 with open(stem+"_R71_fields.csv","w",newline="") as f:
  keys=sorted(set(k for r in rows for k in r)); w=csv.DictWriter(f,fieldnames=keys); w.writeheader(); w.writerows(rows)
 odb.close(); print(json.dumps({k:v for k,v in result.items() if k not in ("history","field_rows")},indent=2))
if __name__=="__main__": main()