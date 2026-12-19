#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Generate R71 report boundary sections and a source/input provenance manifest."""
import argparse,hashlib,json,os,subprocess
from pathlib import Path
BOUNDARY={
 "included":["Concentrated-parameter gas-state closure (record pump curve and input revision).","Constrained centerline optimization and double-wall swept geometry.","Genesis virtual-camera rendering only when enabled in the recorded run.","Retraction is solved using lumped DC-motor dynamics (voltage/current/torque/line speed/tension); trigger remains time-phased, tension parameters await bench calibration."],
 "not_included":["No pointwise material eversion under pressure/contact loads; not material-level eversion FEM.","No validated material/contact friction or buckling model unless explicitly evidenced.","Retraction does not include spool-layer build-up or gear backlash; time-phased trigger is not a physical condition trigger.","Virtual-camera rendering is not real-camera calibration, measured MTF, or measured exposure blur."],
 "unmeasured_pending":["LDPE/TPU film thickness, onset/burst pressure, friction and leakage: pending traceable bench measurement.","Retraction line-tension parameters: order-of-magnitude assumptions pending H2 bench calibration.","Actual pump/tubing pressure-flow and leakage boundary: pending bench measurement unless traceable data is attached.","Real camera FOV, depth of field and 1 m image acceptance threshold: pending measurement."],
 "reference_boundary":"Repositories without an explicit LICENSE are method/algorithm comparisons only. Do not copy, package, lightly modify or redistribute their source. Publications must distinguish cited literature methods, clean-room independent reimplementation comparisons, and this project's own baseline."
}
def sha256(path):
 h=hashlib.sha256()
 with open(path,"rb") as f:
  for b in iter(lambda:f.read(1024*1024),b""):h.update(b)
 return h.hexdigest()
def git_sha(root):
 try:
  return subprocess.check_output(["git","-C",str(root),"rev-parse","HEAD"],stderr=subprocess.DEVNULL,text=True).strip()
 except Exception:return "UNKNOWN"
def main():
 p=argparse.ArgumentParser();p.add_argument("--out",default="r71_report_boundary");p.add_argument("--run-id",default="UNSET");p.add_argument("--track",choices=["S-v1","S-v2","H1","H2"],default="S-v2");p.add_argument("--params",default=None);a=p.parse_args()
 script=Path(__file__).resolve();root=script.parents[3];params=Path(a.params).resolve() if a.params else root/"code"/"R71_pneumatic"/"r71_params_v0_3.json"
 os.makedirs(a.out,exist_ok=True);source_sha=git_sha(root);input_sha=sha256(params) if params.is_file() else "NOT_FOUND"
 payload={"run_id":a.run_id,"track":a.track,"git_sha":source_sha,"input_params_path":str(params),"input_params_sha256":input_sha,
  "status":"TEMPLATE_NOT_AN_ACCEPTANCE_RESULT","boundary":BOUNDARY,"measured_values":{},"solver_metrics":{},"artifacts":[]}
 out=Path(a.out)
 with open(out/"r71_report_boundary.json","w",encoding="utf-8") as f:json.dump(payload,f,indent=2,ensure_ascii=False)
 manifest={"run_id":a.run_id,"track":a.track,"source_git_sha":source_sha,"input":{"path":str(params),"sha256":input_sha},
  "report_file":"r71_report_boundary.json","status":"PROVENANCE_ONLY_NOT_ACCEPTANCE"}
 with open(out/"manifest.json","w",encoding="utf-8") as f:json.dump(manifest,f,indent=2,ensure_ascii=False)
 sections=[]
 for key,title in [("included","Included"),("not_included","Not included"),("unmeasured_pending","Unmeasured / pending measurement")]:
  sections.append("### "+title+"\n"+"\n".join("- "+x for x in BOUNDARY[key]))
 md="# R71 Run Report — "+a.track+"\n\n- Run ID: "+a.run_id+"\n- Git SHA: "+source_sha+"\n- Input params SHA-256: "+input_sha+"\n- Status: TEMPLATE_NOT_AN_ACCEPTANCE_RESULT\n\n## Boundary / Limitations (mandatory)\n\n"+"\n\n".join(sections)+"\n\n### Literature and license boundary\n"+BOUNDARY["reference_boundary"]+"\n\n## Measured values\nFill only with traceable bench measurements; otherwise write pending.\n\n## Solver metrics\nFill from machine-generated run outputs; do not hand-invent PASS values.\n"
 with open(out/"r71_report_boundary.md","w",encoding="utf-8") as f:f.write(md)
 print(json.dumps({"out":str(out.resolve()),"git_sha":source_sha,"input_params_sha256":input_sha,"manifest":str((out/"manifest.json").resolve())},ensure_ascii=False))
if __name__=="__main__":main()
