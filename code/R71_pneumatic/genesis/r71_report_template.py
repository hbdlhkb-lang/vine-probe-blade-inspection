#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Generate mandatory R71 report boundary sections; output is a template, not a PASS report."""
import argparse,json,os
BOUNDARY={
 "included":["Concentrated-parameter gas-state closure (list exact pump curve and input revision).","Constrained centerline optimization and double-wall swept geometry.","Genesis virtual-camera rendering only when enabled in the recorded run.","Retraction must be labelled according to the exact implemented model: kinematic or simplified motor mock."],
 "not_included":["No pointwise material eversion under pressure/contact loads; not material-level eversion FEM.","No unimplemented full tube inertia, tension-structure bidirectional coupling, contact friction, or buckling.","A kinematic or simplified retraction mock must not be presented as validated flexible-body retraction dynamics.","Virtual-camera rendering is not real-camera calibration, measured MTF, or measured exposure blur."],
 "unmeasured_pending":["LDPE/TPU film thickness, onset pressure, burst pressure, static/dynamic friction and leakage rate: mark unmeasured fields as pending.","Actual pump/tubing pressure-flow and leakage boundary: pending bench measurement unless traceable data is attached.","Real camera FOV, depth of field and 1 m image acceptance threshold: pending measurement."],
 "reference_boundary":"Repositories without an explicit LICENSE are method/algorithm comparisons only. Do not copy, package, lightly modify or redistribute their source. Publications must distinguish cited literature methods, clean-room independent reimplementation comparisons, and this project's own baseline."
}
def main():
 p=argparse.ArgumentParser();p.add_argument("--out",default="r71_report_boundary");p.add_argument("--run-id",default="UNSET");p.add_argument("--track",choices=["S-v1","S-v2","H1","H2"],default="S-v2");a=p.parse_args()
 os.makedirs(a.out,exist_ok=True)
 payload={"run_id":a.run_id,"track":a.track,"status":"TEMPLATE_NOT_AN_ACCEPTANCE_RESULT","boundary":BOUNDARY,"measured_values":{},"solver_metrics":{},"artifacts":[]}
 with open(os.path.join(a.out,"r71_report_boundary.json"),"w",encoding="utf-8") as f:json.dump(payload,f,indent=2,ensure_ascii=False)
 sections=[]
 for key,title in [("included","Included"),("not_included","Not included"),("unmeasured_pending","Unmeasured / pending measurement")]:
  sections.append("### "+title+"\n"+"\n".join("- "+x for x in BOUNDARY[key]))
 md="# R71 Run Report — "+a.track+"\n\n- Run ID: "+a.run_id+"\n- Status: TEMPLATE_NOT_AN_ACCEPTANCE_RESULT\n\n## Boundary / Limitations (mandatory)\n\n"+"\n\n".join(sections)+"\n\n### Literature and license boundary\n"+BOUNDARY["reference_boundary"]+"\n\n## Measured values\nFill only with traceable bench measurements; otherwise write pending.\n\n## Solver metrics\nFill from machine-generated run outputs; do not hand-invent PASS values.\n"
 with open(os.path.join(a.out,"r71_report_boundary.md"),"w",encoding="utf-8") as f:f.write(md)
 print(os.path.abspath(a.out))
if __name__=="__main__":main()
