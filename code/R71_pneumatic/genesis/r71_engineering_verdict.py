#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Base engineering gates plus optional L1 working-mechanism gates; never issues PASS."""
from __future__ import annotations
import argparse,json
from pathlib import Path
PROJECT={"onset_factor":1.2,"motor_torque_factor":2.0,
         "note":"project-defined screening factors, not GB/ISO/ASME requirements"}
def evaluate(d):
    m=d.get("measured",{});eid=m.get("evidence_id")
    evidence=d.get("evidence",{})
    plan_id=evidence.get("test_plan_id")
    def row(name,val,threshold,formula,required,note,op="ge",extra_missing=()):
        missing=[k for k in required if m.get(k) is None]
        missing.extend(k for k in extra_missing if not evidence.get(k))
        if op=="ge_positive_margin" and threshold is not None and threshold<=0:
            missing.append("required_clearance_margin_m must be > 0")
        if not eid: missing.append("evidence_id")
        if val is None or threshold is None or missing: status="BLOCKED"
        else:
            passed={"ge":val>=threshold,"le":val<=threshold,"gt":val>threshold,"ge_positive_margin":threshold>0 and val>=threshold}[op]
            status="SCREENING" if passed else "FAIL"
        return {"criterion":name,"status":status,"evidence_level":"L1","value":val,
                "threshold":threshold,"formula":formula,"missing_evidence":missing,
                "evidence_id":eid,"test_plan_id":plan_id,"threshold_note":note}
    a=d.get("onset",{});v=(a.get("available_gauge_pa",0)/a["measured_onset_pa"]) if a.get("measured_onset_pa") else None
    b=d.get("flow",{});q=(b.get("measured_flow_m3_s",0)/b["growth_demand_m3_s"]) if b.get("growth_demand_m3_s") else None
    c=d.get("tip",{});t=(c.get("pressure_pa",0)*c.get("tip_area_m2",0)/c["measured_resistance_n"]) if c.get("measured_resistance_n") else None
    e=d.get("reel",{});r=(e.get("motor_torque_nm",0)/e["tau_required_nm"]) if e.get("tau_required_nm") else None
    f=d.get("clearance",{});g=d.get("film",{});h=d.get("retraction",{});i=d.get("leak",{})
    vals=[
      row("起翻压力充足性",v,PROJECT["onset_factor"],"available_gauge_pa / measured_onset_pa",["onset_pressure_pa"],"项目自定1.2筛查系数"),
      row("泵流量—生长闭合",q,1.0,"measured_flow_m3_s / growth_demand_m3_s",["pump_flow_curve_id"],"实测泵曲线"),
      row("尖端推力/阻力",t,1.0,"pressure_pa * tip_area_m2 / measured_resistance_n",["tip_resistance_test_id"],"实测阻力"),
      row("卷盘电机转矩裕度",r,PROJECT["motor_torque_factor"],"motor_torque_nm / tau_required_nm",["k_pack","mu","plastic_yield_pa"],"项目自定2.0筛查系数"),
      row("变截面通过性",f.get("minimum_measured_clearance_m"),evidence.get("required_clearance_margin_m"),"minimum_measured_clearance_m >= required_clearance_margin_m > 0",["cad_revision","clearance_measurement_id"],"要求正的净空余量，并由 evidence 中的试验方案 ID 绑定","ge_positive_margin",("test_plan_id","required_clearance_margin_m")),
      row("膜材强度",(g.get("measured_allowable_stress_pa",0)/g["peak_stress_pa"]) if g.get("peak_stress_pa") else None,1.0,"allowable_stress / peak_stress",["material_batch_id","tensile_test_id"],"材料拉伸试验"),
      row("回收完整性",(h.get("measured_recovered_length_m",0)/h["initial_deployed_length_m"]) if h.get("initial_deployed_length_m") else None,1.0,"recovered_length / initial_deployed_length",["retraction_test_id"],"全行程实测"),
      row("泄漏保压",(i.get("final_pressure_pa",0)/i["initial_pressure_pa"]) if i.get("initial_pressure_pa") else None,i.get("minimum_retention_ratio"),"final_pressure / initial_pressure",["leak_test_id"],"试验方案给定保压阈值；必须绑定 evidence.test_plan_id","ge",("test_plan_id",))]
    # Optional five-gate L1 working-mechanism bundle. PASS is prohibited at this evidence level.
    wm=d.get("working_mechanism")
    if isinstance(wm,dict):
        for item in wm.get("criteria",[]):
            raw_status=item.get("status","BLOCKED")
            status=raw_status if raw_status in ("FAIL","BLOCKED","SCREENING") else "BLOCKED"
            vals.append({
                "criterion":"机构级-"+str(item.get("criterion","unnamed")),
                "status":status,"evidence_level":"L1",
                "value":item.get("values",item.get("rows")),
                "threshold":None,"formula":item.get("formulas",{}),
                "missing_evidence":item.get("missing_evidence",[]),
                "evidence_id":None,"test_plan_id":None,
                "threshold_note":item.get("rule",item.get("disclaimer","L1 screening only; no PASS")),
            })
    overall="FAIL" if any(x["status"]=="FAIL" for x in vals) else ("BLOCKED" if any(x["status"]=="BLOCKED" for x in vals) else "SCREENING")
    return {"overall_status":overall,"evidence_level":"L1",
      "evidence_label":"reduced-order centerline physical representation",
      "threshold_policy":PROJECT,"measured_fields":{k:m.get(k) for k in ("k_pack","mu","plastic_yield_pa","evidence_id")},
      "rules":["This L1 gate emits SCREENING, FAIL, or BLOCKED only; it never emits PASS.",
               "A BLOCKED item cannot be promoted to PASS.","Missing measurement provenance blocks the criterion.",
               "The five working-mechanism gates accept only FAIL, BLOCKED, or SCREENING; PASS is prohibited."],
      "criteria":vals}
def markdown(r):
    s=["# R71 engineering verdict",f"Overall: **{r['overall_status']}**","",
       "|判据|状态|数值|阈值|公式|缺失证据|","|---|---|---:|---:|---|---|"]
    for x in r["criteria"]:s.append("|"+"|".join(str(x[k]) for k in ("criterion","status","value","threshold","formula"))+"|"+", ".join(x["missing_evidence"])+"|")
    return "\n".join(s)+"\n"
def main():
    p=argparse.ArgumentParser();p.add_argument("--input",required=True);p.add_argument("--out",default="r71_verdict.json");a=p.parse_args()
    r=evaluate(json.loads(Path(a.input).read_text(encoding="utf-8")))
    Path(a.out).write_text(json.dumps(r,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    Path(a.out).with_suffix(".md").write_text(markdown(r),encoding="utf-8")
    print(json.dumps({"overall_status":r["overall_status"],"criteria":len(r["criteria"])}))
if __name__=="__main__":main()
