#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""S-v2 one-step sensitivity screening; never edits the frozen Thomas 1620 input."""
from __future__ import annotations
import argparse,csv,json,os
import numpy as np
import r71_genesis_vine_system as V

def gaps(nodes,obs):
    lower=float(np.min(nodes[:,1]-(V.LOWER_Y+2*V.R_OUT)))
    web=float(np.min(V.WEB_Z-np.abs(nodes[:,2])-V.R_OUT))
    og=[np.linalg.norm(nodes-np.array([o["x"],o["y"],o["z"]]),axis=1)-o["r"]-V.R_OUT for o in obs]
    obstacle=float(min(np.min(x) for x in og)) if og else None
    return lower,web,obstacle,min([lower,web]+([] if obstacle is None else [obstacle]))

def case(name,value,bend=1.0,pump=1.0,dz=0.0,mu=None):
    nodes=V.initial_centerline()
    obs=[{"x":.62,"y":V.LOWER_Y+.004,"z":dz,"r":.004},
         {"x":1.10,"y":V.LOWER_Y+.006,"z":.008+dz,"r":.006},
         {"x":1.65,"y":V.LOWER_Y+.003,"z":-.006+dz,"r":.0035}]
    q0=V.Q0_L_MIN; V.Q0_L_MIN=q0*pump
    try:
        gas=V.GasState(V.V0*V.P_ATM/(V.R_AIR*V.T_GAS),V.V0,V.P_ATM); dl=0.0
        for _ in range(50):
            gas,inc,_,_=V.advance_gas(gas,.02); dl+=inc
        solved,info=V.solve_centerline(nodes,dl,1.0,obs,bend_scale=bend)
    finally: V.Q0_L_MIN=q0
    lo,we,ob,mi=gaps(solved,obs)
    return {"parameter":name,"value":value,"bend_weight_scale":bend,"pump_flow_scale":pump,
      "obstacle_offset_m":dz,"mu_wall":mu,"mu_coupled_to_centerline":False,
      "growth_increment_m":float(dl),"solver_success":bool(info["qp_ok"]),
      "solver_status":info["status"],"iterations":info.get("nit"),"objective":info.get("objective"),
      "min_lower_wall_gap_m":lo,"min_web_gap_m":we,"min_obstacle_gap_m":ob,
      "minimum_gap_m":mi,"message":info["message"]}

def main():
    p=argparse.ArgumentParser();p.add_argument("--out",default="r71_sensitivity_out");a=p.parse_args()
    os.makedirs(a.out,exist_ok=True); rows=[]
    for x in (.5,1.,2.): rows.append(case("equivalent_bend_weight_scale",x,bend=x))
    for x in (0.,.2,.3,.4,.8): rows.append(case("wall_friction_mu",x,mu=x))
    for x in (.85,1.,1.15): rows.append(case("pump_flow_scale",x,pump=x))
    for x in (-.01,0.,.01): rows.append(case("obstacle_lateral_offset_m",x,dz=x))
    report={"track":"S-v2","model":"concentrated gas state + constrained centerline optimization",
      "scan":"independent one-step screening after 1.0 s gas preconditioning",
      "pump_baseline":"Thomas 1620 Q=max(0,16.5-11.25*p_bar) L/min; frozen baseline unchanged",
      "limitations":["bend scale changes a numerical smoothing weight, not calibrated EI or physical bending moment",
        "mu is recorded but not coupled to this centerline solver; no friction sensitivity conclusion",
        "pump scale applies only in-memory to scan cases; frozen input is not modified",
        "obstacle offsets are scenario perturbations, not measured CAD"],
      "cases":rows,"converged_cases":sum(r["solver_success"] for r in rows),"total_cases":len(rows)}
    with open(os.path.join(a.out,"r71_sensitivity_scan.json"),"w",encoding="utf-8") as f:json.dump(report,f,indent=2,ensure_ascii=False)
    with open(os.path.join(a.out,"r71_sensitivity_scan.csv"),"w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print(json.dumps({"converged":report["converged_cases"],"total":len(rows),"out":a.out}))
if __name__=="__main__":main()
