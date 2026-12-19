#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Variable-radius R71 reel mechanics. Missing calibration blocks motion; no guessed recovery."""
from __future__ import annotations
from dataclasses import dataclass
import json, math
from pathlib import Path
from typing import Optional

A_WOUND_M2 = 36.6e-6
DEFAULT_CORE_RADIUS_M = 0.030  # inherited scene geometry only; not a calibrated reel dimension

@dataclass
class SpoolCalibration:
    core_radius_m: float = DEFAULT_CORE_RADIUS_M
    width_m: Optional[float] = None
    k_pack: Optional[float] = None
    mu: Optional[float] = None
    capstan_wrap_angle_rad: Optional[float] = None
    plastic_yield_pa: Optional[float] = None
    film_width_m: Optional[float] = None
    film_thickness_m: Optional[float] = None
    spool_inertia_kg_m2: Optional[float] = None
    motor_torque_limit_nm: Optional[float] = None
    viscous_drag_nms: float = 0.0
    a_wound_m2: float = A_WOUND_M2
    source_note: str = "Only core radius inherited from existing scene; other values require measurement"

    @classmethod
    def from_json(cls, path):
        data=json.loads(Path(path).read_text(encoding="utf-8"))
        allowed=set(cls.__dataclass_fields__)
        return cls(**{k:v for k,v in data.items() if k in allowed})

    def missing(self):
        keys=("width_m","k_pack","mu","capstan_wrap_angle_rad","plastic_yield_pa","film_width_m",
              "film_thickness_m","spool_inertia_kg_m2","motor_torque_limit_nm")
        missing=[k for k in keys if getattr(self,k) is None]
        for k in keys:
            v=getattr(self,k)
            if v is not None and (not math.isfinite(float(v)) or float(v)<=0):
                missing.append(k+"(must_be_positive)")
        return sorted(set(missing))

    @property
    def calibrated(self):
        return not self.missing()

@dataclass
class SpoolState:
    wound_length_m: float = 0.0
    theta_rad: float = 0.0
    omega_rad_s: float = 0.0
    alpha_rad_s2: float = 0.0
    total_paid_out_m: float = 0.0
    total_taken_up_m: float = 0.0

def wound_radius_m(state, cal):
    """r(L)=sqrt(r_core^2+k_pack*L*A_wound/(pi*w)); None until geometry is measured."""
    if cal.width_m is None or cal.k_pack is None:
        return None
    if cal.width_m<=0 or cal.k_pack<=0 or state.wound_length_m<0:
        raise ValueError("invalid spool geometry")
    return math.sqrt(cal.core_radius_m**2+
        cal.k_pack*state.wound_length_m*cal.a_wound_m2/(math.pi*cal.width_m))

def tension_ledger(pressure_pa, pressure_area_m2, state, cal):
    """Force terms are N; J*alpha remains a separate N*m term (dimensional consistency)."""
    if pressure_pa<0 or pressure_area_m2<=0:
        raise ValueError("invalid pressure or effective pressure area")
    r=wound_radius_m(state,cal)
    missing=cal.missing()
    if r is None:
        missing += [k for k in ("width_m","k_pack") if k not in missing]
    if missing:
        return {"status":"BLOCKED","evidence_level":"L1","missing_calibration":sorted(set(missing)),
                "radius_m":r,"T_residual_N":pressure_pa*pressure_area_m2/2,
                "T_bend_N":None,"T_capstan_N":None,"T_line_N":None,
                "inertia_torque_Nm":None,"tau_load_Nm":None,"tau_required_Nm":None,"tau_margin_Nm":None}
    m_bend=cal.plastic_yield_pa*cal.film_width_m*cal.film_thickness_m**2/4
    t_res=pressure_pa*pressure_area_m2/2
    t_bend=m_bend/r
    # Capstan: Tout/Tin=exp(mu*theta); report friction increment.
    t_cap=(t_res+t_bend)*math.expm1(cal.mu*cal.capstan_wrap_angle_rad)
    t_line=t_res+t_bend+t_cap
    inertia=cal.spool_inertia_kg_m2*state.alpha_rad_s2
    tau_required=r*t_line+inertia
    return {"status":"SCREENING","evidence_level":"L1","missing_calibration":[],
            "radius_m":r,"M_bend_Nm":m_bend,"T_residual_N":t_res,
            "T_bend_N":t_bend,"T_capstan_N":t_cap,"T_line_N":t_line,
            "inertia_torque_Nm":inertia,"tau_load_Nm":r*t_line,"tau_required_Nm":tau_required,
            "tau_margin_Nm":cal.motor_torque_limit_nm-tau_required}

def pay_out(state, requested_length_m, cal):
    """Passive-unwind assumption: no tension, brake/holding torque, or slip equilibrium is solved."""
    if requested_length_m<0: raise ValueError("requested payout must be non-negative")
    if not cal.calibrated or wound_radius_m(state,cal) is None:
        return state,{"status":"BLOCKED","paid_out_m":0.0,
                      "missing_calibration":cal.missing(),
                      "radius_m":wound_radius_m(state,cal)}
    paid=min(requested_length_m,state.wound_length_m)
    remaining=paid; wound=state.wound_length_m; theta=state.theta_rad
    while remaining>1e-12:
        r=wound_radius_m(SpoolState(wound_length_m=wound),cal)
        ds=min(remaining,max(1e-8,r*0.005))
        theta-=ds/r; wound-=ds; remaining-=ds
    ns=SpoolState(wound,theta,state.omega_rad_s,state.alpha_rad_s2,
                  state.total_paid_out_m+paid,state.total_taken_up_m)
    return ns,{"status":"SCREENING","paid_out_m":paid,
               "radius_m":wound_radius_m(ns,cal),"theta_rad":theta}

def take_up(state,dt,pressure_pa,pressure_area_m2,cal):
    """Torque-limited winding; no fixed radius or prescribed linear retraction speed."""
    if dt<=0: raise ValueError("dt must be positive")
    ledger=tension_ledger(pressure_pa,pressure_area_m2,state,cal)
    if ledger["status"]=="BLOCKED":
        return state,{**ledger,"taken_up_m":0.0}
    tau_net=cal.motor_torque_limit_nm-ledger["tau_load_Nm"]-cal.viscous_drag_nms*state.omega_rad_s
    if tau_net<=0:
        return state,{**ledger,"status":"BLOCKED","taken_up_m":0.0,
                      "block_reason":"motor torque does not exceed load"}
    alpha=tau_net/cal.spool_inertia_kg_m2
    omega=max(0.0,state.omega_rad_s+alpha*dt)
    dtheta=.5*(state.omega_rad_s+omega)*dt
    wound=state.wound_length_m; theta=state.theta_rad; remaining=dtheta; taken=0.0
    while remaining>1e-12:
        r=wound_radius_m(SpoolState(wound_length_m=wound),cal)
        ds=min(remaining*r,max(1e-8,r*.005))
        wound+=ds; theta+=ds/r; taken+=ds; remaining-=ds/r
    ns=SpoolState(wound,theta,omega,alpha,state.total_paid_out_m,
                  state.total_taken_up_m+taken)
    return ns,{**ledger,"status":"SCREENING","taken_up_m":taken,
               "radius_after_m":wound_radius_m(ns,cal),"omega_rad_s":omega,
               "alpha_rad_s2":alpha,"tau_motor_Nm":cal.motor_torque_limit_nm}

def calibration_template():
    c=SpoolCalibration()
    data={k:getattr(c,k) for k in c.__dataclass_fields__}
    data["centerline"]={
        "line_density_kg_per_m":None,
        "axial_stiffness_n_m":30.0,"bend_stiffness_nm2":0.0001,
        "damping_n_s_m":0.03,"contact_stiffness_n_m":100.0,"mu_contact":0.2,
        "gravity_m_s2":9.81,"friction_v0_m_s":0.001,
        "min_segment_m":0.005,"max_segment_m":0.025,
        "parameter_provenance":{
            "line_density_kg_per_m":"REQUIRED_MEASUREMENT; null intentionally blocks physical mass accounting",
            "axial_stiffness_n_m":"ASSUMPTION_NOT_MEASURED; L1 screening coefficient only",
            "bend_stiffness_nm2":"ASSUMPTION_NOT_MEASURED; L1 screening coefficient only",
            "damping_n_s_m":"ASSUMPTION_NOT_MEASURED; L1 screening coefficient only",
            "contact_stiffness_n_m":"ASSUMPTION_NOT_MEASURED; L1 screening coefficient only",
            "mu_contact":"ASSUMPTION_NOT_MEASURED; L1 screening coefficient only",
            "gravity_m_s2":"standard gravitational acceleration assumption",
            "friction_v0_m_s":"numerical regularization scale; not measured",
            "min_segment_m":"numerical discretization choice",
            "max_segment_m":"numerical discretization choice"
        }
    }
    data["wall_y_m"]=None
    data["wall_z_m"]=None
    return data

if __name__=="__main__":
    import argparse
    p=argparse.ArgumentParser();p.add_argument("--template",action="store_true")
    p.add_argument("--out",default="r71_spool_calibration_template.json");a=p.parse_args()
    if a.template:
        Path(a.out).write_text(json.dumps(calibration_template(),indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
        print(a.out)
