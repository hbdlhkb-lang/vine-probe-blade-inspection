#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""L1 coupled DC motor / gearbox / variable-radius reel recovery.

No prescribed speed or time-distance curve is used. Electrical current, motor torque,
reflected inertia, line resistance and reel radius are integrated in one state loop.
Any catalog or assumption input keeps the engineering result fail-closed.
"""
from __future__ import annotations
import math
from copy import deepcopy
from r71_retraction_catalog import catalog_motor
from r71_spool_mechanism import SpoolCalibration, SpoolState, wound_radius_m, tension_ledger

GEARBOX_CATALOG = {
    "maxon_gpx22hp_111_1": {
        "model": "GPX22HP 111:1",
        "ratio": 111.0,
        "efficiency": 0.65,
        "max_output_torque_nm": 3.3,
        "source_type": "CATALOG_MANUAL",
        "doc_ref": "User-provided Muse catalog-check receipt; GPX22HP 111:1, efficiency 65%",
        "calibration_run_id": None,
        "note": "Catalog-only gearbox data; backlash and load-dependent efficiency are missing."
    }
}

def _valid(x):
    return x is not None and math.isfinite(float(x))

def simulate_coupled_retraction(cfg):
    model_name = cfg.get("motor_model", "maxon_dcx22l")
    motor = catalog_motor(model_name)
    gearbox_name = cfg.get("gearbox_model")
    gearbox = deepcopy(GEARBOX_CATALOG.get(gearbox_name)) if gearbox_name else {
        "model": "direct drive",
        "ratio": 1.0,
        "efficiency": 1.0,
        "source_type": "ASSUMPTION",
        "doc_ref": None,
        "calibration_run_id": None,
        "max_output_torque_nm": None,
        "note": "Direct-drive assumption; no gearbox selected."
    }
    if gearbox_name and gearbox is None:
        raise ValueError("unknown gearbox model; no unverified model may be introduced")
    ratio = float(gearbox["ratio"])
    eta = float(gearbox["efficiency"])
    cal_cfg = dict(cfg.get("spool_calibration", {}))
    cal = SpoolCalibration(**{k:v for k,v in cal_cfg.items()
        if k in SpoolCalibration.__dataclass_fields__})
    required = ["current_limit_a", "voltage_limit_v", "target_take_up_m",
        "duration_s", "dt_s", "pressure_pa", "pressure_area_m2"]
    missing = [k for k in required if not _valid(cfg.get(k))]
    missing += ["spool_calibration."+k for k in cal.missing()]
    resistance = cfg.get("line_resistance_n")
    resistance_prov = cfg.get("parameter_provenance", {}).get("line_resistance_n", "MISSING")
    if not _valid(resistance) or float(resistance) < 0:
        missing.append("line_resistance_n (contact/resistance feedback; no source supplied)")
    if missing:
        return {"status":"BLOCKED","evidence_level":"L1-CATALOG",
            "missing_inputs":sorted(set(missing)), "recovered_m":0.0,
            "motor_catalog":motor,"gearbox":gearbox,"telemetry":[]}
    dt=float(cfg["dt_s"]); duration=float(cfg["duration_s"])
    if dt<=0 or duration<=0 or cfg["current_limit_a"]<=0 or cfg["target_take_up_m"]<0:
        raise ValueError("invalid recovery controls")
    if cal.spool_inertia_kg_m2 is None:
        raise ValueError("spool inertia required")
    initial_length=float(cfg.get("initial_wound_length_m",0.0))
    state=SpoolState(wound_length_m=initial_length)
    target=initial_length+float(cfg["target_take_up_m"])
    kp=float(cfg.get("kp_v_per_m",12.0))
    ki=float(cfg.get("ki_v_per_m_s",1.0))
    kd=float(cfg.get("kd_v_s_per_m",0.15))
    integral=0.0; rows=[]; blocked_reason=None
    J_motor=float(motor["rotor_inertia_kg_m2"])
    J_spool=float(cal.spool_inertia_kg_m2)
    J_reflected=J_motor+J_spool/(ratio*ratio)
    viscous=float(cal.viscous_drag_nms)/(ratio*ratio)
    motor_substeps=max(1,int(cfg.get("motor_substeps_per_step",1)))
    h=dt/motor_substeps
    nsteps=int(math.ceil(duration/dt))
    for k in range(nsteps):
        r=wound_radius_m(state,cal)
        if r is None:
            blocked_reason="variable-radius reel geometry unavailable"; break
        remaining=target-state.wound_length_m
        if remaining<=1e-10: break
        integral=max(-2.0,min(2.0,integral+remaining*dt))
        line_speed=r*state.omega_rad_s
        voltage=max(0.0,min(float(cfg["voltage_limit_v"]),
            kp*remaining+ki*integral-kd*line_speed))
        last=None; stalled=False; step_taken=0.0
        for substep in range(motor_substeps):
            r=wound_radius_m(state,cal)
            omega_motor=state.omega_rad_s*ratio
            current=max(-float(cfg["current_limit_a"]),min(float(cfg["current_limit_a"]),
                (voltage-float(motor["ke_vs_rad"])*omega_motor)/
                float(motor["terminal_resistance_ohm"])))
            tau_motor=float(motor["kt_nm_a"])*current
            ledger=tension_ledger(float(cfg["pressure_pa"]),float(cfg["pressure_area_m2"]),state,cal)
            # Explicit prior-run resistance estimate remains a feedback load, not a bench measurement.
            ledger_force=ledger.get("T_line_N") if ledger.get("status")!="BLOCKED" else 0.0
            tension=max(float(resistance),float(ledger_force or 0.0))
            tau_line=r*tension
            tau_motor_load=tau_line/(ratio*eta)
            motor_continuous_limit=float(motor.get("rated_continuous_torque_nm",float("inf")))
            transmitted_motor_torque=min(tau_motor,motor_continuous_limit)
            gearbox_output_torque=transmitted_motor_torque*ratio*eta
            if gearbox.get("max_output_torque_nm") is not None:
                gearbox_output_torque=min(gearbox_output_torque,float(gearbox["max_output_torque_nm"]))
                transmitted_motor_torque=gearbox_output_torque/(ratio*eta)
            alpha_motor=(transmitted_motor_torque-tau_motor_load-viscous*omega_motor)/J_reflected
            if alpha_motor<=0.0:
                blocked_reason="motor torque does not exceed reflected load; torque margin reached zero"
                stalled=True
                last=(r,omega_motor,current,tau_motor,transmitted_motor_torque,gearbox_output_torque,
                      alpha_motor,tension,tau_line,tau_motor_load,ledger_force,ledger.get("status"))
                break
            alpha_spool=alpha_motor/ratio
            omega_next=max(0.0,state.omega_rad_s+alpha_spool*h)
            dtheta=0.5*(state.omega_rad_s+omega_next)*h
            wound=state.wound_length_m; rem=dtheta; taken=0.0
            while rem>1e-12:
                rr=wound_radius_m(SpoolState(wound_length_m=wound),cal)
                ds=min(rem*rr,max(1e-10,rr*0.002))
                wound+=ds; taken+=ds; rem-=ds/rr
            state=SpoolState(wound_length_m=wound,theta_rad=state.theta_rad+dtheta,
                omega_rad_s=omega_next,alpha_rad_s2=alpha_spool,
                total_paid_out_m=state.total_paid_out_m,
                total_taken_up_m=state.total_taken_up_m+taken)
            step_taken+=taken
            last=(r,omega_motor,current,tau_motor,transmitted_motor_torque,gearbox_output_torque,
                  alpha_motor,tension,tau_line,tau_motor_load,ledger_force,ledger.get("status"))
            if state.wound_length_m>=target: break
        if last is not None:
            (r,omega_motor,current,tau_motor,transmitted_motor_torque,gearbox_output_torque,
             alpha_motor,tension,tau_line,tau_motor_load,ledger_force,ledger_status)=last
            rows.append({"time_s":k*dt+(substep+1)*h,"voltage_v":voltage,"current_a":current,
                "motor_torque_nm":tau_motor,"transmitted_motor_torque_nm":transmitted_motor_torque,
                "gearbox_output_torque_nm":gearbox_output_torque,
                "motor_omega_rad_s":omega_motor,"gearbox_ratio":ratio,"gearbox_efficiency":eta,
                "spool_omega_rad_s":state.omega_rad_s,"alpha_motor_rad_s2":alpha_motor,
                "radius_m":r,"line_speed_m_s":r*state.omega_rad_s,
                "taken_up_step_m":step_taken,"total_taken_up_m":state.total_taken_up_m,
                "wound_length_m":state.wound_length_m,
                "line_tension_n":tension,"tau_line_load_nm":tau_line,
                "tau_motor_load_nm":tau_motor_load,
                "tau_margin_motor_nm":transmitted_motor_torque-tau_motor_load-viscous*omega_motor,
                "ledger_force_n":ledger_force,"ledger_status":ledger_status})
        if stalled or state.wound_length_m>=target: break
    recovered=state.wound_length_m-initial_length
    residual=state.wound_length_m-(initial_length+state.total_taken_up_m-state.total_paid_out_m)
    prov=cfg.get("parameter_provenance",{})
    required_measured=["line_resistance_n","k_pack","mu","plastic_yield_pa",
        "film_thickness_m","spool_inertia_kg_m2","gearbox_ratio","gearbox_efficiency",
        "gearbox_backlash","current_limit_a","voltage_limit_v"]
    evidence={}
    for key in required_measured:
        source=prov.get(key,"MISSING")
        evidence[key]={"source_type":source if source in ("MEASURED","CATALOG_MANUAL","MODEL_DERIVED_FROM_PRIOR_RUN","ASSUMPTION") else "MISSING",
            "doc_ref":prov.get(key+"_doc_ref"),"calibration_run_id":prov.get(key+"_calibration_run_id")}
    if gearbox_name:
        evidence["gearbox_ratio"]={"source_type":"CATALOG_MANUAL","doc_ref":gearbox["doc_ref"],"calibration_run_id":None}
        evidence["gearbox_efficiency"]={"source_type":"CATALOG_MANUAL","doc_ref":gearbox["doc_ref"],"calibration_run_id":None}
        evidence["gearbox_backlash"]={"source_type":"MISSING","doc_ref":None,"calibration_run_id":None}
    missing_measured=[k for k in required_measured if evidence[k]["source_type"]!="MEASURED"]
    if gearbox["source_type"]!="MEASURED":
        missing_measured += ["gearbox_ratio","gearbox_efficiency","gearbox_backlash"]
    status="BLOCKED" if missing_measured or blocked_reason else "SCREENING"
    return {"status":status,"evidence_level":"L1-CATALOG",
        "motor_model":motor["model"],"motor_catalog":{**motor,
            "source_type":"CATALOG_MANUAL","doc_ref":motor["source"],"calibration_run_id":None},
        "gearbox":gearbox,"parameter_evidence":evidence,
        "controller":{"kp_v_per_m":kp,"ki_v_per_m_s":ki,"kd_v_s_per_m":kd,
                      "motor_substeps_per_step":motor_substeps,
                      "source_type":prov.get("controller_gains_source_type","MISSING")},
        "recovered_m":recovered,"target_take_up_m":float(cfg["target_take_up_m"]),
        "initial_radius_m":wound_radius_m(SpoolState(wound_length_m=initial_length),cal),
        "final_radius_m":wound_radius_m(state,cal),
        "final_wound_length_m":state.wound_length_m,
        "final_spool_omega_rad_s":state.omega_rad_s,
        "recovery_complete":recovered>=float(cfg["target_take_up_m"])-1e-8,
        "telemetry_rows":len(rows),"telemetry":rows,
        "ledger_conservation_residual_m":residual,"blocked_reason":blocked_reason,
        "missing_measured_evidence":sorted(set(missing_measured)),
        "motor_equations":{
            "current_a":"I=clip((V-ke*omega_motor)/R, +/- current_limit)",
            "torque_nm":"tau_motor=kt*I",
            "angular_acceleration":"alpha_motor=(tau_transmitted-tau_load-b_ref*omega_motor)/J_eq",
            "gearbox_output":"tau_out=min(tau_transmitted*ratio*eta, gearbox_continuous_output_limit)",
            "motor_continuous_limit":"tau_transmitted<=rated_continuous_torque_nm",
            "line_speed":"v=r(L)*omega_spool"
        },
        "dynamic_model":{
            "electrical":"I=clip((V-ke*omega_motor)/R, +/- current_limit)",
            "motor_torque":"tau_motor=kt*I",
            "transmitted_torque":"tau_transmitted=min(tau_motor, motor_continuous_limit, gearbox_output_limit/(ratio*eta))",
            "gearbox_output":"tau_out=min(tau_transmitted*ratio*eta, 3.3 Nm catalog rating)",
            "reflected_inertia":"J_eq=J_rotor+J_spool/ratio^2",
            "angular_acceleration":"alpha_motor=(tau_transmitted-r*T/(ratio*eta)-b_ref*omega_motor)/J_eq",
            "line_speed":"v=r(L)*omega_spool; omega_spool=omega_motor/ratio",
            "position_control":"PI position loop with velocity damping and voltage/current saturation",
            "contact_feedback":"explicit line_resistance_n feedback combined with pressure/bending/capstan ledger force; source provenance remains fail-closed"
        },
        "reproduction_note":"A run without line_resistance_n is BLOCKED. The 0.249 N input is a MODEL_DERIVED_FROM_PRIOR_RUN estimate, not a bench measurement; it must be supplied explicitly with that provenance and cannot clear the evidence gate.",
        "limitations":["L1 lumped electromechanical/reel model only; not material eversion",
            "line_resistance_n is an explicit MODEL_DERIVED_FROM_PRIOR_RUN input in R11 replay, not a bench measurement or validated distributed wall-contact law",
            "gearbox backlash and load-dependent efficiency are not modeled",
            "gearbox output torque is limited by both the 3.3 Nm catalog gearbox rating and the DCX22L catalog continuous motor torque; driver/thermal continuous-current limits remain unvalidated",
            "CATALOG_MANUAL is not MEASURED; overall recovery cannot PASS",
            "no pressure-chamber transient, membrane wrinkling, Brazier flattening, weld stress, inter-layer slip or actual blade contact model"]}
