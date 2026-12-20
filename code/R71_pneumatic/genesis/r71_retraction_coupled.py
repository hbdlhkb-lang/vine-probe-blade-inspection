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
        "source_type": "CATALOG_MANUAL",
        "doc_ref": "User-provided Muse catalog-check receipt; GPX22HP 111:1, efficiency 65%",
        "calibration_run_id": None,
        "continuous_output_torque_nm": 3.3,
        "note": "Catalog-only gearbox data; backlash, input inertia and load-dependent efficiency are missing."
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
        "note": "Direct-drive assumption; no gearbox selected."
    }
    if gearbox_name and gearbox is None:
        raise ValueError("unknown gearbox model; no unverified model may be introduced")
    ratio = float(gearbox["ratio"])
    eta = float(gearbox["efficiency"])
    belt_ratio = float(cfg.get("belt_ratio", 1.0))
    belt_eta = float(cfg.get("belt_efficiency", 1.0))
    if not math.isfinite(belt_ratio) or belt_ratio <= 0 or not math.isfinite(belt_eta) or not 0 < belt_eta <= 1:
        raise ValueError("invalid timing-belt ratio or efficiency")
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
        return {"status":"BLOCKED","dynamic_status":"BLOCKED_INPUTS","evidence_level":"L1-CATALOG",
            "missing_inputs":sorted(set(missing)), "recovered_m":0.0,"telemetry_rows":0,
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
    motor_continuous_torque=float(motor.get("continuous_torque_nm",0.0305))
    current_limit_effective=min(float(cfg["current_limit_a"]),
        motor_continuous_torque/float(motor["kt_nm_a"]))
    motor_output_capacity=motor_continuous_torque*ratio*eta
    gearbox_output_capacity=float(gearbox.get("continuous_output_torque_nm",math.inf))
    gearbox_output_capacity_effective=min(motor_output_capacity,gearbox_output_capacity)
    current_limited_motor_torque=float(motor["kt_nm_a"])*current_limit_effective
    current_limited_gearbox_output_capacity=min(
        current_limited_motor_torque*ratio*eta,gearbox_output_capacity)
    current_limited_reel_output_capacity=current_limited_gearbox_output_capacity*belt_ratio*belt_eta
    total_ratio=ratio*belt_ratio
    total_efficiency=eta*belt_eta
    J_reflected=J_motor+J_spool/(total_ratio*total_ratio)
    viscous=float(cal.viscous_drag_nms)/(total_ratio*total_ratio)
    nsteps=int(math.ceil(duration/dt))
    for k in range(nsteps):
        r=wound_radius_m(state,cal)
        if r is None:
            blocked_reason="variable-radius reel geometry unavailable"; break
        remaining=target-state.wound_length_m
        if remaining<=1e-10: break
        integral=max(-2.0,min(2.0,integral+remaining*dt))
        omega_motor=state.omega_rad_s*total_ratio
        line_speed=r*state.omega_rad_s
        back_emf=float(motor["ke_vs_rad"])*omega_motor
        feedforward=back_emf if bool(cfg.get("controller_back_emf_feedforward",False)) else 0.0
        voltage=max(0.0,min(float(cfg["voltage_limit_v"]),
            feedforward+kp*remaining+ki*integral-kd*line_speed))
        current=max(-current_limit_effective,min(current_limit_effective,
            (voltage-back_emf)/float(motor["terminal_resistance_ohm"])))
        tau_motor=float(motor["kt_nm_a"])*current
        ledger=tension_ledger(float(cfg["pressure_pa"]),float(cfg["pressure_area_m2"]),state,cal)
        # Prior-run model-derived resistance estimate is a feedback load, not a bench measurement or fitted speed schedule.
        # The physical ledger contributes its pressure/bending/capstan force where available.
        ledger_force=ledger.get("T_line_N") if ledger.get("status")!="BLOCKED" else 0.0
        tension=max(float(resistance),float(ledger_force or 0.0))
        tau_line=r*tension
        gearbox_output_load=tau_line/(belt_ratio*belt_eta)
        tau_motor_load=tau_line/(total_ratio*total_efficiency)
        reel_output_capacity=gearbox_output_capacity_effective*belt_ratio*belt_eta
        tau_motor_available=min(max(0.0,tau_motor),motor_continuous_torque,
            gearbox_output_capacity/(ratio*eta))
        gearbox_output_torque_available=tau_motor_available*ratio*eta
        reel_output_torque_available=gearbox_output_torque_available*belt_ratio*belt_eta
        gearbox_output_torque_margin=gearbox_output_torque_available-gearbox_output_load
        if gearbox_output_load>gearbox_output_capacity:
            blocked_reason="gearbox continuous output torque capacity is below reflected reel load"
            break
        alpha_motor=(tau_motor_available-tau_motor_load-viscous*omega_motor)/J_reflected
        if alpha_motor <= 0.0:
            blocked_reason="motor torque does not exceed reflected load; torque margin reached zero"
            break
        alpha_spool=alpha_motor/total_ratio
        omega_next=max(0.0,state.omega_rad_s+alpha_spool*dt)
        dtheta=0.5*(state.omega_rad_s+omega_next)*dt
        # Integrate wound length using the shared variable-radius state, not a lookup curve.
        wound=state.wound_length_m; rem=dtheta; taken=0.0
        while rem>1e-12:
            rr=wound_radius_m(SpoolState(wound_length_m=wound),cal)
            ds=min(rem*rr,max(1e-10,rr*0.002))
            wound+=ds; taken+=ds; rem-=ds/rr
        new=SpoolState(wound_length_m=wound,theta_rad=state.theta_rad+dtheta,
            omega_rad_s=omega_next,alpha_rad_s2=alpha_spool,
            total_paid_out_m=state.total_paid_out_m,
            total_taken_up_m=state.total_taken_up_m+taken)
        rows.append({"time_s":(k+1)*dt,"voltage_v":voltage,"current_a":current,
            "motor_torque_nm":tau_motor,"motor_omega_rad_s":omega_motor,
            "spool_omega_rad_s":omega_next,"alpha_motor_rad_s2":alpha_motor,
            "radius_m":r,"line_speed_m_s":r*omega_next,
            "taken_up_step_m":taken,"wound_length_m":wound,
            "line_tension_n":tension,"tau_line_load_nm":tau_line,
            "tau_motor_load_nm":tau_motor_load,
            "tau_margin_motor_nm":tau_motor_available-tau_motor_load-viscous*omega_motor,
            "gearbox_output_torque_available_nm":gearbox_output_torque_available,
            "gearbox_output_torque_capacity_nm":gearbox_output_capacity_effective,
            "gearbox_output_torque_load_nm":gearbox_output_load,
            "gearbox_output_torque_margin_nm":gearbox_output_torque_margin,
            "reel_output_torque_available_nm":reel_output_torque_available,
            "reel_output_torque_capacity_nm":reel_output_capacity,
            "motor_continuous_torque_margin_nm":motor_continuous_torque-abs(tau_motor),
            "ledger_force_n":ledger_force,"ledger_status":ledger.get("status")})
        state=new
        if alpha_motor<=0 and omega_next<=1e-10:
            blocked_reason="motor torque does not exceed reflected load; dynamic stall"
            break
    recovered=state.wound_length_m-initial_length
    residual=state.wound_length_m-(initial_length+state.total_taken_up_m-state.total_paid_out_m)
    prov=cfg.get("parameter_provenance",{})
    required_measured=["line_resistance_n","current_limit_a","pressure_area_m2",
        "k_pack","mu","plastic_yield_pa","film_thickness_m","spool_inertia_kg_m2",
        "gearbox_ratio","gearbox_efficiency","gearbox_backlash","gearbox_input_inertia_kg_m2",
        "belt_ratio","belt_efficiency",
        "bearing_drag_torque_nm","belt_tension_n","pinch_preload_n",
        "anti_jam_spring_rate_n_mm","anti_jam_clearance_mm",
        "driver_continuous_current_a","controller_fault_validation"]
    evidence={}
    for key in required_measured:
        source=prov.get(key,"MISSING")
        evidence[key]={"source_type":source if source in
            ("MEASURED","CATALOG_MANUAL","MODEL_DERIVED_FROM_PRIOR_RUN","MISSING") else "MISSING",
            "doc_ref":prov.get(key+"_doc_ref"),"calibration_run_id":prov.get(key+"_calibration_run_id")}
    missing_measured=[k for k in required_measured if evidence[k]["source_type"]!="MEASURED"]
    if gearbox["source_type"]!="MEASURED":
        missing_measured += ["gearbox_ratio","gearbox_efficiency","gearbox_backlash"]
    recovery_complete=recovered>=float(cfg["target_take_up_m"])-1e-8
    dynamic_status="COMPLETE" if recovery_complete else ("STALLED" if blocked_reason else "TIME_LIMIT")
    status="BLOCKED" if missing_measured or blocked_reason else "SCREENING"
    return {"status":status,"dynamic_status":dynamic_status,"evidence_level":"L1-CATALOG",
        "motor_model":motor["model"],"motor_catalog":{**motor,
            "source_type":"CATALOG_MANUAL","doc_ref":motor["source"],"calibration_run_id":None},
        "gearbox":gearbox,"parameter_evidence":evidence,
        "recovered_m":recovered,"target_take_up_m":float(cfg["target_take_up_m"]),
        "recovery_complete":recovery_complete,
        "controller_back_emf_feedforward":bool(cfg.get("controller_back_emf_feedforward",False)),
        "motor_continuous_torque_limit_nm":motor_continuous_torque,
        "motor_continuous_current_a":motor_continuous_torque/float(motor["kt_nm_a"]),
        "current_limit_effective_a":current_limit_effective,
        "motor_continuous_gearbox_output_capacity_nm":gearbox_output_capacity_effective,
        "current_limited_reel_output_capacity_nm":current_limited_reel_output_capacity,
        "gearbox_output_torque_limit_nm":gearbox.get("continuous_output_torque_nm"),
        "belt_ratio":belt_ratio,"belt_efficiency":belt_eta,
        "total_drive_ratio":total_ratio,"total_drive_efficiency":total_efficiency,
        "reflected_inertia_kg_m2":J_reflected,
        "telemetry_rows":len(rows),"telemetry":rows,
        "ledger_conservation_residual_m":residual,"blocked_reason":blocked_reason,
        "missing_measured_evidence":sorted(set(missing_measured)),
        "motor_equations":{
            "current_a":"I=clip((V-ke*omega_motor)/R, +/- current_limit)",
            "torque_nm":"tau_motor=kt*I",
            "angular_acceleration":"alpha_motor=(tau_motor-tau_load-b_ref*omega_motor)/J_eq",
            "line_speed":"v=r(L)*omega_spool"
        },
        "dynamic_model":{
            "electrical":"I=clip((V-ke*omega_motor)/R, +/- current_limit)",
            "motor_torque":"tau_motor=kt*I",
            "reflected_inertia":"J_eq=J_rotor+J_spool/(gearbox_ratio*belt_ratio)^2",
            "angular_acceleration":"alpha_motor=(tau_motor-r*T/(gearbox_ratio*eta*belt_ratio*belt_eta)-b_ref*omega_motor)/J_eq",
            "line_speed":"v=r(L)*omega_spool; omega_spool=omega_motor/(gearbox_ratio*belt_ratio)",
            "position_control":"PI position loop with velocity damping and voltage/current saturation",
            "back_emf_feedforward":"optional V_ff=ke*omega_motor; enabled only when controller_back_emf_feedforward is true",
            "gearbox_output_limit":"min(motor_continuous_torque*gearbox_ratio*gearbox_efficiency, gearbox_continuous_output_torque); reel torque then passes through belt_ratio*belt_efficiency",
            "contact_feedback":"tension=max(line_resistance_n, pressure/bending/capstan ledger T_line); prior-run estimate remains non-measured; max avoids double-counting overlapping aggregate force"
        },
        "reproduction_note":"A run without line_resistance_n is BLOCKED. The 0.249 N input is a MODEL_DERIVED_FROM_PRIOR_RUN estimate, not a bench measurement; it must be supplied explicitly with that provenance and cannot clear the evidence gate.",
        "limitations":["L1 lumped electromechanical/reel model only; not material eversion",
            "line resistance is a MODEL_DERIVED_FROM_PRIOR_RUN estimate in the replay, not a bench measurement or validated distributed wall-contact law",
            "gearbox backlash, input inertia and load-dependent efficiency are not modeled; gearbox inertia is omitted from J_eq",
            "bearing drag, belt tension, pinch preload, anti-jam spring/clearance, driver continuous-board current and controller fault validation remain BLOCKED",
            "CATALOG_MANUAL is not MEASURED; overall recovery cannot PASS",
            "no pressure-chamber transient, membrane wrinkling, Brazier flattening, weld stress, inter-layer slip or actual blade contact model"]}
