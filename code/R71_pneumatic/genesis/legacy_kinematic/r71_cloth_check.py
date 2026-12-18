#!/usr/bin/env python3
"""Static and optional local Genesis 1.6 API audit for the R71 kinematic shell fallback."""
from __future__ import annotations
import argparse, ast, inspect, json
from pathlib import Path
HERE=Path(__file__).resolve().parent
MAIN=HERE/"r71_genesis_cloth.py"
PARAMS=HERE.parent/"r71_params_v0_3.json"
FORBIDDEN=("np."+"clip(", ".add_emitter(", ".emit(")

def static_check():
    src=MAIN.read_text(encoding="utf-8"); checker_src=Path(__file__).read_text(encoding="utf-8")
    passed,errors=[],[]
    for label,content in (("main",src),("checker",checker_src)):
        try: ast.parse(content); passed.append(label+" syntax parses")
        except SyntaxError as exc: errors.append(label+" syntax error: "+str(exc))
    for token in FORBIDDEN:
        (errors if token in src else passed).append(("forbidden token found: " if token in src else "forbidden token absent: ")+token)
    required=("coupler_options=","gs.options.IPCCouplerOptions(","enable_rigid_rigid_contact=False",
        "enable_rigid_ground_contact=False","gs.materials.FEM.Cloth(","stable_neohookean",
        "set_verts_pos","scene.add_camera(","camera.render()","scene.build(n_envs=0)","scene.step()",
        "camera_close","camera_overview","E_proxy_formula","v_growth_pressure_fit_used",
        "first_order_pressure_lag_model_used","geometry_consistency","motion_is_solver_emergent",
        "gravity=(0.0, -9.81, 0.0)","detach()","cpu()","numpy()","R71_gas_boundary.csv",
        "SINGLE_CYLINDER_FEM_CLOTH_IPC_STEPS_COMPLETED","kinematic_preset_axial_stretch",
        "pressure_used_as_load","skin_web_seam_clearance_m","not_claimable")
    for token in required:
        (passed if token in src else errors).append(("required marker: " if token in src else "missing required marker: ")+token)
    for unsupported in ("set_vertex_constraints(","update_constraint_targets("):
        (errors if unsupported in src else passed).append(("unsupported IPC constraint call found: " if unsupported in src else "unsupported IPC constraint call absent: ")+unsupported)
    if "ipc_coupler_options=" in src: errors.append("wrong Scene argument ipc_coupler_options found")
    else: passed.append("legacy ipc_coupler_options spelling absent")
    active=src[src.find("def main_u_fold"):]
    ca,ba,la=active.find("scene.add_camera("),active.find("scene.build(n_envs=0)"),active.find("for k in range(args.steps)")
    camera_count=active[:ba].count("scene.add_camera(") if ba>=0 else 0
    if 0<=ca<ba<la and camera_count>=2:
        passed.append("two cameras registered before build; build precedes trajectory loop")
    else: errors.append("two-camera/build/trajectory ordering invalid")
    for marker,label in (
        ('"pressure_used_as_load":False',"pressure load limitation declared"),
        ('"v_growth_pressure_fit_used":False',"no v_growth-pressure fit used"),
        ('"first_order_pressure_lag_model_used":False',"no first-order pressure lag model used"),
        ('"motion_is_solver_emergent":False',"kinematic motion not solver-emergent"),
        ('"inconsistency_resolved":False',"OD/ID/thickness conflict retained"),
    ):
        (passed if marker in src else errors).append(label if marker in src else "missing report marker: "+label)
    params=json.loads(PARAMS.read_text(encoding="utf-8"))
    expected={("tube","R_mm"):24.25,("tube","film_thickness_mm"):0.12,("tube","nominal_diameter_mm"):50,
        ("tube","natural_diameter_mm"):48.5,("film","C10_MPa"):50.3,("film","E_contrast_MPa"):208,
        ("film","density_kg_m3"):1417,("pressure","working_gauge_kPa"):13.79,("pressure","working_absolute_kPa"):115.115}
    for (section,key),value in expected.items():
        (passed if params[section][key]==value else errors).append(f"frozen parameter {section}.{key}")
    return passed,errors

def runtime_check():
    passed,errors=[],[]
    try: import genesis as gs
    except Exception as exc: return passed,[f"Genesis import failed: {type(exc).__name__}: {exc}"]
    cloth=getattr(getattr(gs.materials,"FEM",None),"Cloth",None)
    if cloth is None: errors.append("gs.materials.FEM.Cloth missing")
    else:
        fields=set(getattr(cloth,"model_fields",{}))
        for key in ("E","nu","rho","thickness","bending_stiffness","friction_mu"):
            (passed if key in fields else errors).append("FEM.Cloth field "+key)
        passed.append("FEM.Cloth signature "+str(inspect.signature(cloth)))
    opts=getattr(gs.options,"IPCCouplerOptions",None)
    if opts is None: errors.append("IPCCouplerOptions missing")
    else:
        try: fields=set(getattr(opts(),"model_fields",{}))
        except Exception: fields=set()
        for key in ("enable_rigid_rigid_contact","enable_rigid_ground_contact"):
            (passed if key in fields else errors).append("IPCCouplerOptions field "+key)
        passed.append("IPCCouplerOptions signature "+str(inspect.signature(opts)))
    try:
        from genesis.engine.entities.fem_entity import FEMEntity
        for name in ("set_verts_pos","get_verts_pos"):
            (passed if callable(getattr(FEMEntity,name,None)) else errors).append("FEMEntity method "+name)
        if callable(getattr(FEMEntity,"set_verts_pos",None)):
            passed.append("FEMEntity.set_verts_pos signature "+str(inspect.signature(FEMEntity.set_verts_pos)))
    except Exception as exc: errors.append("FEMEntity import failed: "+str(exc))
    for label,ok in (("BatchRenderer",hasattr(gs.renderers,"BatchRenderer")),("Mesh morph",hasattr(gs.morphs,"Mesh")),
        ("Rigid material",hasattr(gs.materials,"Rigid")),("Scene.add_camera",hasattr(gs.Scene,"add_camera"))):
        (passed if ok else errors).append("Genesis API "+label)
    try:
        import torch
        gpu=bool(torch.cuda.is_available()); (passed if gpu else errors).append("CUDA available="+str(gpu))
        if gpu: passed.append("CUDA device "+torch.cuda.get_device_name(0))
    except Exception as exc: errors.append("CUDA check failed: "+str(exc))
    return passed,errors

def main():
    ap=argparse.ArgumentParser(); ap.add_argument("--require-genesis",action="store_true"); args=ap.parse_args()
    passed,errors=static_check()
    if args.require_genesis:
        p,e=runtime_check(); passed.extend(p); errors.extend(e)
    for item in passed: print("PASS  "+item)
    for item in errors: print("FAIL  "+item)
    print(f"\nSELF-CHECK: {len(passed)} passed, {len(errors)} failed")
    print("NOTE: static/API checks do not certify successful local scene.build, frame rendering, or physical eversion.")
    return 1 if errors else 0
if __name__=="__main__": raise SystemExit(main())
