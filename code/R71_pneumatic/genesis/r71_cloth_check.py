#!/usr/bin/env python3
"""Static and optional local Genesis 1.6 API audit for R71 U-fold proxy."""
from __future__ import annotations
import argparse
import ast
import inspect
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
MAIN = HERE / "r71_genesis_cloth.py"
PARAMS = HERE.parent / "r71_params_v0_3.json"
FORBIDDEN = ("np." + "clip(", ".add_emitter(", ".emit(")

def static_check():
    src = MAIN.read_text(encoding="utf-8")
    errors, passed = [], []
    for label, content in (("main", src), ("checker", Path(__file__).read_text(encoding="utf-8"))):
        try:
            ast.parse(content)
            passed.append(label + " syntax parses")
        except SyntaxError as exc:
            errors.append(label + " syntax error: " + str(exc))
    for token in FORBIDDEN:
        if token in src:
            errors.append("forbidden token found: " + token)
        else:
            passed.append("forbidden token absent: " + token)
    required = (
        "coupler_options=", "gs.options.IPCCouplerOptions(",
        "gs.materials.FEM.Cloth(", "stable_neohookean",
        "set_vertex_constraints", "update_constraint_targets",
        "BatchRenderer", "gravity=(0.0,-9.81,0.0)",
        "detach()", "cpu()", "numpy()",
        "R71_gas_boundary.csv", "pressure_to_speed_gain_m_per_s_Pa",
        "KINEMATIC_U_FOLD_PROXY_WITH_IPC_STEPS",
        "not_claimable", "contact_count",
    )
    for token in required:
        if token in src:
            passed.append("required marker: " + token)
        else:
            errors.append("missing required marker: " + token)
    if "ipc_coupler_options=" in src:
        errors.append("wrong Scene argument ipc_coupler_options found")
    else:
        passed.append("legacy ipc_coupler_options spelling absent")
    if "np.clip(" in src:
        errors.append("np.clip stability clamp found")
    if "solver-emergent eversion" not in src or "pressure traction" not in src:
        errors.append("limitations do not explicitly reject full physical eversion claims")
    else:
        passed.append("full-physics/pressure-traction limitations declared")
    params = json.loads(PARAMS.read_text(encoding="utf-8"))
    expected = {
        ("tube","R_mm"):24.25, ("tube","film_thickness_mm"):0.12,
        ("tube","nominal_diameter_mm"):50, ("tube","natural_diameter_mm"):48.5,
        ("film","C10_MPa"):50.3, ("film","E_contrast_MPa"):208,
        ("film","density_kg_m3"):1417, ("pressure","working_gauge_kPa"):13.79,
        ("pressure","working_absolute_kPa"):115.115,
    }
    for (section,key), value in expected.items():
        if params[section][key] == value:
            passed.append(f"frozen parameter {section}.{key}")
        else:
            errors.append(f"frozen parameter changed: {section}.{key}")
    return passed, errors

def runtime_check():
    errors, passed = [], []
    try:
        import genesis as gs
    except Exception as exc:
        return passed, [f"Genesis import failed: {type(exc).__name__}: {exc}"]
    cloth = getattr(getattr(gs.materials,"FEM",None),"Cloth",None)
    if cloth is None:
        errors.append("gs.materials.FEM.Cloth missing")
    else:
        fields = set(getattr(cloth,"model_fields",{}))
        for key in ("E","nu","rho","thickness","bending_stiffness","friction_mu"):
            (passed if key in fields else errors).append("FEM.Cloth field " + key)
        passed.append("FEM.Cloth signature " + str(inspect.signature(cloth)))
    opts = getattr(gs.options,"IPCCouplerOptions",None)
    if opts is None:
        errors.append("IPCCouplerOptions missing")
    else:
        passed.append("IPCCouplerOptions signature " + str(inspect.signature(opts)))
    for name in ("set_vertex_constraints","update_constraint_targets","get_verts_pos","set_verts_pos"):
        try:
            from genesis.engine.entities.fem_entity import FEMEntity
            ok = callable(getattr(FEMEntity,name,None))
        except Exception:
            ok = False
        (passed if ok else errors).append("FEMEntity method " + name)
    for label, ok in (
        ("BatchRenderer",hasattr(gs.renderers,"BatchRenderer")),
        ("Mesh morph",hasattr(gs.morphs,"Mesh")),
        ("Rigid material",hasattr(gs.materials,"Rigid")),
        ("Scene.add_camera",hasattr(gs.Scene,"add_camera")),
    ):
        (passed if ok else errors).append("Genesis API " + label)
    try:
        import torch
        gpu = bool(torch.cuda.is_available())
        (passed if gpu else errors).append("CUDA available=" + str(gpu))
        if gpu:
            passed.append("CUDA device " + torch.cuda.get_device_name(0))
    except Exception as exc:
        errors.append("CUDA check failed: " + str(exc))
    return passed, errors

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--require-genesis", action="store_true")
    args = ap.parse_args()
    passed, errors = static_check()
    if args.require_genesis:
        p,e = runtime_check()
        passed.extend(p); errors.extend(e)
    for item in passed:
        print("PASS  " + item)
    for item in errors:
        print("FAIL  " + item)
    print(f"\nSELF-CHECK: {len(passed)} passed, {len(errors)} failed")
    print("NOTE: static/API checks do not certify dynamic eversion or physical validity.")
    return 1 if errors else 0

if __name__ == "__main__":
    raise SystemExit(main())
