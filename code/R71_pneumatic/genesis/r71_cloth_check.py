#!/usr/bin/env python3
"""Static and optional local Genesis API audit for R71 thin-wall Cloth preflight."""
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


def check_genesis_api() -> list[str]:
    errors: list[str] = []
    try:
        import genesis as gs
    except Exception as exc:
        return [f"Genesis import failed: {type(exc).__name__}: {exc}"]
    cloth = getattr(getattr(gs.materials, "FEM", None), "Cloth", None)
    if cloth is None:
        return ["gs.materials.FEM.Cloth is absent"]
    fields = getattr(cloth, "model_fields", {})
    names = set(fields.keys()) if fields else set()
    expected = {"E", "nu", "rho", "thickness", "bending_stiffness", "friction_mu"}
    missing = expected.difference(names)
    if missing:
        errors.append("FEM.Cloth missing model fields: " + ", ".join(sorted(missing)))
    try:
        signature = inspect.signature(cloth)
        print("INFO  installed FEM.Cloth signature:", signature)
    except (TypeError, ValueError) as exc:
        errors.append(f"FEM.Cloth signature introspection failed: {exc}")
    for label, ok in (
        ("IPCCouplerOptions", hasattr(gs.options, "IPCCouplerOptions")),
        ("FEMOptions", hasattr(gs.options, "FEMOptions")),
        ("Rigid material", hasattr(gs.materials, "Rigid")),
        ("Mesh morph", hasattr(gs.morphs, "Mesh")),
        ("Scene.add_camera", hasattr(gs.Scene, "add_camera")),
        ("Scene.step", hasattr(gs.Scene, "step")),
    ):
        print(("PASS" if ok else "FAIL") + "  Genesis API: " + label)
        if not ok:
            errors.append("Genesis API missing: " + label)
    print("INFO  Genesis version:", getattr(gs, "__version__", "unknown"))
    try:
        from genesis.engine.entities.fem_entity import FEMEntity
        for method in ("set_verts_pos", "set_verts_vel", "get_verts_pos"):
            ok = callable(getattr(FEMEntity, method, None))
            print(("PASS" if ok else "FAIL") + "  FEMEntity API: " + method)
            if not ok:
                errors.append("FEMEntity API missing: " + method)
    except Exception as exc:
        errors.append(f"FEMEntity import failed: {type(exc).__name__}: {exc}")
    try:
        import torch
        gpu_ok = bool(torch.cuda.is_available())
        print(("PASS" if gpu_ok else "FAIL") + "  CUDA GPU available")
        if gpu_ok:
            print("INFO  CUDA device:", torch.cuda.get_device_name(0))
        else:
            errors.append("CUDA GPU unavailable in this Python environment")
    except Exception as exc:
        errors.append(f"PyTorch/CUDA check failed: {type(exc).__name__}: {exc}")
    try:
        import uipc  # noqa: F401
        print("PASS  UIPC Python module import")
    except Exception as exc:
        errors.append(f"UIPC import failed: {type(exc).__name__}: {exc}")
    print("INFO  pressure surface traction: not assumed supported; no public Cloth pressure API is called")
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--require-genesis", action="store_true",
        help="Fail if Genesis cannot be imported or required runtime APIs are absent.",
    )
    args = parser.parse_args()
    errors: list[str] = []
    source = MAIN.read_text(encoding="utf-8")
    checker_source = Path(__file__).read_text(encoding="utf-8")

    for label, text in (("main", source), ("checker", checker_source)):
        try:
            ast.parse(text)
            print(f"PASS  {label} Python syntax")
        except SyntaxError as exc:
            print(f"FAIL  {label} Python syntax: {exc}")
            errors.append(f"{label} syntax: {exc}")

    for token in FORBIDDEN:
        present = token in source
        print(("FAIL" if present else "PASS") + f"  forbidden source token absent: {token}")
        if present:
            errors.append("forbidden source token present: " + token)

    required = (
        "gs.materials.FEM.Cloth(",
        "IPCCouplerOptions()",
        "FEMOptions()",
        "thickness=float(params[\"tube\"][\"film_thickness_mm\"]) / 1000.0",
        "friction_mu=args.mu",
        "v_growth_m_s",
        "source_cumulative_mass_kg",
        "source_cumulative_gas_volume_m3",
        "genesis_fold_locus_mm",
        "pressure_surface_traction_public_api",
        ".detach()",
        ".cpu()",
        ".numpy()",
        "camera.render()",
        "gravity=(0.0, -9.81, 0.0)",
        "set_verts_pos",
    )
    for token in required:
        ok = token in source
        print(("PASS" if ok else "FAIL") + "  required implementation marker: " + token)
        if not ok:
            errors.append("missing implementation marker: " + token)

    params = json.loads(PARAMS.read_text(encoding="utf-8"))
    exact = {
        ("tube", "nominal_diameter_mm"): 50,
        ("tube", "natural_diameter_mm"): 48.5,
        ("tube", "R_mm"): 24.25,
        ("tube", "film_thickness_mm"): 0.12,
        ("tube", "segment_length_mm"): 300,
        ("tube", "inner_tail_short_mm"): 90,
        ("film", "C10_MPa"): 50.3,
        ("film", "D10_per_MPa"): 0,
        ("film", "density_kg_m3"): 1417,
        ("film", "E_contrast_MPa"): 208,
        ("film", "nu_contrast"): 0.35,
        ("film", "nu_sensitivity"): 0.45,
        ("pressure", "working_gauge_kPa"): 13.79,
        ("pressure", "working_absolute_kPa"): 115.115,
        ("pressure", "ambient_absolute_kPa"): 101.325,
        ("pressure", "temperature_K"): 293.15,
    }
    for (section, key), expected_value in exact.items():
        actual = params[section][key]
        ok = actual == expected_value
        print(("PASS" if ok else "FAIL") + f"  frozen parameter {section}.{key}={actual}")
        if not ok:
            errors.append(f"frozen parameter changed: {section}.{key}")

    if '"E_contrast_is_not_primary_equivalent": True' not in source:
        errors.append("E_contrast must be explicitly classified as non-equivalent")
    if "C10" in source and "C10-to-E equivalence" not in source:
        errors.append("C10 mapping limitation must be reported")
    if ("np." + "clip") in source:
        errors.append("main script contains forbidden np.clip text")

    if args.require_genesis:
        errors.extend(check_genesis_api())
    else:
        try:
            import genesis  # noqa: F401
            print("INFO  Genesis is importable; use --require-genesis for API checks")
        except Exception:
            print("WARN  Genesis not importable in this environment; runtime API checks skipped")

    if errors:
        for error in errors:
            print("ERROR:", error)
        print(f"SELF-CHECK FAILED: {len(errors)} error(s)")
        return 1
    print("SELF-CHECK PASSED: syntax, frozen parameters, shell/material guards, no np.clip, GPU tensor conversion.")
    print("LIMIT: this checker does not run GPU simulation or certify physical eversion.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
