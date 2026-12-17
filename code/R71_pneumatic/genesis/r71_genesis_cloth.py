#!/usr/bin/env python3
"""R71 thin-wall vine-tube preflight for Genesis FEM.Cloth + IPC.

IMPORTANT MODEL BOUNDARY
-----------------------
This program builds a real 2D shell surface (not particles and not a solid
cylinder), validates the installed Genesis Cloth/IPC API, and can perform a
one-step shell/contact API smoke test plus an initial camera render.

It does NOT pretend that FEM.Cloth currently exposes a public distributed
internal-pressure traction or a Neo-Hookean C10 material input. The R71 C10
baseline is therefore not silently converted to E. An optional E=208 MPa run
is explicitly an E_contrast-only comparison. Pressure-history fold travel is
written as a mapped reference signal, never as a Genesis-computed fold locus.
"""
from __future__ import annotations

import argparse
import csv
import inspect
import json
import math
import time
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
R71_ROOT = HERE.parent
REPO_ROOT = R71_ROOT.parents[1]
PARAMS_PATH = R71_ROOT / "r71_params_v0_3.json"
DEFAULT_GAS_CSV = R71_ROOT / "openmodelica" / "R71_gas_boundary.csv"
OUT_DIR = REPO_ROOT / "out" / "genesis_cloth"
SOURCE_HISTORY_S = 20.7
AMBIENT_PA = 101325.0
R_AIR = 287.05
GAS_CP_COLUMNS = (
    "time_s", "p_gauge_Pa", "p_absolute_Pa",
    "mdot_kg_s", "v_growth_m_s", "Tgas_K",
)
N_AXIAL = 48
N_THETA = 48


def read_params() -> dict[str, Any]:
    return json.loads(PARAMS_PATH.read_text(encoding="utf-8"))


def read_gas_history(path: Path) -> dict[str, np.ndarray]:
    cols: dict[str, list[float]] = {name: [] for name in GAS_CP_COLUMNS}
    with path.open("r", newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        missing = set(GAS_CP_COLUMNS).difference(reader.fieldnames or [])
        if missing:
            raise ValueError("Gas history missing required columns: " + ", ".join(sorted(missing)))
        for line, row in enumerate(reader, start=2):
            values = {name: float(row[name]) for name in GAS_CP_COLUMNS}
            if not all(math.isfinite(value) for value in values.values()):
                raise ValueError(f"Non-finite gas history value at line {line}")
            for name, value in values.items():
                cols[name].append(value)
    history = {name: np.asarray(values, dtype=np.float64) for name, values in cols.items()}
    t = history["time_s"]
    if len(t) < 2 or abs(float(t[0])) > 1e-9 or float(t[-1]) < SOURCE_HISTORY_S - 1e-6:
        raise ValueError("Gas history must span 0 to 20.7 s")
    if np.any(np.diff(t) <= 0):
        raise ValueError("time_s must be strictly increasing")
    if np.any(history["p_absolute_Pa"] <= 0) or np.any(history["Tgas_K"] <= 0):
        raise ValueError("Absolute pressure and gas temperature must be positive")
    if np.any(history["mdot_kg_s"] < 0) or np.any(history["v_growth_m_s"] < 0):
        raise ValueError("mdot_kg_s and v_growth_m_s must be non-negative")
    pressure_error = np.abs(
        history["p_absolute_Pa"] - history["p_gauge_Pa"] - AMBIENT_PA
    )
    if np.any(pressure_error > np.maximum(5.0, 1e-4 * history["p_absolute_Pa"])):
        raise ValueError("p_absolute_Pa != p_gauge_Pa + 101325 Pa")
    return history


def shell_cylinder_mesh(
    radius_m: float, length_m: float, n_axial: int = N_AXIAL, n_theta: int = N_THETA
) -> tuple[np.ndarray, np.ndarray]:
    """Open-ended, single midsurface cylindrical shell; thickness lives in Cloth material."""
    if radius_m <= 0 or length_m <= 0 or n_axial < 2 or n_theta < 8:
        raise ValueError("Invalid shell mesh dimensions/resolution")
    vertices: list[tuple[float, float, float]] = []
    for i in range(n_axial):
        x = -0.090 + length_m * i / (n_axial - 1)
        for j in range(n_theta):
            theta = 2.0 * math.pi * j / n_theta
            vertices.append((x, radius_m * math.cos(theta), radius_m * math.sin(theta)))
    faces: list[tuple[int, int, int]] = []
    for i in range(n_axial - 1):
        for j in range(n_theta):
            a = i * n_theta + j
            b = i * n_theta + (j + 1) % n_theta
            c = (i + 1) * n_theta + (j + 1) % n_theta
            d = (i + 1) * n_theta + j
            faces.extend(((a, b, c), (a, c, d)))
    return np.asarray(vertices, dtype=np.float32), np.asarray(faces, dtype=np.int32)


def write_obj(path: Path, vertices: np.ndarray, faces: np.ndarray) -> None:
    with path.open("w", encoding="utf-8") as stream:
        for vertex in vertices:
            stream.write("v %.9g %.9g %.9g\n" % tuple(float(x) for x in vertex))
        for face in faces:
            stream.write("f %d %d %d\n" % tuple(int(x) + 1 for x in face))


def to_numpy(value: Any) -> np.ndarray:
    """Safe GPU tensor conversion; CUDA tensors must pass through CPU first."""
    if hasattr(value, "detach"):
        value = value.detach()
    if hasattr(value, "cpu"):
        value = value.cpu()
    if hasattr(value, "numpy"):
        value = value.numpy()
    return np.asarray(value)


def build_history_rows(
    history: dict[str, np.ndarray], params: dict[str, Any], duration_s: float, steps: int
) -> list[dict[str, Any]]:
    """Map the measured/supplied gas history onto a compressed clock.

    The integrated fold travel is a reference input signal, not a Genesis result.
    Source mass and source gas volume are integrated on the original 20.7 s clock.
    """
    tube = params["tube"]
    radius_m = float(tube["R_mm"]) / 1000.0
    lumen_radius_m = float(tube["natural_diameter_mm"]) / 2000.0
    shell_length_m = (
        float(tube["segment_length_mm"]) + float(tube["inner_tail_short_mm"])
    ) / 1000.0
    shell_thickness_m = float(tube["film_thickness_mm"]) / 1000.0
    density = float(params["film"]["density_kg_m3"])
    shell_area_m2 = 2.0 * math.pi * radius_m * shell_length_m
    shell_mass_kg = shell_area_m2 * shell_thickness_m * density
    lumen_volume_m3 = math.pi * lumen_radius_m**2 * shell_length_m
    compression = SOURCE_HISTORY_S / duration_s
    rows: list[dict[str, Any]] = []
    source_mass = 0.0
    source_volume = 0.0
    reference_front = 0.0
    previous = None
    for step in range(steps + 1):
        sim_time = duration_s * step / steps
        source_time = sim_time * compression
        sampled = {
            key: float(np.interp(source_time, history["time_s"], history[key]))
            for key in GAS_CP_COLUMNS
        }
        p_bar = sampled["p_gauge_Pa"] / 100000.0
        pump_q_l_min = max(0.0, 16.5 - 11.25 * p_bar)
        q_m3_s = (
            sampled["mdot_kg_s"] * R_AIR * sampled["Tgas_K"]
            / sampled["p_absolute_Pa"]
        )
        if previous is not None:
            dt_source = source_time - previous["source_time_s"]
            source_mass += 0.5 * (
                previous["mdot_kg_s"] + sampled["mdot_kg_s"]
            ) * dt_source
            source_volume += 0.5 * (
                previous["q_m3_s"] + q_m3_s
            ) * dt_source
            reference_front += 0.5 * (
                previous["v_growth_m_s"] + sampled["v_growth_m_s"]
            ) * dt_source
        rows.append({
            "step": step,
            "time_s": sim_time,
            "source_time_s": source_time,
            "phase": "extension_reference",
            "p_gauge_Pa": sampled["p_gauge_Pa"],
            "p_absolute_Pa": sampled["p_absolute_Pa"],
            "mdot_kg_s": sampled["mdot_kg_s"],
            "Tgas_K": sampled["Tgas_K"],
            "pump_Q_datasheet_L_min": pump_q_l_min,
            "q_from_mdot_m3_s": q_m3_s,
            "input_v_growth_m_s": sampled["v_growth_m_s"],
            "pressure_history_front_integral_mm": reference_front * 1000.0,
            "genesis_fold_locus_mm": "",
            "source_cumulative_mass_kg": source_mass,
            "source_cumulative_gas_volume_m3": source_volume,
            "nominal_lumen_volume_m3": lumen_volume_m3,
            "thin_shell_mass_kg": shell_mass_kg,
            "genesis_contact_count": "",
            "contact_count_status": "not exposed/queried by this preflight",
        })
        previous = {
            "source_time_s": source_time,
            "mdot_kg_s": sampled["mdot_kg_s"],
            "q_m3_s": q_m3_s,
            "v_growth_m_s": sampled["v_growth_m_s"],
        }
    return rows


def inspect_genesis_api(gs: Any) -> dict[str, Any]:
    cloth = getattr(getattr(gs.materials, "FEM", None), "Cloth", None)
    if cloth is None:
        raise RuntimeError("Installed Genesis has no gs.materials.FEM.Cloth")
    try:
        cloth_signature = str(inspect.signature(cloth))
    except (TypeError, ValueError):
        cloth_signature = "inspect.signature unavailable; model_fields checked"
    fields = getattr(cloth, "model_fields", {})
    field_names = sorted(fields.keys()) if fields else []
    required_fields = {"E", "nu", "rho", "thickness", "bending_stiffness", "friction_mu"}
    missing_fields = sorted(required_fields.difference(field_names))
    if missing_fields:
        raise RuntimeError("FEM.Cloth missing expected fields: " + ", ".join(missing_fields))
    return {
        "genesis_version": getattr(gs, "__version__", "unknown"),
        "cloth_signature": cloth_signature,
        "cloth_model_fields": field_names,
        "cloth_required_fields_present": True,
        "IPCCouplerOptions_present": hasattr(gs.options, "IPCCouplerOptions"),
        "FEMOptions_present": hasattr(gs.options, "FEMOptions"),
        "Rigid_material_present": hasattr(gs.materials, "Rigid"),
        "Mesh_morph_present": hasattr(gs.morphs, "Mesh"),
        "Scene_add_camera_present": hasattr(gs.Scene, "add_camera"),
        "Scene_step_present": hasattr(gs.Scene, "step"),
        "pressure_surface_traction_public_api": False,
        "pressure_surface_traction_note": (
            "No public per-face internal-pressure traction API was found in the "
            "FEM.Cloth/FEMEntity interface inspected for this adapter."
        ),
        "cloth_constitutive_note": (
            "Genesis IPC Cloth uses its shell constitutive implementation; it does "
            "not accept R71 C10/D1 Neo-Hookean parameters directly."
        ),
    }


def add_blade_walls(gs: Any, scene: Any, params: dict[str, Any], mu: float) -> None:
    tube = params["tube"]
    station = params["stations"]["18m"]
    lower_y = -float(tube["R_mm"]) / 1000.0 - 0.00030
    upper_y = lower_y + float(station["clear_height_mm"]) / 1000.0
    half_z = max(abs(float(z)) for z in station["web_z_mm"]) / 1000.0
    length_x = (
        float(tube["segment_length_mm"]) + float(tube["inner_tail_short_mm"])
    ) / 1000.0
    center_x = 0.105
    wall_thickness = 0.002
    rigid = gs.materials.Rigid(
        rho=7850.0, friction=mu, coup_friction=mu, coup_type="ipc_only"
    )
    scene.add_entity(
        morph=gs.morphs.Box(
            pos=(center_x, lower_y - wall_thickness / 2.0, 0.0),
            size=(length_x, wall_thickness, 2.0 * half_z),
            fixed=True,
        ),
        material=rigid,
    )
    scene.add_entity(
        morph=gs.morphs.Box(
            pos=(center_x, upper_y + wall_thickness / 2.0, 0.0),
            size=(length_x, wall_thickness, 2.0 * half_z),
            fixed=True,
        ),
        material=rigid,
    )
    for z_web in station["web_z_mm"]:
        scene.add_entity(
            morph=gs.morphs.Box(
                pos=(center_x, 0.5 * (lower_y + upper_y), float(z_web) / 1000.0),
                size=(length_x, upper_y - lower_y, wall_thickness),
                fixed=True,
            ),
            material=rigid,
        )


def write_initial_camera_frame(scene: Any, out_dir: Path) -> dict[str, Any]:
    """Best-effort Genesis camera render; never fabricates an image if API differs."""
    result: dict[str, Any] = {"status": "not_rendered"}
    try:
        camera = scene.add_camera(
            res=(1280, 720),
            pos=(0.42, 0.20, 0.42),
            lookat=(0.10, 0.0, 0.0),
            fov=55,
        )
        rendered = camera.render()
        rgb = rendered[0] if isinstance(rendered, tuple) else rendered
        rgb_array = to_numpy(rgb)
        if rgb_array.ndim != 3 or rgb_array.shape[-1] < 3:
            raise RuntimeError(f"Unexpected camera image shape: {rgb_array.shape}")
        rgb_array = rgb_array[..., :3]
        if rgb_array.dtype != np.uint8:
            rgb_array = np.asarray(np.clip(rgb_array * 255.0, 0.0, 255.0), dtype=np.uint8)
        image_path = out_dir / "r71_genesis_initial_shell.png"
        try:
            from PIL import Image
            Image.fromarray(rgb_array).save(image_path)
        except ImportError:
            import imageio.v3 as iio
            iio.imwrite(image_path, rgb_array)
        result = {"status": "rendered_initial_state_only", "path": str(image_path)}
    except Exception as exc:
        result = {"status": "camera_api_unavailable_or_render_failed", "error": f"{type(exc).__name__}: {exc}"}
    return result


def run_genesis_smoke_test(
    args: argparse.Namespace, params: dict[str, Any], vertices: np.ndarray, faces: np.ndarray
) -> dict[str, Any]:
    if args.material_mode != "e-contrast":
        raise RuntimeError(
            "R71 C10/D1 Neo-Hookean baseline is not directly representable by the "
            "inspected Genesis Cloth API. Use --material-mode e-contrast only for "
            "an explicitly separate E_contrast=208 MPa comparison, or stop at preflight."
        )
    import genesis as gs

    api = inspect_genesis_api(gs)
    if not api["IPCCouplerOptions_present"] or not api["FEMOptions_present"]:
        raise RuntimeError("Installed Genesis lacks FEMOptions or IPCCouplerOptions")
    gs.init(backend=gs.gpu, precision="32", logging_level="warning")
    params["film"]["nu_contrast"] = args.nu
    material = gs.materials.FEM.Cloth(
        E=float(params["film"]["E_contrast_MPa"]) * 1e6,
        nu=args.nu,
        rho=float(params["film"]["density_kg_m3"]),
        thickness=float(params["tube"]["film_thickness_mm"]) / 1000.0,
        bending_stiffness=None,
        friction_mu=args.mu,
    )
    shell_path = OUT_DIR / "r71_thin_wall_shell.obj"
    write_obj(shell_path, vertices, faces)
    scene = gs.Scene(
        sim_options=gs.options.SimOptions(
            dt=args.duration_s / args.steps,
            substeps=1,
            gravity=(0.0, -9.81, 0.0),
        ),
        fem_options=gs.options.FEMOptions(),
        coupler_options=gs.options.IPCCouplerOptions(),
        show_viewer=args.viewer,
    )
    add_blade_walls(gs, scene, params, args.mu)
    shell_entity = scene.add_entity(
        morph=gs.morphs.Mesh(file=str(shell_path)),
        material=material,
    )
    scene.build(n_envs=0)
    start = time.perf_counter()
    scene.step()
    elapsed = time.perf_counter() - start
    camera = write_initial_camera_frame(scene, OUT_DIR)
    api.update({
        "cloth_entity_type": str(type(shell_entity)),
        "set_verts_pos_present": callable(getattr(shell_entity, "set_verts_pos", None)),
        "get_verts_pos_present": callable(getattr(shell_entity, "get_verts_pos", None)),
        "one_genesis_step_completed": True,
        "one_step_wall_seconds": elapsed,
        "camera": camera,
        "material_run_classification": "E_contrast_208MPa_separate_comparison_only",
        "pressure_traction_applied": False,
        "eversion_front_driven_in_genesis": False,
    })
    return api


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gas-csv", type=Path, default=DEFAULT_GAS_CSV)
    parser.add_argument("--duration-s", type=float, default=3.0)
    parser.add_argument("--steps", type=int, default=600)
    parser.add_argument("--mu", type=float, default=0.20)
    parser.add_argument("--nu", type=float, choices=(0.35, 0.45), default=0.35)
    parser.add_argument(
        "--material-mode", choices=("preflight-only", "e-contrast"),
        default="preflight-only",
    )
    parser.add_argument("--api-smoke-test", action="store_true")
    parser.add_argument("--viewer", action="store_true")
    args = parser.parse_args()
    if not 0.0 <= args.mu <= 0.8:
        parser.error("--mu must be in [0, 0.8]")
    if not 0.0 < args.duration_s <= SOURCE_HISTORY_S:
        parser.error("--duration-s must be in (0, 20.7]")
    if not 1 <= args.steps <= 100000:
        parser.error("--steps must be in [1, 100000]")

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    params = read_params()
    history = read_gas_history(args.gas_csv)
    tube = params["tube"]
    radius_m = float(tube["R_mm"]) / 1000.0
    shell_length_m = (
        float(tube["segment_length_mm"]) + float(tube["inner_tail_short_mm"])
    ) / 1000.0
    vertices, faces = shell_cylinder_mesh(radius_m, shell_length_m)
    shell_path = OUT_DIR / "r71_thin_wall_shell.obj"
    write_obj(shell_path, vertices, faces)

    rows = build_history_rows(history, params, args.duration_s, args.steps)
    csv_path = OUT_DIR / "r71_cloth_process.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    tube_bottom_y_mm = -float(tube["R_mm"])
    lower_skin_y_mm = tube_bottom_y_mm - 0.30
    report: dict[str, Any] = {
        "title": "R71 Genesis thin-wall vine shell preflight",
        "status": "PREFLIGHT_ARTIFACTS_READY_GENESIS_NOT_RUN",
        "physical_verdict": "NOT_ASSESSED",
        "source_parameters_file": str(PARAMS_PATH),
        "hard_parameters_read_only": True,
        "geometry": {
            "type": "single open-ended cylindrical midsurface shell; not a solid and not particles",
            "radius_reference_mm": tube["R_mm"],
            "shell_thickness_mm": tube["film_thickness_mm"],
            "segment_length_mm": tube["segment_length_mm"],
            "inner_tail_short_mm": tube["inner_tail_short_mm"],
            "mesh_vertices": int(len(vertices)),
            "mesh_triangles": int(len(faces)),
            "lower_tube_datum_Y_mm": tube_bottom_y_mm,
            "lower_skin_Y_mm": lower_skin_y_mm,
            "nominal_clearance_mm": 0.30,
            "OD_ID_thickness_conflict": {
                "nominal_OD_mm": tube["nominal_diameter_mm"],
                "natural_ID_mm": tube["natural_diameter_mm"],
                "OD_ID_implied_radial_thickness_mm": (
                    float(tube["nominal_diameter_mm"]) - float(tube["natural_diameter_mm"])
                ) / 2.0,
                "parameter_film_thickness_mm": tube["film_thickness_mm"],
                "resolution": (
                    "No parameter was changed. Mesh radius follows explicit R=24.25 mm "
                    "and lower-tube datum Y=-24.25 mm; nominal OD/ID and 0.12 mm "
                    "thickness remain separately reported because they are not mutually consistent."
                ),
            },
            "topology_limit": (
                "This first shell mesh is a cylindrical membrane surface, not yet a "
                "continuous U-turn eversion fold with inner/outer sleeve topology."
            ),
        },
        "material": {
            "model_requested": "Neo-Hookean",
            "C10_MPa": params["film"]["C10_MPa"],
            "D1_per_MPa": params["film"]["D10_per_MPa"],
            "density_kg_m3": params["film"]["density_kg_m3"],
            "nu_primary": 0.35,
            "nu_sensitivity": 0.45,
            "E_contrast_MPa": params["film"]["E_contrast_MPa"],
            "genesis_cloth_compatibility": (
                "Genesis FEM.Cloth takes E, nu, rho, thickness, bending_stiffness, "
                "friction_mu, and contact_resistance; it does not take C10 or D1. "
                "No C10-to-E equivalence is asserted."
            ),
            "selected_mode": args.material_mode,
            "E_contrast_is_not_primary_equivalent": True,
        },
        "gas_and_time": {
            "source_history_s": SOURCE_HISTORY_S,
            "requested_simulation_duration_s": args.duration_s,
            "time_compression_factor": SOURCE_HISTORY_S / args.duration_s,
            "non_real_pump_supply_duration_note": (
                "The compressed simulation clock is numerical time mapping. "
                "The real pump supply history remains 20.7 s; it is not physically accelerated."
            ),
            "working_gauge_kPa": params["pressure"]["working_gauge_kPa"],
            "working_absolute_kPa": params["pressure"]["working_absolute_kPa"],
            "ambient_absolute_kPa": params["pressure"]["ambient_absolute_kPa"],
            "temperature_K": params["pressure"]["temperature_K"],
            "literature_growth_range_gauge_kPa": params["pressure"]["literature_growth_range_gauge_kPa"],
            "pump_curve": "Q_L_min=max(0,16.5-11.25*p_bar)",
            "gas_history_interpolation": "linear interpolation of supplied OpenModelica CSV",
            "front_integral_classification": (
                "pressure_history_front_integral_mm integrates CSV v_growth_m_s on source time; "
                "it is an input/reference mapping, not a Genesis-computed fold locus."
            ),
        },
        "contact_and_blade": {
            "station": "18m",
            "web_Z_mm": params["stations"]["18m"]["web_z_mm"],
            "lower_skin_Y_mm": lower_skin_y_mm,
            "upper_skin_Y_mm": lower_skin_y_mm + params["stations"]["18m"]["clear_height_mm"],
            "gravity_m_s2": [0.0, -9.81, 0.0],
            "mu_wall_film": args.mu,
            "mu_film_film": args.mu,
            "law": "constant Coulomb friction requested; actual IPC behavior must be verified locally",
            "hard_contact": "IPC contact, subject to installed UIPC/Genesis support",
        },
        "what_genesis_computes_if_smoke_test_runs": [
            "FEM.Cloth shell entity construction using E_contrast-only material mode",
            "IPC scene construction and one gravity/contact solver step",
            "initial-state camera image if the installed renderer API supports it",
        ],
        "what_is_mapped_or_assumed": [
            "20.7 s OpenModelica gas history linearly interpolated to compressed simulation clock",
            "input v_growth_m_s integral as a reference front trajectory, not a solved fold locus",
            "R=24.25 mm used as shell surface radius datum despite OD/ID/thickness inconsistency",
            "E_contrast=208 MPa is a separate comparison run, not a C10-equivalent material",
        ],
        "not_implemented_or_not_claimable": [
            "No public FEM.Cloth distributed internal-pressure traction is applied",
            "No Genesis-computed pressure-driven fold locus or true 180-degree eversion",
            "No continuous U-turn inner/outer sleeve topology yet",
            "No camera keyframes of a physically simulated extension/retraction cycle",
            "No retraction/rewinding physics",
            "No claim of R71 C10/D1 Neo-Hookean constitutive equivalence",
            "No true v(p) constitutive validation or exact membrane stress",
            "No Abaqus Fluid Cavity, energy, mass scaling, or solver acceptance claim",
        ],
        "retraction": {
            "status": "not_implemented",
            "reason": "No physical eversion/retraction mechanism is present in the inspected public Cloth API path; do not synthesize a reverse trajectory and call it solved.",
        },
        "outputs": {
            "shell_obj": str(shell_path),
            "process_csv": str(csv_path),
            "report_json": str(OUT_DIR / "r71_cloth_report.json"),
            "initial_camera_frame": None,
        },
        "gas_history_check": {
            "rows": int(len(history["time_s"])),
            "start_s": float(history["time_s"][0]),
            "end_s": float(history["time_s"][-1]),
        },
        "runtime_api_check": None,
    }

    if args.api_smoke_test:
        try:
            report["runtime_api_check"] = run_genesis_smoke_test(
                args, params, vertices, faces
            )
            report["outputs"]["initial_camera_frame"] = (
                report["runtime_api_check"].get("camera", {}).get("path")
            )
            report["status"] = "GENESIS_CLOTH_IPC_SMOKE_TEST_ONLY"
        except Exception as exc:
            report["runtime_api_check"] = {
                "status": "not_completed",
                "error": f"{type(exc).__name__}: {exc}",
            }
            report["status"] = "GENESIS_API_OR_MATERIAL_GATE_BLOCKED"
    else:
        report["status"] = "PREFLIGHT_ARTIFACTS_READY_GENESIS_NOT_RUN"

    report_path = OUT_DIR / "r71_cloth_report.json"
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({
        "status": report["status"],
        "physical_verdict": report["physical_verdict"],
        "shell_vertices": len(vertices),
        "shell_triangles": len(faces),
        "time_compression_factor": SOURCE_HISTORY_S / args.duration_s,
        "outputs": report["outputs"],
        "runtime_api_check": report["runtime_api_check"],
    }, indent=2, ensure_ascii=False))
    return 0 if report["status"] == "PREFLIGHT_ARTIFACTS_READY_GENESIS_NOT_RUN" else (
        0 if report["status"] == "GENESIS_CLOTH_IPC_SMOKE_TEST_ONLY" else 2
    )


if __name__ == "__main__":
    raise SystemExit(main())
