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


def add_blade_walls(gs: Any, scene: Any, params: dict[str, Any], mu: float) -> dict[str, Any]:
    """Build four fixed cavity walls with face-to-face seams and no solid overlap."""
    tube = params["tube"]
    station = params["stations"]["18m"]
    lower_y = -float(tube["R_mm"]) / 1000.0 - 0.00030
    upper_y = lower_y + float(station["clear_height_mm"]) / 1000.0
    half_z = max(abs(float(z)) for z in station["web_z_mm"]) / 1000.0
    length_x = (
        float(tube["segment_length_mm"]) + float(tube["inner_tail_short_mm"])
    ) / 1000.0
    center_x = 0.105
    t = 0.002
    seam_gap = 0.00010
    inner_half_z = half_z - t - seam_gap
    if inner_half_z <= 0 or upper_y - lower_y <= 2.0 * seam_gap:
        raise ValueError("Invalid blade cavity dimensions for non-overlapping wall layout")
    rigid = gs.materials.Rigid(
        rho=7850.0, friction=mu, coup_friction=mu, coup_type="ipc_only"
    )
    # A 0.10 mm seam clearance separates each skin from each web. This avoids
    # coplanar/overlapping rigid geometry during IPC world validation.
    scene.add_entity(
        morph=gs.morphs.Box(
            pos=(center_x, lower_y - t / 2.0, 0.0),
            size=(length_x, t, 2.0 * inner_half_z),
            fixed=True,
        ),
        material=rigid,
    )
    scene.add_entity(
        morph=gs.morphs.Box(
            pos=(center_x, upper_y + t / 2.0, 0.0),
            size=(length_x, t, 2.0 * inner_half_z),
            fixed=True,
        ),
        material=rigid,
    )
    for sign in (-1.0, 1.0):
        scene.add_entity(
            morph=gs.morphs.Box(
                pos=(center_x, 0.5 * (lower_y + upper_y),
                     sign * (half_z - t / 2.0)),
                size=(length_x, upper_y - lower_y - 2.0 * seam_gap, t),
                fixed=True,
            ),
            material=rigid,
        )
    return {
        "layout": "non-overlapping face-to-face wall seams",
        "lower_skin_y_m": lower_y - t / 2.0,
        "upper_skin_y_m": upper_y + t / 2.0,
        "skin_thickness_m": t,
        "web_center_z_m": [-(half_z-t/2.0), half_z-t/2.0],
        "web_thickness_m": t,
        "skin_half_width_m": inner_half_z,
        "skin_web_seam_clearance_m": seam_gap,
        "web_skin_seam_clearance_m": seam_gap,
        "rigid_rigid_contact_enabled": False,
        "rigid_ground_contact_enabled": False,
    }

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
            rgb_array = np.asarray(rgb_array * 255.0, dtype=np.uint8)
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




def _u_fold_mesh(front_m: float, radius_m: float, n_leg: int = 36,
                 n_bend: int = 18, n_theta: int = 16):
    """Swept hollow tube midsurface with an explicit semicircular U-turn."""
    front = max(float(front_m), 1e-5)
    xo = np.linspace(0.0, front, n_leg, endpoint=False)
    outer = np.column_stack((xo, np.zeros_like(xo)))
    a = np.linspace(-math.pi / 2.0, math.pi / 2.0, n_bend + 1)
    bend = np.column_stack((front + radius_m * np.cos(a),
                            radius_m + radius_m * np.sin(a)))
    xi = np.linspace(front, 0.0, n_leg + 1)[1:]
    inner = np.column_stack((xi, np.full_like(xi, 2.0 * radius_m)))
    path = np.vstack((outer, bend, inner))
    verts = []
    for i, (x, y) in enumerate(path):
        tangent = path[min(i + 1, len(path)-1)] - path[max(i-1, 0)]
        tangent /= max(float(np.linalg.norm(tangent)), 1e-12)
        normal = np.array([-tangent[1], tangent[0]])
        for j in range(n_theta):
            q = 2.0 * math.pi * j / n_theta
            verts.append([x + radius_m * math.cos(q) * normal[0],
                          y + radius_m * math.cos(q) * normal[1],
                          radius_m * math.sin(q)])
    faces = []
    for i in range(len(path)-1):
        for j in range(n_theta):
            p = i*n_theta+j
            q = i*n_theta+(j+1)%n_theta
            r = (i+1)*n_theta+(j+1)%n_theta
            t = (i+1)*n_theta+j
            faces.extend(((p,q,r),(p,r,t)))
    fold_ids = np.arange(n_leg*n_theta, (n_leg+n_bend+1)*n_theta, dtype=np.int32)
    return np.asarray(verts, np.float32), np.asarray(faces, np.int32), fold_ids


def _constraint_call(entity, method_name, ids, targets):
    fn = getattr(entity, method_name, None)
    if not callable(fn):
        raise RuntimeError(f"FEMEntity.{method_name} is unavailable")
    sig = inspect.signature(fn)
    params = list(sig.parameters.values())
    if not params:
        raise RuntimeError(f"No parameters exposed by {method_name}{sig}")
    idx_param = next((p for p in params if any(k in p.name.lower() for k in
        ("idx", "index", "vertex", "verts", "ids"))), params[0])
    target_param = next((p for p in params if any(k in p.name.lower() for k in
        ("target", "verts_pos", "vertex_pos", "positions"))), None)
    wants_targets = target_param is not None or (
        method_name != "set_vertex_constraints" and len(params) >= 2
    )
    selected = [idx_param]
    if wants_targets:
        selected.append(target_param if target_param is not None else
                        next((p for p in params if p is not idx_param), None))
    if any(p is None for p in selected):
        raise RuntimeError(f"Cannot map parameters for {method_name}{sig}")

    def invoke(values):
        positional, keyword = [], {}
        for parameter, value in zip(selected, values):
            if parameter.kind == inspect.Parameter.KEYWORD_ONLY:
                keyword[parameter.name] = value
            else:
                positional.append(value)
        return fn(*positional, **keyword)

    try:
        invoke([ids, targets] if wants_targets else [ids])
    except Exception as first_error:
        try:
            import torch
            device = "cuda:0" if torch.cuda.is_available() else "cpu"
            tensor_ids = torch.as_tensor(ids, dtype=torch.long, device=device)
            tensor_targets = torch.as_tensor(targets, dtype=torch.float32, device=device)
            invoke([tensor_ids, tensor_targets] if wants_targets else [tensor_ids])
        except Exception as second_error:
            raise RuntimeError(
                f"{method_name}{sig} rejected NumPy ({type(first_error).__name__}: {first_error}) "
                f"and tensor ({type(second_error).__name__}: {second_error}) arguments"
            ) from second_error


def _set_entity_positions(entity, vertices):
    try:
        entity.set_verts_pos(vertices)
    except Exception:
        import torch
        device = "cuda:0" if torch.cuda.is_available() else "cpu"
        entity.set_verts_pos(torch.as_tensor(vertices, dtype=torch.float32, device=device))


def _render_batch_first(gs, scene, path):
    result = {"saved": False, "renderer": None, "error": None}
    try:
        batch = gs.renderers.BatchRenderer()
        if hasattr(batch, "build"):
            batch.build(scene)
        if hasattr(batch, "render"):
            frame = batch.render(scene)
            if isinstance(frame, (tuple, list)):
                frame = frame[0]
            frame = to_numpy(frame)
            if frame.ndim == 4:
                frame = frame[0]
            if frame.ndim == 3 and frame.shape[-1] >= 3:
                from PIL import Image
                if frame.dtype != np.uint8:
                    if float(np.max(frame)) <= 1.0:
                        frame = frame * 255.0
                    frame = np.asarray(frame, dtype=np.uint8)
                Image.fromarray(frame[..., :3]).save(path)
                return {"saved": True, "renderer": "BatchRenderer", "path": str(path)}
    except Exception as exc:
        result["error"] = f"BatchRenderer: {type(exc).__name__}: {exc}"
    try:
        cam = scene.add_camera(res=(960,540), pos=(0.42,0.18,0.45),
                               lookat=(0.35,0.03,0.0), fov=55)
        frame = cam.render()
        frame = frame[0] if isinstance(frame, tuple) else frame
        frame = to_numpy(frame)
        if frame.ndim == 3 and frame.shape[-1] >= 3:
            from PIL import Image
            if frame.dtype != np.uint8:
                if float(np.max(frame)) <= 1.0:
                    frame = frame * 255.0
                frame = np.asarray(frame, dtype=np.uint8)
            Image.fromarray(frame[..., :3]).save(path)
            return {"saved": True, "renderer": "SceneCamera fallback", "path": str(path),
                    "batch_error": result["error"]}
    except Exception as exc:
        result["error"] = (result["error"] or "") + f"; camera: {type(exc).__name__}: {exc}"
    return result


def main_u_fold() -> int:
    """Conservative single-cylinder FEM.Cloth + IPC run; U-fold is explicitly deferred."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gas-csv", type=Path, default=DEFAULT_GAS_CSV)
    parser.add_argument("--duration-s", type=float, default=20.7)
    parser.add_argument("--steps", type=int, default=207)
    parser.add_argument("--time-compression", type=float, default=None)
    parser.add_argument("--solver-dt-s", type=float, default=2.0e-4)
    parser.add_argument("--material-mode", choices=("r71-e-proxy", "e-contrast"), default="r71-e-proxy")
    parser.add_argument("--mu", type=float, default=0.20)
    parser.add_argument("--nu", type=float, choices=(0.35, 0.45), default=0.35)
    parser.add_argument("--no-render", action="store_true")
    parser.add_argument("--viewer", action="store_true")
    args = parser.parse_args()
    if args.steps < 1 or args.duration_s <= 0 or args.solver_dt_s <= 0:
        parser.error("steps >= 1, duration > 0 and solver-dt > 0 required")
    if args.duration_s > SOURCE_HISTORY_S or not 0 <= args.mu <= 0.8:
        parser.error("duration must be <=20.7s and mu must be in [0,0.8]")
    params = read_params()
    gas = read_gas_history(args.gas_csv)
    source_dt = args.duration_s / max(args.steps - 1, 1)
    time_compression = (args.time_compression if args.time_compression is not None
                        else args.solver_dt_s / max(source_dt, 1e-12))
    if time_compression <= 0:
        parser.error("time-compression must be positive")
    solver_dt = source_dt * time_compression if args.steps > 1 else args.solver_dt_s
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    tube, film = params["tube"], params["film"]
    radius = float(tube["R_mm"]) / 1000.0
    thickness = float(tube["film_thickness_mm"]) / 1000.0
    nu = args.nu
    if args.material_mode == "e-contrast":
        young = float(film["E_contrast_MPa"]) * 1e6
        material_label = "E_contrast=208MPa_separate_comparison"
    else:
        # Explicit numerical proxy only; this is not a Neo-Hookean C10 conversion.
        young = 2.0 * float(film["C10_MPa"]) * 1e6 * (1.0 + nu)
        material_label = "assumed_E_from_C10_not_equivalent"

    import genesis as gs
    gs.init(backend=gs.gpu, precision="32", logging_level="warning")
    # Deliberately use a single, non-folded, open-ended shell. The prior U-turn
    # surface failed IPC self-distance validation before the first solver step.
    vertices, faces = shell_cylinder_mesh(
        radius, (float(tube["segment_length_mm"]) +
                 float(tube["inner_tail_short_mm"])) / 1000.0
    )
    shell_path = OUT_DIR / "r71_single_cylinder_shell.obj"
    write_obj(shell_path, vertices, faces)

    coupler_options = gs.options.IPCCouplerOptions(
        contact_enable=True,
        contact_friction_enable=True,
        two_way_coupling=True,
        enable_rigid_rigid_contact=False,
        enable_rigid_ground_contact=False,
    )
    scene = gs.Scene(
        sim_options=gs.options.SimOptions(
            dt=solver_dt, substeps=1, gravity=(0.0, -9.81, 0.0)
        ),
        fem_options=gs.options.FEMOptions(),
        coupler_options=coupler_options,
        show_viewer=args.viewer,
    )
    material = gs.materials.FEM.Cloth(
        E=young, nu=nu, rho=float(film["density_kg_m3"]),
        thickness=thickness, friction_mu=args.mu,
        model="stable_neohookean",
    )
    shell = scene.add_entity(
        morph=gs.morphs.Mesh(file=str(shell_path)),
        material=material,
    )
    wall_report = add_blade_walls(gs, scene, params, args.mu)
    # Build is the critical gate. If it fails, do not write a success report.
    scene.build(n_envs=0)

    initial = to_numpy(shell.get_verts_pos())
    n_theta = N_THETA
    tail_ids = np.arange(n_theta, dtype=np.int32)
    constraint_status = {
        "set_vertex_constraints": {"accepted": False, "signature": None, "error": None},
        "update_constraint_targets": {"accepted": False, "signature": None, "error": None},
    }
    for method_name in ("set_vertex_constraints", "update_constraint_targets"):
        fn = getattr(shell, method_name, None)
        if callable(fn):
            try:
                constraint_status[method_name]["signature"] = str(inspect.signature(fn))
            except Exception:
                constraint_status[method_name]["signature"] = "signature unavailable"
    try:
        _constraint_call(shell, "set_vertex_constraints", tail_ids, initial[tail_ids])
        constraint_status["set_vertex_constraints"]["accepted"] = True
    except Exception as exc:
        constraint_status["set_vertex_constraints"]["error"] = f"{type(exc).__name__}: {exc}"
    if constraint_status["set_vertex_constraints"]["accepted"]:
        try:
            _constraint_call(shell, "update_constraint_targets", tail_ids, initial[tail_ids])
            constraint_status["update_constraint_targets"]["accepted"] = True
        except Exception as exc:
            constraint_status["update_constraint_targets"]["error"] = f"{type(exc).__name__}: {exc}"

    rows = []
    frames = []
    if not args.no_render:
        frames.append(_render_batch_first(gs, scene, OUT_DIR / "keyframe_000_initial.png"))
    step_errors = []
    for k in range(args.steps):
        source_time = (args.duration_s * k / max(args.steps - 1, 1))
        pressure = float(np.interp(source_time, gas["time_s"], gas["p_gauge_Pa"]))
        mdot = float(np.interp(source_time, gas["time_s"], gas["mdot_kg_s"]))
        # The gas history is sampled and recorded, but no pressure load is applied
        # and no U-fold front is inferred in this conservative fallback.
        try:
            scene.step()
            state = to_numpy(shell.get_verts_pos())
            finite = bool(np.all(np.isfinite(state)))
            if not finite:
                raise RuntimeError("non-finite FEM vertex state")
        except Exception as exc:
            step_errors.append({"step": k, "source_time_s": source_time,
                                "error": f"{type(exc).__name__}: {exc}"})
            raise
        rows.append({
            "step": k + 1,
            "source_time_s": source_time,
            "simulation_time_s": (k + 1) * solver_dt,
            "phase": ("extend_reference" if source_time < args.duration_s * 0.68
                      else ("photo_reference" if source_time < args.duration_s * 0.82
                            else "retract_reference")),
            "p_gauge_Pa": pressure,
            "p_absolute_Pa": pressure + AMBIENT_PA,
            "mdot_kg_s": mdot,
            "genesis_vertex_state_finite": finite,
            "fold_constraints_accepted": False,
            "constraint_status": "DEGRADED_SINGLE_CYLINDER_NO_FOLD; " +
                "set=" + str(constraint_status["set_vertex_constraints"]["accepted"]) +
                "; update=" + str(constraint_status["update_constraint_targets"]["accepted"]),
            "genesis_fold_locus_x_m": "",
            "contact_count": "",
        })
        if not args.no_render and k + 1 in (max(1, int(args.steps * 0.68)),
                                             max(1, int(args.steps * 0.82)),
                                             args.steps):
            tag = ("photo" if k + 1 == max(1, int(args.steps * 0.68))
                   else ("retract" if k + 1 == max(1, int(args.steps * 0.82))
                         else "final"))
            frames.append(_render_batch_first(
                gs, scene, OUT_DIR / f"keyframe_{k+1:04d}_{tag}.png"
            ))

    csv_path = OUT_DIR / "r71_cloth_process.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    set_ok = constraint_status["set_vertex_constraints"]["accepted"]
    update_ok = constraint_status["update_constraint_targets"]["accepted"]
    report = {
        "title": "R71 Genesis FEM.Cloth IPC single-cylinder fallback",
        "status": "SINGLE_CYLINDER_FEM_CLOTH_IPC_STEPS_COMPLETED",
        "genesis_version": getattr(gs, "__version__", "unknown"),
        "requested_steps": args.steps,
        "completed_steps": len(rows),
        "solver_step_s": solver_dt,
        "material": {
            "mode": material_label, "E_Pa": young, "nu": nu,
            "rho_kg_m3": film["density_kg_m3"], "thickness_m": thickness,
            "C10_D1_directly_used": False,
        },
        "geometry": {
            "type": "single open-ended cylindrical thin shell; no U-turn return sleeve",
            "vertices": int(len(vertices)), "triangles": int(len(faces)),
            "tube_radius_m": radius, "film_thickness_m": thickness,
            "tail_anchor_vertex_count": int(len(tail_ids)),
            "blade_walls": wall_report,
            "self_contact_degradation": (
                "U-fold removed because previous U-fold mesh failed IPC self-distance "
                "validation (reported 7.92e-05 m separation < 2.4e-04 m thickness)."
            ),
        },
        "gas_history": {
            "csv": str(args.gas_csv), "rows": int(len(gas["time_s"])),
            "source_span_s": [float(gas["time_s"][0]), float(gas["time_s"][-1])],
            "time_compression_factor": time_compression,
            "simulation_duration_s": len(rows) * solver_dt,
            "pressure_used_as_load": False,
            "pressure_history_role": "sampled and logged only; no pressure-to-fold actuation in fallback",
        },
        "phases": {
            "extend": "reference phase only; no shell growth",
            "photo": "reference phase only; keyframe render attempted if enabled",
            "retract": "reference phase only; no motor or geometry retraction",
        },
        "genesis_calculated": [
            "scene.build() completed",
            "FEM.Cloth vertex state after each scene.step()",
            "finite-value checks",
            "IPC coupling/contact solver executed for the built scene",
        ],
        "assumed_or_mapped": [
            "E field is a numerical proxy and not a C10/D1 material equivalence",
            "gas history is sampled on the source clock but is not applied as pressure traction",
            "four cavity walls use station-18m dimensions",
        ],
        "not_claimable": [
            "U-shaped fold or eversion", "pressure-driven growth",
            "mass-conserving membrane feed", "contact count",
            "motor-driven retraction", "full blade physical validation",
        ],
        "degradation": {
            "fold": "disabled; single cylindrical shell fallback",
            "self_contact": "folded shell removed to avoid IPC self-distance sanity failure",
            "rigid_rigid_contact": "disabled; all four blade walls are fixed",
            "rigid_ground_contact": "disabled; no ground body is required",
            "pressure": "no pressure traction applied",
            "phases": "extend/photo/retract are labels only in this fallback",
        },
        "constraint_api": {
            "fold_constraints_accepted": False,
            "anchor_constraints_accepted": bool(set_ok and update_ok),
            "constraint_status": constraint_status,
        },
        "keyframes": frames,
        "step_errors": step_errors,
        "outputs": {
            "shell_obj": str(shell_path),
            "process_csv": str(csv_path),
            "report_json": str(OUT_DIR / "r71_cloth_report.json"),
        },
        "warnings": [
            "Successful completion proves only the single-shell FEM.Cloth+IPC fallback ran.",
            "No U-fold, pressure-driven eversion, physical extension, photo targeting or retraction is implemented.",
            "OD=50 mm and natural ID=48.5 mm imply 0.75 mm radial thickness, conflicting with 0.12 mm film.",
        ],
    }
    (OUT_DIR / "r71_cloth_report.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    print(json.dumps({
        "status": report["status"],
        "completed_steps": len(rows),
        "constraint_api": report["constraint_api"],
        "keyframes": frames,
        "report_json": str(OUT_DIR / "r71_cloth_report.json"),
    }, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main_u_fold())
