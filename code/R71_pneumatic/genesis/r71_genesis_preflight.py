#!/usr/bin/env python3
"""R71 Genesis 1.6 preflight: pressure-driven solid-particle extrusion surrogate.

This is deliberately NOT a hollow thin-wall everting-tube model and NOT an
Abaqus-equivalent verification. Genesis MPM emitter particles provide a
measurable advancing front; the pressure-to-speed closure is inherited from
R71GasCircuit.mo. See report.json for all non-equivalences and gates.
"""
from __future__ import annotations
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
R71_ROOT = HERE.parent
REPO_ROOT = R71_ROOT.parents[1]
PARAMS_PATH = R71_ROOT / "r71_params_v0_3.json"
DEFAULT_GAS_CSV = R71_ROOT / "openmodelica" / "R71_gas_boundary.csv"
OUT_DIR = REPO_ROOT / "out" / "genesis_preflight"
SOURCE_HISTORY_S = 20.7
MPM_DT_S = 1.0e-5
AMBIENT_PA = 101325.0
RAIR = 287.05
NOZZLE_X_M = 0.0  # Fixed physical emitter location; independent of measured front.


def read_params(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def read_gas_history(path: Path) -> dict[str, np.ndarray]:
    if not path.is_file():
        raise FileNotFoundError(
            f"Gas history missing: {path}. Run OpenModelica and export "
            "R71_gas_boundary.csv first; no synthetic history is generated."
        )
    required = ("time_s", "p_gauge_Pa", "p_absolute_Pa", "mdot_kg_s", "Tgas_K")
    cols = {k: [] for k in required}
    with path.open("r", newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames or any(k not in reader.fieldnames for k in required):
            raise ValueError(f"Gas CSV must contain columns: {', '.join(required)}")
        for line, row in enumerate(reader, start=2):
            try:
                values = {k: float(row[k]) for k in required}
            except Exception as exc:
                raise ValueError(f"Invalid gas CSV row {line}: {exc}") from exc
            if not all(math.isfinite(v) for v in values.values()):
                raise ValueError(f"Non-finite gas value at CSV row {line}")
            for k, v in values.items():
                cols[k].append(v)
    arr = {k: np.asarray(v, dtype=np.float64) for k, v in cols.items()}
    if len(arr["time_s"]) < 2:
        raise ValueError("Gas CSV must contain at least two samples")
    if arr["time_s"][0] > 1e-9 or arr["time_s"][-1] < SOURCE_HISTORY_S - 0.02:
        raise ValueError("Gas CSV must span the source 0..20.7 s history")
    if np.any(np.diff(arr["time_s"]) <= 0):
        raise ValueError("Gas CSV time_s must be strictly increasing")
    if np.any(arr["p_absolute_Pa"] <= 0) or np.any(arr["Tgas_K"] <= 0) or np.any(arr["mdot_kg_s"] < 0):
        raise ValueError("Gas CSV contains nonphysical absolute pressure, temperature, or mass flow")
    mismatch = np.abs(arr["p_absolute_Pa"] - arr["p_gauge_Pa"] - AMBIENT_PA)
    if np.any(mismatch > np.maximum(5.0, 1e-4 * arr["p_absolute_Pa"])):
        raise ValueError("Gas CSV absolute/gauge pressure convention mismatch")
    return arr


def pressure_at(history: dict[str, np.ndarray], source_t: float) -> tuple[float, float, float, float]:
    t = history["time_s"]
    return tuple(float(np.interp(source_t, t, history[k])) for k in
                 ("p_gauge_Pa", "p_absolute_Pa", "mdot_kg_s", "Tgas_K"))


def material_density_front(positions: np.ndarray, particle_size: float) -> float:
    """99th-percentile particle-X front proxy; never used to position the emitter."""
    if positions.shape[0] == 0:
        return float("nan")
    x = positions[:, 0]
    return float(np.quantile(x, 0.99))


def make_report(params: dict, args: argparse.Namespace, history: dict[str, np.ndarray],
                sim_dt: float, mpm_substeps: int) -> dict:
    tube = params["tube"]
    gas = params["gas"]
    film = params["film"]
    station = params["stations"][args.station]
    c10 = float(film["C10_MPa"])
    nu = float(film["nu_contrast"])
    e_small = 4.0 * c10 * (1.0 + nu)
    factor = SOURCE_HISTORY_S / args.duration_s
    p_start_pa = float(gas["pStartGauge_Pa"])
    abaqus_recommendations = [
            {"risk": "Constitutive scale mismatch", "evidence": "R71 carries C10=50.3 MPa and separate E_contrast=208 MPa; small-strain E from C10 with nu=0.35 is about %.2f MPa." % e_small, "recommendation": "Keep Neo-Hookean C10=50.3 MPa as the primary Abaqus material; label E=208 MPa only as a separate contrast/sensitivity case, not an equivalent material."},
            {"risk": "Initial contact / clearance", "evidence": "Tube bottom=-24.25 mm; lower skin=-24.55 mm; nominal clearance=0.30 mm.", "recommendation": "In Abaqus inspect initial overclosure/contact status on every generated wall face; do not interpret Genesis particle proximity as resolving this sub-millimetre gap."},
            {"risk": "Time compression", "evidence": "20.7 s source gas history mapped to %.3f s (%.3fx)." % (args.duration_s, factor), "recommendation": "Keep T=0.3/1.0/3.0 s Abaqus sensitivity runs and energy gates; do not call compressed inflator history a physical pump transient."},
            {"risk": "Gas history / pressure convention", "evidence": "Source CSV contains gauge and absolute pressure; Abaqus PCAV is gauge pressure.", "recommendation": "Check PCAV starts at 0 MPa gauge (0.101325 MPa absolute), rises monotonically, CVOL stays positive and CMASS increases; keep exactly one inflator source."},
            {"risk": "Walls and friction", "evidence": "Genesis uses local rigid boxes and coupling friction only; it does not reproduce Abaqus shell SNEG or full cavity walls.", "recommendation": "In Abaqus audit all four wall normals, closed cavity topology, RPs, PipeOuter-to-R71_BLADE_WALLS assignment, IP_Wall/IP_Self and the full mu sweep."},
            {"risk": "Output acceptance gates", "evidence": "Genesis outputs particle kinematics and a contact-proximity proxy only.", "recommendation": "Retain Abaqus CVOL, CMASS, PCAV, CTEMP, MINFL, ALLKE/ALLIE and ALLAE/ALLIE hard gates; missing histories remain FAIL."},
            {"risk": "Pressure-driven front is not physical eversion", "evidence": "The MPM emitter advances a solid particle stream; it has no fold inversion or internal pressure traction.", "recommendation": "Use this run only to expose sign, pressure-history, scale, gravity and gross wall-proximity errors; physical eversion claims require Abaqus plus bench imaging."},
            {"risk": "Coordinate-frame consistency", "evidence": "R71 local frame is X=axial, Y=height, Z=width; lower skin Y=-(R+0.30 mm); webs at Z=+/-half_width.", "recommendation": "Before Abaqus execution, verify the same axis map in tube, blade walls, gravity, contact surfaces and station CAD; verify the lower-skin offset and both web Z planes numerically."},
            {"risk": "Fluid cavity topology / pressure coupling", "evidence": "The Genesis surrogate contains no gas cavity and cannot audit Abaqus cavity closure.", "recommendation": "In the Abaqus deck inspect Fluid Cavity closed-face topology, shell side (SNEG), cavity reference point (RP), and exactly one inflator connected to the intended cavity; reject duplicate or competing pressure sources."},
        ]
    return {
        "title": "R71 Genesis 1.6 prior/screening run",
        "status": "NOT_RUN_YET",
        "physical_verdict": "NOT_ASSESSED",
        "allowed_use": ["Screen coordinate/sign conventions and pressure-history ingestion.", "Screen numerical scale and time-step divisibility.", "Screen gravity direction and gross rigid-wall proximity.", "Screen runtime stability, finite particle positions, particle count and output completeness."],
        "prohibited_claims": ["Do not claim hollow-tube eversion or a verified fold-inversion locus.", "Do not claim real physical growth speed or a validated v(p) law.", "Do not claim a measured pressure-onset or pressure-to-start threshold.", "Do not infer membrane stress, strain, wrinkling, fold radius or wrinkle length scale.", "Do not claim Abaqus contact, energy, cavity, pressure or solver acceptance from this Genesis run.", "Do not extrapolate to the 1 m prototype, full blade, or field operation."],
        "nozzle_position_m": [NOZZLE_X_M, 0.0, 0.0],
        "front_measurement": "Independent particle-position measurement: 99th percentile of particle X; not used as emitter position or emission feedback.",
        "gas_history_method": "numpy.interp linear interpolation on the validated OpenModelica CSV time_s samples",
        "p_start_source": "r71_params_v0_3.json/gas.pStartGauge_Pa",
        "p_start_value_Pa": p_start_pa,
        "mobility_interpretation": "provisional first-order numerical closure; not measured v(p) and not a physical growth-speed prediction",
        "model_class": "pressure-driven MPM particle-extrusion surrogate; solid stream, not hollow everting membrane",
        "not_abaqus_acceptance": True,
        "parameters": {
            "station": args.station, "mu": args.mu, "duration_s_requested": args.duration_s,
            "source_history_s": SOURCE_HISTORY_S, "time_compression_factor": factor,
            "time_mapping": "t_source = t_genesis * 20.7 / duration_s; numerical history compression only",
            "particle_size_m": args.particle_size, "steps": args.steps,
            "scene_dt_s": sim_dt, "mpm_dt_s": MPM_DT_S, "mpm_substeps_per_scene_step": mpm_substeps,
            "mobility_scale": args.mobility_scale, "growth_mobility_m_s_Pa": gas["growth_mobility_m_s_Pa"],
            "growth_onset_pressure_Pa": p_start_pa,
            "OD_mm": tube["nominal_diameter_mm"], "natural_ID_mm": tube["natural_diameter_mm"],
            "R_mm": tube["R_mm"], "lower_skin_gap_mm": 0.30,
            "lower_skin_Y_mm": -(float(tube["R_mm"]) + 0.30),
            "working_gauge_pressure_kPa": params["pressure"]["working_gauge_kPa"],
            "ambient_absolute_pressure_MPa": params["pressure"]["ambient_absolute_kPa"] / 1000.0,
            "Neo_Hookean_C10_MPa": c10, "nu_contrast": nu,
            "Genesis_Elastic_E_mapping_MPa": e_small,
            "Thomas_1620_Q_L_min": "max(0, 16.5 - 11.25*p_bar)",
            "pump_flow_source": "OpenModelica R71_gas_boundary.csv mdot_kg_s; no fabricated CSV",
            "web_Z_planes_mm": station["web_z_mm"],
            "coordinate_map": "X=axial, Y=blade height, Z=blade width; gravity=(0,-9.81,0)",
            "nozzle_position_m": [NOZZLE_X_M, 0.0, 0.0],
        },
        "parameter_mapping_table": [
            {"R71_source": "tube.natural_diameter_mm", "value": tube["natural_diameter_mm"], "Genesis_use": "circular emitter diameter in metres", "limitation": "solid particle stream, no inner lumen"},
            {"R71_source": "gas.growth_mobility_m_s_Pa", "value": gas["growth_mobility_m_s_Pa"], "Genesis_use": "v_raw = mobility*scale*max(p_gauge-p_start,0)", "limitation": "same provisional first-order closure, not measured v(p)"},
            {"R71_source": "gas pump Q(p)", "value": gas["Q_L_min"], "Genesis_use": "OpenModelica mdot history caps speed through q/A", "limitation": "uses source history; compressed timing is not physical pump operation"},
            {"R71_source": "film.C10_MPa", "value": c10, "Genesis_use": "converted to linear-elastic E=4*C10*(1+nu)", "limitation": "not a Neo-Hookean constitutive identity in Genesis MPM"},
            {"R71_source": "friction.mu", "value": args.mu, "Genesis_use": "rigid-wall and MPM coupling friction proxy", "limitation": "Genesis coupling/contact law differs from Abaqus Coulomb contact"},
            {"R71_source": "station web_z_mm", "value": station["web_z_mm"], "Genesis_use": "finite local rigid web segments", "limitation": "only local height around tube is represented"},
        ],
        "genesis_non_equivalent_to_abaqus": [
            "No hollow thin-wall membrane, inner/outer skin, fold geometry, or verified 180-degree eversion locus.",
            "Emitter creates a solid cylindrical particle stream; x_front is the observed leading material-density gradient (last axial bin above 10% of peak occupancy), not an assumed linear trajectory or fold locus.",
            "No internal gas cavity, pressure traction, fluid-structure coupling, or closed gas mass balance inside Genesis.",
            "Genesis MPM Elastic is linear elastic; C10 is mapped to a small-strain E only for stiffness-scale screening.",
            "Particle discretization cannot resolve the 0.30 mm lower-skin clearance when particle size is millimetres.",
            "Rigid-wall contact and friction are a qualitative proxy; not Abaqus General Contact, shell SNEG, or exact interface pairing.",
            "No Abaqus shell integration, hourglass control, mass scaling, ALLKE/ALLIE or ALLAE/ALLIE acceptance equivalence.",
            "Time compression maps the 20.7 s source gas history into the requested duration; it does not accelerate the real Thomas pump.",
        ],
        "stability_guards": {
            "max_steps": 3000, "max_particles": 200000,
            "mpm_dt_s": MPM_DT_S, "scene_dt_divisibility": "scene_dt / mpm_dt must be an integer",
            "no_np_clip_growth_speed": True, "no_get_state_api": True,
            "particle_count_runtime_gate": ">50 active particles required for a meaningful screening run; not a physical validation gate",
            "finite_positions_required": True, "steps_completed_must_equal_requested": True,
            "nonempty_progress_csv_required": True, "front_proxy_must_be_finite": True,
            "no_particle_recycling_required": True,
            "out_directory": str(OUT_DIR), "finite_state_gate": True,
            "domain_m": {"lower": [-0.10, -0.10, -0.30], "upper": [0.40, 0.10, 0.30]},
            "gravity_m_s2": [0.0, -9.81, 0.0],
            "particle_recycling": "max_particles cap; if reached, front metric may become invalid and run is flagged",
        },
        "abaqus_corrections": abaqus_recommendations,
        "abaqus_cores": abaqus_recommendations,
        "gas_history_check": {"samples": int(len(history["time_s"])), "start_s": float(history["time_s"][0]), "end_s": float(history["time_s"][-1]), "strictly_monotonic": True},
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--station", choices=("18m", "50m"), default="18m")
    ap.add_argument("--mu", type=float, default=0.20)
    ap.add_argument("--duration-s", type=float, default=3.0)
    ap.add_argument("--particle-size", type=float, default=0.006, help="MPM particle diameter in metres")
    ap.add_argument("--steps", type=int, default=3000)
    ap.add_argument("--mobility-scale", type=float, choices=(0.5, 1.0, 2.0), default=1.0)
    ap.add_argument("--gas-csv", type=Path, default=DEFAULT_GAS_CSV)
    ap.add_argument("--max-particles", type=int, default=200000)
    ap.add_argument("--viewer", action="store_true", help="Open Genesis viewer; default is headless")
    args = ap.parse_args()
    if not (0.0 <= args.mu <= 0.8): ap.error("--mu must be within the R71 scan range [0, 0.8]")
    if not (0.0 < args.duration_s <= 20.7): ap.error("--duration-s must be in (0, 20.7]")
    if not (0.001 <= args.particle_size <= 0.02): ap.error("--particle-size must be 0.001..0.02 m")
    if not (1 <= args.steps <= 3000): ap.error("--steps must be 1..3000")
    if not (51 <= args.max_particles <= 200000): ap.error("--max-particles must be 51..200000")
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    params = read_params(PARAMS_PATH)
    history = read_gas_history(args.gas_csv)
    sim_dt = args.duration_s / args.steps
    ratio = sim_dt / MPM_DT_S
    mpm_substeps = int(round(ratio))
    if mpm_substeps < 1 or not math.isclose(ratio, mpm_substeps, rel_tol=0.0, abs_tol=1e-8):
        raise ValueError("duration/steps must be an integer multiple of MPM dt=1e-5 s; adjust --steps or --duration-s")
    report = make_report(params, args, history, sim_dt, mpm_substeps)
    report_path = OUT_DIR / "r71_preflight_report.json"
    csv_path = OUT_DIR / "r71_preflight_progress.csv"
    npy_path = OUT_DIR / "r71_preflight_final.npy"
    report["status"] = "RUNNING"
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    import genesis as gs
    gs.init(backend=gs.gpu, precision="32", logging_level="warning")
    station = params["stations"][args.station]
    half_width_m = max(abs(float(z)) for z in station["web_z_mm"]) / 1000.0
    y_lower = -(float(params["tube"]["R_mm"]) + 0.30) / 1000.0
    tube_d = float(params["tube"]["natural_diameter_mm"]) / 1000.0
    c10_pa = float(params["film"]["C10_MPa"]) * 1e6
    nu = float(params["film"]["nu_contrast"])
    e_mpm = 4.0 * c10_pa * (1.0 + nu)
    rho = float(params["film"]["density_kg_m3"])
    p_start = float(params["gas"]["pStartGauge_Pa"])
    mobility = float(params["gas"]["growth_mobility_m_s_Pa"]) * args.mobility_scale
    # Domain encloses the real 18m/50m web planes, unlike the smaller tutorial box.
    lower = (-0.10, -0.10, -max(0.30, half_width_m + 0.02))
    upper = (0.40, 0.10, max(0.30, half_width_m + 0.02))
    scene = gs.Scene(
        sim_options=gs.options.SimOptions(dt=sim_dt, substeps=mpm_substeps, gravity=(0.0, -9.81, 0.0)),
        mpm_options=gs.options.MPMOptions(lower_bound=lower, upper_bound=upper,
                                          particle_size=args.particle_size, grid_density=128),
        show_viewer=args.viewer,
    )
    # Local rigid wall segments. Y is blade height; Z is blade width.
    wall_material = gs.materials.Rigid(rho=7850.0, friction=max(0.01, args.mu),
                                       coup_friction=args.mu, coup_softness=0.002)
    scene.add_entity(morph=gs.morphs.Box(pos=(0.15, y_lower - 0.001, 0.0),
                                        size=(0.40, 0.002, 2.0 * half_width_m), fixed=True),
                     material=wall_material)
    for zweb in station["web_z_mm"]:
        scene.add_entity(morph=gs.morphs.Box(pos=(0.15, 0.0, float(zweb) / 1000.0),
                                            size=(0.40, 0.20, 0.002), fixed=True),
                         material=wall_material)
    emitter = scene.add_emitter(material=gs.materials.MPM.Elastic(E=e_mpm, nu=nu, rho=rho),
                                max_particles=args.max_particles)
    scene.build(n_envs=0)

    start_wall = time.perf_counter()
    rows = []
    front_x_proxy_m = float("nan")
    p_gauge = 0.0
    max_seen_particles = 0
    recycled = False
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=("step", "time_s", "p_gauge_kPa", "front_x_proxy_mm",
                                               "min_z_mm", "max_z_mm", "contact_proxy"))
        writer.writeheader()
        for step in range(args.steps):
            time_s = (step + 1) * sim_dt
            source_t = time_s * SOURCE_HISTORY_S / args.duration_s
            p_gauge, p_abs, mdot, tgas = pressure_at(history, source_t)
            q_cavity = mdot * RAIR * tgas / p_abs
            area = math.pi * (float(params["tube"]["nominal_diameter_mm"]) / 1000.0) ** 2 / 4.0
            v_raw = mobility * max(0.0, p_gauge - p_start)
            v_flow = q_cavity / area
            v_growth = min(v_raw, v_flow)
            if v_growth > 0.0 and emitter.next_particle < args.max_particles:
                emitter.emit(pos=(NOZZLE_X_M, 0.0, 0.0), direction=(1.0, 0.0, 0.0),
                             speed=v_growth, droplet_shape="circle", droplet_size=tube_d)
            scene.step()
            # Genesis 1.6 returns a single-environment (N,3) array; do not index [0].
            positions = np.asarray(emitter.entity.get_particles_pos())
            if positions.ndim != 2 or positions.shape[1] != 3:
                raise RuntimeError(f"Unexpected get_particles_pos shape: {positions.shape}; expected (N,3)")
            n_particles = int(positions.shape[0])
            max_seen_particles = max(max_seen_particles, n_particles)
            if emitter.next_particle >= args.max_particles:
                recycled = True
            if n_particles:
                if not np.isfinite(positions).all():
                    raise RuntimeError("Non-finite MPM particle positions")
                front_x_proxy_m = material_density_front(positions, args.particle_size)
                min_z = float(np.min(positions[:, 2]))
                max_z = float(np.max(positions[:, 2]))
                # Contact proxy = fraction of particles within 2 particle diameters of a wall.
                d_lower = np.abs(positions[:, 1] - y_lower)
                d_web = np.minimum(np.abs(positions[:, 2] - half_width_m),
                                   np.abs(positions[:, 2] + half_width_m))
                near = (d_lower <= 2.0 * args.particle_size) | (d_web <= 2.0 * args.particle_size)
                contact_proxy = float(np.count_nonzero(near) / n_particles)
            else:
                min_z = max_z = float("nan")
                contact_proxy = 0.0
            row = {"step": step + 1, "time_s": time_s, "p_gauge_kPa": p_gauge / 1000.0,
                   "front_x_proxy_mm": front_x_proxy_m * 1000.0,
                   "min_z_mm": min_z * 1000.0, "max_z_mm": max_z * 1000.0,
                   "contact_proxy": contact_proxy}
            writer.writerow(row)
            if (step + 1) % 50 == 0: f.flush()
            rows.append(row)
    final_positions = np.asarray(emitter.entity.get_particles_pos())
    np.save(npy_path, final_positions)
    elapsed = time.perf_counter() - start_wall
    finite_positions = bool(final_positions.ndim == 2 and final_positions.shape[1] == 3 and np.isfinite(final_positions).all())
    csv_nonempty = bool(csv_path.is_file() and csv_path.stat().st_size > 0 and len(rows) > 0)
    front_values = [float(row["front_x_proxy_mm"]) for row in rows]
    front_finite = bool(front_values) and all(math.isfinite(v) for v in front_values)
    front_deltas = np.diff(np.asarray(front_values, dtype=np.float64)) if len(front_values) > 1 else np.asarray([], dtype=np.float64)
    front_monotonic_fraction = (float(np.count_nonzero(front_deltas >= -1e-9) / len(front_deltas))
                                if len(front_deltas) else None)
    steps_complete = len(rows) == args.steps
    no_recycle = not recycled
    screening_complete = (len(final_positions) > 50 and finite_positions and steps_complete and
                          no_recycle and csv_nonempty and front_finite and elapsed <= 300.0)
    report.update({
        "status": "SCREENING_COMPLETE_NO_FATAL_ERROR" if screening_complete else "SCREENING_INCOMPLETE_OR_FATAL_ERROR",
        "physical_verdict": "NOT_ASSESSED",
        "runtime": {"wall_seconds": elapsed, "steps_completed": len(rows),
                    "requested_steps": args.steps, "steps_complete": steps_complete,
                    "active_particles_final": int(len(final_positions)), "max_particles_seen": max_seen_particles,
                    "particle_cap_reached_or_recycled": recycled, "no_recycle": no_recycle,
                    "finite_positions": finite_positions, "nonempty_progress_csv": csv_nonempty,
                    "front_proxy_finite": front_finite, "target_5min_met": elapsed <= 300.0},
        "results": {"front_x_proxy_final_mm": float(front_values[-1]) if front_values else None,
                    "front_measurement": "99th percentile of observed particle X; independent of fixed emitter position",
                    "front_monotonic_fraction": front_monotonic_fraction,
                    "front_monotonic_fraction_role": "diagnostic only; not a screening success criterion",
                    "min_z_final_mm": float(rows[-1]["min_z_mm"]) if rows else None,
                    "max_z_final_mm": float(rows[-1]["max_z_mm"]) if rows else None,
                    "contact_proxy_final": float(rows[-1]["contact_proxy"]) if rows else None},
        "output_files": {"progress_csv": str(csv_path), "report_json": str(report_path),
                         "final_particles_npy": str(npy_path)},
    })
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("status", "physical_verdict", "runtime", "results", "output_files")}, indent=2, ensure_ascii=False))
    return 0 if screening_complete else 2

if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as exc:
        # Preserve a machine-readable failure state when Genesis/API/runtime aborts.
        if (OUT_DIR / "r71_preflight_report.json").is_file():
            try:
                failed_report = json.loads((OUT_DIR / "r71_preflight_report.json").read_text(encoding="utf-8"))
                failed_report.update({
                    "status": "SCREENING_ABORTED",
                    "physical_verdict": "NOT_ASSESSED",
                    "fatal_error": f"{type(exc).__name__}: {exc}",
                })
                (OUT_DIR / "r71_preflight_report.json").write_text(
                    json.dumps(failed_report, indent=2, ensure_ascii=False), encoding="utf-8"
                )
            except Exception:
                pass
        raise
