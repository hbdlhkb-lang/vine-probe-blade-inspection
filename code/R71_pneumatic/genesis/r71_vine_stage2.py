#!/usr/bin/env python3
"""R71 Stage 2: pressure-driven U-fold with Genesis PBD contact.

Stage 1 is an immutable dependency. This runner imports its frozen geometry
and triangle helpers, then uses Genesis PBD Cloth for membrane dynamics.
No prescribed pressure, lip trajectory, or diameter trajectory is used.
"""
from __future__ import annotations
import argparse, csv, importlib.util, json, math, sys, time
from pathlib import Path
from typing import Any
import numpy as np

HERE = Path(__file__).resolve().parent
STAGE1_PATH = HERE / "r71_vine_stage1.py"
CONFIG_PATH = HERE / "r71_vine_stage2_config.json"
DEFAULT_REPORT = HERE / "artifacts" / "R71_stage2_report.json"
DEFAULT_CSV = HERE / "artifacts" / "r71_stage2_gas_contact.csv"

def load_stage1():
    spec = importlib.util.spec_from_file_location("r71_vine_stage1_frozen", STAGE1_PATH)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Cannot load frozen Stage 1 module: {STAGE1_PATH}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module

def load_config(path: Path = CONFIG_PATH) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))

def make_stage1_config(cfg):
    base = load_stage1().load_config()
    base["geometry"].update(cfg["geometry"])
    base["resolution"]["particle_size_mm"] = [cfg["resolution"]["particle_size_mm"]]
    base["material"]["rho_area_kg_m2_target"] = cfg["material"]["rho_area_kg_m2"]
    return base

def build_initial_mesh(cfg):
    s1 = load_stage1()
    return s1, s1.build_u_fold_surface(make_stage1_config(cfg))

def write_obj(path, vertices, faces):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as stream:
        for v in vertices:
            stream.write("v %.9g %.9g %.9g\n" % tuple(float(x) for x in v))
        for f in faces:
            stream.write("f %d %d %d\n" % tuple(int(x) + 1 for x in f))

def to_numpy(value):
    if hasattr(value, "detach"): value = value.detach()
    if hasattr(value, "cpu"): value = value.cpu()
    if hasattr(value, "numpy"): value = value.numpy()
    return np.asarray(value)

def boundary_rings_for_audit(vertices, cfg):
    """Identify the two physical open-end rings from axial position and radius.

    This intentionally avoids walking remeshed face adjacency: Genesis may
    introduce T-junctions/non-manifold boundary edges. The root is the outer
    radius ring at minimum x; the free end is the inner-radius ring at its
    minimum x. Returned indices are angularly ordered for virtual closure only.
    """
    p = np.asarray(vertices, dtype=np.float64)
    x = p[:, 0]
    radius = np.linalg.norm(p[:, 1:3], axis=1)
    g = cfg["geometry"]
    R = float(g["natural_radius_m"])
    r_inner = R - 2.0 * float(g["lip_radius_m"])
    particle = float(cfg["resolution"]["particle_size_mm"]) / 1000.0
    root_tol = max(float(cfg["boundary"]["root_ring_tolerance_m"]), 0.75 * particle)
    radial_tol = max(0.75 * particle, 0.00075)

    x_min = float(np.min(x))
    root_mask = (x <= x_min + root_tol) & (np.abs(radius - R) <= radial_tol)
    root = np.flatnonzero(root_mask)
    if len(root) < 3:
        raise RuntimeError(
            f"Cannot identify outer root ring by x/radius: {len(root)} vertices; "
            f"x_min={x_min:.6g}, target_radius={R:.6g}"
        )

    inner_candidates = np.flatnonzero(np.abs(radius - r_inner) <= radial_tol)
    if len(inner_candidates) < 3:
        wider = max(1.5 * particle, 0.0015)
        inner_candidates = np.flatnonzero(np.abs(radius - r_inner) <= wider)
    if len(inner_candidates) < 3:
        raise RuntimeError(
            f"Cannot identify inner-tail ring by radius: {len(inner_candidates)} "
            f"candidates; target_radius={r_inner:.6g}"
        )
    tail_x_min = float(np.min(x[inner_candidates]))
    tail_tol = max(0.75 * particle, 0.00075)
    tail = inner_candidates[x[inner_candidates] <= tail_x_min + tail_tol]
    if len(tail) < 3:
        raise RuntimeError(
            f"Cannot identify inner-tail end ring by x/radius: {len(tail)} vertices; "
            f"x_min_on_inner_radius={tail_x_min:.6g}"
        )
    if np.intersect1d(root, tail, assume_unique=False).size:
        raise RuntimeError("Outer root and inner-tail ring selections overlap")

    def angular_order(indices):
        q = p[indices]
        order = np.argsort(np.arctan2(q[:, 2], q[:, 1]))
        return np.asarray(indices, dtype=np.int64)[order], np.sort(
            np.arctan2(q[:, 2], q[:, 1])
        )
    return angular_order(root), angular_order(tail)


def close_for_audit(vertices, faces, s1, cfg):
    """Close x/radius-identified end rings virtually; closure is audit-only."""
    (a, aa), (b, ab) = boundary_rings_for_audit(vertices, cfg)
    na, nb = len(a), len(b)
    annulus = []
    ia = ib = 0
    for _ in range(na + nb):
        next_a = aa[ia + 1] if ia + 1 < na else aa[0] + 2.0 * math.pi
        next_b = ab[ib + 1] if ib + 1 < nb else ab[0] + 2.0 * math.pi
        if ia < na and (ib >= nb or next_a <= next_b):
            annulus.append((int(a[ia % na]), int(a[(ia + 1) % na]), int(b[ib % nb])))
            ia += 1
        else:
            annulus.append((int(a[ia % na]), int(b[(ib + 1) % nb]), int(b[ib % nb])))
            ib += 1
    closed = np.vstack((np.asarray(faces, dtype=np.int64),
                        np.asarray(annulus, dtype=np.int64)))
    signed = s1.divergence_volume(vertices, closed)
    if abs(signed) < 1e-12:
        raise ValueError("Virtual x/radius ring closure volume is degenerate")
    membrane = np.asarray(faces, dtype=np.int64).copy()
    if signed < 0:
        membrane[:, [1, 2]] = membrane[:, [2, 1]]
        closed[:, [1, 2]] = closed[:, [2, 1]]
        signed = -signed
    return membrane, closed, float(signed)

def axial_control_volume(cfg, lip_x, lip_x0):
    radius = float(cfg["geometry"]["natural_radius_m"])
    volume = float(cfg["gas"]["V0_m3"]) + math.pi * radius**2 * (lip_x - lip_x0)
    if not math.isfinite(volume) or volume <= 0:
        raise ValueError(f"Axial control volume is not positive: {volume}")
    return volume

def gas_state(cfg, mass_kg, volume_m3):
    g = cfg["gas"]
    p_abs = mass_kg * float(g["R_specific_J_kgK"]) * float(g["temperature_K"]) / volume_m3
    p_gauge = p_abs - float(g["ambient_pressure_Pa"])
    q_l_min = max(0.0, float(g["pump_Q0_L_min"]) -
                  float(g["pump_slope_L_min_bar"]) * (p_gauge / 1e5))
    q_m3_s = q_l_min * 1e-3 / 60.0
    rho = float(g["ambient_pressure_Pa"]) / (
        float(g["R_specific_J_kgK"]) * float(g["temperature_K"]))
    return {"p_absolute_Pa": p_abs, "p_gauge_Pa": p_gauge,
            "Q_free_air_L_min": q_l_min, "mdot_kg_s": rho*q_m3_s,
            "rho_ambient_kg_m3": rho}

def identify_initial_lip_indices(rest_positions, cfg):
    """Freeze a broad, robust initial distal-ring candidate set (>=20 particles)."""
    g = cfg["geometry"]
    expected_tip_x = float(g["outer_wall_length_m"]) + float(g["initial_lip_curvature_radius_m"])
    x = np.asarray(rest_positions, dtype=np.float64)[:, 0]
    target_count = min(len(x), max(20, int(round(0.75 * int(g["n_theta"])))))
    order = np.argsort(np.abs(x - expected_tip_x), kind="stable")
    indices = np.asarray(order[:target_count], dtype=np.int64)
    if len(indices) < 20:
        raise RuntimeError(f"Initial lip candidate set too small: {len(indices)}")
    selected_span_mm = float(np.ptp(x[indices])) * 1000.0
    max_span_mm = 2.0 * float(cfg["resolution"]["particle_size_mm"])
    if selected_span_mm > max_span_mm:
        raise RuntimeError(
            f"Initial lip candidates are not a compact ring: span={selected_span_mm:.3f} mm "
            f"> {max_span_mm:.3f} mm"
        )
    return indices


def find_lip_x(positions, lip_indices):
    """Track the same frozen initial lip candidates using a median estimator."""
    p = np.asarray(positions, dtype=np.float64)
    idx = np.asarray(lip_indices, dtype=np.int64)
    if idx.size < 20 or np.max(idx) >= len(p):
        raise RuntimeError("Initial lip particle IDs are invalid or fewer than 20")
    return float(np.median(p[idx, 0]))


def identify_material_region_tags(rest_positions, initial_mesh, cfg, faces):
    """Transfer outer/lip/inner-tail material labels onto Genesis remeshed particles/faces."""
    try:
        from scipy.spatial import cKDTree
    except Exception as exc:
        raise RuntimeError("scipy is required to transfer material-region tags") from exc
    rest = np.asarray(rest_positions, dtype=np.float64)
    tree = cKDTree(np.asarray(initial_mesh.vertices, dtype=np.float64))
    _, nearest = tree.query(rest, k=1)
    n_theta = int(cfg["geometry"]["n_theta"])
    n_path = len(initial_mesh.path_s)
    n_outer = max(3, int(int(cfg["geometry"]["n_path"]) * 0.45))
    n_lip = max(8, int(int(cfg["geometry"]["n_path"]) * 0.10))
    path_index = np.minimum(np.asarray(nearest, dtype=np.int64) // n_theta, n_path - 1)
    particle_tags = np.where(path_index < n_outer, 0,
                     np.where(path_index < n_outer + n_lip, 1, 2)).astype(np.int8)
    face_tags = np.empty(len(faces), dtype=np.int8)
    for i, face in enumerate(np.asarray(faces, dtype=np.int64)):
        face_tags[i] = int(np.argmax(np.bincount(particle_tags[face], minlength=3)))
    if set(np.unique(face_tags).tolist()) != {0, 1, 2}:
        raise RuntimeError(f"Material face tagging incomplete: {np.unique(face_tags).tolist()}")
    outer_indices = np.flatnonzero(particle_tags == 0)
    lip_material_indices = np.flatnonzero(particle_tags == 1)
    tail_indices = np.flatnonzero(particle_tags == 2)
    if min(len(outer_indices), len(lip_material_indices), len(tail_indices)) < 20:
        raise RuntimeError("Material-region particle tags are unexpectedly sparse")
    return particle_tags, face_tags, outer_indices, lip_material_indices, tail_indices


def pressure_force_decomposition(positions, faces, face_tags, pressure_pa, s1):
    """Audit p*A*n by material region; virtual root closure is deliberately absent."""
    area, normals, centroids = s1.triangle_geometry(positions, faces)
    tri_force = float(pressure_pa) * area[:, None] * normals
    result = {}
    for tag, name in ((0, "outer"), (1, "lip"), (2, "inner_tail")):
        mask = np.asarray(face_tags) == tag
        if not np.any(mask):
            raise RuntimeError(f"No pressure faces found for material region {name}")
        radial = centroids[mask, 1:3]
        radial_unit = radial / np.maximum(np.linalg.norm(radial, axis=1)[:, None], 1e-15)
        radial_force = np.einsum("ij,ij->i", tri_force[mask, 1:3], radial_unit)
        result[name] = {
            "area_m2": float(np.sum(area[mask])),
            "sum_Fx_N": float(np.sum(tri_force[mask, 0])),
            "sum_Fradial_N": float(np.sum(radial_force)),
            "triangle_count": int(np.count_nonzero(mask)),
        }
    result["gas_side_direction_check"] = {
        "outer_radial_outward": result["outer"]["sum_Fradial_N"] > 0.0,
        "lip_axial_forward": result["lip"]["sum_Fx_N"] > 0.0,
        "inner_tail_radial_inward": result["inner_tail"]["sum_Fradial_N"] < 0.0,
    }
    return result


def diameter_metrics(positions, cfg, lip_x, outer_indices, tail_indices):
    p = np.asarray(positions, dtype=np.float64)
    r = np.linalg.norm(p[:, 1:3], axis=1)
    outer_r = r[np.asarray(outer_indices, dtype=np.int64)]
    tail_r = r[np.asarray(tail_indices, dtype=np.int64)]
    tail_x = p[np.asarray(tail_indices, dtype=np.int64), 0]
    if min(len(outer_r), len(tail_r)) < 20:
        return {"outer_OD_mm": None, "inner_tail_OD_mm": None, "inner_tail_axial_span_mm": None}
    return {
        "outer_OD_mm": 2*float(np.median(outer_r))*1000,
        "inner_tail_OD_mm": 2*float(np.median(tail_r))*1000,
        "inner_tail_axial_span_mm": float(np.ptp(tail_x))*1000,
    }


def contact_audit(rest_positions, current_positions, particle_size_m, chunk_size=16):
    """Bounded-memory nonlocal particle audit; never materializes all query pairs.

    Query results are processed in small point batches. Pair distances are
    vectorized per point and rest-neighbor exclusions are tested from the rest
    coordinates directly, avoiding a potentially enormous Python set.
    """
    try:
        from scipy.spatial import cKDTree
    except Exception as exc:
        return {"status": "UNAVAILABLE_SCIPY", "error": str(exc),
                "unresolved_nonlocal_pairs": None, "minimum_nonlocal_distance_mm": None}
    rest = np.asarray(rest_positions, dtype=np.float64)
    current = np.asarray(current_positions, dtype=np.float64)
    if rest.shape != current.shape or rest.ndim != 2 or rest.shape[1] != 3:
        raise ValueError("Rest/current particle arrays must have identical (N,3) shape")
    tree = cKDTree(current)
    threshold = particle_size_m * (1.0 - 1e-3)
    rest_threshold2 = particle_size_m * particle_size_m * (1.0 + 1e-9)
    unresolved, minimum, candidates_examined = 0, float("inf"), 0
    n = len(current)
    for start in range(0, n, max(1, int(chunk_size))):
        stop = min(n, start + max(1, int(chunk_size)))
        neighborhoods = tree.query_ball_point(current[start:stop], r=threshold)
        for offset, neighbors in enumerate(neighborhoods):
            i = start + offset
            js = np.asarray(neighbors, dtype=np.int64)
            js = js[js > i]  # each unordered pair exactly once; omit self
            if js.size == 0:
                continue
            candidates_examined += int(js.size)
            rest_delta = rest[js] - rest[i]
            nonlocal_mask = np.einsum("ij,ij->i", rest_delta, rest_delta) > rest_threshold2
            if not np.any(nonlocal_mask):
                continue
            selected = js[nonlocal_mask]
            delta = current[selected] - current[i]
            distances = np.sqrt(np.einsum("ij,ij->i", delta, delta))
            unresolved += int(len(selected))
            minimum = min(minimum, float(np.min(distances)))
    return {"status": "PASS" if unresolved == 0 else "CONTACT_RESIDUAL",
            "unresolved_nonlocal_pairs": unresolved,
            "candidate_pairs_examined": candidates_examined,
            "audit_chunk_size": max(1, int(chunk_size)),
            "pair_storage": "bounded_per_particle_batches_no_global_pair_set",
            "minimum_nonlocal_distance_mm": None if minimum == float("inf") else minimum*1000,
            "native_genesis_particle_collision": "enabled_by_PBD_solver",
            "triangle_level_CCD": "DEFERRED_NOT_IMPLEMENTED"}

def selfcheck(cfg):
    s1, mesh = build_initial_mesh(cfg)
    particle = float(cfg["resolution"]["particle_size_mm"])/1000
    spacing = 2*math.pi*float(cfg["geometry"]["natural_radius_m"])/int(cfg["geometry"]["n_theta"])
    assert particle <= spacing + 1e-12
    assert math.isclose(float(cfg["material"]["stretch_compliance"]), 1e-12, rel_tol=0, abs_tol=1e-24)
    lip_ids = identify_initial_lip_indices(mesh.vertices, cfg)
    assert len(lip_ids) >= 20
    _, tagged_faces, outer_ids, lip_material_ids, tail_ids = identify_material_region_tags(
        mesh.vertices, mesh, cfg, mesh.faces)
    assert len(tagged_faces) == len(mesh.faces)
    assert min(len(outer_ids), len(lip_material_ids), len(tail_ids)) >= 20
    pressure_audit = pressure_force_decomposition(
        mesh.vertices, mesh.faces, tagged_faces, 1000.0, s1)
    assert all(pressure_audit["gas_side_direction_check"].values()), pressure_audit
    n_outer = max(3, int(int(cfg["geometry"]["n_path"])*0.45))
    n_lip = max(8, int(int(cfg["geometry"]["n_path"])*0.10))
    lip_x0 = float(np.max(mesh.path_s[n_outer:n_outer+n_lip]))
    v0 = float(cfg["gas"]["V0_m3"])
    rho = float(cfg["gas"]["ambient_pressure_Pa"])/(
        float(cfg["gas"]["R_specific_J_kgK"])*float(cfg["gas"]["temperature_K"]))
    initial = gas_state(cfg, rho*v0, v0)
    assert abs(initial["p_gauge_Pa"]) < 1e-8
    return {"mesh_vertices_before_remesh": int(len(mesh.vertices)),
            "mesh_triangles_before_remesh": int(len(mesh.faces)),
            "n_path": int(cfg["geometry"]["n_path"]),
            "n_theta": int(cfg["geometry"]["n_theta"]),
            "circumference_mesh_spacing_mm": spacing*1000,
            "particle_size_mm": particle*1000,
            "particle_size_le_mesh_spacing": True,
            "stretch_compliance": float(cfg["material"]["stretch_compliance"]),
            "stretch_compliance_classification": "resolution_proxy_not_C10_D1_recovery",
            "lip_candidate_count": int(len(lip_ids)),
            "material_region_particle_counts": {"outer": int(len(outer_ids)), "lip": int(len(lip_material_ids)), "inner_tail": int(len(tail_ids))},
            "pressure_face_decomposition_at_1kPa": pressure_audit,
            "lip_x0_m": lip_x0, "V0_m3": v0,
            "initial_gauge_pressure_Pa": initial["p_gauge_Pa"],
            "volume_control": "V0 + pi*R^2*(lip_x-lip_x0)",
            "divergence_volume_role": "audit_only_never_pressure_feedback",
            "tip_open_no_cap": True, "pass": True}

def pressure_acceleration(current_positions, faces, pressure_pa, particle_mass_kg, s1):
    """Current-face p*A*n; each triangle contribution is shared equally by 3 nodes."""
    areas, normals, _ = s1.triangle_geometry(current_positions, faces)
    tri_force = pressure_pa * areas[:, None] * normals
    nodal = np.zeros_like(current_positions, dtype=np.float64)
    for corner in range(3):
        np.add.at(nodal, faces[:, corner], tri_force/3.0)
    return nodal / particle_mass_kg

def run_genesis(cfg, args):
    try:
        import genesis as gs
        import quadrants as qd
    except Exception as exc:
        raise RuntimeError("Genesis 1.6 and Quadrants must be installed") from exc

    s1, initial_mesh = build_initial_mesh(cfg)
    particle_size = float(cfg["resolution"]["particle_size_mm"])/1000
    dt = float(cfg["time"]["dt_s"])
    substeps = int(cfg["solver"]["substeps"])
    if substeps < 1:
        raise ValueError("solver.substeps must be >= 1")
    solver_dt = dt / substeps
    duration = float(args.duration_s if args.duration_s is not None else cfg["time"]["duration_s"])
    steps = int(round(duration/dt))
    if abs(steps*dt-duration) > 1e-10:
        raise ValueError("duration_s must be an integer multiple of dt_s")

    out_dir = Path(args.report).parent
    out_dir.mkdir(parents=True, exist_ok=True)
    obj_path = out_dir/"r71_stage2_initial_u_fold.obj"
    write_obj(obj_path, initial_mesh.vertices, initial_mesh.faces)

    gs.init(backend=gs.gpu if args.gpu else gs.cpu, logging_level="warning")
    zero_gravity = (0.0, 0.0, 0.0)
    sim_options = gs.options.SimOptions(dt=dt, substeps=substeps, gravity=zero_gravity)
    pbd_options = gs.options.PBDOptions(
        dt=solver_dt, gravity=zero_gravity, particle_size=particle_size,
        max_stretch_solver_iterations=int(cfg["solver"]["max_stretch_solver_iterations"]),
        max_bending_solver_iterations=int(cfg["solver"]["max_bending_solver_iterations"]),
        hash_grid_cell_size=float(cfg["solver"]["hash_grid_cell_size_m"]),
        lower_bound=tuple(cfg["solver"]["lower_bound_m"]),
        upper_bound=tuple(cfg["solver"]["upper_bound_m"]))
    scene = gs.Scene(sim_options=sim_options, pbd_options=pbd_options, show_viewer=False)

    # PBD entity remesh count is known only after build; use a checked fixed-capacity
    # Quadrants field for the per-particle acceleration supplied by Custom.
    capacity = int(cfg["solver"]["particle_field_capacity"])
    accel_field = qd.Vector.field(3, dtype=gs.qd_float, shape=(capacity,))
    accel_field.from_numpy(np.zeros((capacity, 3), dtype=gs.np_float))

    @qd.func
    def pressure_accel(pos, vel, t, i):
        return accel_field[i]

    pressure_field = gs.force_fields.Custom(pressure_accel)
    scene.add_force_field(pressure_field)
    cloth = scene.add_entity(
        material=gs.materials.PBD.Cloth(
            rho=float(cfg["material"]["rho_area_kg_m2"]),
            stretch_compliance=float(cfg["material"]["stretch_compliance"]),
            bending_compliance=float(cfg["material"]["bending_compliance"]),
            static_friction=float(cfg["friction"]["mu_self"]),
            kinetic_friction=float(cfg["friction"]["mu_self"]),
            air_resistance=float(cfg["material"]["air_resistance"])),
        morph=gs.morphs.Mesh(file=str(obj_path), pos=(0.0, 0.0, 0.0)),
        surface=gs.surfaces.Default(color=(0.2, 0.65, 0.9, 1.0), vis_mode="visual"))
    scene.build()
    # Genesis Custom force fields are inactive by default; explicitly activate
    # the pressure field or the reported gas pressure would not load the cloth.
    pressure_field.activate()
    if not bool(pressure_field.active):
        raise RuntimeError("Genesis pressure Custom force field failed to activate")

    rest = to_numpy(cloth.get_particles_pos()).astype(np.float64, copy=False)
    mesh_vertices = getattr(cloth.mesh, "verts", None)
    if mesh_vertices is None:
        mesh_vertices = getattr(cloth.mesh, "vertices", None)
    if mesh_vertices is None:
        raise RuntimeError("Genesis cloth mesh exposes neither 'verts' nor 'vertices'")
    faces = np.asarray(cloth.mesh.faces, dtype=np.int64)
    if len(rest) != len(mesh_vertices):
        raise RuntimeError("PBD particle count does not match remeshed surface vertices")
    if len(rest) > capacity:
        raise RuntimeError(f"Remeshed particle count {len(rest)} exceeds capacity {capacity}")
    if int(getattr(cloth, "_particle_start", 0)) != 0:
        raise RuntimeError("Stage 2 expects the vine cloth to be the first and only PBD entity")

    (root_ring, _), _tail_ring = boundary_rings_for_audit(rest, cfg)
    root_idx = root_ring
    cloth.fix_particles(root_idx)

    membrane_faces, virtual_closed_faces, initial_div = close_for_audit(rest, faces, s1, cfg)
    # The virtual annulus exists only in virtual_closed_faces for divergence
    # volume. Pressure traction is intentionally evaluated on membrane_faces.
    if len(membrane_faces) != len(faces):
        raise RuntimeError("Pressure faces unexpectedly include virtual closure triangles")
    particle_tags, face_tags, outer_indices, lip_material_indices, tail_indices = (
        identify_material_region_tags(rest, initial_mesh, cfg, membrane_faces))
    if len(face_tags) != len(membrane_faces) or set(np.unique(face_tags).tolist()) != {0, 1, 2}:
        raise RuntimeError("Pressure-face material tagging failed")
    initial_pressure_audit = pressure_force_decomposition(
        rest, membrane_faces, face_tags, 1000.0, s1)
    if not all(initial_pressure_audit["gas_side_direction_check"].values()):
        raise RuntimeError(f"Pressure normals do not point from gas side as expected: {initial_pressure_audit}")
    rest_area, _, _ = s1.triangle_geometry(rest, membrane_faces)
    estimated_uniform_mass = float(np.sum(rest_area))*float(cfg["material"]["rho_area_kg_m2"])/len(rest)
    # Use Genesis' own per-particle mass computed by PBD2DEntity.sample():
    # _particle_mass = (remeshed surface area * cloth rho) / particle count.
    particle_mass = float(getattr(cloth, "_particle_mass", float("nan")))
    if particle_mass <= 0 or not math.isfinite(particle_mass):
        raise RuntimeError("Genesis cloth._particle_mass is unavailable or invalid")
    mass_ratio = particle_mass / estimated_uniform_mass if estimated_uniform_mass > 0 else float("nan")

    lip_indices = identify_initial_lip_indices(rest, cfg)
    lip_x0 = find_lip_x(rest, lip_indices)
    lip_x, previous_lip = lip_x0, lip_x0
    v0 = float(cfg["gas"]["V0_m3"])
    volume = axial_control_volume(cfg, lip_x, lip_x0)
    rho_ambient = float(cfg["gas"]["ambient_pressure_Pa"])/(
        float(cfg["gas"]["R_specific_J_kgK"])*float(cfg["gas"]["temperature_K"]))
    mass = rho_ambient*v0
    gas = gas_state(cfg, mass, volume)
    pressure_pa = gas["p_gauge_Pa"]
    csv_path = Path(args.csv)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    columns = ["step","time_s","lip_x_m","lip_increment_m","lip_nonnegative_fraction",
               "outer_advance_mm","inner_tail_shortening_mm","recruitment_mismatch_mm",
               "V_axial_control_m3","V_divergence_audit_m3","p_gauge_Pa","p_absolute_Pa",
               "Q_free_air_L_min","mdot_kg_s","outer_OD_mm","inner_tail_OD_mm",
               "inner_tail_axial_span_mm","outer_area_m2","outer_sum_Fx_N","outer_sum_Fradial_N",
               "lip_area_m2","lip_sum_Fx_N","lip_sum_Fradial_N","inner_tail_area_m2",
               "inner_tail_sum_Fx_N","inner_tail_sum_Fradial_N","virtual_root_area_m2",
               "virtual_root_pressure_force_N","unresolved_nonlocal_pairs",
               "minimum_nonlocal_distance_mm","contact_audit_status"]
    audit_stride = int(cfg["contact"]["audit_stride_steps"])
    negative_lip_steps, nonnegative_lip_steps, pressure_limit_exceeded = 0, 0, False
    initial_tail_span_mm = float(np.ptp(rest[tail_indices, 0])) * 1000.0
    last_contact, last_div, last_metrics = {"status":"NOT_RUN"}, initial_div, diameter_metrics(rest,cfg,lip_x,outer_indices,tail_indices)
    audit_history = [{"time_s": 0.0, **last_metrics, "outer_advance_mm": 0.0,
        "inner_tail_shortening_mm": 0.0, "recruitment_mismatch_mm": 0.0}]
    last_pressure_audit = pressure_force_decomposition(rest, membrane_faces, face_tags, pressure_pa, s1)
    virtual_root_faces = virtual_closed_faces[len(membrane_faces):]
    virtual_root_area_m2 = float(np.sum(s1.triangle_geometry(rest, virtual_root_faces)[0]))
    start_time = time.perf_counter()
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerow({"step":0,"time_s":0.0,"lip_x_m":lip_x,"lip_increment_m":0.0,
                         "lip_nonnegative_fraction":1.0,"outer_advance_mm":0.0,
                         "inner_tail_shortening_mm":0.0,"recruitment_mismatch_mm":0.0,
                         "V_axial_control_m3":volume,"V_divergence_audit_m3":last_div,
                         "p_gauge_Pa":pressure_pa,"p_absolute_Pa":gas["p_absolute_Pa"],
                         "Q_free_air_L_min":gas["Q_free_air_L_min"],"mdot_kg_s":gas["mdot_kg_s"],
                         **last_metrics,"outer_area_m2":last_pressure_audit["outer"]["area_m2"],
                         "outer_sum_Fx_N":last_pressure_audit["outer"]["sum_Fx_N"],
                         "outer_sum_Fradial_N":last_pressure_audit["outer"]["sum_Fradial_N"],
                         "lip_area_m2":last_pressure_audit["lip"]["area_m2"],
                         "lip_sum_Fx_N":last_pressure_audit["lip"]["sum_Fx_N"],
                         "lip_sum_Fradial_N":last_pressure_audit["lip"]["sum_Fradial_N"],
                         "inner_tail_area_m2":last_pressure_audit["inner_tail"]["area_m2"],
                         "inner_tail_sum_Fx_N":last_pressure_audit["inner_tail"]["sum_Fx_N"],
                         "inner_tail_sum_Fradial_N":last_pressure_audit["inner_tail"]["sum_Fradial_N"],
                         "virtual_root_area_m2":virtual_root_area_m2,
                         "virtual_root_pressure_force_N":0.0,
                         "unresolved_nonlocal_pairs":0,
                         "minimum_nonlocal_distance_mm":"","contact_audit_status":"INITIAL"})
        for step in range(1, steps+1):
            current = to_numpy(cloth.get_particles_pos()).astype(np.float64, copy=False)
            accel = pressure_acceleration(current, membrane_faces, pressure_pa, particle_mass, s1)
            buf = np.zeros((capacity,3), dtype=gs.np_float)
            buf[:len(accel)] = accel.astype(gs.np_float, copy=False)
            accel_field.from_numpy(buf)
            scene.step()

            current = to_numpy(cloth.get_particles_pos()).astype(np.float64, copy=False)
            lip_x = find_lip_x(current, lip_indices)
            increment = lip_x-previous_lip
            lip_tol = float(cfg["contact"]["lip_monotonic_tolerance_m"])
            if increment < -lip_tol:
                negative_lip_steps += 1
            else:
                nonnegative_lip_steps += 1
            volume = axial_control_volume(cfg, lip_x, lip_x0)

            # Explicit gas update; no pressure or lip trajectory is imposed.
            mass += gas["mdot_kg_s"]*dt
            gas = gas_state(cfg, mass, volume)
            pressure_pa = gas["p_gauge_Pa"]
            if pressure_pa > float(cfg["gas"]["frozen_working_pressure_Pa"]):
                pressure_limit_exceeded = True

            contact_label = ""
            if step % audit_stride == 0 or step == steps:
                last_contact = contact_audit(rest,current,particle_size)
                contact_label = last_contact["status"]
                try:
                    _, _, last_div = close_for_audit(current,faces,s1,cfg)
                except Exception:
                    last_div = float("nan")
                    contact_label = contact_label + ";DIVERGENCE_AUDIT_INVALID"
                last_metrics = diameter_metrics(current,cfg,lip_x,outer_indices,tail_indices)
                last_pressure_audit = pressure_force_decomposition(
                    current, membrane_faces, face_tags, pressure_pa, s1)
                tail_span_now = float(last_metrics["inner_tail_axial_span_mm"])
                outer_advance_now = (lip_x-lip_x0)*1000.0
                tail_shortening_now = initial_tail_span_mm-tail_span_now
                recruitment_mismatch_now = abs(outer_advance_now-tail_shortening_now)
                audit_history.append({"time_s":step*dt, **last_metrics,
                    "outer_advance_mm":outer_advance_now,
                    "inner_tail_shortening_mm":tail_shortening_now,
                    "recruitment_mismatch_mm":recruitment_mismatch_now})
            else:
                tail_span_now = float(last_metrics["inner_tail_axial_span_mm"])
                outer_advance_now = (lip_x-lip_x0)*1000.0
                tail_shortening_now = initial_tail_span_mm-tail_span_now
                recruitment_mismatch_now = abs(outer_advance_now-tail_shortening_now)
            writer.writerow({"step":step,"time_s":step*dt,"lip_x_m":lip_x,
                "lip_increment_m":increment,
                "lip_nonnegative_fraction":nonnegative_lip_steps/max(1,step),
                "outer_advance_mm":outer_advance_now,
                "inner_tail_shortening_mm":tail_shortening_now,
                "recruitment_mismatch_mm":recruitment_mismatch_now,
                "V_axial_control_m3":volume,
                "V_divergence_audit_m3":last_div if step%audit_stride==0 or step==steps else "",
                "p_gauge_Pa":pressure_pa,"p_absolute_Pa":gas["p_absolute_Pa"],
                "Q_free_air_L_min":gas["Q_free_air_L_min"],"mdot_kg_s":gas["mdot_kg_s"],
                **last_metrics,
                "outer_area_m2":last_pressure_audit["outer"]["area_m2"] if step%audit_stride==0 or step==steps else "",
                "outer_sum_Fx_N":last_pressure_audit["outer"]["sum_Fx_N"] if step%audit_stride==0 or step==steps else "",
                "outer_sum_Fradial_N":last_pressure_audit["outer"]["sum_Fradial_N"] if step%audit_stride==0 or step==steps else "",
                "lip_area_m2":last_pressure_audit["lip"]["area_m2"] if step%audit_stride==0 or step==steps else "",
                "lip_sum_Fx_N":last_pressure_audit["lip"]["sum_Fx_N"] if step%audit_stride==0 or step==steps else "",
                "lip_sum_Fradial_N":last_pressure_audit["lip"]["sum_Fradial_N"] if step%audit_stride==0 or step==steps else "",
                "inner_tail_area_m2":last_pressure_audit["inner_tail"]["area_m2"] if step%audit_stride==0 or step==steps else "",
                "inner_tail_sum_Fx_N":last_pressure_audit["inner_tail"]["sum_Fx_N"] if step%audit_stride==0 or step==steps else "",
                "inner_tail_sum_Fradial_N":last_pressure_audit["inner_tail"]["sum_Fradial_N"] if step%audit_stride==0 or step==steps else "",
                "virtual_root_area_m2":virtual_root_area_m2,
                "virtual_root_pressure_force_N":0.0,
                "unresolved_nonlocal_pairs":last_contact.get("unresolved_nonlocal_pairs",""),
                "minimum_nonlocal_distance_mm":last_contact.get("minimum_nonlocal_distance_mm",""),
                "contact_audit_status":contact_label})
            previous_lip = lip_x
            if step%1000==0:
                elapsed = time.perf_counter()-start_time
                print(f"step={step}/{steps} t={step*dt:.4f}s lip={lip_x:.6f}m "
                      f"p={pressure_pa/1000:.3f}kPa unresolved={last_contact.get('unresolved_nonlocal_pairs')} "
                      f"elapsed={elapsed:.1f}s", flush=True)
            if (step%audit_stride==0 and
                last_contact.get("unresolved_nonlocal_pairs",0) not in (0,None) and
                bool(cfg["contact"]["stop_on_unresolved_particle_contact"])):
                break

    elapsed = time.perf_counter()-start_time
    final = to_numpy(cloth.get_particles_pos()).astype(np.float64, copy=False)
    final_lip = find_lip_x(final,lip_indices)
    final_volume = axial_control_volume(cfg,final_lip,lip_x0)
    try: _, _, final_div = close_for_audit(final,faces,s1,cfg)
    except Exception: final_div = float("nan")
    final_metrics = diameter_metrics(final,cfg,final_lip,outer_indices,tail_indices)
    final_pressure_audit = pressure_force_decomposition(
        final, membrane_faces, face_tags, pressure_pa, s1)
    final_tail_span_mm = float(final_metrics["inner_tail_axial_span_mm"])
    outer_advance_mm = (final_lip-lip_x0)*1000.0
    inner_tail_shortening_mm = initial_tail_span_mm-final_tail_span_mm
    recruitment_mismatch_mm = abs(outer_advance_mm-inner_tail_shortening_mm)
    completed_steps = int(min(steps, step))
    lip_nonnegative_fraction = nonnegative_lip_steps/max(1, completed_steps)
    od_values = [float(x["outer_OD_mm"]) for x in audit_history if x.get("outer_OD_mm") is not None]
    od_min_mm = min(od_values+[float(final_metrics["outer_OD_mm"])])
    od_max_mm = max(od_values+[float(final_metrics["outer_OD_mm"])])
    tail_max_mm = max([float(x["inner_tail_axial_span_mm"]) for x in audit_history]+[final_tail_span_mm])
    tail_growth_tolerance_mm = float(cfg["acceptance"]["tail_span_growth_tolerance_mm"])
    od_gate = (od_min_mm >= float(cfg["acceptance"]["outer_OD_min_mm"])
               and od_max_mm <= float(cfg["acceptance"]["outer_OD_max_mm"]))
    lip_gate = lip_nonnegative_fraction >= float(cfg["acceptance"]["lip_nonnegative_fraction_min"])
    tail_gate = tail_max_mm <= initial_tail_span_mm+tail_growth_tolerance_mm
    recruitment_gate = recruitment_mismatch_mm <= max(
        float(cfg["acceptance"]["recruitment_absolute_tolerance_mm"]),
        float(cfg["acceptance"]["recruitment_relative_tolerance"])*max(abs(outer_advance_mm),abs(inner_tail_shortening_mm),1e-9))
    pressure_gate = (cfg["gas"]["control_volume"] == "V0 + A_cross*(lip_x-lip_x0)"
                     and cfg["gas"]["state_equation"] == "p_absolute=m*R*T/V"
                     and cfg["gas"]["divergence_volume_role"] == "audit_only_never_pressure_feedback")
    contact_pairs = last_contact.get("unresolved_nonlocal_pairs")
    contact_gate = ("BLOCKED_UNRESOLVED_PARTICLE_PAIRS" if contact_pairs not in (0,None)
                    else "PENDING_LOCAL_VISUAL_PENETRATION_REVIEW")
    acceptance = {
        "outer_OD_band_no_ballooning": {"pass": bool(od_gate),
            "min_OD_mm": od_min_mm, "max_OD_mm": od_max_mm,
            "allowed_band_mm": [float(cfg["acceptance"]["outer_OD_min_mm"]),
                                float(cfg["acceptance"]["outer_OD_max_mm"])],
            "lower_bound_measurement_tolerance_mm": float(cfg["acceptance"]["outer_OD_min_tolerance_below_nominal_mm"])},
        "lip_nonnegative_fraction": {"pass": bool(lip_gate), "fraction": lip_nonnegative_fraction,
            "minimum": float(cfg["acceptance"]["lip_nonnegative_fraction_min"]),
            "negative_steps": negative_lip_steps, "nonnegative_steps": nonnegative_lip_steps},
        "inner_tail_span_not_increasing": {"pass": bool(tail_gate),
            "initial_span_mm": initial_tail_span_mm, "max_span_mm": tail_max_mm,
            "allowed_growth_mm": tail_growth_tolerance_mm},
        "material_recruitment_balance": {"pass": bool(recruitment_gate),
            "outer_advance_mm": outer_advance_mm,
            "inner_tail_shortening_mm": inner_tail_shortening_mm,
            "mismatch_mm": recruitment_mismatch_mm},
        "pressure_from_pump_and_pV_mRT_only": {"pass": bool(pressure_gate),
            "pump_curve": "Q=max(0,16.5-11.25*p_bar_gauge) L/min",
            "gas_law": "p_absolute=m*R*T/V_axial",
            "divergence_volume_feedback": False},
        "contact_and_visual_penetration": {"status": contact_gate,
            "unresolved_nonlocal_pairs": contact_pairs,
            "triangle_level_CCD": "DEFERRED_NOT_IMPLEMENTED",
            "visual_review_required": True},
        "pbd_constitutive_validity": {
            "status": "BLOCKED_FOR_PHYSICAL_ACCEPTANCE",
            "reason": "Genesis PBD.Cloth exposes edge stretch/bending constraints, not the frozen C10/D1 membrane constitutive law or a triangle-area XPBD constraint. The iteration increase is only a numerical convergence probe."
        }
    }
    contact_numeric_gate = (contact_pairs == 0)
    acceptance["contact_and_visual_penetration"]["particle_contact_gate_pass"] = bool(contact_numeric_gate)
    all_numeric_gates = [od_gate, lip_gate, tail_gate, recruitment_gate, pressure_gate, contact_numeric_gate]
    result = {
      "stage":"R71_STAGE2_CONTACT",
      "status":"FAIL_OR_PENDING_PHYSICAL_ACCEPTANCE",
      "genesis_version":getattr(gs,"__version__","unknown"),
      "not_claimable":list(cfg["claims"]["not_claimable"]),
      "resolution_proxy":{"particle_size_mm":particle_size*1000,
        "circumference_mesh_spacing_mm":2*math.pi*float(cfg["geometry"]["natural_radius_m"])/int(cfg["geometry"]["n_theta"])*1000,
        "expected_particle_count_from_local_benchmark":int(cfg["resolution"]["expected_particle_count"]),
        "actual_particle_count":int(len(rest)),"classification":"resolution_proxy"},
      "leakage_modeled":False,
      "gas_csv_status":"PENDING_LOCAL: generated audit CSV still requires user inspection",
      "time":{"dt_s":dt,"substeps_per_scene_step":substeps,"solver_substep_dt_s":solver_dt,
        "duration_requested_s":duration,"steps_requested":steps,
        "steps_completed":min(steps,step),"elapsed_wall_s":elapsed},
      "pressure_force_field":{"type":"Genesis Custom acceleration field",
        "active":bool(pressure_field.active),
        "activation":"explicitly activated after scene.build",
        "units":"m/s^2"},
      "material":{"stretch_compliance":float(cfg["material"]["stretch_compliance"]),
        "classification":"resolution_proxy_calibration_not_C10_D1_recovery",
        "rho_area_kg_m2":float(cfg["material"]["rho_area_kg_m2"]),
        "genesis_particle_mass_kg":particle_mass,
        "area_uniform_mass_estimate_kg":estimated_uniform_mass,
        "genesis_to_area_estimate_mass_ratio":mass_ratio,
        "mass_source":"cloth._particle_mass from Genesis PBD2DEntity.sample"},
      "geometry":{"open_tip_no_cap":True,"continuous_single_surface":True,
        "root_virtual_annulus":"volume_audit_only_no_pressure_force",
        "pressure_force_surface":"membrane_faces_only_excludes_virtual_annulus",
        "pressure_face_decomposition_initial_1kPa":initial_pressure_audit,
        "pressure_face_decomposition_final":final_pressure_audit,
        "material_face_tags":{"0":"outer","1":"lip","2":"inner_tail"},
        "virtual_root_annulus":{"area_m2":virtual_root_area_m2,"pressure_force_N":0.0},
        "lip_tracking":"fixed initial distal lip candidate IDs (>=20); median current x",
        "lip_particle_count":int(len(lip_indices)),
        "lip_x0_m":lip_x0,"lip_x_final_m":final_lip,
        "lip_growth_mm":(final_lip-lip_x0)*1000,
        "negative_lip_increment_steps":negative_lip_steps,
        "nonnegative_lip_increment_fraction":lip_nonnegative_fraction,
        "outer_advance_mm":outer_advance_mm,
        "inner_tail_shortening_mm":inner_tail_shortening_mm,
        "recruitment_mismatch_mm":recruitment_mismatch_mm,
        "initial_inner_tail_axial_span_mm":initial_tail_span_mm,**final_metrics},
      "gas":{"control_volume":"V0 + pi*R^2*(lip_x-lip_x0)",
        "divergence_volume_role":"audit_only_never_pressure_feedback",
        "V0_m3":v0,"V_axial_final_m3":final_volume,
        "V_divergence_final_audit_m3":final_div,
        "p_gauge_final_Pa":gas["p_gauge_Pa"],"p_absolute_final_Pa":gas["p_absolute_Pa"],
        "Q_free_air_final_L_min":gas["Q_free_air_L_min"],
        "pressure_exceeded_frozen_13_79kPa":pressure_limit_exceeded,
        "pump_curve":"Q=max(0,16.5-11.25*p_bar_gauge) L/min",
        "mass_update":"dm=rho_ambient*Q_free_air*dt","state_equation":"p_abs=m*R*T/V_axial"},
      "acceptance":acceptance,
      "acceptance_numeric_gates_pass":bool(all(all_numeric_gates)),
      "contact":{"genesis_native_particle_self_collision":"enabled",
        "contact_audit":last_contact,"triangle_level_CCD":"DEFERRED_NOT_IMPLEMENTED",
        "unresolved_particle_contact_stops_run":bool(cfg["contact"]["stop_on_unresolved_particle_contact"])},
      "files":{"gas_contact_csv":str(csv_path),"initial_mesh_obj":str(obj_path)},
      "runtime_acceptance":"NOT_CLAIMABLE: numeric gates and local visual review required; Genesis PBD constitutive validity is blocked"}
    Path(args.report).parent.mkdir(parents=True,exist_ok=True)
    Path(args.report).write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=True),encoding="utf-8")
    print(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=True))
    return result

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config",type=Path,default=CONFIG_PATH)
    ap.add_argument("--selfcheck",action="store_true")
    ap.add_argument("--duration-s",type=float,default=None)
    ap.add_argument("--gpu",action="store_true")
    ap.add_argument("--report",type=Path,default=DEFAULT_REPORT)
    ap.add_argument("--csv",type=Path,default=DEFAULT_CSV)
    args = ap.parse_args()
    cfg = load_config(args.config)
    if args.selfcheck:
        print(json.dumps(selfcheck(cfg),indent=2,ensure_ascii=False))
        return 0
    run_genesis(cfg,args)
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
