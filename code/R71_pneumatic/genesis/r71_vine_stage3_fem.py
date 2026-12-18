#!/usr/bin/env python3
"""R71 Stage 3: pressure-driven U-fold with Genesis FEM.Cloth + IPC shell contact.

Stage 1 is an immutable dependency. This runner imports its frozen geometry
and triangle helpers, then uses Genesis FEM.Cloth and the IPC shell backend for membrane dynamics.
No prescribed pressure, lip trajectory, or diameter trajectory is used.
"""
from __future__ import annotations
import argparse, csv, importlib.util, json, math, sys, time, tempfile
from pathlib import Path
from typing import Any
import numpy as np

HERE = Path(__file__).resolve().parent
STAGE1_PATH = HERE / "r71_vine_stage1.py"
CONFIG_PATH = HERE / "r71_vine_stage3_fem_config.json"
DEFAULT_REPORT = HERE / "artifacts" / "R71_stage3_fem_report.json"
DEFAULT_CSV = HERE / "artifacts" / "r71_stage3_fem_gas_contact.csv"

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
    base["material"]["rho_area_kg_m2_target"] = float(cfg["material"]["rho_kg_m3"]) * float(cfg["material"]["thickness_m"])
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
    # FIX (2026-12-18 ROOT CAUSE): use the ACTUAL bilayer gap, which may be
    # regularized (initial_layer_gap_m) and differ from film thickness. The old
    # hardcode R-film_thickness was wrong whenever gap != film_thickness.
    gap = float(g.get("initial_layer_gap_m", g["film_thickness_m"]))
    r_inner = R - gap
    particle = float(cfg["resolution"]["particle_size_mm"]) / 1000.0
    root_tol = max(float(cfg["boundary"]["root_ring_tolerance_m"]), 0.75 * particle)
    # CRITICAL: radial_tol MUST be smaller than gap/2, otherwise the outer root
    # ring (r=R) and the free inner-tail end (r=R-gap, both at x=0 when
    # tail length == outer length) collapse into ONE selection and the tail end
    # gets pinned. That pins the supply material => pure stretch, no eversion.
    radial_tol = min(max(0.75 * particle, 0.00075), 0.4 * gap)

    x_min = float(np.min(x))
    root_mask = (x <= x_min + root_tol) & (np.abs(radius - R) <= radial_tol)
    root = np.flatnonzero(root_mask)
    if len(root) < 3:
        raise RuntimeError(
            f"Cannot identify outer root ring by x/radius: {len(root)} vertices; "
            f"x_min={x_min:.6g}, target_radius={R:.6g}"
        )

    # FIX (2026-12-18): with a concentric tail (r_inner ~= R - film_thickness),
    # radius alone cannot separate outer root from inner tail because the
    # particle-size tolerance (1.875 mm) >> film thickness (0.12 mm).
    # Separate by AXIAL position: the inner tail starts far from the outer root.
    x_span = float(np.max(x) - np.min(x))
    tail_zone = x >= x_min + 0.3 * x_span
    inner_candidates = np.flatnonzero(
        tail_zone & (np.abs(radius - r_inner) <= radial_tol)
    )
    if len(inner_candidates) < 3:
        wider = max(1.5 * particle, 0.0015)
        inner_candidates = np.flatnonzero(
            tail_zone & (np.abs(radius - r_inner) <= wider)
        )
    if len(inner_candidates) < 3:
        raise RuntimeError(
            f"Cannot identify inner-tail ring by radius+x: {len(inner_candidates)} "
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
            "native_genesis_particle_collision": "not_claimed; IPC shell collision backend",
            "triangle_level_CCD": "DEFERRED_NOT_IMPLEMENTED"}

def selfcheck(cfg):
    s1, mesh = build_initial_mesh(cfg)
    mat = cfg["material"]
    c10 = float(mat["C10_Pa"])
    nu = float(mat["nu"])
    mu = 2.0*c10
    E = 2.0*mu*(1.0+nu)
    h = float(mat["thickness_m"])
    rho = float(mat["rho_kg_m3"])
    bending = E*h**3/(24.0*(1.0-nu**2))
    assert math.isclose(mu, float(mat["mu_small_strain_Pa"]), rel_tol=1e-12)
    assert math.isclose(E, float(mat["E_Genesis_Pa"]), rel_tol=1e-12)
    assert math.isclose(h, float(cfg["geometry"]["film_thickness_m"]), rel_tol=0, abs_tol=1e-15)
    assert math.isclose(rho, 1417.0, rel_tol=0, abs_tol=1e-12)
    assert -1.0 < nu < 0.5
    assert math.isclose(bending, float(mat["bending_stiffness_Nm"]), rel_tol=1e-9)
    lip_ids = identify_initial_lip_indices(mesh.vertices, cfg)
    assert len(lip_ids) >= 20
    _, face_tags, outer_ids, lip_ids_material, tail_ids = identify_material_region_tags(
        mesh.vertices, mesh, cfg, mesh.faces)
    assert len(face_tags) == len(mesh.faces)
    assert min(len(outer_ids), len(lip_ids_material), len(tail_ids)) >= 20
    pressure_audit = pressure_force_decomposition(mesh.vertices, mesh.faces, face_tags, 1000.0, s1)
    assert all(pressure_audit["gas_side_direction_check"].values()), pressure_audit
    v0 = float(cfg["gas"]["V0_m3"])
    rho_air = float(cfg["gas"]["ambient_pressure_Pa"])/(
        float(cfg["gas"]["R_specific_J_kgK"])*float(cfg["gas"]["temperature_K"]))
    initial = gas_state(cfg, rho_air*v0, v0)
    assert abs(initial["p_gauge_Pa"]) < 1e-8
    force_probe = run_ipc_force_probe(cfg)
    zero_probe = run_zero_load_invariance_probe(cfg,steps=100) if force_probe.get("status")=="PASS" else {"status":"BLOCKED_FORCE_PROBE","pass":False}
    return {
        "mesh_vertices_before_remesh": int(len(mesh.vertices)),
        "mesh_triangles_before_remesh": int(len(mesh.faces)),
        "FEM_material": {
            "C10_Pa": c10, "D1_Pa_inverse": float(mat["D1_Pa_inverse"]),
            "mu_small_strain_Pa": mu, "E_Genesis_Pa": E, "nu": nu,
            "rho_kg_m3": rho, "thickness_m": h,
            "bending_stiffness_Nm": bending,
            "mapping": "C10/D1_to_Genesis_E/nu_calibration_proxy_not_equivalence",
        },
        "lip_candidate_count": int(len(lip_ids)),
        "material_region_vertex_counts": {"outer": int(len(outer_ids)),
            "lip": int(len(lip_ids_material)), "inner_tail": int(len(tail_ids))},
        "pressure_face_decomposition_at_1kPa": pressure_audit,
        "virtual_root_pressure_force_N": 0.0,
        "divergence_volume_role": "audit_only_never_pressure_feedback",
        "tip_open_no_cap": True,
        "runtime_force_probe": force_probe,
        "zero_load_100_step_invariance": zero_probe,
        "pass": force_probe.get("status") == "PASS" and zero_probe.get("pass",False),
    }

def pressure_nodal_forces(current_positions, faces, pressure_pa, s1, face_mask=None):
    """Consistent triangle traction: each p*A*n contribution is shared by its 3 vertices (N).

    face_mask (optional bool array over faces): if given, only these faces are
    pressurized. Used by the EXPERIMENTAL pressure_only_lip load model.
    """
    areas, normals, _ = s1.triangle_geometry(current_positions, faces)
    tri_force = float(pressure_pa)*areas[:, None]*normals
    if face_mask is not None:
        tri_force = tri_force * np.asarray(face_mask, dtype=bool)[:, None]
    nodal = np.zeros_like(current_positions, dtype=np.float64)
    for corner in range(3):
        np.add.at(nodal, faces[:, corner], tri_force/3.0)
    return nodal


def current_front_indices(pos, cfg):
    """Identify the LIVE everting-front ring from the current configuration.

    The fold front is the most-distal ring of particles (largest x) at radius
    near R.  It migrates forward as material is recruited from the inner tail,
    so the drive force must follow it; freezing the initial ring would leave
    the force behind.  This is geometric identification of WHERE the gas
    pressure resultant acts, not a prescribed trajectory.
    """
    p = np.asarray(pos, dtype=np.float64)
    R = float(cfg["geometry"]["natural_radius_m"])
    x = p[:, 0]
    x_max = float(np.max(x))
    r = np.linalg.norm(p[:, 1:3], axis=1)
    band = float(cfg["geometry"]["initial_lip_curvature_radius_m"])  # lip radius only
    cand = np.flatnonzero((x >= x_max - band) & (np.abs(r - R) <= 1.5*band))
    if len(cand) < 12:
        cand = np.flatnonzero(x >= x_max - 2.0*band)
    if len(cand) < 8:
        cand = np.argsort(x)[-max(8, int(0.5*int(cfg["geometry"]["n_theta"]))):]
    return np.asarray(cand, dtype=np.int64)


def projection_front_nodal_forces(current_positions, faces, face_tags, outer_indices,
                                  lip_indices, tail_indices, pressure_pa, cfg, s1):
    """Physics-correct pressure load for an evertingvine (literature model).

    Blumenschein et al. 2017 (quasi-static growth), Hawkes et al. 2017
    Science Robotics (pulley model), Wang et al. 2024 all agree:
        F_drive = p_gauge * A_tip,  A_tip = pi * R^2
    By the projection-area theorem the resultant of uniform pressure acting on
    the gas-side surface of an open tube equals p times the projected end area,
    directed along the growth axis.  Decomposing it face-by-face (p*A*n) is
    numerically ill-conditioned once the U-fold lip radial drop is only one
    film thickness: the lip normals rotate from axial to radial and the axial
    drive collapses (measured 0.055 N vs ~25 N expected).

    Correct decomposition used here:
      * outer wall : radial p*A*n  -> keeps the tube inflated (vector sum ~0)
      * fold lip   : axial F = p*pi*R^2 spread over the everting-front particles
      * inner tail : ZERO net force (gas pressurizes BOTH sides of the folded
                     tail; a one-sided p*A*n is spurious and collapses the tail)
    Every term is computed from the live pressure p; no prescribed trajectory.
    """
    pos = np.asarray(current_positions, dtype=np.float64)
    nodal = np.zeros_like(pos, dtype=np.float64)
    if pressure_pa <= 0.0 or not math.isfinite(pressure_pa):
        return nodal, {"F_drive_N": 0.0, "A_tip_m2": math.pi*float(cfg["geometry"]["natural_radius_m"])**2}

    R = float(cfg["geometry"]["natural_radius_m"])
    A_tip = math.pi * R * R
    # Literature-correct net eversion drive (Hawkes 2017 / Blumenschein 2017):
    #   m*x'' + (1/2) B v^n = (1/2)(P - P_y) A_tip      (inertia negligible)
    # The 1/2 is the pulley ratio; P_y is the yield pressure (growth iff P>P_y).
    # Defaults use frozen gas.pStartGauge_Pa as the P_y proxy; plastic_yield is
    # null in the frozen params, so P_y MUST ultimately be bench-measured.
    ipc_cfg = cfg.get("ipc", {})
    P_y = float(ipc_cfg.get("yield_pressure_Pa",
                            cfg.get("gas", {}).get("pStartGauge_Pa", 13790.0)))
    pulley = float(ipc_cfg.get("pulley_coefficient", 0.5))
    F_mult = float(ipc_cfg.get("force_multiplier", 1.0))  # calibration only, default 1
    overpressure = max(0.0, float(pressure_pa) - P_y)
    F_drive = pulley * overpressure * A_tip * F_mult

    # (1) outer wall radial inflation: p*A*n on tag-0 faces only.
    # Config switch outer_radial=False isolates the axial drive for diagnosis.
    if bool(cfg.get("ipc", {}).get("outer_radial_pressure", True)):
        areas, normals, _ = s1.triangle_geometry(pos, faces)
        tri_force = np.zeros((len(faces), 3), dtype=np.float64)
        outer_mask = np.asarray(face_tags) == 0
        tri_force[outer_mask] = float(pressure_pa)*areas[outer_mask, None]*normals[outer_mask]
        for corner in range(3):
            np.add.at(nodal, faces[:, corner], tri_force/3.0)

    # (2) axial eversion drive on the LIVE fold-front particles.
    front = current_front_indices(pos, cfg)
    if len(front) == 0:
        raise RuntimeError("projection_front: no everting-front particles")
    nodal[front, 0] += F_drive / float(len(front))
    return nodal, {"F_drive_N": float(F_drive), "A_tip_m2": float(A_tip),
                   "front_particles": int(len(front)),
                   "front_x_m": float(np.max(pos[:, 0]))}


def tail_feed_nodal_forces(current_positions, faces, face_tags, outer_indices,
                           tail_indices, pressure_pa, cfg, s1):
    """Drive eversion from the inner-tail SUPPLY side (material recruitment).

    True eversion recruits inner-tail material over the fold into new outer
    wall.  ``projection_front`` pulls the distal outer-wall ring forward, which
    merely stretches the membrane (diagnosed: tail span GREW).  Here the gas
    load, transmitted by the pulley ratio, pushes the inner-tail material
    forward toward/over the fold while the outer wall stays anchored at its
    root.  The supply ring is re-identified from LIVE positions every step
    (follower load), never prescribed.  No trajectory / displacement / pressure
    ceiling is hardcoded.
    """
    pos = np.asarray(current_positions, dtype=np.float64)
    nodal = np.zeros_like(pos, dtype=np.float64)
    A_tip = math.pi * float(cfg["geometry"]["natural_radius_m"]) ** 2
    if pressure_pa <= 0.0 or not math.isfinite(pressure_pa):
        return nodal, {"F_drive_N": 0.0, "A_tip_m2": A_tip, "feed_particles": 0}
    ipc_cfg = cfg.get("ipc", {})
    P_y = float(ipc_cfg.get("yield_pressure_Pa",
                            cfg.get("gas", {}).get("pStartGauge_Pa", 13790.0)))
    pulley = float(ipc_cfg.get("pulley_coefficient", 0.5))
    F_mult = float(ipc_cfg.get("force_multiplier", 1.0))
    F_drive = pulley * max(0.0, float(pressure_pa) - P_y) * A_tip * F_mult

    tail = np.asarray(tail_indices, dtype=np.int64)
    if tail.size == 0:
        raise RuntimeError("tail_feed: no inner-tail material points found")
    frac = min(1.0, max(0.05, float(ipc_cfg.get("tail_feed_fraction", 1.0))))
    if frac < 1.0:
        x = pos[tail, 0]
        n_feed = max(8, int(frac * len(tail)))
        feed = tail[np.argsort(x)[-n_feed:]]  # tail points nearest the lip
    else:
        feed = tail
    nodal[feed, 0] += F_drive / float(len(feed))

    # Optional weak radial sealing on the outer wall (keeps OD, NO axial drive).
    if bool(ipc_cfg.get("outer_radial_pressure", False)):
        seal = float(ipc_cfg.get("outer_seal_pressure_Pa", pressure_pa))
        areas, normals, _ = s1.triangle_geometry(pos, faces)
        tri_force = np.zeros((len(faces), 3), dtype=np.float64)
        outer_mask = np.asarray(face_tags) == 0
        tri_force[outer_mask] = seal * areas[outer_mask, None] * normals[outer_mask]
        for corner in range(3):
            np.add.at(nodal, faces[:, corner], tri_force / 3.0)

    return nodal, {"F_drive_N": float(F_drive), "A_tip_m2": float(A_tip),
                   "feed_particles": int(len(feed)),
                   "feed_x_mean_m": float(np.mean(pos[feed, 0]))}


def cavity_drive_nodal_forces(current_positions, faces, face_tags, outer_indices,
                              lip_indices, tail_indices, pressure_pa, cfg, s1):
    """Gas-side pressure decomposition consistent with the eversion pulley model.

    The gas cavity is the tube interior. Correct traction on the three regions:
      * outer wall (tag 0): radial OUTWARD p*A*n -> keeps the tube inflated (the
        circumferential vector sum is ~0, so it does NOT translate the tube);
      * inner tail (tag 2): radial OUTWARD (-p*A*n, because its normals point
        inward) -> presses tail material against the outer wall, the capstan
        feed that lets material be recruited over the fold;
      * fold lip (tag 1): the net axial drive F = pulley*(P-P_y)*pi*R^2 spread
        over the LIVE lip material points (identified by tag, not by the
        ambiguous outermost-x ring), directed +x.

    This is a follower load: every term is recomputed from live positions.
    No prescribed trajectory/position/velocity/pressure ceiling is used.
    """
    pos = np.asarray(current_positions, dtype=np.float64)
    nodal = np.zeros_like(pos, dtype=np.float64)
    R = float(cfg["geometry"]["natural_radius_m"])
    A_tip = math.pi * R * R
    if pressure_pa <= 0.0 or not math.isfinite(pressure_pa):
        return nodal, {"F_drive_N": 0.0, "A_tip_m2": A_tip, "feed_particles": 0}

    areas, normals, _ = s1.triangle_geometry(pos, faces)
    p = float(pressure_pa)
    tri = np.zeros((len(faces), 3), dtype=np.float64)

    # (1) outer wall: radial outward (normals already point outward).
    if bool(cfg.get("ipc", {}).get("outer_radial_pressure", True)):
        m0 = np.asarray(face_tags) == 0
        tri[m0] = p * areas[m0, None] * normals[m0]
    # (2) inner tail: radial OUTWARD = -p*A*n (its normals point inward).
    if bool(cfg.get("ipc", {}).get("inner_feed_pressure", True)):
        m2 = np.asarray(face_tags) == 2
        tri[m2] = -p * areas[m2, None] * normals[m2]
    # (2b) FOLD LIP surface pressure: the real eversion drive. Gas acts on the
    # 180-degree return; the pressure couple across the fold produces a ROLLING
    # moment (material recruits over the lip) instead of a pure tensile pull.
    # lip_pressure_sign is +1/-1 (direction judged by experiment); default off
    # so all historical experiments remain reproducible.
    if bool(cfg.get("ipc", {}).get("lip_surface_pressure", False)):
        m1 = np.asarray(face_tags) == 1
        sgn = float(cfg.get("ipc", {}).get("lip_pressure_sign", 1.0))
        tri[m1] = sgn * p * areas[m1, None] * normals[m1]
    for corner in range(3):
        np.add.at(nodal, faces[:, corner], tri / 3.0)

    # (3) axial eversion drive on the LIVE fold-lip material points.
    ipc_cfg = cfg.get("ipc", {})
    P_y = float(ipc_cfg.get("yield_pressure_Pa",
                            cfg.get("gas", {}).get("pStartGauge_Pa", 13790.0)))
    pulley = float(ipc_cfg.get("pulley_coefficient", 0.5))
    F_mult = float(ipc_cfg.get("force_multiplier", 1.0))
    F_drive = pulley * max(0.0, p - P_y) * A_tip * F_mult
    lip = np.asarray(lip_indices, dtype=np.int64)
    if lip.size == 0:
        raise RuntimeError("cavity_drive: no lip material points found")
    # Restrict to lip points that are still at the distal fold (live x near max).
    x_max = float(np.max(pos[:, 0]))
    band = max(3.0 * float(cfg["geometry"]["initial_lip_curvature_radius_m"]),
               float(cfg["geometry"]["natural_radius_m"]) * 0.10)
    live_lip = lip[pos[lip, 0] >= x_max - band]
    if len(live_lip) < 8:
        live_lip = lip[np.argsort(pos[lip, 0])[-max(8, len(lip) // 4):]]
    nodal[live_lip, 0] += F_drive / float(len(live_lip))

    return nodal, {"F_drive_N": float(F_drive), "A_tip_m2": float(A_tip),
                   "feed_particles": int(len(live_lip)),
                   "feed_x_mean_m": float(np.mean(pos[live_lip, 0])),
                   "outer_radial_N": float(np.sum(tri[np.asarray(face_tags) == 0, 1]) * 0 +
                                           float(p) * float(np.sum(areas[np.asarray(face_tags) == 0]))) }


def _unique_spatial_map(source_positions, query_positions, max_distance_m, label):
    """Return query-index -> source-index bijection using live geometric anchors."""
    from scipy.spatial import cKDTree
    source = np.asarray(source_positions, dtype=np.float64)
    query = np.asarray(query_positions, dtype=np.float64)
    if source.shape != query.shape or source.ndim != 2 or source.shape[1] != 3:
        raise RuntimeError(f"{label}: source/query vertex shapes differ: {source.shape} vs {query.shape}")
    distances, indices = cKDTree(source).query(query, k=1)
    if len(np.unique(indices)) != len(indices):
        raise RuntimeError(f"{label}: nearest-anchor mapping is not one-to-one")
    max_d = float(np.max(distances)) if len(distances) else 0.0
    if max_d > float(max_distance_m):
        raise RuntimeError(f"{label}: anchor drift {max_d:.6g} m exceeds {max_distance_m:.6g} m")
    return np.asarray(indices, dtype=np.int64), max_d


def map_current_to_stable(current_positions, previous_stable_positions, particle_size_m):
    """Map a potentially permuted current array onto persistent material IDs.

    FIX (2026-12-18): with a concentric U-fold, the outer wall and inner tail
    sit only one film thickness apart, so nearest-neighbour spatial mapping is
    ambiguous (one anchor matches several particles) and fails one-to-one.
    Genesis FEM.Cloth + IPC does NOT dynamically remesh, so particle order is
    persistent: use identity first, fall back to spatial map only if the
    per-particle drift from the previous state is genuinely large.
    """
    current = np.asarray(current_positions, dtype=np.float64)
    n = len(current)
    if previous_stable_positions is None or len(previous_stable_positions) != n:
        previous_stable_positions = current
    prev = np.asarray(previous_stable_positions, dtype=np.float64)
    # Identity hypothesis: index i is the same material point across steps.
    drift = np.linalg.norm(current - prev, axis=1)
    max_d = float(np.max(drift)) if n else 0.0
    tol = max(3.0 * float(particle_size_m), 1e-4)
    if max_d <= tol:
        idx = np.arange(n, dtype=np.int64)
        return current.copy(), idx, max_d
    # Fallback: spatial nearest-anchor (original behaviour) for genuine reorder.
    stable_to_current, max_d2 = _unique_spatial_map(
        current, prev, max(2.0*float(particle_size_m), 1e-4),
        "Genesis-to-stable material mapping")
    stable = current[stable_to_current]
    current_to_stable = np.empty(n, dtype=np.int64)
    current_to_stable[stable_to_current] = np.arange(n, dtype=np.int64)
    return stable, current_to_stable, max_d2


def install_ipc_surface_force_hook(uipc, force_state, cfg, hook_state, pin_root=True):
    """Attach native IPC nodal loads, remapping by live positions, never array order."""
    from genesis.engine.simulator import IPCCoupler
    original_trimesh = uipc.geometry.trimesh
    original_add_fem = IPCCoupler._add_fem_entities_to_ipc
    original_register_pairs = IPCCoupler._register_contact_pairs

    # REBUILD: shrink shell collision thickness so 2r < initial bilayer gap,
    # passing libuipc sanity check WITH self-contact on. Keep membrane stiffness
    # Ka=E*2r/(1-nu^2) constant by scaling E by r_old/r_new.
    enable_self = bool(cfg.get("ipc", {}).get("enable_self_contact", True))
    r_new = float(cfg.get("ipc", {}).get("contact_thickness_m", 8e-6))
    r_old = float(cfg["material"]["thickness_m"])
    if enable_self and r_new < r_old:
        shell_cls = getattr(uipc.constitution, "StrainLimitingBaraffWitkinShell", None)
        if shell_cls is not None and not getattr(shell_cls, "_r71_patched", False):
            orig_apply = shell_cls.apply_to
            scale = r_old / r_new
            keep_Ka = bool(cfg.get("ipc", {}).get("keep_Ka_invariant", True))
            E_mult = scale if keep_Ka else 1.0
            mat_E = float(cfg["material"].get("E_Genesis_Pa",
                          cfg["material"].get("youngs_modulus_Pa", 3.0e8)))
            mat_nu = float(cfg["material"].get("nu", 0.49))
            def patched_shell_apply(self, mesh, moduli, mass_density, thickness, *a, **k):
                # optionally scale E to keep Ka=E*2r/(1-nu^2) invariant
                new_moduli = uipc.constitution.ElasticModuli2D.youngs_poisson(
                    mat_E * E_mult, mat_nu)
                return orig_apply(self, mesh, moduli=new_moduli,
                                  mass_density=mass_density, thickness=r_new, *a, **k)
            shell_cls.apply_to = patched_shell_apply
            shell_cls._r71_patched = True
            hook_state["shell_thickness_patch"] = {"r_old": r_old, "r_new": r_new,
                                                    "E_scale": scale}
            print(f"[IPC] shell apply_to patched: thickness {r_old:.2e}->{r_new:.2e}, "
                  f"E x{scale:.1f} (Ka invariant), self-contact ON", flush=True)

    def patched_register_pairs(self):
        # REBUILD (2026-12-18): Genesis 1.6 default already enables cloth self
        # pairs (coupler.py:792-797). The old code disabled them, which removed
        # the capstan mechanic that IS eversion. Now: keep self pairs enabled
        # unless config explicitly opts out. Thickness is shrunk separately in
        # the shell apply_to patch so the sanity check passes.
        original_register_pairs(self)
        enable_self = bool(cfg.get("ipc", {}).get("enable_self_contact", True))
        if not enable_self:
            try:
                tab = self._ipc_contact_tabular
                for e in list(self._ipc_cloth_contacts.values()):
                    for f in list(self._ipc_cloth_contacts.values()):
                        tab.insert(e, f, 0.0, 0.0, False)
                print("[IPC] self-contact DISABLED by config", flush=True)
            except Exception as exc:
                print(f"[IPC] self-contact disable skipped: {exc}", flush=True)
        else:
            print("[IPC] self-contact ENABLED (Genesis default retained)", flush=True)
        return None

    IPCCoupler._register_contact_pairs = patched_register_pairs

    def patched_trimesh(vertices, triangles, *args, **kwargs):
        verts = np.asarray(vertices, dtype=np.float64)
        mesh = original_trimesh(vertices, triangles, *args, **kwargs)
        force_const = uipc.constitution.FiniteElementExternalForce()
        force_const.apply_to(mesh, np.zeros(3, dtype=np.float64))
        force_attr = mesh.vertices().find("external_force")
        force_mask = mesh.vertices().find("external_force/is_constrained")
        if force_attr is None or force_mask is None:
            raise RuntimeError("libuipc did not create external_force and external_force/is_constrained")
        uipc.view(force_attr).reshape(len(verts), -1)[:] = 0.0
        uipc.view(force_mask)[:] = 1
        # The force buffer exists before Genesis builds the IPC animator.
        force_state["forces"] = np.zeros((len(verts), 3), dtype=np.float64)
        force_state["source_positions"] = verts.copy()
        if pin_root:
            anchor_mode = str(cfg.get("boundary", {}).get("outer_wall_anchor", "root_ring"))
            fixed_attr = mesh.vertices().find(uipc.builtin.is_fixed)
            if fixed_attr is None:
                fixed_attr = mesh.vertices().create(uipc.builtin.is_fixed, 0)
            uipc.view(fixed_attr)[:] = 0
            if anchor_mode == "whole_outer_wall":
                # FIX 2026-12-18c: use PATH INDEX (vertex ordering), not radius.
                # The inner tail and outer wall are only one film thickness
                # apart (0.12 mm) << any radius tolerance, so a radius test
                # wrongly anchors the inner tail too (the earlier 0.063 mm
                # result was this bug). Genesis FEM keeps vertex order == the
                # source mesh order (identity mapping verified), and the
                # source mesh is built path-major: vertex v has path index
                # v // n_theta.  Only the deployed outer-wall path is pinned;
                # the fold and inner tail remain free to roll/recruit.
                n_theta = int(cfg["geometry"]["n_theta"])
                n_s = int(cfg["geometry"]["n_path"])
                n_outer = max(3, int(n_s * 0.45))
                n_outer_vertices = n_outer * n_theta
                outer_idx = np.arange(min(n_outer_vertices, len(verts)), dtype=np.int64)
                (root_idx, _), _ = boundary_rings_for_audit(verts, cfg)
                anchor_idx = np.union1d(outer_idx, root_idx)
                uipc.view(fixed_attr)[anchor_idx] = 1
                hook_state["root_fixed_vertex_count"] = int(len(anchor_idx))
                hook_state["anchor_mode"] = "whole_outer_wall"
                print(f"[IPC] outer-wall anchor (path index 0..{n_outer-1}): "
                      f"{len(anchor_idx)} vertices pinned; fold+tail free", flush=True)
            else:
                (root_idx, _), _ = boundary_rings_for_audit(verts, cfg)
                uipc.view(fixed_attr)[root_idx] = 1
                hook_state["root_fixed_vertex_count"] = int(len(root_idx))
                hook_state["anchor_mode"] = "root_ring"
        hook_state["vertex_count"] = int(len(verts))
        hook_state["force_constitution"] = type(force_const).__name__
        return mesh

    def patched_add_fem_entities(self):
        original_add_fem(self)
        found = self._ipc_objects.find("cloth_0_0")
        if found is None:
            raise RuntimeError("Cannot find IPC cloth object 'cloth_0_0' for pressure animator")
        obj = found[0] if isinstance(found, (list, tuple)) else found

        # Self-contact thickness is handled by the shell apply_to patch (installed
        # above); self pairs stay enabled via patched_register_pairs. Nothing to
        # do here beyond the force animator below.

        def update_force(info):
            for slot in info.geo_slots():
                geo = slot.geometry()
                force_attr = geo.vertices().find("external_force")
                force_mask = geo.vertices().find("external_force/is_constrained")
                position_attr = geo.vertices().find(uipc.builtin.position)
                if force_attr is None or force_mask is None or position_attr is None:
                    raise RuntimeError("IPC geometry missing position/external_force attributes")
                forces = force_state.get("forces")
                source_positions = force_state.get("source_positions")
                if forces is None or source_positions is None:
                    raise RuntimeError("IPC force source buffer was not initialized")
                forces = np.asarray(forces, dtype=np.float64)
                source_positions = np.asarray(source_positions, dtype=np.float64)
                if forces.shape != (hook_state["vertex_count"], 3):
                    raise RuntimeError(f"Pressure force buffer shape mismatch: {forces.shape}")
                ipc_positions = to_numpy(uipc.view(position_attr)).reshape(-1, 3)
                # FIX (2026-12-18): concentric U-fold makes spatial nearest-anchor
                # mapping ambiguous (outer/inner layers 1 film apart), so the old
                # map failed every substep -> pressure never applied. IPC particle
                # order is identical to the source mesh (no remesh); use identity
                # when per-index drift is small, else fall back to spatial map.
                n_src = len(source_positions)
                if ipc_positions.shape == source_positions.shape:
                    drift = np.linalg.norm(ipc_positions - source_positions, axis=1)
                    mapping_error = float(np.max(drift)) if len(drift) else 0.0
                    if mapping_error <= max(3.0*float(cfg["resolution"]["particle_size_mm"])/1000.0, 5e-4):
                        ipc_to_source = np.arange(n_src, dtype=np.int64)
                    else:
                        ipc_to_source, mapping_error = _unique_spatial_map(
                            source_positions, ipc_positions,
                            max(2.0*float(cfg["resolution"]["particle_size_mm"])/1000.0, 1e-4),
                            "Genesis-to-IPC force-buffer mapping")
                else:
                    ipc_to_source, mapping_error = _unique_spatial_map(
                        source_positions, ipc_positions,
                        max(0.75*float(cfg["resolution"]["particle_size_mm"])/1000.0, 1e-6),
                        "Genesis-to-IPC force-buffer mapping")
                ipc_forces = forces[ipc_to_source]
                uipc.view(force_attr).reshape(len(ipc_forces), -1)[:] = ipc_forces
                uipc.view(force_mask)[:] = 1
                hook_state["last_force_mapping_max_error_m"] = mapping_error
                hook_state["animator_calls"] = int(hook_state.get("animator_calls", 0)) + 1
                hook_state["last_force_norm_N"] = float(np.linalg.norm(ipc_forces))
                hook_state["last_force_max_abs_N"] = float(np.max(np.abs(ipc_forces))) if ipc_forces.size else 0.0

        self._ipc_animator.insert(obj, update_force)
        hook_state["animator_registered"] = True

    uipc.geometry.trimesh = patched_trimesh
    IPCCoupler._add_fem_entities_to_ipc = patched_add_fem_entities

    def restore():
        uipc.geometry.trimesh = original_trimesh
        IPCCoupler._add_fem_entities_to_ipc = original_add_fem
        IPCCoupler._register_contact_pairs = original_register_pairs
    return restore


def run_ipc_force_probe(cfg):
    """One-triangle Genesis FEM.Cloth + IPC test proving native nodal force moves vertices."""
    try:
        import genesis as gs
        import uipc
    except Exception as exc:
        return {"status": "BLOCKED_IMPORT", "detail": repr(exc)}
    gs.init(backend=gs.gpu, logging_level="error")
    with tempfile.TemporaryDirectory(prefix="r71_stage3_force_probe_") as td:
        obj_path = Path(td)/"probe.obj"
        probe_v = np.array([[0.0,0.0,0.0],[0.02,0.0,0.0],[0.0,0.02,0.0]],dtype=np.float64)
        probe_f = np.array([[0,1,2]],dtype=np.int32)
        write_obj(obj_path, probe_v, probe_f)
        state = {"forces": np.zeros((3,3),dtype=np.float64)}
        hook = {"vertex_count":0,"animator_registered":False,"animator_calls":0}
        restore = install_ipc_surface_force_hook(uipc,state,cfg,hook,pin_root=False)
        try:
            sim = gs.options.SimOptions(dt=1e-4,substeps=1,gravity=(0.0,0.0,0.0))
            fem = gs.options.FEMOptions(dt=1e-4,damping=0.0,use_implicit_solver=False)
            scene = gs.Scene(sim_options=sim,fem_options=fem,
                             coupler_options=gs.options.IPCCouplerOptions(contact_d_hat=1e-5),show_viewer=False)
            cloth = scene.add_entity(
                material=gs.materials.FEM.Cloth(
                    E=float(cfg["material"]["E_Genesis_Pa"]),
                    nu=float(cfg["material"]["nu"]),
                    rho=float(cfg["material"]["rho_kg_m3"]),
                    thickness=float(cfg["material"]["thickness_m"]),
                    bending_stiffness=float(cfg["material"]["bending_stiffness_Nm"]),
                    friction_mu=0.0),
                morph=gs.morphs.Mesh(file=str(obj_path),pos=(0.0,0.0,0.0)))
            scene.build()
        finally:
            restore()
        before = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
        state["forces"] = np.tile(np.array([[0.0,0.0,1e-3]],dtype=np.float64),(len(before),1))
        scene.step()
        after = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
        dz = float(np.mean(after[:,2]-before[:,2]))
        coupler = None
        for holder in (getattr(scene,"_sim",None),getattr(scene,"sim",None)):
            if holder is not None:
                coupler = getattr(holder,"coupler",None) or getattr(holder,"_coupler",None)
                if coupler is not None: break
        shell_type = type(getattr(coupler,"_ipc_strain_limiting_shell",None)).__name__ if coupler is not None else "UNKNOWN"
        force_ok = bool(hook["animator_registered"] and hook.get("animator_calls",0)>=1 and dz>1e-10)
        shell_ok = "StrainLimitingBaraffWitkinShell" in shell_type
        if not force_ok or not shell_ok:
            return {"status":"FAIL","animator_registered":hook["animator_registered"],
                    "mean_delta_z_m":dz,"runtime_shell_constitution":shell_type,
                    "force_effect_pass":force_ok,"StrainLimitingBaraffWitkinShell_pass":shell_ok,"hook":hook}
        return {"status":"PASS","animator_registered":True,"mean_delta_z_m":dz,
                "runtime_shell_constitution":shell_type,
                "force_constitution":hook.get("force_constitution"),
                "animator_calls":hook.get("animator_calls"),
                "external_force_enabled_mask":True,"backend":"Genesis FEM.Cloth + IPCCoupler + libuipc CUDA"}



def run_zero_load_invariance_probe(cfg, steps=100):
    """Hard gate: zero pressure/zero gravity preserves all persistent material vertices."""
    import genesis as gs
    import uipc
    _, initial_mesh = build_initial_mesh(cfg)
    dt = float(cfg["time"]["dt_s"])
    substeps = int(cfg["solver"]["substeps"])
    with tempfile.TemporaryDirectory(prefix="r71_stage3_zero_load_") as td:
        obj_path = Path(td)/"zero_load.obj"
        write_obj(obj_path, initial_mesh.vertices, initial_mesh.faces)
        sim = gs.options.SimOptions(dt=dt,substeps=substeps,gravity=(0.0,0.0,0.0))
        fem = gs.options.FEMOptions(dt=dt/substeps,damping=0.0,use_implicit_solver=False)
        scene = gs.Scene(sim_options=sim,fem_options=fem,
                         coupler_options=gs.options.IPCCouplerOptions(contact_d_hat=1e-5),show_viewer=False)
        state = {"forces":None,"source_positions":None}
        hook = {"vertex_count":0,"animator_registered":False,"animator_calls":0}
        restore = install_ipc_surface_force_hook(uipc,state,cfg,hook,pin_root=True)
        try:
            cloth = scene.add_entity(
                material=gs.materials.FEM.Cloth(
                    E=float(cfg["material"]["E_Genesis_Pa"]),nu=float(cfg["material"]["nu"]),
                    rho=float(cfg["material"]["rho_kg_m3"]),thickness=float(cfg["material"]["thickness_m"]),
                    bending_stiffness=float(cfg["material"]["bending_stiffness_Nm"]),
                    friction_mu=float(cfg["friction"]["mu_self"])),
                morph=gs.morphs.Mesh(file=str(obj_path),pos=(0.0,0.0,0.0)))
            scene.build()
        finally:
            restore()
        raw0 = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
        stable_to_raw,_ = _unique_spatial_map(
            raw0,np.asarray(initial_mesh.vertices),
            max(0.75*float(cfg["resolution"]["particle_size_mm"])/1000.0,1e-6),
            "zero-load initial material anchors")
        rest = raw0[stable_to_raw].copy()
        lip_ids = identify_initial_lip_indices(rest,cfg)
        stable_previous = rest.copy()
        particle_size = float(cfg["resolution"]["particle_size_mm"])/1000.0
        max_all = max_lip = max_map_error = 0.0
        for _ in range(int(steps)):
            raw = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
            stable,_,err = map_current_to_stable(raw,stable_previous,particle_size)
            state["source_positions"] = raw.copy()
            state["forces"] = np.zeros((len(raw),3),dtype=np.float64)
            scene.step()
            after_raw = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
            after,_,err2 = map_current_to_stable(after_raw,stable,particle_size)
            disp = np.linalg.norm(after-rest,axis=1)
            max_all=max(max_all,float(np.max(disp))*1000.0)
            max_lip=max(max_lip,float(np.max(disp[lip_ids]))*1000.0)
            max_map_error=max(max_map_error,err,err2)
            stable_previous=after
        passed = max_all < 0.01 and max_lip < 0.01
        return {"status":"PASS" if passed else "FAIL","steps":int(steps),
            "pressure_Pa":0.0,"gravity_m_s2":[0.0,0.0,0.0],
            "max_all_vertex_displacement_mm":max_all,
            "max_fixed_lip_id_displacement_mm":max_lip,"threshold_mm":0.01,
            "max_spatial_mapping_error_m":max_map_error,
            "animator_calls":int(hook.get("animator_calls",0)),
            "force_buffer_exactly_zero":bool(np.count_nonzero(state["forces"])==0),
            "pass":bool(passed and np.count_nonzero(state["forces"])==0)}

def run_genesis(cfg, args):
    try:
        import genesis as gs
        import uipc
    except Exception as exc:
        raise RuntimeError("Genesis 1.6, Quadrants and libuipc are required for Stage 3 FEM.Cloth") from exc

    s1, initial_mesh = build_initial_mesh(cfg)
    dt = float(cfg["time"]["dt_s"])
    substeps = int(cfg["solver"]["substeps"])
    solver_dt = dt/substeps
    duration = float(args.duration_s if args.duration_s is not None else cfg["time"]["duration_s"])
    steps = int(round(duration/dt))
    if abs(steps*dt-duration)>1e-10:
        raise ValueError("duration_s must be an integer multiple of dt_s")
    out_dir = Path(args.report).parent
    out_dir.mkdir(parents=True,exist_ok=True)
    obj_path = out_dir/"r71_stage3_fem_initial_u_fold.obj"
    write_obj(obj_path,initial_mesh.vertices,initial_mesh.faces)

    gs.init(backend=gs.gpu,logging_level="warning")
    sim_options = gs.options.SimOptions(dt=dt,substeps=substeps,gravity=(0.0,0.0,0.0))
    fem_options = gs.options.FEMOptions(dt=solver_dt,damping=float(cfg["fem"]["damping"]),use_implicit_solver=False)
    # DIAGNOSTIC: contact_d_hat is configurable so the d_hat-downshift ablation
    # can be run without touching code. Default stays 1e-5 (previous baseline).
    d_hat = float(cfg.get("ipc", {}).get("contact_d_hat_m", 1e-5))
    coupler_options = gs.options.IPCCouplerOptions(contact_d_hat=d_hat)
    print(f"[IPC] contact_d_hat={d_hat:.3e} m", flush=True)
    scene = gs.Scene(sim_options=sim_options,fem_options=fem_options,
                     coupler_options=coupler_options,show_viewer=False)

    force_state = {"forces":None}
    hook_state = {"vertex_count":0,"animator_registered":False,"animator_calls":0}
    restore_hook = install_ipc_surface_force_hook(uipc,force_state,cfg,hook_state,pin_root=True)
    try:
        # DIAGNOSTIC: friction and bending stiffness are configurable for the
        # three discriminating ablations (mu=0 / bending=None / layer-gap).
        mu_self = float(cfg.get("friction", {}).get("mu_self", 0.84))
        if cfg.get("friction", {}).get("mu_self_zero_ablation", False):
            mu_self = 0.0
        bs_cfg = cfg["material"].get("bending_stiffness_Nm", None)
        bending_kw = {} if bs_cfg is None else {"bending_stiffness": float(bs_cfg)}
        print(f"[IPC] friction_mu={mu_self:.4f} bending_stiffness={bs_cfg}", flush=True)
        material = gs.materials.FEM.Cloth(
            E=float(cfg["material"]["E_Genesis_Pa"]),
            nu=float(cfg["material"]["nu"]),
            rho=float(cfg["material"]["rho_kg_m3"]),
            thickness=float(cfg["material"]["thickness_m"]),
            friction_mu=mu_self,
            contact_resistance=cfg["ipc"].get("contact_resistance_Pa"),
            **bending_kw)
        cloth = scene.add_entity(material=material,
            morph=gs.morphs.Mesh(file=str(obj_path),pos=(0.0,0.0,0.0)),
            surface=gs.surfaces.Default(color=(0.2,0.65,0.9,1.0),vis_mode="visual"))
        scene.build()
    finally:
        restore_hook()

    raw_rest = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
    faces_raw = np.asarray(cloth.surface_triangles,dtype=np.int64)
    if len(raw_rest) != hook_state["vertex_count"]:
        raise RuntimeError("FEM vertex count does not match libuipc force hook topology")
    particle_size = float(cfg["resolution"]["particle_size_mm"])/1000.0
    stable_to_raw, initial_map_error = _unique_spatial_map(
        raw_rest,np.asarray(initial_mesh.vertices),max(0.75*particle_size,1e-6),
        "initial Genesis-to-rest material map")
    raw_to_stable = np.empty(len(raw_rest),dtype=np.int64)
    raw_to_stable[stable_to_raw] = np.arange(len(raw_rest),dtype=np.int64)
    rest = raw_rest[stable_to_raw].copy()
    faces = raw_to_stable[faces_raw]
    if not hook_state["animator_registered"]:
        raise RuntimeError("Native libuipc pressure animator was not registered")
    (root_idx,_),_ = boundary_rings_for_audit(rest,cfg)
    membrane_faces,virtual_closed_faces,initial_div = close_for_audit(rest,faces,s1,cfg)
    if len(membrane_faces)!=len(faces):
        raise RuntimeError("Virtual root closure unexpectedly entered the FEM pressure surface")
    particle_tags,face_tags,outer_indices,lip_material_indices,tail_indices = (
        identify_material_region_tags(rest,initial_mesh,cfg,membrane_faces))
    # Load-model switch. three_face=frozen (known wrong); lip_only=experimental;
    # projection_front=literature model F=p*pi*R^2 on the live everting front.
    load_model = str(cfg.get("ipc", {}).get("load_model", "three_face"))
    only_lip = bool(cfg.get("ipc", {}).get("pressure_only_lip", False))
    print(f"[LOAD-MODEL] load_model={load_model} pressure_only_lip={only_lip}", flush=True)
    front_force_audit = {"F_drive_N":0.0,"A_tip_m2":math.pi*float(cfg["geometry"]["natural_radius_m"])**2}
    initial_pressure_audit = pressure_force_decomposition(rest,membrane_faces,face_tags,1000.0,s1)
    if not all(initial_pressure_audit["gas_side_direction_check"].values()):
        raise RuntimeError("Initial pressure triangle normals fail gas-side direction audit")
    lip_indices = identify_initial_lip_indices(rest,cfg)
    lip_x0 = find_lip_x(rest,lip_indices)
    stable_reference_positions = rest.copy()
    previous_lip = lip_x0
    v0 = float(cfg["gas"]["V0_m3"])
    volume = axial_control_volume(cfg,lip_x0,lip_x0)
    rho_air = float(cfg["gas"]["ambient_pressure_Pa"])/(
        float(cfg["gas"]["R_specific_J_kgK"])*float(cfg["gas"]["temperature_K"]))
    mass = rho_air*v0
    gas = gas_state(cfg,mass,volume)
    pressure_pa = gas["p_gauge_Pa"]
    audit_stride = int(cfg["contact"]["audit_stride_steps"])
    initial_tail_span_mm = float(np.ptp(rest[tail_indices,0]))*1000
    virtual_root_faces = virtual_closed_faces[len(membrane_faces):]
    virtual_root_area_m2 = float(np.sum(s1.triangle_geometry(rest,virtual_root_faces)[0]))
    last_contact = {"status":"NOT_RUN","unresolved_nonlocal_pairs":None}
    last_metrics = diameter_metrics(rest,cfg,lip_x0,outer_indices,tail_indices)
    last_pressure_audit = pressure_force_decomposition(rest,membrane_faces,face_tags,pressure_pa,s1)
    negative_lip_steps = 0
    nonnegative_lip_steps = 0
    pressure_limit_exceeded = False
    audit_history = [{"time_s":0.0,**last_metrics}]
    csv_path = Path(args.csv)
    csv_path.parent.mkdir(parents=True,exist_ok=True)
    columns = ["step","time_s","lip_x_m","lip_increment_m","lip_nonnegative_fraction",
        "outer_advance_mm","inner_tail_shortening_mm","recruitment_mismatch_mm",
        "V_axial_control_m3","V_divergence_audit_m3","p_gauge_Pa","p_absolute_Pa",
        "Q_free_air_L_min","mdot_kg_s","outer_OD_mm","inner_tail_OD_mm",
        "inner_tail_axial_span_mm","outer_area_m2","outer_sum_Fx_N","outer_sum_Fradial_N",
        "lip_area_m2","lip_sum_Fx_N","lip_sum_Fradial_N","inner_tail_area_m2",
        "inner_tail_sum_Fx_N","inner_tail_sum_Fradial_N","virtual_root_area_m2",
        "virtual_root_pressure_force_N","unresolved_nonlocal_pairs",
        "minimum_nonlocal_distance_mm","contact_audit_status"]
    start = time.perf_counter()
    with csv_path.open("w",newline="",encoding="utf-8") as stream:
        writer = csv.DictWriter(stream,fieldnames=columns)
        writer.writeheader()
        for step in range(steps+1):
            if step>0:
                current_raw = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
                current,raw_to_stable,mapping_error = map_current_to_stable(current_raw,stable_reference_positions,particle_size)
                if load_model == "projection_front":
                    nodal_stable, front_force_audit = projection_front_nodal_forces(
                        current,membrane_faces,face_tags,outer_indices,
                        lip_indices,tail_indices,pressure_pa,cfg,s1)
                elif load_model == "tail_feed":
                    nodal_stable, front_force_audit = tail_feed_nodal_forces(
                        current,membrane_faces,face_tags,outer_indices,
                        tail_indices,pressure_pa,cfg,s1)
                elif load_model == "cavity_drive":
                    nodal_stable, front_force_audit = cavity_drive_nodal_forces(
                        current,membrane_faces,face_tags,outer_indices,
                        lip_indices,tail_indices,pressure_pa,cfg,s1)
                elif only_lip:
                    lip_mask = np.asarray(face_tags) == 1  # tag 1 = fold lip
                    nodal_stable = pressure_nodal_forces(current,membrane_faces,pressure_pa,s1,face_mask=lip_mask)
                else:
                    nodal_stable = pressure_nodal_forces(current,membrane_faces,pressure_pa,s1)
                if pressure_pa == 0.0 and np.count_nonzero(nodal_stable) != 0:
                    raise RuntimeError("Zero gauge pressure produced nonzero membrane nodal force")
                force_state["forces"] = nodal_stable[raw_to_stable]
                force_state["source_positions"] = current_raw.copy()
                hook_state["last_material_mapping_max_error_m"] = mapping_error
                calls_before = int(hook_state.get("animator_calls",0))
                scene.step()
                if int(hook_state.get("animator_calls",0)) <= calls_before:
                    raise RuntimeError("Native IPC external-force Animator did not execute during scene.step")
            current_raw = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
            current,raw_to_stable,mapping_error = map_current_to_stable(current_raw,stable_reference_positions,particle_size)
            hook_state["last_material_mapping_max_error_m"] = mapping_error
            lip_x = find_lip_x(current,lip_indices)
            increment = lip_x-previous_lip if step else 0.0
            if step:
                if increment < -float(cfg["contact"]["lip_monotonic_tolerance_m"]):
                    negative_lip_steps += 1
                else:
                    nonnegative_lip_steps += 1
            volume = axial_control_volume(cfg,lip_x,lip_x0)
            if step:
                mass += gas["mdot_kg_s"]*dt
                gas = gas_state(cfg,mass,volume)
                pressure_pa = gas["p_gauge_Pa"]
                # CALIBRATION: optional clamped pressure removes gas-loop feedback
                # so the force-displacement response can be measured in isolation.
                fixed_p = cfg["gas"].get("force_fixed_pressure_Pa", None)
                if fixed_p is not None:
                    pressure_pa = float(fixed_p)
                if pressure_pa > float(cfg["gas"]["frozen_working_pressure_Pa"]):
                    pressure_limit_exceeded = True
            contact_label = ""
            if step%audit_stride==0 or step==steps:
                last_contact = contact_audit(rest,current,particle_size)
                contact_label = last_contact["status"]
                try: _,_,last_div = close_for_audit(current,faces,s1,cfg)
                except Exception: last_div=float("nan"); contact_label += ";DIVERGENCE_AUDIT_INVALID"
                last_metrics = diameter_metrics(current,cfg,lip_x,outer_indices,tail_indices)
                last_pressure_audit = pressure_force_decomposition(current,membrane_faces,face_tags,pressure_pa,s1)
                outer_adv = (lip_x-lip_x0)*1000
                tail_short = initial_tail_span_mm-float(last_metrics["inner_tail_axial_span_mm"])
                mismatch = abs(outer_adv-tail_short)
                audit_history.append({"time_s":step*dt,**last_metrics})
            else:
                outer_adv = (lip_x-lip_x0)*1000
                tail_short = initial_tail_span_mm-float(last_metrics["inner_tail_axial_span_mm"])
                mismatch = abs(outer_adv-tail_short)
                last_div = ""
            writer.writerow({"step":step,"time_s":step*dt,"lip_x_m":lip_x,
                "lip_increment_m":increment,
                "lip_nonnegative_fraction":nonnegative_lip_steps/max(1,step),
                "outer_advance_mm":outer_adv,"inner_tail_shortening_mm":tail_short,
                "recruitment_mismatch_mm":mismatch,"V_axial_control_m3":volume,
                "V_divergence_audit_m3":last_div,
                "p_gauge_Pa":pressure_pa,"p_absolute_Pa":gas["p_absolute_Pa"],
                "Q_free_air_L_min":gas["Q_free_air_L_min"],"mdot_kg_s":gas["mdot_kg_s"],
                **last_metrics,
                "outer_area_m2":last_pressure_audit["outer"]["area_m2"],
                "outer_sum_Fx_N":last_pressure_audit["outer"]["sum_Fx_N"],
                "outer_sum_Fradial_N":last_pressure_audit["outer"]["sum_Fradial_N"],
                "lip_area_m2":last_pressure_audit["lip"]["area_m2"],
                "lip_sum_Fx_N":last_pressure_audit["lip"]["sum_Fx_N"],
                "lip_sum_Fradial_N":last_pressure_audit["lip"]["sum_Fradial_N"],
                "inner_tail_area_m2":last_pressure_audit["inner_tail"]["area_m2"],
                "inner_tail_sum_Fx_N":last_pressure_audit["inner_tail"]["sum_Fx_N"],
                "inner_tail_sum_Fradial_N":last_pressure_audit["inner_tail"]["sum_Fradial_N"],
                "virtual_root_area_m2":virtual_root_area_m2,"virtual_root_pressure_force_N":0.0,
                "unresolved_nonlocal_pairs":last_contact.get("unresolved_nonlocal_pairs"),
                "minimum_nonlocal_distance_mm":last_contact.get("minimum_nonlocal_distance_mm"),
                "contact_audit_status":contact_label})
            previous_lip = lip_x
            stable_reference_positions = current.copy()
            if step and step%1000==0:
                print(f"step={step}/{steps} t={step*dt:.4f}s lip={lip_x:.6f}m p={pressure_pa/1000:.3f}kPa",flush=True)

    elapsed = time.perf_counter()-start
    final_raw = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
    final,_,final_mapping_error = map_current_to_stable(final_raw,stable_reference_positions,particle_size)
    final_lip = find_lip_x(final,lip_indices)
    final_metrics = diameter_metrics(final,cfg,final_lip,outer_indices,tail_indices)
    final_pressure_audit = pressure_force_decomposition(final,membrane_faces,face_tags,pressure_pa,s1)
    final_tail_span = float(final_metrics["inner_tail_axial_span_mm"])
    outer_advance = (final_lip-lip_x0)*1000
    tail_shortening = initial_tail_span_mm-final_tail_span
    recruitment_mismatch = abs(outer_advance-tail_shortening)
    lip_fraction = nonnegative_lip_steps/max(1,steps)
    od_samples = [float(x["outer_OD_mm"]) for x in audit_history]+[float(final_metrics["outer_OD_mm"])]
    tail_samples = [float(x["inner_tail_axial_span_mm"]) for x in audit_history]+[final_tail_span]
    od_min,od_max = min(od_samples),max(od_samples)
    tail_max = max(tail_samples)
    od_gate = (od_min>=float(cfg["acceptance"]["outer_OD_min_mm"]) and
               od_max<=float(cfg["acceptance"]["outer_OD_max_mm"]))
    lip_gate = lip_fraction>=float(cfg["acceptance"]["lip_nonnegative_fraction_min"])
    tail_gate = tail_max<=initial_tail_span_mm+float(cfg["acceptance"]["tail_span_growth_tolerance_mm"])
    recruit_gate = recruitment_mismatch<=max(
        float(cfg["acceptance"]["recruitment_absolute_tolerance_mm"]),
        float(cfg["acceptance"]["recruitment_relative_tolerance"])*max(abs(outer_advance),abs(tail_shortening),1e-9))
    contact_pairs = last_contact.get("unresolved_nonlocal_pairs")
    contact_gate = contact_pairs==0
    force_gate = bool(hook_state["animator_registered"] and hook_state.get("animator_calls",0)>0 and hook_state.get("last_force_norm_N",0.0)>0.0)
    pressure_gate = (cfg["gas"]["state_equation"]=="p_absolute=m*R*T/V" and
        cfg["gas"]["divergence_volume_role"]=="audit_only_never_pressure_feedback")
    coupler = None
    for candidate in (getattr(scene,"_sim",None),getattr(scene,"sim",None)):
        if candidate is not None:
            coupler = getattr(candidate,"coupler",None) or getattr(candidate,"_coupler",None)
            if coupler is not None: break
    shell_type = type(getattr(coupler,"_ipc_strain_limiting_shell",None)).__name__ if coupler is not None else "UNKNOWN"
    material_model_gate = ("StrainLimitingBaraffWitkinShell" in shell_type)
    mapping_gate = hook_state.get("last_material_mapping_max_error_m", float("inf")) <= max(
        3.0 * particle_size, 5e-4)
    acceptance = {
        "outer_OD_band_no_ballooning":{"pass":bool(od_gate),"min_OD_mm":od_min,"max_OD_mm":od_max,
            "band_mm":[float(cfg["acceptance"]["outer_OD_min_mm"]),float(cfg["acceptance"]["outer_OD_max_mm"])]},
        "lip_nonnegative_fraction":{"pass":bool(lip_gate),"fraction":lip_fraction,
            "minimum":float(cfg["acceptance"]["lip_nonnegative_fraction_min"]),
            "negative_steps":negative_lip_steps,"nonnegative_steps":nonnegative_lip_steps},
        "inner_tail_span_not_increasing":{"pass":bool(tail_gate),"initial_span_mm":initial_tail_span_mm,
            "max_span_mm":tail_max,"allowed_growth_mm":float(cfg["acceptance"]["tail_span_growth_tolerance_mm"])},
        "material_recruitment_balance":{"pass":bool(recruit_gate),"outer_advance_mm":outer_advance,
            "inner_tail_shortening_mm":tail_shortening,"mismatch_mm":recruitment_mismatch},
        "pressure_from_pump_and_pV_mRT_only":{"pass":bool(pressure_gate),
            "pump_curve":"Q=max(0,16.5-11.25*p_bar_gauge) L/min",
            "gas_law":"p_absolute=m*R*T/V_axial","divergence_volume_feedback":False},
        "contact_and_visual_penetration":{"status":"BLOCKED_RESIDUAL" if not contact_gate else "PENDING_VISUAL_REVIEW",
            "unresolved_vertex_pairs":contact_pairs,"visual_review_required":True,
            "ipc_solver":"IPCCoupler native CCD; visual review remains mandatory"},
        "FEM_constitutive_backend":{"pass":bool(material_model_gate),"runtime_shell_constitution":shell_type,
            "required":"StrainLimitingBaraffWitkinShell","C10_D1_mapping":"calibration_proxy_not_equivalence"},
        "vertex_identity_mapping":{"pass":bool(mapping_gate),"method":"identity-first (concentric fold), spatial fallback",
            "max_mapping_error_m":hook_state.get("last_material_mapping_max_error_m"),
            "initial_mapping_error_m":initial_map_error,"final_mapping_error_m":final_mapping_error},
        "native_pressure_force":{"pass":bool(force_gate),
            "animator_calls":int(hook_state.get("animator_calls",0)),
            "mechanism":"libuipc FiniteElementExternalForce + per-vertex IPC Animator",
            "units":"N per vertex","virtual_root_pressure_force_N":0.0},
    }
    all_gates = [od_gate,lip_gate,tail_gate,recruit_gate,pressure_gate,contact_gate,material_model_gate,force_gate,mapping_gate]
    result = {
        "stage":"R71_STAGE3_FEM_SHELL",
        "status":"PHYSICAL_ACCEPTANCE_PENDING_OR_FAIL",
        "genesis_version":getattr(gs,"__version__","unknown"),
        "not_claimable":list(cfg["claims"]["not_claimable"]),
        "resolution_proxy":{"surface_mesh_vertices":int(len(rest)),"surface_triangles":int(len(faces)),
            "classification":"resolution_proxy_not_material_calibration"},
        "leakage_modeled":False,
        "gas_csv_status":"PENDING_LOCAL",
        "time":{"dt_s":dt,"substeps":substeps,"solver_substep_dt_s":solver_dt,
            "duration_requested_s":duration,"steps_requested":steps,"elapsed_wall_s":elapsed},
        "material":{"E_Genesis_Pa":float(cfg["material"]["E_Genesis_Pa"]),
            "nu":float(cfg["material"]["nu"]),"C10_Pa":float(cfg["material"]["C10_Pa"]),
            "D1_Pa_inverse":float(cfg["material"]["D1_Pa_inverse"]),
            "mu_small_strain_Pa":float(cfg["material"]["mu_small_strain_Pa"]),
            "rho_kg_m3":float(cfg["material"]["rho_kg_m3"]),
            "thickness_m":float(cfg["material"]["thickness_m"]),
            "bending_stiffness_Nm":(None if cfg["material"].get("bending_stiffness_Nm") is None
                                    else float(cfg["material"]["bending_stiffness_Nm"])),
            "mapping":"C10/D1_to_Genesis_E/nu_calibration_proxy_not_equivalence",
            "runtime_shell_constitution":shell_type},
        "pressure_force":{"active":bool(force_gate),
            "animator_calls":int(hook_state.get("animator_calls",0)),
            "constitution":"libuipc FiniteElementExternalForce",
            "distribution":"per-triangle p*A*n, one-third to each vertex",
            "units":"N per vertex","gas_side":"membrane_faces_only",
            "virtual_root_annulus_pressure_force_N":0.0},
        "geometry":{"tip_open_no_cap":True,"continuous_single_surface":True,
            "root_boundary":"fixed through libuipc FEM is_fixed vertex attribute",
            "virtual_root_annulus":"divergence audit only, no pressure load",
            "lip_candidate_count":int(len(lip_indices)),"lip_x0_m":lip_x0,
            "lip_x_final_m":final_lip,"lip_growth_mm":outer_advance,
            "negative_lip_steps":negative_lip_steps,"lip_nonnegative_fraction":lip_fraction,
            "outer_advance_mm":outer_advance,"inner_tail_shortening_mm":tail_shortening,
            "recruitment_mismatch_mm":recruitment_mismatch,"initial_inner_tail_span_mm":initial_tail_span_mm,
            **final_metrics},
        "gas":{"control_volume":"V0 + A_cross*(lip_x-lip_x0)",
            "divergence_volume_role":"audit_only_never_pressure_feedback",
            "V0_m3":v0,"V_axial_final_m3":volume,"V_divergence_final_audit_m3":last_div if 'last_div' in locals() else None,
            "p_gauge_final_Pa":gas["p_gauge_Pa"],"p_absolute_final_Pa":gas["p_absolute_Pa"],
            "Q_free_air_final_L_min":gas["Q_free_air_L_min"],
            "pressure_exceeded_frozen_13_79kPa":pressure_limit_exceeded,
            "pump_curve":"Q=max(0,16.5-11.25*p_bar_gauge) L/min",
            "state_equation":"p_absolute=m*R*T/V_axial"},
        "pressure_face_decomposition_initial_1kPa":initial_pressure_audit,
        "pressure_face_decomposition_final":final_pressure_audit,
        "virtual_root_annulus":{"area_m2":virtual_root_area_m2,"pressure_force_N":0.0},
        "contact":{"contact_audit":last_contact,"ipc_coupler":"enabled","visual_review_required":True},
        "acceptance":acceptance,"acceptance_numeric_gates_pass":bool(all(all_gates)),
        "files":{"gas_contact_csv":str(csv_path),"initial_mesh_obj":str(obj_path)},
        "runtime_acceptance":"NOT_CLAIMABLE: local Genesis 1.6 GPU/IPC run and visual contact review required",
    }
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
        check = selfcheck(cfg)
        print(json.dumps(check,indent=2,ensure_ascii=False))
        return 0 if check.get("pass",False) and check.get("runtime_force_probe",{}).get("status")=="PASS" else 2
    run_genesis(cfg,args)
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
