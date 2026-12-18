#!/usr/bin/env python3
"""R71 Stage 3: pressure-driven U-fold with Genesis FEM.Cloth + IPC shell contact.

Stage 1 is an immutable dependency. This runner imports its frozen geometry
and triangle helpers, then uses Genesis FEM.Cloth and the IPC shell backend for membrane dynamics.
No prescribed pressure, lip trajectory, or diameter trajectory is used.
"""
from __future__ import annotations
import argparse, csv, importlib.util, json, math, sys, time, tempfile, traceback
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

def resolve_contact_d_hat(cfg):
    """Derive IPC barrier activation distance from film thickness.

    This is a numerical contact-envelope resolution proxy, not a new
    physical/material parameter and not the shell's physical thickness.
    """
    spec = cfg["contact"]["contact_d_hat"]
    ratio = float(spec["thickness_ratio"])
    lo, hi = (float(x) for x in spec.get("allowed_ratio_range", [0.2, 0.5]))
    if not (0.2 <= lo <= ratio <= hi <= 0.5):
        raise ValueError(
            f"contact_d_hat thickness ratio must remain within 0.2-0.5; "
            f"got ratio={ratio}, configured range=({lo}, {hi})"
        )
    film_h = float(cfg["geometry"]["film_thickness_m"])
    if not math.isclose(film_h, float(cfg["material"]["thickness_m"]), rel_tol=0.0, abs_tol=1e-12):
        raise ValueError("geometry.film_thickness_m and material.thickness_m must agree")
    d_hat = ratio * film_h
    if not math.isfinite(d_hat) or d_hat <= 0.0:
        raise ValueError(f"Derived contact_d_hat is invalid: {d_hat}")
    return d_hat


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

def gas_cross_section_area(cfg):
    """Projected area of the pressurized annular gap between outer wall and inner tail.

    The pressure traction is applied to both sides of the continuous U-fold:
    outward on the outer wall and inward on the inner tail. Its axial virtual
    work therefore corresponds to this annular projected area, not the full
    bore disk area.
    """
    g = cfg["geometry"]
    radius = float(g["natural_radius_m"])
    inner_radius = radius - 2.0 * float(g["lip_radius_m"])
    if inner_radius <= 0.0 or inner_radius >= radius:
        raise ValueError(f"Invalid U-fold gas annulus radii: R={radius}, r={inner_radius}")
    return math.pi * (radius**2 - inner_radius**2)


def axial_control_volume(cfg, lip_x, lip_x0):
    area = gas_cross_section_area(cfg)
    volume = float(cfg["gas"]["V0_m3"]) + area * (lip_x - lip_x0)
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
    # The Stage-1 surface already carries authoritative strip tags. Rebuild
    # the lookup by canonical vertex triples because Genesis may reorder faces;
    # majority-voting particle tags incorrectly steals boundary lip triangles.
    source_faces = np.asarray(initial_mesh.faces, dtype=np.int64)
    source_tags = np.asarray(initial_mesh.face_tags, dtype=np.int8)
    if len(source_faces) != len(source_tags):
        raise RuntimeError("Frozen Stage-1 face-tag array does not match its topology")
    face_tag_lookup = {tuple(sorted(map(int, tri))): int(tag)
                       for tri, tag in zip(source_faces, source_tags)}
    face_tags = np.empty(len(faces), dtype=np.int8)
    for i, face in enumerate(np.asarray(faces, dtype=np.int64)):
        key = tuple(sorted(map(int, face)))
        if key not in face_tag_lookup:
            raise RuntimeError(f"Genesis face {i} is absent from frozen Stage-1 face-tag topology")
        face_tags[i] = face_tag_lookup[key]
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


def contact_audit(rest_positions, current_positions, contact_distance_m, topology_exclusion_distance_m, chunk_size=16):
    """Bounded-memory nonlocal particle audit; never materializes all query pairs.

    Query results are processed in small point batches. Current-position
    proximity uses the derived IPC d_hat; rest-neighbor exclusion still uses
    particle spacing. This remains a vertex-distance proxy, not native IPC
    contact-pair telemetry or triangle-level CCD. Pair distances are vectorized
    per point, avoiding a potentially enormous Python set.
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
    threshold = float(contact_distance_m) * (1.0 - 1e-3)
    rest_exclusion = float(topology_exclusion_distance_m)
    if threshold <= 0.0 or rest_exclusion <= 0.0:
        raise ValueError("Contact audit distances must be positive")
    rest_threshold2 = rest_exclusion * rest_exclusion * (1.0 + 1e-9)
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
            "contact_distance_threshold_mm": float(contact_distance_m) * 1000.0,
            "topology_exclusion_distance_mm": float(topology_exclusion_distance_m) * 1000.0,
            "audit_chunk_size": max(1, int(chunk_size)),
            "pair_storage": "bounded_per_particle_batches_no_global_pair_set",
            "minimum_nonlocal_distance_mm": None if minimum == float("inf") else minimum*1000,
            "native_genesis_particle_collision": "not_claimed; IPC shell collision backend",
            "triangle_level_CCD": "DEFERRED_NOT_IMPLEMENTED"}

def mapping_algorithm_selfcheck():
    """Deterministic tests for identity-first and optimal bijective mapping."""
    source = np.array([[0.0, 0.0, 0.0], [0.0008, 0.0, 0.0]], dtype=np.float64)
    # Both queries choose source[0] as their nearest neighbor, but same-index
    # correspondence is valid and must win without a nearest-neighbor tie failure.
    near_tie = np.array([[0.0003, 0.0, 0.0], [0.00039, 0.0, 0.0]], dtype=np.float64)
    ids, err = _unique_spatial_map(source, near_tie, 0.0005, "mapping selfcheck identity")
    assert np.array_equal(ids, np.array([0, 1], dtype=np.int64))
    assert math.isclose(err, 0.00041, rel_tol=0.0, abs_tol=1e-12)

    # If identity is outside the threshold, the global assignment must recover
    # the valid permutation and still enforce the same strict per-vertex limit.
    permuted = source[::-1].copy()
    ids2, err2 = _unique_spatial_map(source, permuted, 1e-6, "mapping selfcheck assignment")
    assert np.array_equal(ids2, np.array([1, 0], dtype=np.int64))
    assert err2 <= 1e-12

    # No identity or one-to-one assignment may silently pass excessive drift.
    too_far = np.array([[0.01, 0.0, 0.0], [0.011, 0.0, 0.0]], dtype=np.float64)
    failed = False
    try:
        _unique_spatial_map(source, too_far, 0.0005, "mapping selfcheck hard fail")
    except RuntimeError:
        failed = True
    assert failed, "mapping drift above threshold must remain a hard failure"
    return {"status": "PASS", "identity_first": True,
            "hungarian_fallback": True, "strict_drift_gate": True}


def selfcheck(cfg):
    mapping_check = mapping_algorithm_selfcheck()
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
    annular_area = gas_cross_section_area(cfg)
    lip_projected_area = pressure_audit["lip"]["sum_Fx_N"] / 1000.0
    projected_area_ratio = lip_projected_area / annular_area
    assert abs(projected_area_ratio - 1.0) <= 0.08, (
        f"Pressure lip projected area {lip_projected_area:.6g} m^2 does not match "
        f"gas annulus {annular_area:.6g} m^2 (ratio={projected_area_ratio:.4f})"
    )
    zero_nodal = pressure_nodal_forces(mesh.vertices,mesh.faces,0.0,s1)
    assert np.count_nonzero(zero_nodal) == 0, "p=0 must produce an exactly zero nodal-force array"
    v0 = float(cfg["gas"]["V0_m3"])
    rho_air = float(cfg["gas"]["ambient_pressure_Pa"])/(
        float(cfg["gas"]["R_specific_J_kgK"])*float(cfg["gas"]["temperature_K"]))
    initial = gas_state(cfg, rho_air*v0, v0)
    assert abs(initial["p_gauge_Pa"]) < 1e-8
    force_probe = run_ipc_force_probe(cfg)
    zero_probe = run_zero_load_invariance_probe(cfg,steps=100) if force_probe.get("status")=="PASS" else {"status":"BLOCKED_FORCE_PROBE","pass":False}
    return {
        "mapping_algorithm_selfcheck": mapping_check,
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
        "gas_annular_cross_section":{"area_m2":annular_area,
            "lip_projected_area_m2":lip_projected_area,
            "lip_projected_to_annular_ratio":projected_area_ratio,
            "pass":True},
        "virtual_root_pressure_force_N": 0.0,
        "divergence_volume_role": "audit_only_never_pressure_feedback",
        "contact_d_hat_m": resolve_contact_d_hat(cfg),
        "tip_open_no_cap": True,
        "runtime_force_probe": force_probe,
        "zero_load_100_step_invariance": zero_probe,
        "pass": force_probe.get("status") == "PASS" and zero_probe.get("pass",False),
    }

def pressure_nodal_forces(current_positions, faces, pressure_pa, s1):
    """Consistent triangle traction: each p*A*n contribution is shared by its 3 vertices (N)."""
    areas, normals, _ = s1.triangle_geometry(current_positions, faces)
    tri_force = float(pressure_pa)*areas[:, None]*normals
    nodal = np.zeros_like(current_positions, dtype=np.float64)
    for corner in range(3):
        np.add.at(nodal, faces[:, corner], tri_force/3.0)
    return nodal


def pressure_nodal_forces_by_region(current_positions, faces, face_tags, pressure_pa, s1):
    """Assemble pressure nodal forces separately for outer, lip and inner-tail faces."""
    area, normals, _ = s1.triangle_geometry(current_positions, faces)
    tri_force = float(pressure_pa) * area[:, None] * normals
    result = {}
    for tag, name in ((0, "outer"), (1, "lip"), (2, "inner_tail")):
        mask = np.asarray(face_tags) == tag
        nodal = np.zeros_like(current_positions, dtype=np.float64)
        if np.any(mask):
            selected_faces = np.asarray(faces, dtype=np.int64)[mask]
            selected_force = tri_force[mask] / 3.0
            for corner in range(3):
                np.add.at(nodal, selected_faces[:, corner], selected_force)
        result[name] = nodal
    return result


def build_hinge_topology(faces):
    """Build interior-edge/adjacent-face pairs for a discrete bending-energy audit."""
    edge_faces = {}
    for fi, tri in enumerate(np.asarray(faces, dtype=np.int64)):
        for a, b in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
            edge = (int(min(a, b)), int(max(a, b)))
            edge_faces.setdefault(edge, []).append(fi)
    hinges = [(edge, adjacent) for edge, adjacent in edge_faces.items() if len(adjacent) == 2]
    if not hinges:
        raise RuntimeError("No interior shell hinges available for bending-energy audit")
    return (np.asarray([x[0] for x in hinges], dtype=np.int64),
            np.asarray([x[1] for x in hinges], dtype=np.int64))


def estimate_shell_energy(rest_positions, current_positions, faces, cfg, hinge_topology):
    """Audit-only Green-strain membrane and dihedral-hinge energy estimates.

    These are transparent discrete proxies, not Genesis/libuipc's exact
    StrainLimitingBaraffWitkinShell potential or a material calibration.
    """
    rest = np.asarray(rest_positions, dtype=np.float64)
    current = np.asarray(current_positions, dtype=np.float64)
    tri0, tri1 = rest[faces], current[faces]
    e10, e20 = tri0[:, 1] - tri0[:, 0], tri0[:, 2] - tri0[:, 0]
    l10 = np.linalg.norm(e10, axis=1)
    n0v = np.cross(e10, e20)
    area0 = 0.5 * np.linalg.norm(n0v, axis=1)
    valid = (l10 > 1e-14) & (area0 > 1e-18)
    if not np.all(valid):
        raise RuntimeError("Degenerate rest triangle in shell energy audit")
    t10 = e10 / l10[:, None]
    n0 = n0v / np.maximum(np.linalg.norm(n0v, axis=1)[:, None], 1e-30)
    t20 = np.cross(n0, t10)
    d20 = np.stack((np.einsum("ij,ij->i", e20, t10),
                    np.einsum("ij,ij->i", e20, t20)), axis=1)
    Dm = np.zeros((len(faces), 2, 2), dtype=np.float64)
    Dm[:, 0, 0] = l10
    Dm[:, 0, 1] = d20[:, 0]
    Dm[:, 1, 1] = d20[:, 1]
    invDm = np.linalg.inv(Dm)
    e1 = tri1[:, 1] - tri1[:, 0]
    e2 = tri1[:, 2] - tri1[:, 0]
    Ds = np.stack((e1, e2), axis=2)
    F = Ds @ invDm
    C = np.einsum("nki,nkj->nij", F, F)
    strain = 0.5 * (C - np.eye(2)[None, :, :])
    tr = np.trace(strain, axis1=1, axis2=2)
    E = float(cfg["material"]["E_Genesis_Pa"])
    nu = float(cfg["material"]["nu"])
    h = float(cfg["material"]["thickness_m"])
    density = E / (2.0 * (1.0 + nu)) * (
        np.einsum("nij,nij->n", strain, strain) +
        (nu / (1.0 - nu)) * tr**2)
    stretch_energy = float(np.sum(density * h * area0))

    edge_ids, adjacent_faces = hinge_topology
    def face_normals_and_areas(tri):
        cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        mag = np.linalg.norm(cross, axis=1)
        return cross / np.maximum(mag[:, None], 1e-30), 0.5 * mag
    n_rest, a_rest = face_normals_and_areas(tri0)
    n_now, a_now = face_normals_and_areas(tri1)
    er0 = rest[edge_ids[:, 1]] - rest[edge_ids[:, 0]]
    er1 = current[edge_ids[:, 1]] - current[edge_ids[:, 0]]
    l_edge0 = np.linalg.norm(er0, axis=1)
    l_edge1 = np.linalg.norm(er1, axis=1)
    f0, f1 = adjacent_faces[:, 0], adjacent_faces[:, 1]
    cos0 = np.clip(np.einsum("ij,ij->i", n_rest[f0], n_rest[f1]), -1.0, 1.0)
    cos1 = np.clip(np.einsum("ij,ij->i", n_now[f0], n_now[f1]), -1.0, 1.0)
    theta0, theta1 = np.arccos(cos0), np.arccos(cos1)
    delta_theta = theta1 - theta0
    dual_height = (2.0 * a_now[f0] + 2.0 * a_now[f1]) / np.maximum(l_edge1, 1e-15)
    hinge_weight = l_edge1 / np.maximum(dual_height, 1e-15)
    D = float(cfg["material"]["bending_stiffness_Nm"])
    bending_energy = float(0.5 * D * np.sum(hinge_weight * delta_theta**2))
    return {"stretch_energy_estimate_J": stretch_energy,
            "bending_energy_estimate_J": bending_energy,
            "elastic_energy_estimate_J": stretch_energy + bending_energy,
            "energy_model": "Green_strain_membrane_plus_dihedral_hinge_proxy_not_native_IPC_shell_energy"}


def _unique_spatial_map(source_positions, query_positions, max_distance_m, label, stats=None):
    """Return query-index -> source-index bijection.

    Prefer stable array identity when every same-index pair remains within the
    strict drift threshold. If identity is not geometrically admissible, solve
    the global one-to-one correspondence with a minimum-cost assignment.
    """
    from scipy.optimize import linear_sum_assignment
    from scipy.spatial.distance import cdist

    source = np.asarray(source_positions, dtype=np.float64)
    query = np.asarray(query_positions, dtype=np.float64)
    limit = float(max_distance_m)
    if source.shape != query.shape or source.ndim != 2 or source.shape[1] != 3:
        raise RuntimeError(f"{label}: source/query vertex shapes differ: {source.shape} vs {query.shape}")
    if not np.isfinite(source).all() or not np.isfinite(query).all():
        raise RuntimeError(f"{label}: source/query coordinates contain NaN or Inf")
    if not np.isfinite(limit) or limit <= 0.0:
        raise RuntimeError(f"{label}: invalid maximum mapping distance {limit}")

    # Fast path: Genesis/libuipc commonly preserves vertex order. Do not let
    # a nearest-neighbor tie between adjacent vertices destroy this identity.
    identity_distances = np.linalg.norm(query - source, axis=1)
    identity_max = float(np.max(identity_distances)) if len(identity_distances) else 0.0
    if identity_max <= limit:
        if stats is not None:
            stats["identity_calls"] = int(stats.get("identity_calls", 0)) + 1
            stats["identity_vertices"] = int(stats.get("identity_vertices", 0)) + len(query)
            stats["max_error_m"] = max(float(stats.get("max_error_m", 0.0)), identity_max)
        return np.arange(len(query), dtype=np.int64), identity_max

    # Fallback only when identity is not admissible. Hungarian assignment
    # minimizes total correspondence distance while enforcing a bijection.
    cost = cdist(query, source, metric="euclidean")
    query_rows, source_cols = linear_sum_assignment(cost)
    if len(query_rows) != len(query) or len(source_cols) != len(source):
        raise RuntimeError(
            f"{label}: optimal assignment is incomplete "
            f"({len(query_rows)} query / {len(source_cols)} source for {len(query)} vertices)"
        )
    query_to_source = np.empty(len(query), dtype=np.int64)
    query_to_source[query_rows] = source_cols
    assigned_distances = cost[query_rows, source_cols]
    max_assigned = float(np.max(assigned_distances)) if len(assigned_distances) else 0.0
    if max_assigned > limit:
        nearest_distances = cdist(query, source, metric="euclidean").min(axis=1)
        duplicate_nearest = len(query) - len(np.unique(np.argmin(cost, axis=1)))
        raise RuntimeError(
            f"{label}: optimal one-to-one assignment exceeds drift threshold; "
            f"max_assigned={max_assigned:.6g} m, limit={limit:.6g} m, "
            f"nearest_neighbor_duplicate_queries={duplicate_nearest}, "
            f"max_nearest_distance={float(np.max(nearest_distances)):.6g} m"
        )
    if stats is not None:
        stats["hungarian_calls"] = int(stats.get("hungarian_calls", 0)) + 1
        stats["hungarian_vertices"] = int(stats.get("hungarian_vertices", 0)) + len(query)
        stats["max_error_m"] = max(float(stats.get("max_error_m", 0.0)), max_assigned)
    return query_to_source, max_assigned


def map_current_to_stable(current_positions, previous_stable_positions, particle_size_m, stats=None):
    """Map a potentially permuted current array onto persistent material IDs."""
    current = np.asarray(current_positions, dtype=np.float64)
    stable_to_current, max_d = _unique_spatial_map(
        current, previous_stable_positions, max(0.75*particle_size_m, 1e-6),
        "Genesis-to-stable material mapping", stats=stats)
    stable = current[stable_to_current]
    current_to_stable = np.empty(len(current), dtype=np.int64)
    current_to_stable[stable_to_current] = np.arange(len(current), dtype=np.int64)
    return stable, current_to_stable, max_d



def validate_topology_mapping(current_raw_faces, current_to_stable, stable_reference_faces, label):
    """Require current raw-index triangles to reproduce the frozen stable-ID adjacency."""
    mapped = np.sort(np.asarray(current_to_stable,dtype=np.int64)[
        np.asarray(current_raw_faces,dtype=np.int64)],axis=1)
    expected = np.sort(np.asarray(stable_reference_faces,dtype=np.int64),axis=1)
    if mapped.shape != expected.shape:
        raise RuntimeError(f"{label}: triangle topology shape changed {mapped.shape} vs {expected.shape}")
    order_m = np.lexsort((mapped[:,2],mapped[:,1],mapped[:,0]))
    order_e = np.lexsort((expected[:,2],expected[:,1],expected[:,0]))
    if not np.array_equal(mapped[order_m],expected[order_e]):
        raise RuntimeError(f"{label}: mapped triangle adjacency differs from frozen material topology")
    return True

def install_ipc_surface_force_hook(uipc, force_state, cfg, hook_state, pin_root=True):
    """Attach native IPC nodal loads, remapping by live positions, never array order."""
    from genesis.engine.simulator import IPCCoupler
    original_trimesh = uipc.geometry.trimesh
    original_add_fem = IPCCoupler._add_fem_entities_to_ipc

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
            (root_idx, _), _ = boundary_rings_for_audit(verts, cfg)
            fixed_attr = mesh.vertices().find(uipc.builtin.is_fixed)
            if fixed_attr is None:
                fixed_attr = mesh.vertices().create(uipc.builtin.is_fixed, 0)
            uipc.view(fixed_attr)[:] = 0
            uipc.view(fixed_attr)[root_idx] = 1
            hook_state["root_fixed_vertex_count"] = int(len(root_idx))
        hook_state["vertex_count"] = int(len(verts))
        hook_state["force_constitution"] = type(force_const).__name__
        return mesh

    def patched_add_fem_entities(self):
        original_add_fem(self)
        found = self._ipc_objects.find("cloth_0_0")
        if found is None:
            raise RuntimeError("Cannot find IPC cloth object 'cloth_0_0' for pressure animator")
        obj = found[0] if isinstance(found, (list, tuple)) else found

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
                force_stats = hook_state.setdefault("force_mapping_stats", {})
                ipc_to_source, mapping_error = _unique_spatial_map(
                    source_positions, ipc_positions,
                    max(0.75*float(cfg["resolution"]["particle_size_mm"])/1000.0, 1e-6),
                    "Genesis-to-IPC force-buffer mapping", stats=force_stats)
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
                             coupler_options=gs.options.IPCCouplerOptions(contact_d_hat=resolve_contact_d_hat(cfg)),show_viewer=False)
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
        s1_probe = load_stage1()
        probe_pressure_pa = 15.0
        probe_nodal = pressure_nodal_forces(probe_v,probe_f,probe_pressure_pa,s1_probe)
        if not np.all(probe_nodal[:,2] > 0.0) or np.any(probe_nodal[:,:2] != 0.0):
            raise RuntimeError("Synthetic triangle p*A*n probe did not produce a +Z nodal load")
        state["forces"] = probe_nodal.copy()
        state["source_positions"] = probe_v.copy()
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
                         coupler_options=gs.options.IPCCouplerOptions(contact_d_hat=resolve_contact_d_hat(cfg)),show_viewer=False)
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
        zero_raw_faces = np.asarray(cloth.surface_triangles,dtype=np.int64)
        zero_raw_to_stable = np.empty(len(raw0),dtype=np.int64)
        zero_raw_to_stable[stable_to_raw] = np.arange(len(raw0),dtype=np.int64)
        zero_stable_faces = zero_raw_to_stable[zero_raw_faces]
        validate_topology_mapping(zero_raw_faces,zero_raw_to_stable,zero_stable_faces,"zero-load initial topology")
        lip_ids = identify_initial_lip_indices(rest,cfg)
        stable_previous = rest.copy()
        particle_size = float(cfg["resolution"]["particle_size_mm"])/1000.0
        max_all = max_lip = max_map_error = 0.0
        for _ in range(int(steps)):
            raw = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
            stable,raw_to_stable,err = map_current_to_stable(raw,stable_previous,particle_size)
            validate_topology_mapping(zero_raw_faces,raw_to_stable,zero_stable_faces,"zero-load topology mapping")
            state["source_positions"] = raw.copy()
            state["forces"] = np.zeros((len(raw),3),dtype=np.float64)
            scene.step()
            after_raw = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
            after,after_raw_to_stable,err2 = map_current_to_stable(after_raw,stable,particle_size)
            validate_topology_mapping(zero_raw_faces,after_raw_to_stable,zero_stable_faces,"zero-load post-step topology mapping")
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
    contact_d_hat_m = resolve_contact_d_hat(cfg)
    diagnostic_disable_contact = bool(getattr(args, "diagnostic_disable_contact", False))
    diagnostic_disable_contact_friction = bool(getattr(args, "diagnostic_disable_contact_friction", False))
    diagnostic_friction_mu = (float(cfg["friction"]["mu_self"])
        if getattr(args, "diagnostic_friction_mu", None) is None
        else float(args.diagnostic_friction_mu))
    diagnostic_bending_scale = float(getattr(args, "diagnostic_bending_scale", 1.0))
    if diagnostic_friction_mu < 0.0 or diagnostic_bending_scale < 0.0:
        raise ValueError("Diagnostic friction_mu and bending scale must be non-negative")
    energy_cfg = json.loads(json.dumps(cfg))
    energy_cfg["material"]["bending_stiffness_Nm"] *= diagnostic_bending_scale
    coupler_options = gs.options.IPCCouplerOptions(
        contact_d_hat=contact_d_hat_m,
        contact_enable=not diagnostic_disable_contact,
        contact_friction_enable=not (diagnostic_disable_contact or diagnostic_disable_contact_friction))
    scene = gs.Scene(sim_options=sim_options,fem_options=fem_options,
                     coupler_options=coupler_options,show_viewer=False)

    force_state = {"forces":None}
    hook_state = {"vertex_count":0,"animator_registered":False,"animator_calls":0,
        "material_mapping_stats":{},"force_mapping_stats":{}}
    # Initialize every gate before any runtime branch; report generation must
    # never fail with an unbound acceptance variable after a valid CSV exists.
    mapping_gate = False
    force_mapping_gate = False
    restore_hook = install_ipc_surface_force_hook(uipc,force_state,cfg,hook_state,pin_root=True)
    try:
        material = gs.materials.FEM.Cloth(
            E=float(cfg["material"]["E_Genesis_Pa"]),
            nu=float(cfg["material"]["nu"]),
            rho=float(cfg["material"]["rho_kg_m3"]),
            thickness=float(cfg["material"]["thickness_m"]),
            bending_stiffness=float(cfg["material"]["bending_stiffness_Nm"])*diagnostic_bending_scale,
            friction_mu=diagnostic_friction_mu,
            contact_resistance=cfg["ipc"].get("contact_resistance_Pa"))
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
        "initial Genesis-to-rest material map", stats=hook_state["material_mapping_stats"])
    raw_to_stable = np.empty(len(raw_rest),dtype=np.int64)
    raw_to_stable[stable_to_raw] = np.arange(len(raw_rest),dtype=np.int64)
    rest = raw_rest[stable_to_raw].copy()
    hook_state["last_material_mapping_max_error_m"] = initial_map_error
    faces = raw_to_stable[faces_raw]
    validate_topology_mapping(faces_raw,raw_to_stable,np.asarray(initial_mesh.faces,dtype=np.int64),"initial Genesis-to-rest topology")
    if not hook_state["animator_registered"]:
        raise RuntimeError("Native libuipc pressure animator was not registered")
    (root_idx,_),_ = boundary_rings_for_audit(rest,cfg)
    membrane_faces,virtual_closed_faces,initial_div = close_for_audit(rest,faces,s1,cfg)
    if len(membrane_faces)!=len(faces):
        raise RuntimeError("Virtual root closure unexpectedly entered the FEM pressure surface")
    particle_tags,face_tags,outer_indices,lip_material_indices,tail_indices = (
        identify_material_region_tags(rest,initial_mesh,cfg,membrane_faces))
    initial_pressure_audit = pressure_force_decomposition(rest,membrane_faces,face_tags,1000.0,s1)
    if not all(initial_pressure_audit["gas_side_direction_check"].values()):
        raise RuntimeError("Initial pressure triangle normals fail gas-side direction audit")
    lip_indices = identify_initial_lip_indices(rest,cfg)
    lip_x0 = find_lip_x(rest,lip_indices)
    hinge_topology = build_hinge_topology(faces)
    energy_audit = estimate_shell_energy(rest, rest, faces, energy_cfg, hinge_topology)
    stable_reference_positions = rest.copy()
    previous_lip = lip_x0
    v0 = float(cfg["gas"]["V0_m3"])
    volume = axial_control_volume(cfg,lip_x0,lip_x0)
    rho_air = float(cfg["gas"]["ambient_pressure_Pa"])/(
        float(cfg["gas"]["R_specific_J_kgK"])*float(cfg["gas"]["temperature_K"]))
    mass = rho_air*v0
    gas = gas_state(cfg,mass,volume)
    if abs(float(gas["p_gauge_Pa"])) < 1e-8:
        gas["p_gauge_Pa"] = 0.0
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
    pressure_reached_working = False
    audit_history = [{"time_s":0.0,**last_metrics}]
    csv_path = Path(args.csv)
    csv_path.parent.mkdir(parents=True,exist_ok=True)
    columns = ["step","time_s","lip_x_m","lip_increment_m","lip_nonnegative_fraction",
        "outer_advance_mm","inner_tail_shortening_mm","recruitment_mismatch_mm",
        "V_axial_control_m3","V_divergence_audit_m3","p_applied_Pa","p_gauge_Pa","p_absolute_Pa",
        "Q_free_air_L_min","mdot_kg_s","outer_OD_mm","inner_tail_OD_mm",
        "inner_tail_axial_span_mm","outer_area_m2","outer_sum_Fx_N","outer_sum_Fradial_N",
        "lip_area_m2","lip_sum_Fx_N","lip_sum_Fradial_N","inner_tail_area_m2",
        "inner_tail_sum_Fx_N","inner_tail_sum_Fradial_N","virtual_root_area_m2",
        "virtual_root_pressure_force_N","unresolved_nonlocal_pairs",
        "minimum_nonlocal_distance_mm","contact_audit_status","material_mapping_max_error_m","force_mapping_max_error_m",
        "material_identity_calls","material_hungarian_calls","force_identity_calls","force_hungarian_calls",
        "dV_m3","gas_pressure_work_J","gas_pressure_work_full_bore_counterfactual_J",
        "lip_axial_force_work_J","lip_pressure_vector_work_J","outer_pressure_work_J",
        "inner_tail_pressure_work_J","total_pressure_surface_work_J","pressure_work_balance_residual_J",
        "gas_vs_lip_axial_work_residual_J","stretch_energy_estimate_J","bending_energy_estimate_J","elastic_energy_estimate_J"]
    start = time.perf_counter()
    with csv_path.open("w",newline="",encoding="utf-8") as stream:
        writer = csv.DictWriter(stream,fieldnames=columns)
        writer.writeheader()
        step_audit_rows = []
        cumulative_gas_work = cumulative_surface_work = cumulative_lip_axial_work = 0.0
        for step in range(steps+1):
            pressure_applied_pa = pressure_pa
            step_work = {"dV_m3":0.0,"gas_pressure_work_J":0.0,
                "gas_pressure_work_full_bore_counterfactual_J":0.0,
                "lip_axial_force_work_J":0.0,"lip_pressure_vector_work_J":0.0,
                "outer_pressure_work_J":0.0,"inner_tail_pressure_work_J":0.0,
                "total_pressure_surface_work_J":0.0,"pressure_work_balance_residual_J":0.0,
                    "gas_vs_lip_axial_work_residual_J":0.0}
            if step>0:
                current_raw = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
                current,raw_to_stable,mapping_error = map_current_to_stable(
                    current_raw,stable_reference_positions,particle_size,stats=hook_state["material_mapping_stats"])
                validate_topology_mapping(faces_raw,raw_to_stable,faces,"per-step Genesis material topology")
                pre_step_positions = current.copy()
                regional_nodal_forces = pressure_nodal_forces_by_region(
                    current, membrane_faces, face_tags, pressure_pa, s1)
                nodal_stable = sum(regional_nodal_forces.values())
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
            current,raw_to_stable,mapping_error = map_current_to_stable(
                current_raw,stable_reference_positions,particle_size,stats=hook_state["material_mapping_stats"])
            validate_topology_mapping(faces_raw,raw_to_stable,faces,"per-step Genesis audit topology")
            hook_state["last_material_mapping_max_error_m"] = mapping_error
            lip_x = find_lip_x(current,lip_indices)
            increment = lip_x-previous_lip if step else 0.0
            if step:
                area_cross = gas_cross_section_area(cfg)
                dV = area_cross * increment
                gas_work = pressure_applied_pa * dV
                delta_positions = current - pre_step_positions
                outer_work = float(np.sum(regional_nodal_forces["outer"] * delta_positions))
                lip_vector_work = float(np.sum(regional_nodal_forces["lip"] * delta_positions))
                tail_work = float(np.sum(regional_nodal_forces["inner_tail"] * delta_positions))
                surface_work = outer_work + lip_vector_work + tail_work
                lip_force_x = float(np.sum(regional_nodal_forces["lip"][:, 0]))
                lip_axial_work = lip_force_x * increment
                full_bore_work = pressure_applied_pa * math.pi * float(cfg["geometry"]["natural_radius_m"])**2 * increment
                step_work = {"dV_m3":dV,"gas_pressure_work_J":gas_work,
                    "gas_pressure_work_full_bore_counterfactual_J":full_bore_work,
                    "lip_axial_force_work_J":lip_axial_work,"lip_pressure_vector_work_J":lip_vector_work,
                    "outer_pressure_work_J":outer_work,"inner_tail_pressure_work_J":tail_work,
                    "total_pressure_surface_work_J":surface_work,
                    "pressure_work_balance_residual_J":gas_work-surface_work,
                    "gas_vs_lip_axial_work_residual_J":gas_work-lip_axial_work}
                cumulative_gas_work += gas_work
                cumulative_surface_work += surface_work
                cumulative_lip_axial_work += lip_axial_work
                if increment < -float(cfg["contact"]["lip_monotonic_tolerance_m"]):
                    negative_lip_steps += 1
                else:
                    nonnegative_lip_steps += 1
            volume = axial_control_volume(cfg,lip_x,lip_x0)
            if step:
                mass += gas["mdot_kg_s"]*dt
                gas = gas_state(cfg,mass,volume)
                pressure_pa = gas["p_gauge_Pa"]
                if pressure_pa >= float(cfg["gas"]["frozen_working_pressure_Pa"]):
                    pressure_reached_working = True
                if pressure_pa > float(cfg["gas"]["frozen_working_pressure_Pa"]):
                    pressure_limit_exceeded = True
            contact_label = ""
            if step%audit_stride==0 or step==steps:
                last_contact = contact_audit(rest,current,contact_d_hat_m,particle_size)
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
            energy_audit = estimate_shell_energy(rest, current, faces, energy_cfg, hinge_topology)
            writer_row = {"step":step,"time_s":step*dt,"lip_x_m":lip_x,
                "lip_increment_m":increment,
                "lip_nonnegative_fraction":nonnegative_lip_steps/max(1,step),
                "outer_advance_mm":outer_adv,"inner_tail_shortening_mm":tail_short,
                "recruitment_mismatch_mm":mismatch,"V_axial_control_m3":volume,
                "V_divergence_audit_m3":last_div,
                "p_applied_Pa":pressure_applied_pa,"p_gauge_Pa":pressure_pa,"p_absolute_Pa":gas["p_absolute_Pa"],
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
                "contact_audit_status":contact_label,
                "material_mapping_max_error_m":hook_state.get("last_material_mapping_max_error_m"),
                "force_mapping_max_error_m":hook_state.get("last_force_mapping_max_error_m",""),
                "material_identity_calls":hook_state["material_mapping_stats"].get("identity_calls",0),
                "material_hungarian_calls":hook_state["material_mapping_stats"].get("hungarian_calls",0),
                "force_identity_calls":hook_state["force_mapping_stats"].get("identity_calls",0),
                "force_hungarian_calls":hook_state["force_mapping_stats"].get("hungarian_calls",0),
                **step_work,
                **energy_audit}
            writer.writerow(writer_row)
            if step <= 1:
                step_audit_rows.append({k: writer_row.get(k) for k in (
                    "step","time_s","lip_x_m","lip_increment_m","p_applied_Pa","p_gauge_Pa",
                    "dV_m3","gas_pressure_work_J","lip_axial_force_work_J",
                    "total_pressure_surface_work_J","pressure_work_balance_residual_J",
                    "gas_vs_lip_axial_work_residual_J","stretch_energy_estimate_J","bending_energy_estimate_J","elastic_energy_estimate_J",
                    "material_mapping_max_error_m","force_mapping_max_error_m")})
            previous_lip = lip_x
            stable_reference_positions = current.copy()
            if step and step%1000==0:
                print(f"step={step}/{steps} t={step*dt:.4f}s lip={lip_x:.6f}m p={pressure_pa/1000:.3f}kPa",flush=True)

    elapsed = time.perf_counter()-start
    final_raw = to_numpy(cloth.get_verts_pos()).astype(np.float64,copy=False)
    final,final_raw_to_stable,final_mapping_error = map_current_to_stable(
        final_raw,stable_reference_positions,particle_size,stats=hook_state["material_mapping_stats"])
    validate_topology_mapping(faces_raw,final_raw_to_stable,faces,"final Genesis material topology")
    hook_state["last_material_mapping_max_error_m"] = final_mapping_error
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
    lip_growth_resolution_gate = outer_advance >= float(cfg["resolution"]["particle_size_mm"])
    initial_tail_od_mm = float(diameter_metrics(rest,cfg,lip_x0,outer_indices,tail_indices)["inner_tail_OD_mm"])
    tail_od_retention = float(final_metrics["inner_tail_OD_mm"]) / max(initial_tail_od_mm, 1e-12)
    tail_od_retention_gate = tail_od_retention >= 0.80
    tail_collapse_warning = not tail_od_retention_gate
    tail_gate = tail_max<=initial_tail_span_mm+float(cfg["acceptance"]["tail_span_growth_tolerance_mm"])
    recruit_gate = recruitment_mismatch<=max(
        float(cfg["acceptance"]["recruitment_absolute_tolerance_mm"]),
        float(cfg["acceptance"]["recruitment_relative_tolerance"])*max(abs(outer_advance),abs(tail_shortening),1e-9))
    contact_pairs = last_contact.get("unresolved_nonlocal_pairs")
    contact_gate = contact_pairs==0
    force_mapping_gate = hook_state.get("last_force_mapping_max_error_m",float("inf")) <= max(0.75*particle_size,1e-6)
    force_gate = bool(hook_state["animator_registered"] and hook_state.get("animator_calls",0)>0 and hook_state.get("last_force_norm_N",0.0)>0.0 and force_mapping_gate)
    pressure_gate = (cfg["gas"]["state_equation"]=="p_absolute=m*R*T/V" and
        cfg["gas"]["divergence_volume_role"]=="audit_only_never_pressure_feedback" and
        pressure_reached_working)
    coupler = None
    for candidate in (getattr(scene,"_sim",None),getattr(scene,"sim",None)):
        if candidate is not None:
            coupler = getattr(candidate,"coupler",None) or getattr(candidate,"_coupler",None)
            if coupler is not None: break
    shell_type = type(getattr(coupler,"_ipc_strain_limiting_shell",None)).__name__ if coupler is not None else "UNKNOWN"
    material_model_gate = ("StrainLimitingBaraffWitkinShell" in shell_type)
    mapping_gate = hook_state.get("last_material_mapping_max_error_m",float("inf")) <= max(0.75*particle_size,1e-6)
    acceptance = {
        "outer_OD_band_no_ballooning":{"pass":bool(od_gate),"min_OD_mm":od_min,"max_OD_mm":od_max,
            "band_mm":[float(cfg["acceptance"]["outer_OD_min_mm"]),float(cfg["acceptance"]["outer_OD_max_mm"])]},
        "lip_nonnegative_fraction":{"pass":bool(lip_gate),"fraction":lip_fraction,
            "minimum":float(cfg["acceptance"]["lip_nonnegative_fraction_min"]),
            "negative_steps":negative_lip_steps,"nonnegative_steps":nonnegative_lip_steps},
        "lip_growth_above_one_mesh_spacing":{"pass":bool(lip_growth_resolution_gate),"growth_mm":outer_advance,
            "minimum_mm":float(cfg["resolution"]["particle_size_mm"]),
            "interpretation":"minimum resolvable progress only; not a 1 m performance validation"},
        "inner_tail_OD_retention":{"pass":bool(tail_od_retention_gate),"initial_OD_mm":initial_tail_od_mm,
            "final_OD_mm":float(final_metrics["inner_tail_OD_mm"]),"retention_ratio":tail_od_retention,
            "minimum_ratio":0.80,"classification":"conservative diagnostic gate; not a material specification"},
        "inner_tail_span_not_increasing":{"pass":bool(tail_gate),"initial_span_mm":initial_tail_span_mm,
            "max_span_mm":tail_max,"allowed_growth_mm":float(cfg["acceptance"]["tail_span_growth_tolerance_mm"])},
        "material_recruitment_balance":{"pass":bool(recruit_gate),"outer_advance_mm":outer_advance,
            "inner_tail_shortening_mm":tail_shortening,"mismatch_mm":recruitment_mismatch},
        "pressure_from_pump_and_pV_mRT_only":{"pass":bool(pressure_gate),
            "working_pressure_target_Pa":float(cfg["gas"]["frozen_working_pressure_Pa"]),
            "working_pressure_reached":bool(pressure_reached_working),
            "final_gauge_pressure_Pa":float(pressure_pa),
            "pump_curve":"Q=max(0,16.5-11.25*p_bar_gauge) L/min",
            "gas_law":"p_absolute=m*R*T/V_axial","divergence_volume_feedback":False},
        "contact_and_visual_penetration":{"status":"BLOCKED_RESIDUAL" if not contact_gate else "PENDING_VISUAL_REVIEW",
            "unresolved_vertex_pairs":contact_pairs,"visual_review_required":True,
            "ipc_solver":"IPCCoupler native CCD; visual review remains mandatory"},
        "FEM_constitutive_backend":{"pass":bool(material_model_gate),"runtime_shell_constitution":shell_type,
            "required":"StrainLimitingBaraffWitkinShell","C10_D1_mapping":"calibration_proxy_not_equivalence"},
        "vertex_identity_mapping":{"pass":bool(mapping_gate),"method":"identity-first then Hungarian one-to-one geometric anchors",
            "max_mapping_error_m":hook_state.get("last_material_mapping_max_error_m"),
            "initial_mapping_error_m":initial_map_error,"final_mapping_error_m":final_mapping_error},
        "native_pressure_force":{"pass":bool(force_gate),
            "animator_calls":int(hook_state.get("animator_calls",0)),
            "mechanism":"libuipc FiniteElementExternalForce + per-vertex IPC Animator",
            "units":"N per vertex","virtual_root_pressure_force_N":0.0,
            "force_mapping_pass":bool(force_mapping_gate),"force_mapping_max_error_m":hook_state.get("last_force_mapping_max_error_m")},
    }
    all_gates = [od_gate,lip_gate,lip_growth_resolution_gate,tail_od_retention_gate,tail_gate,recruit_gate,pressure_gate,contact_gate,material_model_gate,force_gate,mapping_gate]
    physical_classification = ("FAIL_NO_RESOLVABLE_EVERSION" if not lip_growth_resolution_gate or not lip_gate or tail_collapse_warning
        else "PENDING_BENCH_VALIDATION_NOT_A_PHYSICAL_PASS")
    result = {
        "stage":"R71_STAGE3_FEM_SHELL",
        "status":physical_classification,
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
            "bending_stiffness_Nm":float(cfg["material"]["bending_stiffness_Nm"]),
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
            "initial_inner_tail_OD_mm":initial_tail_od_mm,"inner_tail_OD_retention_ratio":tail_od_retention,
            "inner_tail_collapse_warning":bool(tail_collapse_warning),
            **final_metrics},
        "gas":{"control_volume":"V0 + A_annulus*(lip_x-lip_x0)",
            "A_cross_m2":gas_cross_section_area(cfg),
            "A_cross_definition":"pi*(R_outer^2-r_inner_tail^2); consistent with annular pressure traction",
            "full_bore_area_counterfactual_m2":math.pi*float(cfg["geometry"]["natural_radius_m"])**2,
            "divergence_volume_role":"audit_only_never_pressure_feedback",
            "V0_m3":v0,"V_axial_final_m3":volume,"V_divergence_final_audit_m3":last_div if 'last_div' in locals() else None,
            "p_gauge_final_Pa":gas["p_gauge_Pa"],"p_absolute_final_Pa":gas["p_absolute_Pa"],
            "Q_free_air_final_L_min":gas["Q_free_air_L_min"],
            "pressure_exceeded_frozen_13_79kPa":pressure_limit_exceeded,
            "working_pressure_reached":pressure_reached_working,
            "pump_curve":"Q=max(0,16.5-11.25*p_bar_gauge) L/min",
            "state_equation":"p_absolute=m*R*T/V_axial"},
        "pressure_face_decomposition_initial_1kPa":initial_pressure_audit,
        "pressure_face_decomposition_final":final_pressure_audit,
        "virtual_root_annulus":{"area_m2":virtual_root_area_m2,"pressure_force_N":0.0},
        "diagnostic_overrides":{"contact_enable":not diagnostic_disable_contact,
            "contact_friction_enable":not (diagnostic_disable_contact or diagnostic_disable_contact_friction),
            "material_friction_mu":diagnostic_friction_mu,
            "bending_stiffness_scale":diagnostic_bending_scale,
            "purpose":"real FEM/IPC solver ablation; not a physical acceptance configuration unless all frozen baseline values are restored"},
        "mapping_statistics":{"material":hook_state.get("material_mapping_stats",{}),
            "force_buffer":hook_state.get("force_mapping_stats",{}),
            "interpretation":"identity and Hungarian calls/vertices are counted separately; max drift remains gated"},
        "contact":{"contact_audit":last_contact,"ipc_coupler":"enabled",
            "contact_d_hat_m":contact_d_hat_m,
            "contact_d_hat_film_thickness_ratio":float(cfg["contact"]["contact_d_hat"]["thickness_ratio"]),
            "contact_d_hat_classification":"resolution_proxy_not_physical_parameter",
            "visual_review_required":True},
        "work_audit":{"step0_step1":step_audit_rows,
            "cumulative_gas_pressure_work_J":cumulative_gas_work,
            "cumulative_pressure_surface_work_J":cumulative_surface_work,
            "cumulative_lip_axial_force_work_J":cumulative_lip_axial_work,
            "cumulative_gas_vs_lip_axial_work_residual_J":cumulative_gas_work-cumulative_lip_axial_work,
            "cumulative_work_balance_residual_J":cumulative_gas_work-cumulative_surface_work,
            "work_balance_note":"gas-vs-total-surface residual also includes radial pressure work; use gas_vs_lip_axial_work_residual_J for the axial projected-area consistency check",
            "final_stretch_energy_estimate_J":energy_audit["stretch_energy_estimate_J"],
            "final_bending_energy_estimate_J":energy_audit["bending_energy_estimate_J"],
            "final_elastic_energy_estimate_J":energy_audit["elastic_energy_estimate_J"],
            "energy_method":energy_audit["energy_model"],
            "warning":"energy estimates are audit proxies, not native Genesis/libuipc shell potential"},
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
    ap.add_argument("--diagnostic-disable-contact",action="store_true",
                    help="Ablation only: disable IPC contact detection; still runs real FEM dynamics.")
    ap.add_argument("--diagnostic-disable-contact-friction",action="store_true",
                    help="Ablation only: disable IPC contact friction while retaining contact.")
    ap.add_argument("--diagnostic-friction-mu",type=float,default=None,
                    help="Ablation only: override FEM cloth friction_mu (e.g. 0.0).")
    ap.add_argument("--diagnostic-bending-scale",type=float,default=1.0,
                    help="Ablation only: multiply frozen bending stiffness (e.g. 0.1).")
    ap.add_argument("--report",type=Path,default=DEFAULT_REPORT)
    ap.add_argument("--csv",type=Path,default=DEFAULT_CSV)
    args = ap.parse_args()
    cfg = load_config(args.config)
    if args.selfcheck:
        check = selfcheck(cfg)
        print(json.dumps(check,indent=2,ensure_ascii=False))
        return 0 if check.get("pass",False) and check.get("runtime_force_probe",{}).get("status")=="PASS" else 2
    try:
        run_genesis(cfg,args)
    except Exception as exc:
        failure = {
            "stage": "R71_STAGE3_FEM_SHELL",
            "status": "HARD_STOP_PHYSICAL_ACCEPTANCE_FAILED",
            "failure_type": type(exc).__name__,
            "failure_message": str(exc),
            "traceback": traceback.format_exc(),
            "duration_requested_s": float(args.duration_s if args.duration_s is not None else cfg["time"]["duration_s"]),
            "working_pressure_target_Pa": float(cfg["gas"]["frozen_working_pressure_Pa"]),
            "working_pressure_reached": "NOT_EVALUATED_AFTER_HARD_STOP",
            "contact_d_hat_m": resolve_contact_d_hat(cfg),
            "contact_d_hat_film_thickness_ratio": float(cfg["contact"]["contact_d_hat"]["thickness_ratio"]),
            "contact_d_hat_classification": "resolution_proxy_not_physical_parameter",
            "csv_path": str(args.csv),
            "diagnostic": "CSV contains only completed valid steps up to the hard stop; do not relax mapping or geometry tolerances to continue."
        }
        Path(args.report).parent.mkdir(parents=True, exist_ok=True)
        Path(args.report).write_text(json.dumps(failure, indent=2, ensure_ascii=False), encoding="utf-8")
        print(json.dumps(failure, indent=2, ensure_ascii=False))
        return 3
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
