#!/usr/bin/env python3
"""R71 Stage-1 pressure-driven U-fold membrane model.

Genesis is the particle/cloth backend. This module deliberately isolates mesh
construction, remesh topology transfer, pressure/gas bookkeeping and checks so
that the Genesis adapter can fail closed when its installed API differs.
No kinematic vertex setter is used as an eversion law.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Iterable

import numpy as np

HERE = Path(__file__).resolve().parent
CONFIG_PATH = HERE / "r71_vine_stage1_config.json"
DEFAULT_REPORT = HERE / "artifacts" / "r71_stage1_report.json"
GAS_COLUMNS = ("time_s", "p_gauge_Pa", "p_absolute_Pa", "mdot_kg_s", "Tgas_K", "V_eff_m3")


@dataclass
class SurfaceMesh:
    vertices: np.ndarray
    faces: np.ndarray
    face_tags: np.ndarray
    path_s: np.ndarray
    theta: np.ndarray


@dataclass
class ParticleMap:
    """Post-remesh face-to-particle map; indices refer to the remeshed mesh."""
    face_particles: list[np.ndarray]
    particle_mass_kg: np.ndarray
    particle_positions_m: np.ndarray
    vertex_particle_indices: np.ndarray
    rho_area_kg_m2: float
    max_face_map_distance_m: float


def load_config(path: Path = CONFIG_PATH) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def build_u_fold_surface(cfg: dict) -> SurfaceMesh:
    """One continuous, full-circumference membrane midsurface with a U-turn lip.

    Parameter path runs outer root -> distal lip -> inner tail. The tip is not
    capped. A small lip radius is an explicit initial-geometry sensitivity,
    not a simulated result.
    """
    g = cfg["geometry"]
    n_s, n_theta = int(g["n_path"]), int(g["n_theta"])
    R = float(g["natural_radius_m"])
    t = float(g["film_thickness_m"])
    L = float(g["outer_wall_length_m"])
    rlip = float(g["initial_lip_curvature_radius_m"])
    tail = float(g["inner_tail_length_m"])
    # DIAGNOSTIC (exp-C): initial bilayer gap is an explicit INITIAL GEOMETRY
    # regularization, independent of the physical film thickness. Default stays
    # == t so existing runs are bit-identical. Only the layer-gap ablation sets
    # it larger (1-2 mm) so the fold has a cell-resolvable radius.
    gap = float(g.get("initial_layer_gap_m", t))
    if min(R, t, L, tail, rlip, gap) <= 0 or n_s < 12 or n_theta < 12:
        raise ValueError("Invalid U-fold geometry or resolution")
    # Piecewise arc-length-like samples. The lip centreline semicircle is
    # parameterized in axial/radial section; revolving it gives a continuous
    # annular U-fold, not a flat end cap.
    n_outer = max(3, int(n_s * 0.45))
    n_lip = max(8, int(n_s * 0.10))
    n_inner = n_s - n_outer - n_lip
    if n_inner < 3:
        raise ValueError("n_path too small for outer/lip/inner segments")
    x_outer = np.linspace(0.0, L, n_outer, endpoint=False)
    r_outer = np.full_like(x_outer, R)
    phi = np.linspace(math.pi / 2, -math.pi / 2, n_lip, endpoint=False)
    # Start at the outer wall (L,R), turn around the distal lip, end at inner wall.
    # FIX (2026-12-18): inner tail must be concentric with the outer wall,
    # separated by ONE film thickness, not R-2*rlip. SOFA sheath_v5_3.obj
    # shows 97% of vertices at the same radius -> equidistant U-fold. The old
    # R-2*rlip left a 6 mm radial mismatch -> unbalanced outward pressure -> balloon.
    r_tail = R - gap
    # FIX (2026-12-18 root cause): the original lip used radial amplitude
    # (R-r_tail)/2 = gap/2 (=0.06 mm) but axial amplitude rlip (=3 mm), making
    # a 50:1 flat ellipse whose distal tip curvature radius b^2/a = 1.2 um --
    # 1/100 of film thickness and 1/625 of a lip cell. Material cannot turn
    # around such a mathematical cusp, so the membrane only stretches.
    # lip_true_semicircle makes it a real semicircle of radius gap/2 in both
    # directions, giving tip curvature = gap/2 (mesh-resolvable if gap>=4 cells).
    # Default OFF keeps every prior run bit-identical.
    if bool(g.get("lip_true_semicircle", False)):
        lip_R = gap / 2.0
        r_lip = (R + r_tail) / 2.0 + lip_R * np.sin(phi)
        x_lip = L + lip_R * np.cos(phi)
    else:
        r_lip = (R + r_tail) / 2.0 + (R - r_tail) / 2.0 * np.sin(phi)
        x_lip = L + rlip * np.cos(phi)
    x_inner = np.linspace(L, L - tail, n_inner)
    r_inner = np.full_like(x_inner, r_tail)
    x = np.concatenate((x_outer, x_lip, x_inner))
    radius = np.concatenate((r_outer, r_lip, r_inner))
    if np.any(radius <= t):
        raise ValueError("U-fold radius makes inner liner radius non-positive")
    tags = np.concatenate((
        np.zeros(n_outer - 1, dtype=np.int8),  # outer wetted side
        np.ones(n_lip, dtype=np.int8),         # continuous fold lip
        np.full(n_inner - 1, 2, dtype=np.int8) # inner-tail wetted side
    ))
    # Face tag is assigned from the lower path index of each quad strip.
    theta = np.linspace(0.0, 2.0 * math.pi, n_theta, endpoint=False)
    verts = np.empty((len(x) * n_theta, 3), dtype=np.float64)
    for i, (xx, rr) in enumerate(zip(x, radius)):
        verts[i*n_theta:(i+1)*n_theta, 0] = xx
        verts[i*n_theta:(i+1)*n_theta, 1] = rr * np.cos(theta)
        verts[i*n_theta:(i+1)*n_theta, 2] = rr * np.sin(theta)
    faces, face_tags = [], []
    for i in range(len(x)-1):
        tag = 0 if i < n_outer-1 else (1 if i < n_outer+n_lip-1 else 2)
        for j in range(n_theta):
            a, b = i*n_theta+j, i*n_theta+(j+1)%n_theta
            c, d = (i+1)*n_theta+(j+1)%n_theta, (i+1)*n_theta+j
            # Orientation is checked independently; do not assume this winding.
            faces.extend(((a,b,c),(a,c,d)))
            face_tags.extend((tag,tag))
    return SurfaceMesh(verts, np.asarray(faces, dtype=np.int64),
                       np.asarray(face_tags, dtype=np.int8),
                       np.asarray(x), theta)


def close_volume_with_root_virtual_disk(mesh: SurfaceMesh):
    """Add a mathematical root annulus to close V_mesh; it receives no force."""
    ntheta, npath = len(mesh.theta), len(mesh.path_s)
    faces = mesh.faces.tolist()
    tags = mesh.face_tags.tolist()
    for j in range(ntheta):
        jn = (j + 1) % ntheta
        outer, outer_n = j, jn
        inner, inner_n = (npath - 1) * ntheta + j, (npath - 1) * ntheta + jn
        faces.extend(((outer, inner, inner_n), (outer, inner_n, outer_n)))
        tags.extend((3, 3))
    f = np.asarray(faces, dtype=np.int64)
    tag = np.asarray(tags, dtype=np.int8)
    signed = divergence_volume(mesh.vertices, f)
    if abs(signed) < 1e-12:
        raise ValueError("U-fold control volume is open or degenerate")
    if signed < 0:
        f[:, [1, 2]] = f[:, [2, 1]]
    return f, tag


def triangle_geometry(vertices: np.ndarray, faces: np.ndarray):
    tri = vertices[faces]
    cross = np.cross(tri[:,1]-tri[:,0], tri[:,2]-tri[:,0])
    area = 0.5*np.linalg.norm(cross, axis=1)
    normals = cross / np.maximum(np.linalg.norm(cross, axis=1)[:,None], 1e-30)
    centroids = tri.mean(axis=1)
    return area, normals, centroids


def divergence_volume(vertices: np.ndarray, faces: np.ndarray) -> float:
    """V=1/3 sum_f A_f (x_f dot n_f), for an oriented closed boundary."""
    area, normal, center = triangle_geometry(vertices, faces)
    return float(np.sum(area * np.einsum("ij,ij->i", center, normal)) / 3.0)


def orient_closed_surface(vertices: np.ndarray, faces: np.ndarray) -> np.ndarray:
    """Orient a closed triangular surface outward by signed divergence volume."""
    out = np.asarray(faces, dtype=np.int64).copy()
    v = divergence_volume(vertices, out)
    if abs(v) < 1e-15:
        raise ValueError("Surface is open/degenerate: signed volume is near zero")
    if v < 0:
        out[:, [1,2]] = out[:, [2,1]]
    return out


def pressure_face_forces(vertices: np.ndarray, faces: np.ndarray, pressure_pa: float,
                          face_tags: np.ndarray | None = None):
    """F=p*A*n on wetted triangles only; virtual root closure (tag 3) is force-free."""
    if pressure_pa < 0 or not math.isfinite(pressure_pa):
        raise ValueError("pressure must be finite non-negative gauge Pa")
    area, normals, _ = triangle_geometry(vertices, faces)
    wetted = np.ones(len(faces), dtype=bool) if face_tags is None else np.isin(face_tags, [0, 1, 2])
    tri_force = np.zeros((len(faces), 3), dtype=np.float64)
    tri_force[wetted] = pressure_pa * area[wetted, None] * normals[wetted]
    nodal = np.zeros_like(vertices, dtype=np.float64)
    for k in range(3):
        np.add.at(nodal, faces[:,k], tri_force / 3.0)
    return nodal, tri_force, area, normals


def post_remesh_face_particle_map(
    remesh_vertices: np.ndarray, remesh_faces: np.ndarray,
    particle_positions: np.ndarray, particle_mass_kg: np.ndarray,
    max_distance_m: float = 0.003,
) -> ParticleMap:
    """Map remeshed triangle vertices to nearby Genesis cloth particles.

    This is intentionally performed AFTER Genesis remeshing. Every triangle
    corner must have a particle within tolerance; no stale pre-remesh indices.
    """
    pv = np.asarray(particle_positions, dtype=float)
    pm = np.asarray(particle_mass_kg, dtype=float).reshape(-1)
    if pv.ndim != 2 or pv.shape[1] != 3 or len(pv) != len(pm):
        raise ValueError("Particle position/mass shape mismatch")
    if np.any(pm <= 0) or not np.all(np.isfinite(pm)):
        raise ValueError("Particle masses must be finite and positive")
    # Chunk-free O(N*M) reference mapping is robust for Stage 1 small meshes.
    nearest, distances = [], []
    for point in np.asarray(remesh_vertices):
        d2 = np.einsum("ij,ij->i", pv-point, pv-point)
        idx = int(np.argmin(d2))
        nearest.append(idx); distances.append(math.sqrt(float(d2[idx])))
    if max(distances, default=0.0) > max_distance_m:
        raise ValueError("Post-remesh vertex-to-particle map exceeds tolerance")
    nearest = np.asarray(nearest, dtype=np.int64)
    fp = [np.unique(nearest[np.asarray(face, dtype=np.int64)]) for face in remesh_faces]
    if any(len(x) < 3 for x in fp):
        raise ValueError("A remeshed face maps to fewer than three particles")
    total_mass = float(pm.sum())
    surface_area = float(np.sum(triangle_geometry(remesh_vertices, remesh_faces)[0]))
    rho_area = total_mass / max(surface_area, 1e-30)
    return ParticleMap(fp, pm, pv, nearest, rho_area, max(distances, default=0.0))


def distribute_pressure_acceleration(
    vertices: np.ndarray, faces: np.ndarray, pressure_pa: float,
    mapping: ParticleMap, particle_positions: np.ndarray | None = None,
) -> np.ndarray:
    """Return acceleration using current remeshed vertex positions."""
    current_particles = (mapping.particle_positions_m if particle_positions is None
                         else np.asarray(particle_positions, dtype=float))
    if current_particles.shape != mapping.particle_positions_m.shape:
        raise ValueError("Current Genesis particle-position shape changed")
    if len(mapping.vertex_particle_indices) != len(vertices):
        raise ValueError("Remesh vertex-to-particle index map shape mismatch")
    nodal_force, _, _, _ = pressure_face_forces(vertices, faces, pressure_pa)
    particle_force = np.zeros_like(current_particles)
    for vi, force in enumerate(nodal_force):
        particle_force[int(mapping.vertex_particle_indices[vi])] += force
    return particle_force / mapping.particle_mass_kg[:,None]


def analytic_cylinder_volume_test(radius=0.02425, length=0.30, n=96):
    """Closed cylinder mesh test of divergence theorem and normal sign."""
    verts=[]
    for x in (0.0,length):
        for j in range(n):
            a=2*math.pi*j/n
            verts.append((x,radius*math.cos(a),radius*math.sin(a)))
    faces=[]
    for j in range(n):
        a,b=j,(j+1)%n
        c,d=n+(j+1)%n,n+j
        faces.extend(((a,b,c),(a,c,d)))
    # Add root and distal disks with outward winding.
    root_center=len(verts); verts.append((0,0,0))
    tip_center=len(verts); verts.append((length,0,0))
    for j in range(n):
        k=(j+1)%n
        faces.append((root_center,k,j))
        faces.append((tip_center,n+j,n+k))
    v=np.asarray(verts,float); f=np.asarray(faces,int)
    measured=divergence_volume(v,f)
    exact=math.pi*radius*radius*length
    if abs(measured-exact)/exact > 2e-3:
        # Reverse all faces once if the constructor's convention is inward.
        f[:,[1,2]]=f[:,[2,1]]
        measured=divergence_volume(v,f)
    if measured <= 0 or abs(measured-exact)/exact > 2e-3:
        raise AssertionError(f"divergence cylinder failed: {measured} vs {exact}")
    area,normals,_=triangle_geometry(v,f)
    side_normals=normals[:2*n]
    radial=np.asarray(v)[np.asarray(f[:2*n])].mean(axis=1)[:,1:]
    # The cylinder axis is x; side normals have no axial component. Compare
    # only their y/z components with the y/z radial vector (both N x 2).
    side_normal_yz=side_normals[:,1:]
    if side_normal_yz.shape != radial.shape or radial.shape != (2*n,2):
        raise AssertionError(f"normal/radial shape mismatch: {side_normal_yz.shape} vs {radial.shape}")
    radial_dot=np.einsum("ij,ij->i",side_normal_yz,radial)
    if np.any(np.abs(side_normals[:,0]) > 1e-10):
        raise AssertionError("cylinder side normal has unexpected axial component")
    if np.any(radial_dot <= 0.0):
        raise AssertionError("cylinder side normals are not outward on every face")
    # Positive internal gauge pressure must act along the verified outward normal.
    side_faces=f[:2*n]
    _,side_force,_,_=pressure_face_forces(v,side_faces,1000.0)
    pressure_dot=np.einsum("ij,ij->i",side_force,side_normals)
    if np.any(pressure_dot <= 0.0):
        raise AssertionError("positive pressure traction is not outward on every side face")
    return {"volume_m3":measured,"analytic_m3":exact,"relative_error":abs(measured-exact)/exact,
            "outward_normal":True,"min_radial_normal_dot":float(radial_dot.min()),
            "min_pressure_normal_dot_N":float(pressure_dot.min()),
            "side_normal_shape":list(side_normal_yz.shape),"radial_shape":list(radial.shape)}


def zero_pressure_controls(cfg: dict):
    """Numerical control expectations; dynamics are run by Genesis adapter."""
    g=cfg["gravity"]["gravity_m_s2"]
    return {
        "no_gravity": {"gravity_m_s2":[0,0,0], "pressure_Pa":0.0,
                       "expected":"lip displacement approximately zero; numerical drift only"},
        "gravity_only": {"gravity_m_s2":list(g), "pressure_Pa":0.0,
                         "expected":"gravity sag is allowed; no source-free sustained eversion"},
    }


def integrate_gas(cfg: dict, dt: float, steps: int,
                  V_mesh: float | Iterable[float] | Callable[[int], float] | None = None):
    """Gas preview: dm=rho_ambient*Q(p_gauge)*dt; p_abs=mRT/V_eff(t).

    V_mesh accepts a scalar, a steps+1 sequence, or a callable of step index.
    If omitted, initial_volume_m3 is used. Stage 1 currently passes one static
    divergence_volume value, not a time-varying Genesis mesh volume. Thus the
    present result is constant_volume_preview_only / NOT physical; its pressure
    curve is not claimable. Thomas pump curve is Q=max(0,16.5-11.25*p_bar)
    L/min, where p_bar is gauge pressure in bar.
    """
    gas=cfg["gas"]; ambient=gas["ambient_pressure_Pa"]; temp=gas["temperature_K"]
    rho=ambient/(gas["R_specific_J_kgK"]*temp)
    if V_mesh is None:
        volume_at=lambda i: float(gas["initial_volume_m3"])
    elif callable(V_mesh):
        volume_at=V_mesh
    elif np.isscalar(V_mesh):
        volume_at=lambda i: float(V_mesh)
    else:
        volumes=np.asarray(list(V_mesh),dtype=float)
        if volumes.shape != (steps+1,):
            raise ValueError("V_mesh sequence must contain steps+1 volumes")
        volume_at=lambda i: float(volumes[i])
    # Initialize gas mass using the exact same t=0 control volume used below.
    V0=float(volume_at(0))
    if not math.isfinite(V0) or V0 <= 0:
        raise ValueError("Initial V_mesh volume must be finite and positive")
    mass=rho*V0
    rows=[]
    for i in range(steps+1):
        t=i*dt
        Veff=float(volume_at(i))
        if not math.isfinite(Veff) or Veff <= 0:
            raise ValueError("V_mesh must be finite and positive")
        pabs=mass*gas["R_specific_J_kgK"]*temp/Veff
        pg=pabs-ambient
        p_bar=pg/1e5
        q_lmin=max(0.0,16.5-11.25*p_bar)
        q_m3s=q_lmin*1e-3/60.0
        mdot=rho*q_m3s
        rows.append((t,pg,pabs,mdot,temp,Veff))
        if i<steps: mass += mdot*dt
    return rows


def load_openmodelica_csv(path: Path):
    """Read the existing OpenModelica export when present; never synthesize a CSV."""
    with path.open(newline="",encoding="utf-8-sig") as f:
        reader=csv.DictReader(f)
        required={"time_s","p_gauge_Pa","p_absolute_Pa","mdot_kg_s","Tgas_K"}
        missing=required-set(reader.fieldnames or [])
        if missing: raise ValueError("OpenModelica CSV missing columns: "+", ".join(sorted(missing)))
        rows=list(reader)
    if len(rows)<2: raise ValueError("OpenModelica CSV has fewer than two samples")
    return rows


def build_genesis_acceleration_callback(mesh: SurfaceMesh, remesh_faces: np.ndarray,
                                        mapping: ParticleMap, pressure_getter: Callable[[],float]):
    """Recompute pressure face area/normals from current Genesis pos each call.

    pos is the current post-remesh particle-position array. The vertex-particle
    index map extracts current remesh vertices. Reading mesh.vertices here
    would be an initial-configuration approximation and is not done.
    """
    def callback(pos, vel, t, i_p):
        p=float(pressure_getter())
        current_particles=np.asarray(pos,dtype=float)
        current_vertices=current_particles[mapping.vertex_particle_indices]
        acc=distribute_pressure_acceleration(
            current_vertices, remesh_faces, p, mapping, current_particles)
        if i_p < 0: return np.zeros(3)
        return acc[int(i_p)]
    return callback


def run_selfcheck(cfg: dict):
    tests={}
    tests["analytic_cylinder_V_mesh"]=analytic_cylinder_volume_test()
    controls=zero_pressure_controls(cfg)
    assert controls["no_gravity"]["pressure_Pa"] == 0
    assert controls["gravity_only"]["pressure_Pa"] == 0
    gravity_vector=controls["gravity_only"]["gravity_m_s2"]
    assert isinstance(gravity_vector,list) and len(gravity_vector)==3
    tests["zero_pressure_controls_defined"]=controls
    mesh=build_u_fold_surface(cfg)
    tail=float(cfg["geometry"]["inner_tail_length_m"])
    n_outer=max(3,int(len(mesh.path_s)*0.45))
    n_lip=max(8,int(len(mesh.path_s)*0.10))
    inner_x=mesh.path_s[n_outer+n_lip:]
    actual_inner_tail=float(np.max(inner_x)-np.min(inner_x))
    assert math.isclose(actual_inner_tail,tail,rel_tol=0.0,abs_tol=1e-9)
    tests["inner_tail_length"]={"configured_m":tail,"actual_m":actual_inner_tail,"pass":True}
    closed_faces, closed_tags = close_volume_with_root_virtual_disk(mesh)
    v_mesh = divergence_volume(mesh.vertices, closed_faces)
    assert v_mesh > 0.0
    assert np.all(closed_tags[-2*len(mesh.theta):] == 3)
    assert len(mesh.vertices)==len(mesh.path_s)*len(mesh.theta)
    assert set(np.unique(mesh.face_tags))=={0,1,2}
    tests["u_fold_V_mesh"]={"volume_m3":v_mesh,
        "root_virtual_closure_faces":int(np.sum(closed_tags==3)),
        "root_virtual_closure_force":False}
    tests["continuous_full_circle_U_fold_mesh"]={
        "vertices":int(len(mesh.vertices)),"triangles":int(len(mesh.faces)),
        "face_tags":{"pressurized_outer_inner":0,"pressurized_inner_fold":1,"tail_inner":2},
        "open_tip_no_cap":True,"not_claimable":cfg["claims"]["not_claimable"],
        "resolution_proxy":cfg["resolution"]["particle_size_mm"],
        "leakage_modeled":False
    }
    # Face load direction smoke test on a single outward-oriented triangle.
    tri=np.array([[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]])
    f=np.array([[0,1,2]])
    _,force,_,normal=pressure_face_forces(tri,f,1000)
    assert np.dot(force[0],normal[0])>0
    tests["pressure_face_force_sign"]="positive p*A*n"
    gas_preview=integrate_gas(cfg,1e-4,2,V_mesh=v_mesh)
    assert len(gas_preview)==3 and all(row[5]>0 for row in gas_preview)
    initial_gauge_pa=float(gas_preview[0][1])
    assert abs(initial_gauge_pa)<1e-6, (
        f"Gas preview initial gauge pressure must be approximately zero; got {initial_gauge_pa} Pa"
    )
    tests["gas_preview_initial_state"]={
        "rows_0_gauge_pressure_Pa":initial_gauge_pa,
        "initial_volume_m3":float(gas_preview[0][5]),
        "mass_initialization":"rho_ambient * V_mesh(0)",
        "pass":True
    }
    tests["gas_preview_contract"]={
        "mode":"constant_volume_preview_only","status":"NOT physical",
        "pressure_curve_claimable":False,
        "V_mesh_input":"static divergence_volume; dynamic mesh volume not connected"
    }
    tests["pressure_callback_contract"]={
        "area_normals":"recomputed from current pos on each callback",
        "initial_configuration_approximation":False,"genesis_runtime":"PENDING_LOCAL"
    }
    return tests


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--config",type=Path,default=CONFIG_PATH)
    ap.add_argument("--selfcheck",action="store_true")
    ap.add_argument("--gas-csv",type=Path,default=None)
    ap.add_argument("--steps",type=int,default=100)
    ap.add_argument("--dt",type=float,default=1e-4)
    ap.add_argument("--report",type=Path,default=DEFAULT_REPORT)
    args=ap.parse_args()
    cfg=load_config(args.config)
    result={"stage":"R71_stage1","status":"STATIC_MODEL_AND_GEOMETRY_CHECKS_ONLY",
            "not_claimable":cfg["claims"]["not_claimable"],
            "resolution_proxy":cfg["resolution"]["particle_size_mm"],
            "leakage_modeled":False,
            "zero_pressure_controls":zero_pressure_controls(cfg)}
    if args.selfcheck: result["selfcheck"]=run_selfcheck(cfg)
    if args.gas_csv:
        result["openmodelica_csv_samples"]=len(load_openmodelica_csv(args.gas_csv))
        result["gas_csv_path"]=str(args.gas_csv)
    else:
        result["gas_csv_status"]="PENDING_LOCAL: R71_gas_boundary.csv is not tracked in this branch"
        preview_mesh=build_u_fold_surface(cfg)
        preview_faces,_=close_volume_with_root_virtual_disk(preview_mesh)
        V_mesh=divergence_volume(preview_mesh.vertices,preview_faces)
        result["gas_preview_mode"]="constant_volume_preview_only"
        result["gas_preview_status"]="NOT physical; pressure curve not claimable (dynamic Genesis V_mesh/CSV not connected)"
        result["gas_preview_rows"]=integrate_gas(cfg,args.dt,args.steps,V_mesh=V_mesh)[:3]
        result["gas_preview_initial_gauge_pressure_Pa"]=float(result["gas_preview_rows"][0][1])
    result["genesis_runtime"]="PENDING_LOCAL: Genesis 1.6 scene/remesh/Custom callback integration not executed here"
    args.report.parent.mkdir(parents=True,exist_ok=True)
    args.report.write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding="utf-8")
    print(json.dumps(result,indent=2,ensure_ascii=False))
    return 0

if __name__=="__main__":
    raise SystemExit(main())
