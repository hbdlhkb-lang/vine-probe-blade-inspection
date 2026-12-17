#!/usr/bin/env python3
"""R71 Genesis 1.6 vine-like hollow-tube eversion proxy.

Primary route: FEM.Cloth on a closed hollow annular surface mesh. The pressure
history drives an independently integrated kinematic eversion-front proxy.
This is NOT a fully coupled pressure-loaded shell/FSI model and NOT Abaqus
acceptance. If the installed Genesis API cannot construct/drive the cloth
surface, the run fails closed; the optional annular-MPM fallback is explicitly
labelled degraded and is never a solid emitter stream.
"""
from __future__ import annotations
import argparse, csv, inspect, json, math, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
R71_ROOT = HERE.parent
REPO_ROOT = R71_ROOT.parents[1]
PARAMS_PATH = R71_ROOT / "r71_params_v0_3.json"
DEFAULT_GAS_CSV = R71_ROOT / "openmodelica" / "R71_gas_boundary.csv"
OUT_DIR = REPO_ROOT / "out" / "genesis_preflight"
SOURCE_HISTORY_S = 20.7
AMBIENT_PA = 101325.0
RAIR = 287.05
MAX_STEPS = 3000
MAX_PARTICLES = 200000
N_THETA = 24
N_AXIAL = 36
PROXY_WALL_MM = 1.0  # numerical shell thickness; natural film remains 0.12 mm


def read_params(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def read_gas_history(path):
    required = ("time_s", "p_gauge_Pa", "p_absolute_Pa", "mdot_kg_s", "Tgas_K")
    cols = {k: [] for k in required}
    with Path(path).open("r", newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames or any(k not in reader.fieldnames for k in required):
            raise ValueError("Gas CSV missing required SI columns: " + ", ".join(required))
        for line, row in enumerate(reader, 2):
            v = {k: float(row[k]) for k in required}
            if not all(math.isfinite(x) for x in v.values()):
                raise ValueError(f"Non-finite gas CSV value at row {line}")
            for k in required: cols[k].append(v[k])
    h = {k: np.asarray(v, dtype=np.float64) for k, v in cols.items()}
    if len(h["time_s"]) < 2 or h["time_s"][0] > 1e-9 or h["time_s"][-1] < SOURCE_HISTORY_S - .02:
        raise ValueError("Gas CSV must span 0..20.7 s with at least two samples")
    if np.any(np.diff(h["time_s"]) <= 0): raise ValueError("Gas CSV time_s must be strictly increasing")
    if np.any(h["p_absolute_Pa"] <= 0) or np.any(h["Tgas_K"] <= 0) or np.any(h["mdot_kg_s"] < 0):
        raise ValueError("Nonphysical pressure, temperature, or mass flow in gas CSV")
    err = np.abs(h["p_absolute_Pa"] - h["p_gauge_Pa"] - AMBIENT_PA)
    if np.any(err > np.maximum(5.0, 1e-4*h["p_absolute_Pa"])):
        raise ValueError("Absolute/gauge pressure convention mismatch")
    return h


def interp_history(h, source_t):
    return tuple(float(np.interp(source_t, h["time_s"], h[k])) for k in
                 ("p_gauge_Pa", "p_absolute_Pa", "mdot_kg_s", "Tgas_K"))


def pressure_front_history(h, params, duration_s, steps, mobility_scale):
    """Integrate v_growth=min(mobility*scale*max(p-p_start,0), q/A)."""
    tube = params["tube"]; gas = params["gas"]
    od = float(tube["nominal_diameter_mm"])/1000.0
    area = math.pi*od*od/4.0
    p_start = float(gas["pStartGauge_Pa"])
    mobility = float(gas["growth_mobility_m_s_Pa"])*mobility_scale
    dt = duration_s/steps
    x = 0.0; rows = []; last_v = 0.0
    for i in range(steps):
        t = (i+1)*dt
        source_t = t*SOURCE_HISTORY_S/duration_s
        p, pabs, mdot, temp = interp_history(h, source_t)
        q = mdot*RAIR*temp/pabs
        v_raw = mobility*max(p-p_start, 0.0)
        v_flow = q/area
        v = min(v_raw, v_flow)
        # Trapezoidal integration of the sampled growth velocity.
        x += 0.5*(last_v+v)*dt
        rows.append({"step":i+1,"time_s":t,"source_time_s":source_t,
                     "p_gauge_Pa":p,"p_gauge_kPa":p/1000.0,
                     "v_raw_m_s":v_raw,"v_flow_m_s":v_flow,
                     "v_growth_m_s":v,"x_front_m":x})
        last_v = v
    return rows


def hollow_tube_surface(od_m, id_m, length_m, n_axial=N_AXIAL, n_theta=N_THETA):
    """Closed annular tube surface: outer wall, inner wall, and annular end rims."""
    ro, ri = od_m/2.0, id_m/2.0
    if not (ro > ri > 0): raise ValueError("Need OD > ID > 0 for hollow tube")
    xs = np.linspace(0.0, length_m, n_axial)
    verts=[]; faces=[]
    # vertex blocks: outer [0], inner [1], each indexed axial x theta
    for radius in (ro, ri):
        for x in xs:
            for j in range(n_theta):
                a=2.0*math.pi*j/n_theta
                verts.append((float(x), radius*math.cos(a), radius*math.sin(a)))
    block=n_axial*n_theta
    def idx(layer,i,j): return layer*block+i*n_theta+(j%n_theta)
    # Outer and inner cylindrical skins; reverse inner winding.
    for layer in (0,1):
        for i in range(n_axial-1):
            for j in range(n_theta):
                a,b=idx(layer,i,j),idx(layer,i,j+1)
                c,d=idx(layer,i+1,j+1),idx(layer,i+1,j)
                faces.extend(((a,b,c),(a,c,d)) if layer==0 else ((a,d,c),(a,c,b)))
    # Annular rims close both ends without capping the lumen.
    for i in (0,n_axial-1):
        for j in range(n_theta):
            rim=((idx(0,i,j),idx(1,i,j),idx(1,i,j+1)),(idx(0,i,j),idx(1,i,j+1),idx(0,i,j+1)))
            if i == 0:
                faces.extend(rim)
            else:
                faces.extend(tuple(reversed(face)) for face in rim)
    return np.asarray(verts,dtype=np.float32), np.asarray(faces,dtype=np.int32)


def write_obj(path, vertices, faces):
    with Path(path).open("w",encoding="utf-8") as f:
        for v in vertices: f.write("v %.8g %.8g %.8g\n"%tuple(v))
        for face in faces: f.write("f "+" ".join(str(int(k)+1) for k in face)+"\n")


def kinematic_eversion_map(vertices, x_front, natural_ro, natural_ri, proxy_ro, proxy_ri):
    """Material-side swap beyond the moving fold-front; a kinematic mapping only.

    Before the front, natural inner/outer material radii are retained. Behind
    the front, the material-side identity is swapped (inner->outer, outer->inner)
    while the annular section is mapped to the proxy wall radii. This does not
    solve fold curvature, membrane constitutive response, or contact mechanics.
    """
    out=np.array(vertices,copy=True)
    r=np.hypot(out[:,1],out[:,2])
    is_outer=r > 0.5*(natural_ro+natural_ri)
    beyond=out[:,0] >= x_front
    swap=np.logical_and(is_outer,beyond)
    swap_inner=np.logical_and(~is_outer,beyond)
    out[swap,1:3] *= proxy_ri/np.maximum(r[swap,None],1e-12)
    out[swap_inner,1:3] *= proxy_ro/np.maximum(r[swap_inner,None],1e-12)
    return out


def to_numpy(value):
    """Genesis GPU tensor conversion: never np.asarray(cuda_tensor)."""
    if hasattr(value,"detach"):
        value=value.detach()
    if hasattr(value,"cpu"):
        value=value.cpu()
    if hasattr(value,"numpy"):
        value=value.numpy()
    return np.asarray(value)


def add_local_blade_walls(gs, scene, station, lower_y, mu):
    half_z=max(abs(float(z)) for z in station["web_z_mm"])/1000.0
    rigid=gs.materials.Rigid(rho=7850.0, friction=mu, coup_friction=mu, coup_type="ipc_only")
    scene.add_entity(morph=gs.morphs.Box(pos=(0.15,lower_y-0.001,0.0),
        size=(0.40,0.002,2.0*half_z),fixed=True), material=rigid)
    for zw in station["web_z_mm"]:
        scene.add_entity(morph=gs.morphs.Box(pos=(0.15,0.0,float(zw)/1000.0),
            size=(0.40,0.20,0.002),fixed=True),material=rigid)


def cloth_route(gs, args, params, station, report):
    """Construct the hollow FEM.Cloth shell and verify Genesis build/step API only.

    The moving eversion front is generated as a separate kinematic OBJ post-process.
    It is not imposed as a moving boundary condition on the Genesis cloth solver.
    """
    fem=getattr(getattr(gs.materials,"FEM",None),"Cloth",None)
    if fem is None:
        raise RuntimeError("FEM.Cloth unavailable in installed Genesis; FEM primary route unavailable")
    cloth_kwargs={"E":float(params["film"]["C10_MPa"])*4.0*(1.0+float(params["film"]["nu_contrast"]))*1e6,
        "nu":float(params["film"]["nu_contrast"]),
        "rho":float(params["film"]["density_kg_m3"]),
        "thickness":PROXY_WALL_MM/1000.0,
        "bending_stiffness":1e-5,"friction_mu":args.mu}
    try:
        material=fem(**cloth_kwargs)
    except Exception as exc:
        raise RuntimeError(f"FEM.Cloth constructor rejected documented R71 arguments: {exc}") from exc
    tube=params["tube"]
    od=float(tube["nominal_diameter_mm"])/1000.0
    proxy_id=max(0.001,od-2.0*PROXY_WALL_MM/1000.0)
    length=max(0.25,min(0.60,float(report["kinematic_front_final_mm"])/1000.0+0.05))
    vertices,faces=hollow_tube_surface(od,proxy_id,length)
    mesh_path=OUT_DIR/"r71_vine_hollow_shell.obj"
    write_obj(mesh_path,vertices,faces)
    try:
        morph=gs.morphs.Mesh(file=str(mesh_path))
    except Exception as exc:
        raise RuntimeError(f"Genesis Mesh morph rejected hollow OBJ: {exc}") from exc
    entity=report["_scene"].add_entity(morph=morph,material=material)
    report["fem_runtime_api"]={
        "cloth_material":str(type(material)),
        "mesh_morph":"Mesh(file=OBJ)",
        "entity_type":str(type(entity)),
        "set_verts_pos_available":callable(getattr(entity,"set_verts_pos",None)),
        "pressure_load":"not applied as distributed lumen traction; pressure history only drives a separate kinematic front calculation",
        "kinematics":"eversion proxy is exported as a separate mapped OBJ; it is not imposed on the Genesis FEM/IPC solver",
        "status":"cloth_entity_constructed_pending_scene_build_and_single_step"
    }
    return entity,vertices,faces,mesh_path

def make_report(params,args,history,front_rows):
    tube=params["tube"]; film=params["film"]; station=params["stations"][args.station]
    factor=SOURCE_HISTORY_S/args.duration_s
    final_x=front_rows[-1]["x_front_m"] if front_rows else 0.0
    return {
      "title":"R71 Genesis vine-like hollow-tube preflight",
      "status":"NOT_RUN_YET","physical_verdict":"NOT_ASSESSED",
      "model_class":"vine-like hollow/annular eversion kinematic proxy",
      "primary_model_route":"FEM.Cloth hollow closed triangular surface mesh with IPC coupler",
      "fallback_route":{"name":"annular MPM particle layers","priority":"degraded fallback only",
        "status":"not_selected","degradation_notice":"If FEM.Cloth cannot build or accept kinematic updates, do not substitute a solid emitter stream. A future annular MPM fallback must explicitly initialize inner/outer annular particle layers."},
      "kinematic_front_final_mm":final_x*1000.0,
      "front_definition":"x_front(t) = time integral of v_growth(t) sampled from R71_gas_boundary.csv; not hard-coded linear motion",
      "gas_history_method":"numpy.interp linear interpolation of validated OpenModelica CSV samples",
      "p_start_source":"r71_params_v0_3.json/gas.pStartGauge_Pa",
      "time_compression":{"source_history_s":SOURCE_HISTORY_S,"requested_duration_s":args.duration_s,
        "compression_factor":factor,"mapping":"t_source=t_genesis*20.7/duration_s"},
      "tube_geometry":{"OD_natural_mm":tube["nominal_diameter_mm"],"ID_natural_mm":tube["natural_diameter_mm"],
        "natural_wall_thickness_mm":tube["film_thickness_mm"],"OD_ID_implied_radial_wall_mm":(float(tube["nominal_diameter_mm"])-float(tube["natural_diameter_mm"]))/2.0,"proxy_wall_thickness_mm":PROXY_WALL_MM,
        "proxy_ID_mm":float(tube["nominal_diameter_mm"])-2*PROXY_WALL_MM,
        "proxy_wall_thickness_reason":"FEM mesh numerical thickness; not the natural 0.12 mm film"},
      "geometry_consistency_warning":{"OD_radius_mm":float(tube["nominal_diameter_mm"])/2.0,"R_parameter_mm":float(tube["R_mm"]),"lower_skin_Y_mm":-(float(tube["R_mm"])+0.30),"centered_OD_lower_extent_Y_mm":-float(tube["nominal_diameter_mm"])/2.0,"OD_ID_implied_radial_wall_mm":(float(tube["nominal_diameter_mm"])-float(tube["natural_diameter_mm"]))/2.0,"film_thickness_parameter_mm":float(tube["film_thickness_mm"]),"warning":"R71 parameter set is internally inconsistent: OD/2 differs from R_mm, and OD-ID radial thickness differs from film_thickness_mm. Do not silently reconcile; confirm tube datum and wall definition before physical interpretation."},
      "parameter_mapping_table":[
        {"R71_source":"tube.nominal_diameter_mm","value":tube["nominal_diameter_mm"],"Genesis_use":"outer shell radius"},
        {"R71_source":"tube.natural_diameter_mm","value":tube["natural_diameter_mm"],"Genesis_use":"natural lumen ID"},
        {"R71_source":"tube.film_thickness_mm","value":tube["film_thickness_mm"],"Genesis_use":"natural wall thickness; separately distinguished from proxy mesh thickness"},
        {"R71_source":"gas.pStartGauge_Pa","value":params["gas"]["pStartGauge_Pa"],"Genesis_use":"v_raw onset pressure"},
        {"R71_source":"gas.growth_mobility_m_s_Pa","value":params["gas"]["growth_mobility_m_s_Pa"],"Genesis_use":"provisional v_raw mobility"},
        {"R71_source":"OpenModelica mdot_kg_s","value":"CSV time history","Genesis_use":"q=mdot*R*T/p; v_flow=q/A"},
        {"R71_source":"film.C10_MPa, nu_contrast","value":[film["C10_MPa"],film["nu_contrast"]],"Genesis_use":"small-strain E mapping for FEM.Cloth only; not constitutive equivalence"},
        {"R71_source":"friction.mu","value":args.mu,"Genesis_use":"FEM.Cloth friction_mu and rigid wall friction where supported"},
        {"R71_source":"station.web_z_mm","value":station["web_z_mm"],"Genesis_use":"local rigid web planes"}
      ],
      "coordinate_map":{"X":"axial","Y":"blade height","Z":"blade width","lower_skin_Y_mm":-(float(tube["R_mm"])+0.30),
        "web_Z_mm":station["web_z_mm"],"gravity_m_s2":[0.0,-9.81,0.0]},
      "pressure_front_law":{"v_raw":"mobility*mobility_scale*max(p_gauge-p_start,0)",
        "v_flow":"q/A; q=mdot*R_air*Tgas/p_absolute","v_growth":"min(v_raw,v_flow)",
        "integration":"trapezoidal time integration over compressed source-history samples","np_clip_used":False},
      "allowed_use":["Check hollow shell mesh construction and FEM.Cloth API compatibility.",
        "Inspect pressure-history-driven kinematic front trend and coordinate/contact setup.",
        "Screen gross wall proximity and numerical runtime only if FEM entity updates are supported."],
      "prohibited_claims":["Do not claim full 3D physical vine eversion or validated fold mechanics.",
        "Do not claim measured v(p), true growth speed, or measured pressure onset.",
        "Do not infer membrane stress, wrinkle size, fold radius, or thin-wall constitutive validation.",
        "Do not claim a fully coupled internal gas pressure/FSI solution unless separately implemented and verified.",
        "Do not claim Abaqus contact, energy, cavity, pressure, or solver acceptance.",
        "Do not extrapolate to 1 m prototype, full blade, or field operation."],
      "genesis_non_equivalent_to_abaqus":["FEM.Cloth is a shell/cloth approximation; not the R71 Abaqus continuum/shell model.",
        "Current front law is a one-way pressure-history-to-kinematic-front closure, not two-way fluid-structure coupling.",
        "No verified internal pressure traction is applied to the lumen in this adapter.",
        "Kinematic inner/outer material-side swap is not a resolved 180-degree fold with finite curvature.",
        "set_verts_pos" prescribes vertex motion each step; the FEM solver is not predicting the eversion trajectory or internal pressure response.",
        "Proxy wall thickness is numerically thickened relative to natural 0.12 mm film.",
        "Rigid blade walls and Genesis contact/friction are not Abaqus General Contact/SNEG equivalence.",
        "Time compression does not accelerate a real pump or reproduce physical transient."],
      "abaqus_corrections":[
        {"risk":"Coordinate and wall convention","recommendation":"Keep X=axial, Y=height, Z=width; lower skin Y=-(R+0.30 mm); web planes Z=+/-269.5 mm at 18m and station-specific values at 50m."},
        {"risk":"Cavity topology","recommendation":"Independently audit Abaqus Fluid Cavity closure, SNEG, RP and exactly one inflator."},
        {"risk":"Contact/clearance","recommendation":"Audit initial overclosure and 0.30 mm lower-skin clearance in Abaqus; this proxy does not resolve it."},
        {"risk":"Energy/solver acceptance","recommendation":"Retain Abaqus CVOL, CMASS, PCAV, CTEMP, MINFL, ALLKE/ALLIE and ALLAE/ALLIE hard gates."}],
      "parameters":{"station":args.station,"mu":args.mu,"steps":args.steps,"duration_s":args.duration_s,
        "mobility_scale":args.mobility_scale,"source_history_s":SOURCE_HISTORY_S,"time_compression_factor":factor,
        "max_particles":MAX_PARTICLES,"max_steps":MAX_STEPS,"output_dir":str(OUT_DIR)},
      "gas_history_check":{"samples":len(history["time_s"]),"start_s":float(history["time_s"][0]),
        "end_s":float(history["time_s"][-1]),"strictly_monotonic":True}
    }


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--station",choices=("18m","50m"),default="18m")
    ap.add_argument("--mu",type=float,default=.20)
    ap.add_argument("--duration-s",type=float,default=3.0)
    ap.add_argument("--steps",type=int,default=3000)
    ap.add_argument("--mobility-scale",type=float,choices=(.5,1.0,2.0),default=1.0)
    ap.add_argument("--gas-csv",type=Path,default=DEFAULT_GAS_CSV)
    ap.add_argument("--route",choices=("fem","annular-mpm"),default="fem")
    ap.add_argument("--viewer",action="store_true")
    args=ap.parse_args()
    if not 0<=args.mu<=.8: ap.error("--mu must be in [0,0.8]")
    if not 0<args.duration_s<=SOURCE_HISTORY_S: ap.error("--duration-s must be in (0,20.7]")
    if not 1<=args.steps<=MAX_STEPS: ap.error("--steps must be 1..3000")
    OUT_DIR.mkdir(parents=True,exist_ok=True)
    params=read_params(PARAMS_PATH); history=read_gas_history(args.gas_csv)
    front_rows=pressure_front_history(history,params,args.duration_s,args.steps,args.mobility_scale)
    report=make_report(params,args,history,front_rows)
    od_radius_mm=float(params["tube"]["nominal_diameter_mm"])/2.0
    lower_skin_mm=-(float(params["tube"]["R_mm"])+0.30)
    tube_bottom_mm=-od_radius_mm
    clearance_mm=tube_bottom_mm-lower_skin_mm
    report["geometry_gate"]={
        "pass":clearance_mm>=-1e-6,
        "tube_bottom_mm":tube_bottom_mm,
        "lower_skin_mm":lower_skin_mm,
        "clearance_mm":clearance_mm,
        "required_clearance_mm":0.0,
        "meaning":"negative clearance means initial tube/wall geometric overlap; Genesis run is blocked until OD/R/lower-skin datum is reconciled"
    }
    report_path=OUT_DIR/"r71_preflight_report.json"
    csv_path=OUT_DIR/"r71_preflight_progress.csv"
    obj_path=OUT_DIR/"r71_vine_hollow_shell.obj"
    report_path.write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding="utf-8")
    # CSV front is available even if Genesis FEM API compatibility fails.
    station=params["stations"][args.station]
    od_m=float(params["tube"]["nominal_diameter_mm"])/1000.0
    proxy_id_m=max(0.001,od_m-2.0*PROXY_WALL_MM/1000.0)
    tube_length=max(0.25,min(0.60,front_rows[-1]["x_front_m"]+0.05))
    base_verts,base_faces=hollow_tube_surface(od_m,proxy_id_m,tube_length)
    ro=od_m/2.0; ri=float(params["tube"]["natural_diameter_mm"])/2000.0
    proxy_ri=ro-PROXY_WALL_MM/1000.0
    y_lower=-(float(params["tube"]["R_mm"])+0.30)/1000.0
    half_z=max(abs(float(z)) for z in station["web_z_mm"])/1000.0
    rows=[]; prev=-math.inf
    for r in front_rows:
        x=r["x_front_m"]*1000.0
        monotonic=(x>=prev-1e-10)
        mapped=kinematic_eversion_map(base_verts,r["x_front_m"],ro,ri,ro,proxy_ri)
        min_y=float(np.min(mapped[:,1])); max_y=float(np.max(mapped[:,1]))
        near_lower=np.abs(mapped[:,1]-y_lower)<=2.0*PROXY_WALL_MM/1000.0
        near_web=np.minimum(np.abs(mapped[:,2]-half_z),np.abs(mapped[:,2]+half_z))<=2.0*PROXY_WALL_MM/1000.0
        contact=float(np.count_nonzero(near_lower|near_web)/len(mapped))
        rows.append({"step":r["step"],"time_s":r["time_s"],"p_gauge_kPa":r["p_gauge_kPa"],
          "x_front_mm":x,"front_monotonic":int(monotonic),"eversion_proxy_front_mm":x,
          "tip_x_mm":x,"min_y_mm":min_y*1000.0,"max_y_mm":max_y*1000.0,"contact_proxy":contact})
        prev=x
    fields=("step","time_s","p_gauge_kPa","x_front_mm","front_monotonic",
      "eversion_proxy_front_mm","tip_x_mm","min_y_mm","max_y_mm","contact_proxy")
    with csv_path.open("w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=fields); w.writeheader(); w.writerows(rows)
    report["output_files"]={"progress_csv":str(csv_path),"report_json":str(report_path),"surface_obj":str(obj_path)}
    report["status"]="KINEMATIC_FRONT_READY_GENESIS_NOT_RUN"
    # Always export the base shell for inspection, even when the geometry gate blocks Genesis.
    write_obj(obj_path,base_verts,base_faces)
    report["output_files"]["eversion_proxy_obj"]=str(OUT_DIR/"r71_vine_everted_kinematic_proxy.obj")
    try:
        if args.route=="annular-mpm":
            raise RuntimeError("Annular MPM fallback is reserved but not implemented; refusing to substitute a solid emitter stream.")
        if not report["geometry_gate"]["pass"]:
            raise RuntimeError("Geometry gate blocked Genesis run: nominal OD=50 mm overlaps the configured lower skin by %.3f mm. Resolve OD/R/lower-skin datum first." % report["geometry_gate"]["clearance_mm"])
        if front_rows[-1]["x_front_m"] > 0.55:
            raise RuntimeError("Integrated eversion front exceeds the 0.60 m local shell domain; increase the domain deliberately before running.")
        import genesis as gs
        gs.init(backend=gs.gpu,precision="32",logging_level="warning")
        lower_y=-(float(params["tube"]["R_mm"])+.30)/1000.0
        scene=gs.Scene(sim_options=gs.options.SimOptions(dt=args.duration_s/args.steps,
          substeps=1,gravity=(0.0,-9.81,0.0)),
          fem_options=gs.options.FEMOptions(),coupler_options=gs.options.IPCCouplerOptions(),show_viewer=args.viewer)
        add_local_blade_walls(gs,scene,station,lower_y,args.mu)
        report["_scene"]=scene
        entity,verts,faces,mesh_path=cloth_route(gs,args,params,station,report)
        scene.build(n_envs=0)
        started=time.perf_counter()
        scene.step()  # one API smoke-test step; not a time-resolved eversion simulation
        elapsed=time.perf_counter()-started
        x_final=front_rows[-1]["x_front_m"]
        mapped=kinematic_eversion_map(verts,x_final,float(params["tube"]["nominal_diameter_mm"])/2000.0,
            float(params["tube"]["natural_diameter_mm"])/2000.0,
            float(params["tube"]["nominal_diameter_mm"])/2000.0,
            float(params["tube"]["nominal_diameter_mm"])/2000.0-PROXY_WALL_MM/1000.0)
        mapped_path=OUT_DIR/"r71_vine_everted_kinematic_proxy.obj"
        write_obj(mapped_path,mapped,faces)
        report.pop("_scene",None)
        report["fem_runtime_api"]["terminal_kinematic_mesh"]=str(mapped_path)
        report["fem_runtime_api"]["genesis_steps_completed"]=1
        report["fem_runtime_api"]["wall_seconds"]=elapsed
        report["fem_runtime_api"]["runtime_scope"]="FEM.Cloth construction + scene build + one Genesis step; pressure-driven eversion OBJ is a separate Python post-process"
        report["status"]="FEM_CLOTH_API_SMOKE_TEST_PASSED_KINEMATIC_PROXY_EXPORTED"
        report["physical_verdict"]="NOT_ASSESSED"
    except Exception as exc:
        report.pop("_scene",None)
        report["status"]="GEOMETRY_GATE_BLOCKED" if not report["geometry_gate"]["pass"] else "FEM_ROUTE_UNAVAILABLE_OR_INCOMPLETE"
        report["fatal_error"]=f"{type(exc).__name__}: {exc}"
        report["physical_verdict"]="NOT_ASSESSED"
        if args.route=="annular-mpm":
            report["fallback_route"]["status"]="explicit_fallback_requested_but_not_implemented"
            report["fallback_route"]["degradation_notice"]="Annular MPM initialization is not implemented in this revision; no solid emitter fallback is permitted."
        elif report["status"]!="GEOMETRY_GATE_BLOCKED":
            report["fallback_route"]["status"]="not_run"
    report_path.write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding="utf-8")
    print(json.dumps({k:report.get(k) for k in ("status","physical_verdict","model_class","primary_model_route","geometry_gate","fallback_route","fatal_error","time_compression","output_files")},indent=2,ensure_ascii=False))
    return 0 if report["status"]=="FEM_CLOTH_API_SMOKE_TEST_PASSED_KINEMATIC_PROXY_EXPORTED" else 2


if __name__=="__main__":
    raise SystemExit(main())
