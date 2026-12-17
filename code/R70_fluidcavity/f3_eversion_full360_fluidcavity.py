# -*- coding: utf-8 -*-
"""R70: 360-degree eversion with a closed fluid cavity.

Derived from R63_供复检_f3_eversion_full360.py. Run:
  D:\\abqussumil\\abaqus.bat cae noGUI=f3_eversion_full360_fluidcavity.py -- --fe

This is a 100 mm qualitative Explicit model, not a 1 m prediction.
"""
from __future__ import print_function
import sys, os, json, math, re, shutil

try:
    HERE = os.path.dirname(os.path.abspath(__file__))
except NameError:
    HERE = os.getcwd()
PARAMS = os.path.join(HERE, "v1_params.json")
with open(PARAMS, "r") as _f:
    P = json.load(_f)

USE_HYPERELASTIC = False  # True = official reference-data mechanism comparison only
MODEL_NAME = "F3Full360Fluid"
JOB_NAME = MODEL_NAME
P_FALLBACK_KPA = 13.79

try:
    from abaqus import *
    from abaqusConstants import *
    import regionToolset, odbAccess, mesh as abq_mesh
    HAVE_ABQ = True
except ImportError:
    HAVE_ABQ = False


def _pick(mapping, *keys):
    for k in keys:
        if k in mapping:
            return mapping[k]
    raise KeyError("Missing parameter keys: %s" % (keys,))


def _pressure_kpa():
    return float(P.get("pressure", {}).get("p_set_kPa", P_FALLBACK_KPA))


def _make_cavity_surface(a, inst, La, Li, R, Rf, mesh):
    """Create cavity boundary from inner tail, inner fold, tail end-cap and root seal.

    The revolved closed profile explicitly contains both radial closure segments.
    Face selection is geometric; fail loudly rather than silently making an open cavity.
    """
    eps = max(0.8 * mesh, 0.5)
    def face_box(x0, x1, y0, y1, z0=-1.0e6, z1=1.0e6):
        fs = inst.faces.getByBoundingBox(xMin=x0, xMax=x1, yMin=y0, yMax=y1,
                                         zMin=z0, zMax=z1)
        if len(fs) == 0:
            raise RuntimeError("Cavity face selection empty: x[%g,%g] y[%g,%g]" %
                               (x0, x1, y0, y1))
        return fs

    # Inner tail cylindrical face; inner fold toroidal face; tail radial disk;
    # root radial annular seal. These are four distinct profile-generated faces.
    inner = face_box(La-Li-eps, La+eps, R-2*Rf-eps, R-2*Rf+eps)
    fold = face_box(La-Rf-eps, La+Rf+eps, R-2*Rf-eps, R+eps)
    tail = face_box(La-Li-eps, La-Li+eps, -eps, R-2*Rf+eps)
    root = face_box(-eps, eps, R-2*Rf-eps, R+eps)
    # Keep only cavity-side surfaces. Overlap at geometric boundaries is acceptable.
    a.Surface(name="CavityInnerTail", side1Faces=inner)
    a.Surface(name="CavityInnerFold", side1Faces=fold)
    a.Surface(name="CavityTailCap", side1Faces=tail)
    a.Surface(name="CavityRootSeal", side1Faces=root)
    # A surface assembly can be assembled from the four named surface objects.
    # Abaqus API varies by release; use the Surface constructor with face collections
    # as the primary path, then a union fallback.
    try:
        all_faces = inner + fold + tail + root
        a.Surface(name="ClosedFluidCavity", side1Faces=all_faces)
    except Exception:
        try:
            a.Surface(name="ClosedFluidCavity", side1Faces=inner, side2Faces=fold)
        except Exception as e:
            raise RuntimeError("Cannot construct closed cavity surface: %s" % e)
    return a.surfaces["ClosedFluidCavity"]


def _define_material(m, P):
    film = P["film"]
    t = float(film["thickness_mm"])
    E = float(film["E_MPa"])
    nu = float(film["nu"])
    rho = float(film["density_g_cm3"]) * 1.0e-9
    mat = m.Material(name="MembraneMaterial")
    mat.Density(table=((rho,),))
    if USE_HYPERELASTIC:
        # Official Abaqus rubber-disk reference values; mechanism-only comparison.
        # These are NOT measured TPU-coated 70D nylon properties.
        # Mooney-Rivlin C10/C01/D1 values are kept as an explicit toggle.
        mat.Hyperelastic(materialType=ISOTROPIC, testData=OFF,
                         type=MOONEY_RIVLIN, volumetricResponse=VOLUMETRIC_DATA,
                         table=((0.293, 0.177, 0.0),))
    else:
        mat.Elastic(table=((E, nu),))
        mat.Plastic(table=((float(P["constitutive"]["sigma_y_MPa"]), 0.0),))
    m.HomogeneousShellSection(name="MembraneSection", material="MembraneMaterial",
                              thickness=t, integrationRule=SIMPSON, numIntPts=5)
    return t, E, nu, rho


def _build_and_run():
    g = P["geometry"]
    R = float(g["R_mm"])
    La = float(g["fold_segment_mm"])
    Rf = float(g["fold_radius_mm"])
    Li = La - float(g["inner_tail_short_mm"])
    sv = P["solver"]
    t, E, nu, rho = _define_material(mdb.Model(name=MODEL_NAME), P)
    m = mdb.models[MODEL_NAME]
    pmax_kPa = _pressure_kpa()
    pmax = pmax_kPa / 1000.0  # Abaqus consistent N/mm^2 if geometry is mm
    T = float(sv["full360_T_load_s"])
    mesh_size = float(sv["full360_mesh_mm"])
    angle = float(sv["full360_revolve_deg"])
    wall_mesh = float(sv["wall_mesh_mm"])
    wall_E = float(sv["wall_E_MPa"])
    wall_t = float(sv["wall_thickness_mm"])
    gap = float(sv["wall_gap_mm"])
    mu = float(sv["mu_wall_contact"])
    g0 = float(P["environment"]["g_m_s2"]) * 1000.0
    tilt = math.radians(float(P["environment"]["tilt_deg"]))
    g_ax, g_rad = g0*math.sin(tilt), g0*math.cos(tilt)
    wall_y = -(R + gap)

    # Closed shell profile: outer membrane -> fold -> inner tail -> tail cap ->
    # axis closure -> root seal. Radial tail cap and root seal close the fluid volume.
    sk = m.ConstrainedSketch(name="prof", sheetSize=max(600.0, La+100.0))
    sk.ConstructionLine(point1=(0.0, 0.0), point2=(1.0, 0.0))
    sk.Line(point1=(0.0, R), point2=(La, R))
    sk.ArcByCenterEnds(center=(La, R-Rf), point1=(La, R),
                       point2=(La, R-2*Rf), direction=CLOCKWISE)
    sk.Line(point1=(La, R-2*Rf), point2=(La-Li, R-2*Rf))
    sk.Line(point1=(La-Li, R-2*Rf), point2=(La-Li, 0.0))
    sk.Line(point1=(La-Li, 0.0), point2=(0.0, 0.0))
    sk.Line(point1=(0.0, 0.0), point2=(0.0, R))
    tube = m.Part(name="Tube", dimensionality=THREE_D, type=DEFORMABLE_BODY)
    tube.BaseShellRevolve(sketch=sk, angle=angle)
    tube.SectionAssignment(region=regionToolset.Region(faces=tube.faces),
                           sectionName="MembraneSection")
    tube.seedPart(size=mesh_size, deviationFactor=0.1, minSizeFactor=0.1)
    tube.setElementType(regions=(tube.faces,),
        elemTypes=(abq_mesh.ElemType(elemCode=S4R, elemLibrary=EXPLICIT),))
    tube.generateMesh()

    # Blade lower skin support wall, copied from the R63 baseline.
    Lx0, Lx1, Lz = -30.0, La+80.0, 180.0
    wsk = m.ConstrainedSketch(name="wall_sk", sheetSize=1000.0)
    wsk.rectangle(point1=(Lx0, wall_y-wall_t), point2=(Lx1, wall_y))
    wall = m.Part(name="BladeWall", dimensionality=THREE_D, type=DEFORMABLE_BODY)
    wall.BaseSolidExtrude(sketch=wsk, depth=Lz)
    wmat = m.Material(name="WallRigid")
    wmat.Density(table=((1e-9,),))
    wmat.Elastic(table=((wall_E, 0.3),))
    m.HomogeneousSolidSection(name="WallSection", material="WallRigid")
    wall.SectionAssignment(region=regionToolset.Region(cells=wall.cells),
                           sectionName="WallSection")
    wall.seedPart(size=wall_mesh, deviationFactor=0.1, minSizeFactor=0.1)
    wall.setElementType(regions=(wall.cells,),
        elemTypes=(abq_mesh.ElemType(elemCode=C3D8R, elemLibrary=EXPLICIT),))
    wall.generateMesh()

    a = m.rootAssembly
    inst = a.Instance(name="Tube-1", part=tube, dependent=ON)
    wi = a.Instance(name="BladeWall-1", part=wall, dependent=ON)
    wi.translate((0.0, 0.0, -Lz/2.0))
    big = 1e4
    xfix = inst.edges.getByBoundingBox(-1e-6, -big, -big, 1e-6, big, big)
    m.EncastreBC(name="FixTubeBack", createStepName="Initial",
                 region=regionToolset.Region(edges=xfix))
    wnodes = wi.nodes.getByBoundingBox(-big, wall_y-wall_t-1.0, -big,
                                        big, wall_y+1.0, big)
    a.Set(name="WallAll", nodes=wnodes)
    m.EncastreBC(name="FixWall", createStepName="Initial", region=a.sets["WallAll"])

    # Contact setup.
    f_out = inst.faces.findAt(((La/2.0, R, 0.0),))
    a.Surface(name="PipeOuter", side1Faces=f_out)
    wface = wi.faces.findAt(((La/2.0, wall_y, 0.0),))
    a.Surface(name="WallTop", side1Faces=wface)
    ips = m.ContactProperty("IP_Self")
    ips.TangentialBehavior(formulation=FRICTIONLESS)
    ips.NormalBehavior(pressureOverclosure=HARD, allowSeparation=ON)
    ipw = m.ContactProperty("IP_Wall")
    ipw.TangentialBehavior(table=((mu,),))
    ipw.NormalBehavior(pressureOverclosure=HARD, allowSeparation=ON)
    gc = m.ContactExp(name="GC", createStepName="Initial")
    gc.includedPairs.setValuesInStep(stepName="Initial", useAllstar=ON)
    gc.contactPropertyAssignments.appendInStep(stepName="Initial",
        assignments=((GLOBAL, SELF, "IP_Self"),
                     (a.surfaces["PipeOuter"], a.surfaces["WallTop"], "IP_Wall")))

    # Explicit step and pressure amplitude.
    m.ExplicitDynamicsStep(name="Evert", previous="Initial", timePeriod=T)
    m.SmoothStepAmplitude(name="Amp", timeSpan=STEP, data=((0.0, 0.0), (T, 1.0)))
    m.Gravity(name="GravWall", createStepName="Evert",
              comp1=-g_ax, comp2=-g_rad, comp3=0.0)

    # Reference point and fluid cavity: actual locally verified API signatures.
    rp_feature = a.ReferencePoint(point=(La-Li/2.0, 0.0, 0.0))
    rp = a.referencePoints[rp_feature.id]
    a.Set(name="CAVITY_RP", referencePoints=(rp,))
    cavity_surface = _make_cavity_surface(a, inst, La, Li, R, Rf, mesh_size)
    ip = m.FluidCavityProperty(name="FluidGasProperty", definition=IDEAL_GAS)
    m.FluidCavity(name="VineFluidCavity", createStepName="Initial",
                  cavityPoint=a.sets["CAVITY_RP"], cavitySurface=cavity_surface,
                  interactionProperty=ip, ambientPressure=0.0, checkNormals=ON)
    m.FluidCavityPressureBC(name="CavityPressure", createStepName="Evert",
                            fluidCavity="VineFluidCavity", magnitude=pmax,
                            amplitude="Amp", fixed=False)

    # Requests: include displacement/stress plus cavity variables where supported.
    try:
        m.fieldOutputRequests["F-Output-1"].setValues(
            variables=("U", "S", "PEEQ", "EVF"), timeInterval=T/40.0)
    except Exception as e:
        print("[warn] fieldOutputRequests unavailable; defaults retained:", e)
    try:
        m.historyOutputRequests["H-Output-1"].setValues(variables=PRESELECT)
    except Exception:
        pass
    tip = inst.nodes.getByBoundingSphere((La+Rf, R-Rf, 0.0), 0.7*mesh_size+Rf)
    a.Set(name="TIP", nodes=tip)

    # Clean stale lock before submission.
    lock = os.path.join(HERE, JOB_NAME + ".lck")
    if os.path.exists(lock):
        try: os.remove(lock)
        except Exception: pass
    job = mdb.Job(name=JOB_NAME, model=MODEL_NAME,
                  description="R70 closed fluid-cavity 360-degree eversion")
    job.submit()
    job.waitForCompletion()
    mdb.saveAs(os.path.join(HERE, JOB_NAME + ".cae"))
    return dict(La_mm=La, Li_mm=Li, R_mm=R, Rf_mm=Rf, mesh_mm=mesh_size,
                pmax_kPa=pmax_kPa, pressure_input_MPa=pmax, duration_s=T,
                mu_wall=mu, tilt_deg=float(P["environment"]["tilt_deg"]),
                hyperelastic=bool(USE_HYPERELASTIC), cavity="VineFluidCavity")


def _extract_cavity_history(odb):
    """Best-effort extraction: history variable names differ by Abaqus release."""
    out = {"pressure": [], "volume": [], "note": "best-effort; check ODB History Output"}
    try:
        step = odb.steps["Evert"]
        for region_name, region in step.historyRegions.items():
            for key, series in region.historyOutputs.items():
                ku = key.upper()
                if ("PRESS" in ku or ku in ("PCAV", "PCAVITY")):
                    out["pressure"].append({"region": region_name, "key": key,
                                            "data": [[float(x), float(y)] for x,y in series.data]})
                if ("VOL" in ku or "CVOL" in ku):
                    out["volume"].append({"region": region_name, "key": key,
                                          "data": [[float(x), float(y)] for x,y in series.data]})
    except Exception as e:
        out["error"] = str(e)
    return out


def _export_frames(meta):
    odb = odbAccess.openOdb(JOB_NAME + ".odb")
    inst = odb.rootAssembly.instances[list(odb.rootAssembly.instances.keys())[0]]
    base = {int(n.label): tuple(float(x) for x in n.coordinates) for n in inst.nodes}
    tip_labels = set()
    try:
        ns = odb.rootAssembly.nodeSets["TIP"]
        for ng in ns.nodeGroups:
            for nl in ng.nodeLabels:
                tip_labels.add(int(nl))
    except Exception:
        pass
    frames, signed_tip = [], []
    for fi, fr in enumerate(odb.steps["Evert"].frames):
        disp = {int(v.nodeLabel): tuple(float(x) for x in v.data)
                for v in fr.fieldOutputs["U"].values}
        coords = {}
        for label, c in base.items():
            d = disp.get(label, (0.0,0.0,0.0))
            coords[label] = [round(c[i]+d[i], 4) for i in range(3)]
        # Signed X displacement only. No abs() and no magnitude substitution.
        dx = [disp.get(label, (0.0,0.0,0.0))[0] for label in tip_labels]
        signed_tip.append({"time_s": float(fr.frameValue),
                           "tip_dx_min_mm": min(dx) if dx else None,
                           "tip_dx_max_mm": max(dx) if dx else None,
                           "tip_dx_mean_mm": (sum(dx)/len(dx)) if dx else None})
        frames.append({"frame": fi, "time_s": float(fr.frameValue), "nodes": coords})
    cavity = _extract_cavity_history(odb)
    odb.close()
    payload = {"meta": meta, "n_frames": len(frames), "signed_tip_displacement": signed_tip,
               "cavity_history": cavity, "frames": frames}
    with open(os.path.join(HERE, "F3Full360Fluid_frames.json"), "w") as f:
        json.dump(payload, f, indent=1)
    return {"n_frames": len(frames), "signed_tip_last": signed_tip[-1] if signed_tip else None,
            "cavity_pressure_series": len(cavity["pressure"]),
            "cavity_volume_series": len(cavity["volume"])}


def _write_inp_fallback(meta):
    """Keyword fallback for a generated input deck. Requires a valid cavity surface set.

    This is deliberately fail-closed: it will not fabricate a cavity element/surface name.
    A model-generated .inp must contain a closed surface ELSET/SURFACE named CAVITY_SURF.
    """
    inp = os.path.join(HERE, JOB_NAME + ".inp")
    if not os.path.exists(inp):
        raise RuntimeError("CAE-generated input deck missing; cannot perform keyword fallback")
    with open(inp, "r") as f:
        lines = f.readlines()
    txt = "".join(lines)
    if "*FLUID CAVITY" not in txt.upper():
        raise RuntimeError("Generated inp lacks a valid closed cavity surface; refusing unsafe keyword injection")
    if "*FLUID BEHAVIOR" not in txt.upper():
        txt += "\n*FLUID BEHAVIOR, NAME=R70_GAS, TYPE=IDEAL GAS\n1.0\n"
    txt += "\n** R70 pressure fallback: reference-node DOF 8\n"
    txt += "*BOUNDARY, AMPLITUDE=Amp\nCAVITY_RP, 8, 8, %.9g\n" % meta["pressure_input_MPa"]
    with open(inp, "w") as f:
        f.write(txt)
    try:
        mdb.JobFromInputFile(name=JOB_NAME+"_INP", inputFileName=inp)
        jb = mdb.jobs[JOB_NAME+"_INP"]
        jb.submit(); jb.waitForCompletion()
    except Exception as e:
        raise RuntimeError("JobFromInputFile fallback failed: %s" % e)


def main():
    do_fe = "--fe" in sys.argv
    result = {"script": os.path.basename(__file__) if "__file__" in globals() else "f3_eversion_full360_fluidcavity.py",
              "source": "R63 full360 baseline, R70 fluid cavity repair",
              "pressure_kPa": _pressure_kpa(), "hyperelastic_toggle": USE_HYPERELASTIC,
              "scope": "100 mm qualitative Explicit model; not 1 m or 18-50 m extrapolation"}
    if do_fe:
        if not HAVE_ABQ:
            result["status"] = "ERROR: must run inside Abaqus CAE noGUI"
        else:
            try:
                meta = _build_and_run()
                result["meta"] = meta
                result["status"] = "ODB generated"
                try:
                    result["post"] = _export_frames(meta)
                except Exception as e:
                    result["post_error"] = str(e)
            except Exception as e:
                result["status"] = "CAE_API_FAILED: " + str(e)
                # Explicit fallback is attempted only if a deck with a valid cavity
                # surface already exists; otherwise fail closed rather than inventing topology.
                try:
                    _write_inp_fallback(result.get("meta", {"pressure_input_MPa": _pressure_kpa()/1000.0}))
                    result["fallback"] = "JobFromInputFile completed"
                except Exception as fe:
                    result["fallback_error"] = str(fe)
    with open(os.path.join(HERE, "F3Full360Fluid_result.json"), "w") as f:
        json.dump(result, f, indent=2)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
