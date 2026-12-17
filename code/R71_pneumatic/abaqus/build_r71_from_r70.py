#!/usr/bin/env python
# R71 v0.3. Reuses R70 CAE geometry; exports INP only and patches it; never submits solver.
from __future__ import print_function
import os,sys,json,argparse,subprocess
HERE=os.path.dirname(os.path.abspath(__file__))
CODE=os.path.abspath(os.path.join(HERE,"..",".."))
R70=os.path.join(CODE,"R70_fluidcavity","f3_eversion_full360_fluidcavity.py")
R70P=os.path.join(CODE,"R70_fluidcavity","v1_params.json")
def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--station",choices=("18m","50m"),required=True)
    ap.add_argument("--mesh",type=float,choices=(2.0,4.0),default=2.0)
    ap.add_argument("--gas-csv",default=os.path.join(HERE,"..","openmodelica","R71_gas_boundary.csv"))
    ap.add_argument("--duration-s",type=float,choices=(0.3,1.0,3.0),default=3.0)
    a,_=ap.parse_known_args([x for x in sys.argv[1:] if x!="--"])
    work=os.path.join(HERE,"work_"+a.station+"_m%.1f"%a.mesh)
    if not os.path.isdir(work): os.makedirs(work)
    if not os.path.isfile(R70) or not os.path.isfile(R70P):
        raise RuntimeError("R70 source script/parameter file missing; expected "+R70+" and "+R70P)
    with open(R70,"r",encoding="utf-8") as f: src=f.read()
    with open(R70P,"r",encoding="utf-8") as f: p=json.load(f)
    if "len(face_sequences) != 4" not in src or src.count('("Cavity')<4:
        raise RuntimeError("R70 cavity face-selection structure changed; re-audit before adapting")
    p["meta"]["version"]="R71-v0.3"
    p["coordinate_map"]="X=axial, Y=blade height, Z=blade width; lower skin Y=-(R+gap), webs at Z=+/-half_width; gravity is -Y."
    p["film"].update({"thickness_mm":.12,"density_g_cm3":1.417,"E_MPa":208.,"nu":.35,
                      "C10_MPa":50.3,"D10_per_MPa":0.0,"model":"Neo-Hookean isotropic effective proxy"})
    p["constitutive"]={"type":"Neo-Hookean hyperelastic only","plastic":False,
                       "sigma_y_MPa":None,"C10_MPa":50.3,"D10_per_MPa":0.0}
    p["geometry"].update({"fold_segment_mm":300.,"inner_tail_short_mm":90.,
                          "scope":"300 mm local verification segment only; no 1 m claim",
                          "segment_classification":"数值假设","inner_tail_classification":"数值假设"})
    p["geometry"].pop("L_target_m",None)
    p["solver"].update({"full360_mesh_mm":a.mesh,"full360_T_load_s":a.duration_s,"wall_mesh_mm":20.})
    p["solver"]["duration_sensitivity_s"]=[0.3,1.0,3.0]
    p["solver"]["time_mapping_note"]="Numerical time mapping only; not physical pump flow. Compare all three durations and pass energy gates."
    p["solver"]["duration_classification"]="数值假设"
    p.setdefault("gas",{}).update({"time_compression_classification":"数值假设：0.3s/69x仅历史基准，不是物理供流曲线","growth_mobility_m_s_Pa":1e-5,"growth_mobility_sensitivity_multipliers":[0.5,1.0,2.0],"growth_mobility_status":"一阶数值闭合系统级估算；非实测本构；非双向强耦合；待台架v(p)回填"})
    p["pressure"]["p_set_kPa"]=13.79
    with open(os.path.join(work,"v1_params.json"),"w",encoding="utf-8") as f: json.dump(p,f,indent=2)
    i=src.index("def _define_material(m, P):"); j=src.index("\ndef _build_and_run():",i)
    mat='''def _define_material(m, P):
    t=0.12
    rho=1.417e-9
    mat=m.Material(name="MembraneMaterial")
    mat.Density(table=((rho,),))
    mat.Hyperelastic(materialType=ISOTROPIC,testData=OFF,type=NEO_HOOKE,
                     volumetricResponse=VOLUMETRIC_DATA,table=((50.3,0.0),))
    m.HomogeneousShellSection(name="MembraneSection",material="MembraneMaterial",
                              thickness=t,integrationRule=SIMPSON,numIntPts=5)
    return t,208.0,0.35,rho
'''
    src=src[:i]+mat+src[j:]
    src=src.replace("wall_y = -(R + gap)","wall_y = -500.0  # R71 legacy plate is moved outside the station-wall slice")
    old_elem="elemTypes=(abq_mesh.ElemType(elemCode=S4R, elemLibrary=EXPLICIT),))"
    if old_elem not in src: raise RuntimeError("R70 S4R element declaration changed; cannot set hourglass control safely")
    src=src.replace(old_elem,"elemTypes=(abq_mesh.ElemType(elemCode=S4R, elemLibrary=EXPLICIT, hourglassControl=ENHANCED),))",1)
    tracking = """    tube.Set(name="R71_ALL_MEMBRANE_ELSET", elements=tube.elements)
    inner_nodes = tube.nodes.getByBoundingBox(xMin=La-Li+2.0*mesh_size, xMax=La-2.0*mesh_size,
                                               yMin=-1.0e4, yMax=1.0e4, zMin=-1.0e4, zMax=1.0e4)
    inner_elems = tube.elements.getByBoundingBox(xMin=La-Li+2.0*mesh_size, xMax=La-2.0*mesh_size,
                                                  yMin=-1.0e4, yMax=1.0e4, zMin=-1.0e4, zMax=1.0e4)
    fold_nodes = tube.nodes.getByBoundingBox(xMin=La-2.0*Rf, xMax=La+2.0*Rf,
                                              yMin=-1.0e4, yMax=1.0e4, zMin=-1.0e4, zMax=1.0e4)
    fold_elems = tube.elements.getByBoundingBox(xMin=La-2.0*Rf, xMax=La+2.0*Rf,
                                                 yMin=-1.0e4, yMax=1.0e4, zMin=-1.0e4, zMax=1.0e4)
    if len(inner_elems) == 0 or len(fold_elems) == 0:
        raise RuntimeError("R71 tracking sets are empty; revise mesh/bounding boxes")
    tube.Set(name="R71_INNER_WALL_TRACK_NSET", nodes=inner_nodes)
    tube.Set(name="R71_INNER_WALL_TRACK_ELSET", elements=inner_elems)
    tube.Set(name="R71_FOLD_OUTER_TRACK_NSET", nodes=fold_nodes)
    tube.Set(name="R71_FOLD_OUTER_TRACK_ELSET", elements=fold_elems)
"""
    if "    tube.generateMesh()" not in src: raise RuntimeError("R70 mesh generation hook missing")
    src=src.replace("    tube.generateMesh()","    tube.generateMesh()\n"+tracking.rstrip(),1)
    src=src.replace("USE_HYPERELASTIC = False","USE_HYPERELASTIC = True")
    src=src.replace("This is a 100 mm qualitative Explicit model, not a 1 m prediction.","R71 uses a 300 mm local segment only; no 1 m/full-length claim.")
    src=src.replace("100 mm qualitative Explicit model; not 1 m or 18-50 m extrapolation","300 mm local verification segment only; no 1 m or 18-50 m extrapolation")
    src=src.replace("job.submit()\n    job.waitForCompletion()","job.writeInput(consistencyChecking=OFF)  # R71 export only; no solver submission")
    src=src.replace('result["status"] = "ODB generated"','result["status"] = "CAE deck exported only; no ODB generated"')
    src=src.replace('''                try:
                    result["post"] = _export_frames(meta)
                except Exception as e:
                    result["post_error"] = str(e)''','''                if os.path.exists(JOB_NAME + ".odb"):
                    try:
                        result["post"] = _export_frames(meta)
                    except Exception as e:
                        result["post_error"] = str(e)
                else:
                    result["post"] = "skipped: R71 deck-export mode does not create an ODB"''')
    r70copy=os.path.join(work,"f3_eversion_full360_fluidcavity.py")
    with open(r70copy,"w",encoding="utf-8") as f: f.write(src)
    old=os.getcwd()
    try:
        os.chdir(work)
        ns={"__name__":"__main__","__file__":r70copy}
        sys.argv.append("--fe")
        exec(compile(src,r70copy,"exec"),ns,ns)
    finally:
        os.chdir(old)
    cae_inp=os.path.join(work,"F3Full360Fluid.inp")
    if not os.path.isfile(cae_inp):
        raise RuntimeError("Expected CAE export F3Full360Fluid.inp; file missing")
    if not os.path.isfile(a.gas_csv):
        raise RuntimeError("Run OpenModelica and export R71_gas_boundary.csv first: "+a.gas_csv)
    patch=os.path.join(HERE,"patch_r70_deck.py")
    subprocess.check_call([sys.executable,patch,"--inp",cae_inp,"--gas-csv",a.gas_csv,"--station",a.station,"--explicit-duration-s",str(a.duration_s)],cwd=work)
    for mu in (0,.2,.3,.4,.8):
        deck=os.path.join(work,"R71_%s_T%.2fs_mu%.2f.inp"%(a.station,a.duration_s,mu))
        if not os.path.isfile(deck) or os.path.getsize(deck)==0:
            raise RuntimeError("Expected patched deck missing/empty: "+deck)
    orientation={"station":a.station,"coordinate_map":"X=axial, Y=blade height, Z=blade width","tube_center_Y_mm":0.0,"tube_bottom_Y_mm":-24.25,"lower_skin_Y_mm":-24.55,"upper_skin_Y_mm":-24.55+({"18m":3250.0,"50m":953.0}[a.station]),"nominal_gap_mm":0.30,"gravity_primary_direction":"-Y","R70_gravity_components":"X=-g*sin(tilt), Y=-g*cos(tilt), Z=0","web_planes_Z_mm":{"18m":[-269.5,269.5],"50m":[-274.6,274.6]},"explicit_duration_s":a.duration_s,"source_history_s":20.7,"time_mapping_factor":20.7/a.duration_s,"time_mapping_is_numerical_not_physical_pump_curve":True}
    with open(os.path.join(work,"R71_initial_assembly_check.json"),"w") as f: json.dump(orientation,f,indent=2)
    print("Five decks generated only; no solver submitted. Assembly convention: tube bottom Y=-24.25 mm, lower skin Y=-24.55 mm, g=-Y; see R71_initial_assembly_check.json.")
if __name__=="__main__": main()
