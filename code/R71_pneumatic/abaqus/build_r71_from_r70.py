#!/usr/bin/env python
# R71 v0.3. Reuses R70 CAE build, exports an INP and patches; never submits solver.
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
 a,_=ap.parse_known_args([x for x in sys.argv[1:] if x!="--"])
 work=os.path.join(HERE,"work_"+a.station+"_m%.1f"%a.mesh)
 if not os.path.isdir(work): os.makedirs(work)
 with open(R70,"r",encoding="utf-8") as f: src=f.read()
 with open(R70P,"r",encoding="utf-8") as f: p=json.load(f)
 p["meta"]["version"]="R71-v0.3"; p["film"].update({"thickness_mm":.12,"density_g_cm3":1.417,"E_MPa":208.,"nu":.35})
 p["geometry"].update({"fold_segment_mm":300.,"inner_tail_short_mm":90.})
 p["solver"].update({"full360_mesh_mm":a.mesh,"full360_T_load_s":20.7,"wall_mesh_mm":20.})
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
 src=src.replace("wall_y = -(R + gap)","wall_y = -500.0  # R71 legacy plate is outside both station sidewalls")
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
    tube.Set(name="R71_INNER_WALL_TRACK_NSET", nodes=inner_nodes)
    tube.Set(name="R71_INNER_WALL_TRACK_ELSET", elements=inner_elems)
    tube.Set(name="R71_FOLD_OUTER_TRACK_NSET", nodes=fold_nodes)
    tube.Set(name="R71_FOLD_OUTER_TRACK_ELSET", elements=fold_elems)
"""
 src=src.replace("    tube.generateMesh()","    tube.generateMesh()\n"+tracking.rstrip())

 src=src.replace("USE_HYPERELASTIC = False","USE_HYPERELASTIC = True")
 src=src.replace("job.submit()\n    job.waitForCompletion()","job.writeInput(consistencyChecking=OFF)  # R71 export only")
 src=src.replace('result["status"] = "ODB generated"','result["status"] = "CAE deck exported only; no ODB generated"')
 r70copy=os.path.join(work,"f3_eversion_full360_fluidcavity.py")
 with open(r70copy,"w",encoding="utf-8") as f: f.write(src)
 old=os.getcwd()
 try:
  os.chdir(work); ns={"__name__":"__main__","__file__":r70copy}; sys.argv.append("--fe"); exec(compile(src,r70copy,"exec"),ns,ns)
 finally: os.chdir(old)
 candidates=[os.path.join(work,x) for x in os.listdir(work) if x.lower().endswith(".inp")]
 if len(candidates)!=1: raise RuntimeError("Expected one CAE-exported INP, found %s"%candidates)
 if not os.path.isfile(a.gas_csv): raise RuntimeError("Run OpenModelica and export R71_gas_boundary.csv first: "+a.gas_csv)
 patch=os.path.join(HERE,"patch_r70_deck.py")
 subprocess.check_call([sys.executable,patch,"--inp",candidates[0],"--gas-csv",a.gas_csv,"--station",a.station],cwd=work)
 print("Decks generated only; inspect before running Abaqus/Explicit.")
if __name__=="__main__": main()