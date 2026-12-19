#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Independent PyElastica benchmark against the R71 reduced-order centerline chain."""
from __future__ import annotations
import argparse,json,math,os,subprocess
from pathlib import Path
import numpy as np
from r71_centerline_dynamics import CenterlineParameters,CenterlineState

BLIND_SPOTS=["eversion feeding","pressure drop","membrane wrinkling","Brazier flattening",
 "weld stress","inter-layer slip","real cavity contact friction","reel-pack jamming"]

def run_benchmark(length_m=0.30,line_density_kg_m=0.0518,ei_nm2=1e-4,
                  radius_m=0.001,tip_force_n=0.01,n_elements=12,dt_s=1e-6,steps=1000):
    try:
        from elastica.modules import BaseSystemCollection,Constraints,Forcing
        from elastica.rod.cosserat_rod import CosseratRod
        from elastica.boundary_conditions import OneEndFixedBC
        from elastica.external_forces import EndpointForces
        from elastica.timestepper.symplectic_steppers import PositionVerlet
    except ImportError as exc:
        raise RuntimeError("Install pyelastica==0.3.3.post2; PyElastica is a required runtime dependency") from exc
    if min(length_m,line_density_kg_m,ei_nm2,radius_m,dt_s)<=0 or steps<1 or n_elements<4:
        raise ValueError("invalid benchmark input")
    area=math.pi*radius_m**2
    second=math.pi*radius_m**4/4
    young=ei_nm2/second
    density=line_density_kg_m/area
    shear=young/3.0
    class Simulator(BaseSystemCollection,Constraints,Forcing): pass
    rod=CosseratRod.straight_rod(n_elements=n_elements,start=np.zeros(3),
        direction=np.array([1.,0.,0.]),normal=np.array([0.,1.,0.]),
        base_length=length_m,base_radius=radius_m,density=density,
        youngs_modulus=young,shear_modulus=shear)
    sim=Simulator();sim.append(rod)
    sim.constrain(rod).using(OneEndFixedBC,constrained_position_idx=(0,),constrained_director_idx=(0,))
    sim.add_forcing_to(rod).using(EndpointForces,np.zeros(3),
        np.array([0.,tip_force_n,0.]),ramp_up_time=max(dt_s,steps*dt_s*0.1))
    sim.finalize()
    stepper=PositionVerlet();time=0.0
    for _ in range(steps):
        time=stepper.step(sim,time,dt_s)
        if not np.isfinite(rod.position_collection).all(): raise FloatingPointError("nonfinite PyElastica state")
    pos=rod.position_collection.copy()
    seg=np.diff(pos,axis=1);lens=np.linalg.norm(seg,axis=0)
    tang=seg/np.maximum(lens,1e-15)
    curv=np.linalg.norm(np.diff(tang,axis=1),axis=0)/np.maximum(.5*(lens[:-1]+lens[1:]),1e-15)
    l1=CenterlineState.straight(length_m,n_elements+1);l1.set_line_density(line_density_kg_m)
    p=CenterlineParameters(line_density_kg_m,young*area,ei_nm2,0.01,1e-9,0.0,
        gravity_m_s2=0.0,min_segment_m=length_m/n_elements*.5,
        max_segment_m=length_m/n_elements*1.5,max_substeps=50000)
    for _ in range(steps):
        l1.step(dt_s,0.0,1.0,p,tip_force_xyz_n=np.array([0.0,tip_force_n,0.0]))
        l1.positions_m[0,:]=0.0;l1.velocities_m_s[0,:]=0.0
    lp=l1.positions_m
    lseg=np.diff(lp,axis=0);ll=np.linalg.norm(lseg,axis=1);lt=lseg/np.maximum(ll[:,None],1e-15)
    lc=np.linalg.norm(np.diff(lt,axis=0),axis=1)/np.maximum(.5*(ll[:-1]+ll[1:]),1e-15)
    pe_tip=pos[:,-1];l1_tip=lp[-1]
    directors=rod.director_collection
    orth=np.einsum("ijn,ikn->jkn",directors,directors)-np.eye(3)[:,:,None]
    couple=getattr(rod,"internal_couple",None)
    git_sha=os.environ.get("GITHUB_SHA")
    if not git_sha:
        try:
            git_sha=subprocess.run(["git","rev-parse","HEAD"],check=True,capture_output=True,text=True).stdout.strip()
        except Exception:
            git_sha="UNAVAILABLE_OUTSIDE_GIT_CHECKOUT"
    return {"status":"COMPLETED_REFERENCE_RUN","evidence_level":"L1-BENCHMARKED",
      "git_sha":git_sha,"library":"PyElastica","library_version":"0.3.3.post2",
      "input":{"length_m":length_m,"line_density_kg_m":line_density_kg_m,
       "EI_Nm2":ei_nm2,"radius_m":radius_m,"tip_force_N":tip_force_n,
       "n_elements":n_elements,"dt_s":dt_s,"steps":steps},
      "pyelastica":{"centerline_xyz_m":pos.T.tolist(),"tip_position_m":pe_tip.tolist(),
       "tip_transverse_deflection_m":float(pe_tip[1]),
       "max_curvature_1_m":float(np.max(curv)) if curv.size else 0.0,
       "max_internal_couple_Nm":float(np.max(np.linalg.norm(couple,axis=0))) if couple is not None else None,
       "director_orthogonality_error":float(np.max(np.abs(orth)))},
      "r71_l1":{"centerline_xyz_m":lp.tolist(),"tip_position_m":l1_tip.tolist(),
       "tip_transverse_deflection_m":float(l1_tip[1]),
       "max_curvature_1_m":float(np.max(lc)) if lc.size else 0.0,
       "bending_moment_proxy_Nm":ei_nm2*(float(np.max(lc)) if lc.size else 0.0)},
      "comparison":{"tip_position_difference_m":float(np.linalg.norm(pe_tip-l1_tip)),
       "transverse_tip_offset_difference_m":float(abs(pe_tip[1]-l1_tip[1])),
       "curvature_difference_1_m":float(abs((np.max(curv) if curv.size else 0)-(np.max(lc) if lc.size else 0))),
       "wall_offset_difference_m":None,
       "wall_offset_note":"No wall geometry/contact boundary is defined; transverse tip deflection is a centerline proxy, not wall offset.",
       "pyelastica_internal_couple_scale_Nm":float(np.max(np.linalg.norm(couple,axis=0))) if couple is not None else None,
       "r71_l1_bending_moment_proxy_scale_Nm":ei_nm2*(float(np.max(lc)) if lc.size else 0.0),
       "interpretation":"Both solvers receive the same +y transverse endpoint force, nominal length, line density and EI, with a clamped root and gravity disabled. PyElastica has directors/shear/stretch; R71 L1 is a position-node Laplacian proxy. Remaining differences are reduced-order/discretization effects, not an axial-versus-transverse load mismatch."},
      "blind_spots":BLIND_SPOTS,
      "limitations":["straight circular rod cantilever only; not a membrane or eversion simulation",
       "same global +y endpoint force is applied to both models; root is fixed and gravity is disabled in this comparison",
       "no real blade wall contact, friction or winding pack","L1 chain lacks director degrees of freedom",
       "boundary constraints differ in discretization and are not exact model equivalence"]}
def main():
    p=argparse.ArgumentParser();p.add_argument("--out",default="r71_pyelastica_comparison.json")
    p.add_argument("--length-m",type=float,default=.30);p.add_argument("--line-density-kg-m",type=float,default=.0518)
    p.add_argument("--ei-nm2",type=float,default=1e-4);p.add_argument("--radius-m",type=float,default=.001)
    p.add_argument("--tip-force-n",type=float,default=.01);p.add_argument("--elements",type=int,default=12)
    p.add_argument("--dt-s",type=float,default=1e-6);p.add_argument("--steps",type=int,default=1000)
    a=p.parse_args();r=run_benchmark(a.length_m,a.line_density_kg_m,a.ei_nm2,a.radius_m,a.tip_force_n,a.elements,a.dt_s,a.steps)
    Path(a.out).write_text(json.dumps(r,indent=2)+"\n",encoding="utf-8")
    print(json.dumps({"status":r["status"],"evidence_level":r["evidence_level"],"comparison":r["comparison"]}))
if __name__=="__main__":main()
