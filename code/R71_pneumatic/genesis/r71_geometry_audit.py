#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Audit swept-tube geometry; centerline proxy and optional selected-frame mesh spot checks."""
from __future__ import annotations
import argparse,csv,json,os
import numpy as np
import r71_genesis_vine_system as V

def segdist(p1,q1,p2,q2):
    d1=q1-p1; d2=q2-p2; r=p1-p2
    aa=float(np.dot(d1,d1)); ee=float(np.dot(d2,d2)); ff=float(np.dot(d2,r)); eps=1e-14
    if aa<=eps and ee<=eps:return float(np.linalg.norm(p1-p2))
    if aa<=eps:ss=0.0; tt=float(np.clip(ff/ee,0.0,1.0))
    else:
        cc=float(np.dot(d1,r))
        if ee<=eps:tt=0.0; ss=float(np.clip(-cc/aa,0.0,1.0))
        else:
            bb=float(np.dot(d1,d2)); den=aa*ee-bb*bb
            ss=0.0 if abs(den)<=eps else float(np.clip((bb*ff-cc*ee)/den,0.0,1.0))
            tt=(bb*ss+ff)/ee
            if tt<0:tt=0.0; ss=float(np.clip(-cc/aa,0.0,1.0))
            elif tt>1:tt=1.0; ss=float(np.clip((bb-cc)/aa,0.0,1.0))
    return float(np.linalg.norm(r+ss*d1-tt*d2))

def radii(x):
    out=[]
    for i in range(1,len(x)-1):
        a=x[i]-x[i-1];b=x[i+1]-x[i];c=x[i+1]-x[i-1]; cr=np.linalg.norm(np.cross(a,b))
        if cr>1e-12:out.append(float(np.linalg.norm(a)*np.linalg.norm(b)*np.linalg.norm(c)/(2*cr)))
    return out

def audit(x,k):
    v,f=V.build_vine_mesh(x,float(np.sum(np.linalg.norm(np.diff(x,axis=0),axis=1))))
    pairs=[]; seg=list(zip(x[:-1],x[1:]))
    for i in range(len(seg)):
        for j in range(i+2,len(seg)):
            d=segdist(*seg[i],*seg[j])
            if d<2*V.R_OUT:pairs.append({"segment_i":i,"segment_j":j,"distance_m":d})
    rr=radii(x); lower=float(np.min(x[:,1]-(V.LOWER_Y+V.R_OUT))); web=float(np.min(V.WEB_Z-np.abs(x[:,2])-V.R_OUT))
    return {"frame":k,"vertex_count":len(v),"expected_vertex_count":V.N_PATH*V.NR,"face_count":len(f),
      "finite_mesh":bool(np.isfinite(v).all() and f.min()>=0 and f.max()<len(v)),
      "envelope_extent_xyz_m":np.ptp(v,axis=0).tolist(),"maximum_envelope_extent_m":float(np.max(np.ptp(v,axis=0))),
      "centerline_proximity_proxy_pair_count":len(pairs),"centerline_proximity_proxy_pairs":pairs,
      "centerline_nonlocal_proximity_pair_count":len(pairs),"proximity_pairs":pairs,
      "exact_triangle_self_intersection_count":None,"exact_triangle_self_intersection_status":"NOT_COMPUTED",
      "lip_mesh_self_intersection":"NOT_CHECKED_BY_CENTERLINE_PROXY",
      "min_lower_wall_gap_m":lower,"min_web_gap_m":web,"minimum_wall_gap_m":min(lower,web),
      "minimum_curvature_radius_m":min(rr) if rr else None,"maximum_curvature_radius_m":max(rr) if rr else None}

def select_frames(nodes, rows, count):
    n=len(rows)
    if n==0 or count<=0:return []
    # Pick extrema plus evenly spaced candidates, deduplicated and capped.
    curvature=[rows[i]["minimum_curvature_radius_m"] for i in range(n)]
    valid=[i for i,x in enumerate(curvature) if x is not None and np.isfinite(x)]
    high_curv=min(valid,key=lambda i:curvature[i]) if valid else 0
    min_gap=min(range(n),key=lambda i:rows[i]["minimum_wall_gap_m"])
    finite_r=[(i,float(v)) for i,v in enumerate(curvature) if v is not None and np.isfinite(v)]
    if len(finite_r)>1:
        deltas=[(abs(finite_r[j][1]-finite_r[j-1][1]),finite_r[j][0]) for j in range(1,len(finite_r))]
        transition=max(deltas,key=lambda item:item[0])[1]
    else:
        transition=max(1,min_gap) if n>1 else 0
    seeds=[]
    for idx in (high_curv,min_gap,transition):
        if idx not in seeds:seeds.append(idx)
    uniform=[int(round(i*(n-1)/max(1,count-1))) for i in range(count)]
    for idx in uniform:
        if len(seeds)>=count:break
        if idx not in seeds:seeds.append(idx)
    return sorted(seeds[:count])

def mesh_spotcheck(vertices,faces):
    """Use trimesh's available exact self-intersection API; fail closed if unavailable."""
    try:
        import trimesh
        mesh=trimesh.Trimesh(vertices=np.asarray(vertices),faces=np.asarray(faces),process=False)
        fn=getattr(mesh,"is_self_intersecting",None)
        if callable(fn): result=bool(fn())
        elif isinstance(fn,(bool,np.bool_)): result=bool(fn)
        else:
            from trimesh import intersections
            candidate=getattr(intersections,"mesh_self_intersection",None)
            if candidate is None:
                return {"checked":False,"method":"trimesh API unavailable","self_intersection":None,"status":"UNAVAILABLE"}
            result=bool(candidate(mesh))
        return {"checked":True,"method":"trimesh mesh self-intersection API","self_intersection":result,"status":"CHECKED"}
    except Exception as exc:
        return {"checked":False,"method":"trimesh","self_intersection":None,"status":"ERROR","error":str(exc)}

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--trajectory-npz",required=True);p.add_argument("--key",default="nodes");p.add_argument("--out",default="r71_geometry_audit_out")
    p.add_argument("--spotcheck",action="store_true",help="spot-check selected highest-risk frames with trimesh")
    p.add_argument("--spotcheck-count",type=int,default=5)
    a=p.parse_args(); os.makedirs(a.out,exist_ok=True)
    with np.load(a.trajectory_npz) as data:nodes=np.asarray(data[a.key],float)
    if nodes.ndim!=3 or nodes.shape[1:]!=(V.N_NODE,3):raise ValueError("Expected nodes shape (frames,%d,3)"%V.N_NODE)
    rows=[audit(x,i) for i,x in enumerate(nodes)]
    report={"track":"S-v2","geometry":"double-wall swept tube, 180-degree lip and inner tail",
      "expected_vertices_per_frame":V.N_PATH*V.NR,"OD_m":2*V.R_OUT,"ID_m":2*V.R_IN,
      "trajectory_file":os.path.abspath(a.trajectory_npz),"frames":len(rows),"results":rows,
      "claim_boundary":"仅排除中心线邻近冲突；未排除折返唇网格级自交。精确网格抽检仅覆盖 spotcheck.json 中的 selected_frames_only 帧。",
      "limitations":["centerline_proximity_proxy only screens nonlocal centerline proximity; it does not exclude fold-lip or swept-mesh self-intersection",
        "exact mesh checks, when requested, apply only to selected_frames_only","wall gaps use simplified planes, not full blade CAD",
        "curvature is discrete centerline geometry, not material strain"]}
    with open(os.path.join(a.out,"r71_geometry_audit.json"),"w",encoding="utf-8") as f:json.dump(report,f,indent=2,ensure_ascii=False)
    with open(os.path.join(a.out,"r71_geometry_audit.csv"),"w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=[k for k in rows[0] if k not in ("proximity_pairs","centerline_proximity_proxy_pairs")]);w.writeheader()
        for row in rows:w.writerow({k:v for k,v in row.items() if k not in ("proximity_pairs","centerline_proximity_proxy_pairs")})
    if a.spotcheck:
        ids=select_frames(nodes,rows,max(1,a.spotcheck_count));checks=[]
        for i in ids:
            verts,faces=V.build_vine_mesh(nodes[i],float(np.sum(np.linalg.norm(np.diff(nodes[i],axis=0),axis=1))))
            result=mesh_spotcheck(verts,faces)
            checks.append({"frame":i,"selection_reasons":{"highest_curvature":i==min([j for j in range(len(rows)) if rows[j]["minimum_curvature_radius_m"] is not None],key=lambda j:rows[j]["minimum_curvature_radius_m"]) if any(r["minimum_curvature_radius_m"] is not None for r in rows) else False,
                "minimum_wall_gap":i==min(range(len(rows)),key=lambda j:rows[j]["minimum_wall_gap_m"]),
                "fold_transition_candidate":i in ([max((j for j in range(1,len(rows)) if rows[j]["minimum_curvature_radius_m"] is not None and rows[j-1]["minimum_curvature_radius_m"] is not None),key=lambda j:abs(rows[j]["minimum_curvature_radius_m"]-rows[j-1]["minimum_curvature_radius_m"]))] if len(rows)>1 and any(rows[j]["minimum_curvature_radius_m"] is not None and rows[j-1]["minimum_curvature_radius_m"] is not None for j in range(1,len(rows))) else [])},
                "method":result["method"],"checked":result["checked"],"self_intersection":result["self_intersection"],"status":result["status"],"error":result.get("error")})
        spot={"scope":"selected_frames_only","frames":checks,"claim_boundary":"Does not establish full-trajectory mesh self-intersection absence; unavailable/error is not a pass."}
        with open(os.path.join(a.out,"spotcheck.json"),"w",encoding="utf-8") as f:json.dump(spot,f,indent=2,ensure_ascii=False)
    print(json.dumps({"frames":len(rows),"vertices_per_frame":V.N_PATH*V.NR,"spotcheck":bool(a.spotcheck),"out":a.out}))
if __name__=="__main__":main()
