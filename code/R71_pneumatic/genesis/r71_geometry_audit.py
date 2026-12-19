#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Audit saved centerline frames against the 960-vertex swept-tube generator.
NPZ input key nodes: (frames, N_NODE, 3), units metres.
Exact triangle self-intersection is deliberately not fabricated; a centerline proximity proxy is reported.
"""
from __future__ import annotations
import argparse,csv,json,os
import numpy as np
import r71_genesis_vine_system as V

def segdist(p1,q1,p2,q2):
    u=q1-p1;v=q2-p2;w=p1-p2
    a=np.dot(u,u);b=np.dot(u,v);c=np.dot(v,v);d=np.dot(u,w);e=np.dot(v,w);D=a*c-b*b
    if D<1e-14: s=0.;t=np.clip(e/max(c,1e-14),0,1)
    else:
        s=np.clip((b*e-c*d)/D,0,1);t=np.clip((a*e-b*d)/D,0,1)
        s=np.clip((b*t-d)/max(a,1e-14),0,1);t=np.clip((b*s+e)/max(c,1e-14),0,1)
    return float(np.linalg.norm(w+s*u-t*v))

def radii(x):
    r=[]
    for i in range(1,len(x)-1):
        a=x[i]-x[i-1];b=x[i+1]-x[i];c=x[i+1]-x[i-1]
        cr=np.linalg.norm(np.cross(a,b))
        if cr>1e-12:r.append(float(np.linalg.norm(a)*np.linalg.norm(b)*np.linalg.norm(c)/(2*cr)))
    return r

def audit(x,k):
    v,f=V.build_vine_mesh(x,float(np.sum(np.linalg.norm(np.diff(x,axis=0),axis=1))))
    close=[]
    seg=list(zip(x[:-1],x[1:]))
    for i in range(len(seg)):
        for j in range(i+2,len(seg)):
            d=segdist(*seg[i],*seg[j])
            if d<2*V.R_OUT:close.append({"segment_i":i,"segment_j":j,"distance_m":d})
    rr=radii(x)
    lower=float(np.min(x[:,1]-(V.LOWER_Y+2*V.R_OUT)))
    web=float(np.min(V.WEB_Z-np.abs(x[:,2])-V.R_OUT))
    return {"frame":k,"vertex_count":len(v),"expected_vertex_count":V.N_PATH*V.NR,
      "face_count":len(f),"finite_mesh":bool(np.isfinite(v).all() and f.min()>=0 and f.max()<len(v)),
      "centerline_nonlocal_proximity_pair_count":len(close),"proximity_pairs":close,
      "exact_triangle_self_intersection_count":None,"exact_triangle_self_intersection_status":"NOT_COMPUTED",
      "min_lower_wall_gap_m":lower,"min_web_gap_m":web,"minimum_wall_gap_m":min(lower,web),
      "minimum_curvature_radius_m":min(rr) if rr else None,
      "maximum_curvature_radius_m":max(rr) if rr else None}

def main():
    p=argparse.ArgumentParser();p.add_argument("--trajectory-npz",required=True);p.add_argument("--key",default="nodes");p.add_argument("--out",default="r71_geometry_audit_out");a=p.parse_args()
    os.makedirs(a.out,exist_ok=True);data=np.load(a.trajectory_npz);nodes=np.asarray(data[a.key],float)
    if nodes.ndim!=3 or nodes.shape[1:]!=(V.N_NODE,3):raise ValueError("Expected nodes shape (frames,%d,3)"%V.N_NODE)
    rows=[audit(x,i) for i,x in enumerate(nodes)]
    report={"track":"S-v2","geometry":"double-wall swept tube, 180-degree lip and inner tail",
      "expected_vertices_per_frame":V.N_PATH*V.NR,"OD_m":2*V.R_OUT,"ID_m":2*V.R_IN,
      "trajectory_file":os.path.abspath(a.trajectory_npz),"frames":len(rows),"results":rows,
      "limitations":["centerline proximity is a proxy, not exact triangle-mesh self-intersection",
        "wall gaps use simplified planes, not full blade CAD","curvature is discrete centerline geometry, not material strain"]}
    with open(os.path.join(a.out,"r71_geometry_audit.json"),"w",encoding="utf-8") as f:json.dump(report,f,indent=2,ensure_ascii=False)
    with open(os.path.join(a.out,"r71_geometry_audit.csv"),"w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=[k for k in rows[0] if k!="proximity_pairs"]);w.writeheader()
        for row in rows:w.writerow({k:v for k,v in row.items() if k!="proximity_pairs"})
    print(json.dumps({"frames":len(rows),"vertices_per_frame":V.N_PATH*V.NR,"out":a.out}))
if __name__=="__main__":main()
