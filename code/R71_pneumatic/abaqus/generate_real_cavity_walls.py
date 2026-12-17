#!/usr/bin/env python3
# R71 v0.3. Local frame: X=axial, Y=blade height, Z=blade width.
"""Generate four rigid shell walls; local station slice, not imported blade CAD."""
import argparse, math, json
ST={"18m":(269.5,1625.0),"50m":(274.6,476.5)}
def axis(a,b,h):
    n=max(1,int(math.ceil((b-a)/h)))
    return [a+(b-a)*i/n for i in range(n+1)]
def build(station,L,h,R,gap,out):
    half_width,half_height=ST[station]
    ylo=-(R+gap); yhi=ylo+2*half_height
    xs=axis(0,L,h); ys=axis(ylo,yhi,h); zs=axis(-half_width,half_width,h)
    nodes=[]; elems=[]; elsets=[]; nsets=[]; rps=[]
    nid=9000001; eid=9000001
    def wall(name,grid,reverse=False):
        nonlocal nid,eid
        rows=[]
        for row in grid:
            rr=[]
            for x,y,z in row:
                rr.append(nid); nodes.append((nid,x,y,z)); nid+=1
            rows.append(rr)
        es=[]
        for j in range(len(rows)-1):
            for i in range(len(rows[0])-1):
                q=[rows[j][i],rows[j][i+1],rows[j+1][i+1],rows[j+1][i]]
                if reverse: q=[q[0],q[3],q[2],q[1]]
                elems.append((eid,)+tuple(q)); es.append(eid); eid+=1
        elsets.append((name+"_E",es))
        nsets.append((name+"_N",[v for rr in rows for v in rr]))
        pts=[xyz for row in grid for xyz in row]
        rp=nid
        nodes.append((rp,sum(q[0] for q in pts)/len(pts),
                         sum(q[1] for q in pts)/len(pts),
                         sum(q[2] for q in pts)/len(pts)))
        nid+=1; rps.append((name+"_RP",rp))
    # SPOS normals face out of the cavity: lower -Y, upper +Y, left -Z, right +Z.
    wall("R71_LOWER_SKIN", [[(x,ylo,z) for x in xs] for z in zs],False)
    wall("R71_UPPER_SKIN", [[(x,yhi,z) for x in xs] for z in zs],True)
    wall("R71_LEFT_WEB", [[(x,y,-half_width) for x in xs] for y in ys],True)
    wall("R71_RIGHT_WEB", [[(x,y,half_width) for x in xs] for y in ys],False)
    allids=[e[0] for e in elems]
    lookup={e[0]:e[1:] for e in elems}
    with open(out,"w") as f:
        f.write("** R71 rigid walls; X=axial,Y=height,Z=width; local station frame, not CAD\n")
        f.write("** Lower skin Y=%.6f; tube center Y=0; tube bottom Y=%.6f; nominal gap=%.6f mm\n"%(ylo,-R,gap))
        f.write("** Gravity convention: -Y; webs at Z=+/-%.6f mm\n"%half_width)
        f.write("*NODE\n")
        for n,x,y,z in nodes: f.write("%d, %.8g, %.8g, %.8g\n"%(n,x,y,z))
        for name,ids in elsets:
            f.write("*ELEMENT, TYPE=S4R, ELSET=%s\n"%name)
            for e in ids: f.write("%d, %s\n"%(e,", ".join(map(str,lookup[e]))))
        f.write("*ELSET, ELSET=R71_ALL_WALLS\n")
        for i in range(0,len(allids),16): f.write(", ".join(map(str,allids[i:i+16]))+"\n")
        for name,ids in nsets:
            f.write("*NSET, NSET=%s\n"%name)
            for i in range(0,len(ids),16): f.write(", ".join(map(str,ids[i:i+16]))+"\n")
        for name,rp in rps: f.write("*NSET, NSET=%s\n%d\n"%(name,rp))
        for name,rp in rps:
            f.write("*RIGID BODY, REF NODE=%d, ELSET=%s_E\n"%(rp,name))
            f.write("*BOUNDARY\n%s, 1, 6, 0.0\n"%name)
    return {"station":station,"coordinate_map":"X=axial, Y=blade height, Z=blade width",
            "clear_width_mm":2*half_width,"clear_height_mm":2*half_height,
            "web_z_mm":[-half_width,half_width],"lower_skin_y_mm":ylo,"upper_skin_y_mm":yhi,
            "tube_center_y_mm":0.0,"tube_bottom_y_mm":-R,
            "nominal_wall_gap_mm":gap,"gravity_axis":"-Y",
            "nodes":len(nodes),"elements":len(elems)}
if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--station",choices=ST,required=True)
    p.add_argument("--length-mm",type=float,default=300)
    p.add_argument("--mesh-mm",type=float,default=20)
    p.add_argument("--radius-mm",type=float,default=24.25)
    p.add_argument("--gap-mm",type=float,default=.30)
    p.add_argument("--out",default="r71_walls.inc")
    a=p.parse_args()
    summary=build(a.station,a.length_mm,a.mesh_mm,a.radius_mm,a.gap_mm,a.out)
    with open(a.out+".json","w") as f: json.dump(summary,f,indent=2)
    print(json.dumps(summary,indent=2))
