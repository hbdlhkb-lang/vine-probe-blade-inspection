#!/usr/bin/env python3
# R71 v0.3. Gurit 98m 2SW rectangular station approximation from dispatch.
import argparse,math
ST={"18m":(269.5,1625.0),"50m":(274.6,476.5)}
def axis(a,b,h):
 n=max(1,int(math.ceil((b-a)/h))); return [a+(b-a)*i/n for i in range(n+1)]
def build(station,L,h,R,gap,out):
 yw,hh=ST[station]; zl=-(R+gap); zh=zl+2*hh
 xs=axis(0,L,h); ys=axis(-yw,yw,h); zs=axis(zl,zh,h)
 nodes=[]; elems=[]; elsets=[]; nsets=[]; rps=[]; nid=9000001; eid=9000001
 def wall(name,grid):
  nonlocal nid,eid
  rows=[]
  for row in grid:
   rr=[]
   for x,y,z in row: rr.append(nid); nodes.append((nid,x,y,z)); nid+=1
   rows.append(rr)
  es=[]
  for j in range(len(rows)-1):
   for i in range(len(rows[0])-1):
    elems.append((eid,rows[j][i],rows[j][i+1],rows[j+1][i+1],rows[j+1][i])); es.append(eid); eid+=1
  elsets.append((name+"_E",es)); nsets.append((name+"_N",[v for rr in rows for v in rr]))
  pts=[xyz for row in grid for xyz in row]\n  rp=nid; nodes.append((rp,sum(q[0] for q in pts)/len(pts),sum(q[1] for q in pts)/len(pts),sum(q[2] for q in pts)/len(pts))); nid+=1; rps.append((name+"_RP",rp))
 wall("R71_BOTTOM", [[(x,y,zl) for x in xs] for y in ys])
 wall("R71_TOP", [[(x,y,zh) for x in xs] for y in ys])
 wall("R71_LEFT_WEB", [[(x,-yw,z) for x in xs] for z in zs])
 wall("R71_RIGHT_WEB", [[(x,yw,z) for x in xs] for z in zs])
 allids=[e[0] for e in elems]
 with open(out,"w") as f:
  f.write("** R71 v0.3 rigid four-wall station approximation; local frame X=axial,Y=width,Z=height\n*NODE\n")
  for n,x,y,z in nodes: f.write("%d, %.8g, %.8g, %.8g\n"%(n,x,y,z))
  for name,ids in elsets:
   f.write("*ELEMENT, TYPE=S4R, ELSET=%s\n"%name)
   lookup={e[0]:e[1:] for e in elems}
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
 return {"station":station,"clear_width_mm":2*yw,"clear_height_mm":2*hh,"z_lower_mm":zl,"z_upper_mm":zh,"nodes":len(nodes),"elements":len(elems)}
if __name__=="__main__":
 p=argparse.ArgumentParser(); p.add_argument("--station",choices=ST,required=True); p.add_argument("--length-mm",type=float,default=300); p.add_argument("--mesh-mm",type=float,default=20); p.add_argument("--radius-mm",type=float,default=24.25); p.add_argument("--gap-mm",type=float,default=.30); p.add_argument("--out",default="r71_walls.inc"); a=p.parse_args()
 print(build(a.station,a.length_mm,a.mesh_mm,a.radius_mm,a.gap_mm,a.out))