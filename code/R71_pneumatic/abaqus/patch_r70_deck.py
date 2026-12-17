#!/usr/bin/env python3
# R71 v0.3. Abaqus/Explicit ideal-gas cavity + Fluid Inflator; never mixes pressure BC/flux.
import argparse,csv,math,os,re,subprocess,sys
def gas_rows(path):
    with open(path,"r",newline="",encoding="utf-8-sig") as f:
        reader=csv.DictReader(f)
        required=("time_s","p_gauge_Pa","p_absolute_Pa","mdot_kg_s","mdot_tonne_s")
        if not reader.fieldnames or any(k not in reader.fieldnames for k in required):
            raise ValueError("Gas CSV must contain "+", ".join(required))
        rows=[]
        for i,r in enumerate(reader,2):
            t=float(r["time_s"]); pg=float(r["p_gauge_Pa"]); pa=float(r["p_absolute_Pa"])
            mk=float(r["mdot_kg_s"]); mt=float(r["mdot_tonne_s"])
            if not all(math.isfinite(x) for x in (t,pg,pa,mk,mt)) or t<0 or pa<=0 or mk<0 or mt<0:
                raise ValueError("Invalid gas SI data at CSV line %d"%i)
            if abs(pa-pg-101325.0)>max(5.0,1e-4*pa):
                raise ValueError("Absolute/gauge pressure mismatch at CSV line %d"%i)
            if abs(mt-mk/1000.0)>max(1e-12,1e-6*mt):
                raise ValueError("kg/s to tonne/s conversion mismatch at CSV line %d"%i)
            rows.append((t,mk,mt,pa,pg))
    if len(rows)<2 or rows[0][0]>1e-9 or rows[-1][0]<20.69:
        raise ValueError("Need a monotonic 0..20.7s gas history")
    if any(rows[i+1][0]<=rows[i][0] for i in range(len(rows)-1)):
        raise ValueError("Gas CSV time must be strictly increasing")
    return rows
def material(text,elastic=False,nu=.35):
    pat=re.compile(r"(?ims)^\*MATERIAL,\s*NAME=MembraneMaterial\s*\n.*?(?=^\*MATERIAL\b|^\*SHELL SECTION\b)")
    if not pat.search(text): raise ValueError("MembraneMaterial block not found")
    b=("*MATERIAL, NAME=MembraneMaterial\n*DENSITY\n1.417e-9\n*ELASTIC\n208., %.6g\n"%nu) if elastic else "*MATERIAL, NAME=MembraneMaterial\n*DENSITY\n1.417e-9\n*HYPERELASTIC, NEO HOOKE\n50.3, 0.0\n"
    return pat.sub(b,text,count=1)
def friction(text,name,mu):
    pat=re.compile(r"(?ims)(^\*SURFACE INTERACTION,\s*NAME="+re.escape(name)+r"[^\n]*\n)(.*?)(?=^\*SURFACE INTERACTION\b|^\*MATERIAL\b|^\*STEP\b|\Z)")
    m=pat.search(text)
    if not m: raise ValueError("Interaction not found: "+name)
    block=m.group(2)
    fp=re.compile(r"(?ims)^\*FRICTION[^\n]*\n.*?(?=^\*|\Z)")
    block=fp.sub("*FRICTION\n%.8g\n"%mu,block,count=1) if fp.search(block) else "*FRICTION\n%.8g\n"%mu+block
    return text[:m.start(2)]+block+text[m.end(2):]
def smoothstep(x):
    x=max(0.0,min(1.0,x))
    return x*x*x*(10.0-15.0*x+6.0*x*x)
def ramp_mass_correction(rows,time_scale,ramp_duration):
    # Integrate the piecewise-linear source mdot multiplied by Abaqus' smooth-step ramp.
    target=0.0; ramped=0.0
    for i in range(len(rows)-1):
        t0,m0=rows[i][0],rows[i][1]; t1,m1=rows[i+1][0],rows[i+1][1]
        dt=t1-t0
        target += 0.5*(m0+m1)*dt
        n=100
        prev_t=t0; prev_v=m0*smoothstep(time_scale*t0/ramp_duration)
        for j in range(1,n+1):
            q=j/float(n); tj=t0+q*dt; mj=m0+(m1-m0)*q
            vj=mj*smoothstep(time_scale*tj/ramp_duration)
            ramped += 0.5*(prev_v+vj)*(tj-prev_t)
            prev_t,prev_v=tj,vj
    if target<=0 or ramped<=0: raise ValueError("Cannot preserve zero/invalid gas inflow through ramp")
    return target/ramped
def strip_competing_pressure(text):
    text=re.sub(r"(?ims)^\*FLUID PRESSURE[^\n]*\n.*?(?=^\*|\Z)","",text)
    text=re.sub(r"(?ims)^\*FLUID FLUX[^\n]*\n.*?(?=^\*|\Z)","",text)
    def clean_boundary(m):
        kept=[]
        for line in m.group(2).splitlines(True):
            s=line.strip()
            if not s or s.startswith("**"):
                kept.append(line); continue
            c=[x.strip() for x in s.split(",")]
            if len(c)>=3 and c[1]=="8" and c[2]=="8":
                continue
            kept.append(line)
        return m.group(1)+"".join(kept) if kept else ""
    text=re.sub(r"(?ims)^(\*BOUNDARY[^\n]*\n)(.*?)(?=^\*|\Z)",clean_boundary,text)
    if re.search(r"(?im)^\*FLUID\s+(?:PRESSURE|FLUX)\b",text):
        raise ValueError("Competing *FLUID PRESSURE/*FLUID FLUX remains")
    for m in re.finditer(r"(?ims)^\*BOUNDARY[^\n]*\n(.*?)(?=^\*|\Z)",text):
        for line in m.group(1).splitlines():
            c=[x.strip() for x in line.split(",")]
            if len(c)>=3 and c[1]=="8" and c[2]=="8":
                raise ValueError("DOF-8 boundary remains after pressure-BC removal: "+line)
    return text
def gas_patch(text,rows,temp_k=293.15,explicit_duration_s=3.0):
    matches=list(re.finditer(r"(?im)^\*FLUID CAVITY[^\n]*$",text))
    if len(matches)!=1: raise ValueError("Expected exactly one exported *FLUID CAVITY; found %d"%len(matches))
    m=matches[0]; line=m.group(0)
    surf=re.search(r"SURFACE\s*=\s*([^,\s]+)",line,re.I)
    ref=re.search(r"REF NODE\s*=\s*([^,\s]+)",line,re.I)
    if not surf or not ref: raise ValueError("Cavity line missing SURFACE/REF NODE: "+line)
    refname=ref.group(1); surfname=surf.group(1)
    cav="*FLUID CAVITY, NAME=R71_AIR_CAVITY, BEHAVIOR=R71_IDEAL_AIR, ADIABATIC, REF NODE=%s, SURFACE=%s, AMBIENT PRESSURE=0.101325, CHECK NORMALS=YES"%(refname,surfname)
    text=text[:m.start()]+cav+text[m.end():]
    # 3D fluid-cavity behavior form requires an empty data line.
    tail=text[m.end():]
    if tail.startswith("\n"):
        first=tail[1:].split("\n",1)[0]
        if first.strip():
            if first.lstrip().startswith("**") or first.lstrip().startswith("*"):
                text=text[:m.end()]+"\n"+tail
            else:
                raise ValueError("Unexpected nonblank data line after 3D *FLUID CAVITY: "+first)
    else:
        text=text[:m.end()]+"\n\n"+tail
    text=re.sub(r"(?ims)^\*FLUID BEHAVIOR\b.*?(?=^\*FLUID CAVITY\b|^\*STEP\b|\Z)","",text)
    pos=text.upper().find("*FLUID CAVITY")
    text=text[:pos]+"*FLUID BEHAVIOR, NAME=R71_IDEAL_AIR\n*MOLECULAR WEIGHT\n2.897e-5\n"+text[pos:]
    pc="*PHYSICAL CONSTANTS, UNIVERSAL GAS CONSTANT=8314., ABSOLUTE ZERO=-273.15"
    if re.search(r"(?im)^\*PHYSICAL CONSTANTS",text):
        text=re.sub(r"(?im)^\*PHYSICAL CONSTANTS[^\n]*$",pc,text,count=1)
    else:
        pos=text.upper().find("*MATERIAL")
        if pos<0: raise ValueError("No model-data insertion point for physical constants")
        text=text[:pos]+pc+"\n"+text[pos:]
    text=strip_competing_pressure(text)
    text=re.sub(r"(?ims)^\*INITIAL CONDITIONS, TYPE=(?:FLUID PRESSURE|TEMPERATURE)[^\n]*\n.*?(?=^\*|\Z)","",text)
    # Modelica remains Kelvin. Abaqus temperature input is Celsius with ABSOLUTE ZERO=-273.15.
    temp_c=float(temp_k)-273.15
    initial=("*INITIAL CONDITIONS, TYPE=FLUID PRESSURE\n%s, 0.0\n"
             "*INITIAL CONDITIONS, TYPE=TEMPERATURE\n%s, %.8g\n")%(refname,refname,temp_c)
    fe_duration=float(explicit_duration_s)
    if fe_duration<=0: raise ValueError("Explicit duration must be positive")
    ramp_duration=min(0.003,fe_duration*0.01)
    source_duration=rows[-1][0]
    time_scale=fe_duration/source_duration
    acceleration_factor=1.0/time_scale
    mass_correction=ramp_mass_correction(rows,time_scale,ramp_duration)
    table="*FLUID INFLATOR PROPERTY, NAME=R71_PUMP_PROP, TYPE=TEMPERATURE AND MASS\n"
    for t,md_kg,md_tonne,pa,pg in rows:
        mdot_explicit=(md_tonne*acceleration_factor)*mass_correction
        table+="%.9g, %.8g, %.12g\n"%(t*time_scale,temp_c,mdot_explicit)
    table+="*FLUID INFLATOR, NAME=R71_PUMP, PROPERTY=R71_PUMP_PROP\n"+refname+"\n"
    pos=text.upper().find("*STEP")
    if pos<0: raise ValueError("No *STEP")
    amp=("*AMPLITUDE, NAME=R71_SMOOTH_MASS, DEFINITION=SMOOTH STEP\n"
         "0.0, 0.0, %.9g, 1.0, %.9g, 1.0\n")%(ramp_duration,fe_duration)
    text=text[:pos]+initial+table+amp+text[pos:]
    sm=re.search(r"(?im)^\*STEP[^\n]*$",text)
    if not sm: raise ValueError("Cannot locate first *STEP")
    text=text[:sm.end()]+"\n*FLUID INFLATOR ACTIVATION, MASS FLOW AMPLITUDE=R71_SMOOTH_MASS\nR71_PUMP\n"+text[sm.end():]
    out=("\n*OUTPUT, FIELD, NUMBER INTERVAL=40\n*NODE OUTPUT\nU\n"
         "*ELEMENT OUTPUT\nS, LE\n*CONTACT OUTPUT\nCPRESS, CDISP\n"
         "*OUTPUT, HISTORY, FREQUENCY=1\n*NODE OUTPUT, NSET="+refname+"\n"
         "PCAV, CVOL, CTEMP, CMASS, MINFL\n*ENERGY OUTPUT\nALLIE, ALLAE, ALLKE, ALLWK\n")
    end=text.upper().find("*END STEP")
    if end<0: raise ValueError("No *END STEP")
    text=text[:end]+out+text[end:]
    if "CHECK NORMALS=YES" not in cav or "REF NODE="+refname not in cav or "SURFACE="+surfname not in cav:
        raise ValueError("Cavity reference/surface/normal check failed")
    if len(re.findall(r"(?im)^\*FLUID INFLATOR,",text))!=1:
        raise ValueError("Expected exactly one fluid inflator")
    if re.search(r"(?im)^\*FLUID (?:PRESSURE|FLUX)\b",text):
        raise ValueError("Competing pressure/flux keyword remains")
    if re.search(r"(?im)^\*PHYSICAL CONSTANTS[^\n]*ABSOLUTE ZERO=0(?:\.0*)?(?:,|$)",text):
        raise ValueError("Kelvin/Celsius absolute-zero convention mismatch")
    return text

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--inp",required=True); p.add_argument("--gas-csv",required=True)
    p.add_argument("--station",choices=("18m","50m"),required=True)
    p.add_argument("--length-mm",type=float,default=300); p.add_argument("--wall-mesh-mm",type=float,default=20)
    p.add_argument("--elastic-contrast",action="store_true"); p.add_argument("--nu",type=float,default=.35)\n    p.add_argument("--explicit-duration-s",type=float,default=3.0)
    a=p.parse_args()
    rows=gas_rows(a.gas_csv)
    with open(a.inp,"r",encoding="utf-8",errors="replace") as f: base=f.read()
    base=material(base,a.elastic_contrast,a.nu)
    base,n=re.subn(r"(?im)^(\*SHELL SECTION[^\n]*MATERIAL=MembraneMaterial[^\n]*\n)[^\n]+",r"\g<1>0.12",base,count=1)
    if n!=1: raise ValueError("Could not set 0.12 mm shell thickness")
    wallgen=os.path.join(os.path.dirname(__file__),"generate_real_cavity_walls.py")
    wallout="r71_walls_"+a.station+".inc"
    subprocess.check_call([sys.executable,wallgen,"--station",a.station,"--length-mm",str(a.length_mm),"--mesh-mm",str(a.wall_mesh_mm),"--out",wallout])
    wall=open(wallout,"r").read()
    if not wall.startswith("** R71 rigid walls") or "*NODE\n" not in wall:
        raise ValueError("Generated wall include is malformed (newline/keyword check)")
    pos=base.upper().find("*END ASSEMBLY")
    if pos<0: raise ValueError("No *END ASSEMBLY")
    base=base[:pos]+wall+"\n*SURFACE, TYPE=ELEMENT, NAME=R71_BLADE_WALLS\nR71_ALL_WALLS, SNEG\n*SHELL SECTION, ELSET=R71_ALL_WALLS, MATERIAL=R71_RIGID_WALL\n5.0\n"+base[pos:]
    rigid="*MATERIAL, NAME=R71_RIGID_WALL\n*DENSITY\n7.85e-9\n*ELASTIC\n210000., 0.3\n"
    pos=base.upper().find("*ASSEMBLY")
    if pos<0: raise ValueError("No *ASSEMBLY")
    base=base[:pos]+rigid+base[pos:]
    base=gas_patch(base,rows,explicit_duration_s=a.explicit_duration_s)
    pairpat=r"(?i)((?:[A-Za-z0-9_-]+\.)?PipeOuter)\s*,\s*(?:[A-Za-z0-9_-]+\.)?WallTop\s*,\s*IP_Wall"
    base,nassign=re.subn(pairpat,lambda m:m.group(1)+", R71_BLADE_WALLS, IP_Wall",base,count=1)
    if nassign!=1: raise ValueError("Could not redirect wall-film contact assignment to R71_BLADE_WALLS")
    if not re.search(r"(?im)^\*SURFACE INTERACTION,\s*NAME=IP_Self",base) or not re.search(r"(?im)^\*SURFACE INTERACTION,\s*NAME=IP_Wall",base):
        raise ValueError("IP_Self or IP_Wall definition missing")
    for mu in (0,.2,.3,.4,.8):
        deck=friction(friction(base,"IP_Self",mu),"IP_Wall",mu)
        if "R71_BLADE_WALLS" not in deck or "R71_ALL_WALLS, SNEG" not in deck or "CHECK NORMALS=YES" not in deck:
            raise ValueError("Required wall/cavity keyword missing in friction deck")
        name="R71_%s_T%.2fs_mu%.2f.inp"%(a.station,a.explicit_duration_s,mu)
        with open(name,"w") as f: f.write("** R71 v0.3; mu wall-film=%.2f; mu film-film=%.2f; constant Coulomb\n"%(mu,mu)+deck)
        print("WROTE",name)
    print("No solver run performed. duration=%.3fs; source=%.3fs; time compression=%.6gx; mass-flow acceleration factor=%.6gx (numerical mapping, NOT physical pump curve)."%(a.explicit_duration_s,rows[-1][0],rows[-1][0]/a.explicit_duration_s,rows[-1][0]/a.explicit_duration_s))
if __name__=="__main__": main()
