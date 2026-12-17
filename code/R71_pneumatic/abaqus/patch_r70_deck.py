#!/usr/bin/env python3
# R71 v0.3. Official Abaqus/Explicit ideal-gas inflator workflow; no DOF8/Fluid Flux.
import argparse,csv,os,re,subprocess,sys
def gas_rows(path):
 with open(path,"r",newline="",encoding="utf-8-sig") as f: rows=[(float(r["time_s"]),float(r["mdot_kg_s"])) for r in csv.DictReader(f)]
 if len(rows)<2 or rows[-1][0]<20.69: raise ValueError("Need 20.7s mass-flow history")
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
 block=m.group(2); fp=re.compile(r"(?ims)^\*FRICTION[^\n]*\n.*?(?=^\*|\Z)")
 block=fp.sub("*FRICTION\n%.8g\n"%mu,block,count=1) if fp.search(block) else "*FRICTION\n%.8g\n"%mu+block
 return text[:m.start(2)]+block+text[m.end(2):]
def gas_patch(text,rows,temp=293.15):
 m=re.search(r"(?im)^\*FLUID CAVITY[^\n]*$",text)
 if not m: raise ValueError("No exported *FLUID CAVITY")
 line=m.group(0)
 surf=re.search(r"SURFACE\s*=\s*([^,\s]+)",line,re.I)
 ref=re.search(r"REF NODE\s*=\s*([^,\s]+)",line,re.I)
 if not surf or not ref: raise ValueError("Cavity line missing SURFACE/REF NODE: "+line)
 cav="*FLUID CAVITY, NAME=R71_AIR_CAVITY, BEHAVIOR=R71_IDEAL_AIR, REF NODE=%s, SURFACE=%s, AMBIENT PRESSURE=0.101325, CHECK NORMALS=YES"%(ref.group(1),surf.group(1))
 text=text[:m.start()]+cav+text[m.end():]
 text=re.sub(r"(?ims)^\*FLUID BEHAVIOR\b.*?(?=^\*FLUID CAVITY\b|^\*STEP\b|\Z)","",text)
 pos=text.upper().find("*FLUID CAVITY")
 text=text[:pos]+"*FLUID BEHAVIOR, NAME=R71_IDEAL_AIR\n*MOLECULAR WEIGHT\n2.897e-5\n"+text[pos:]
 if re.search(r"(?im)^\*PHYSICAL CONSTANTS",text):
  text=re.sub(r"(?im)^\*PHYSICAL CONSTANTS[^\n]*$","*PHYSICAL CONSTANTS, UNIVERSAL GAS CONSTANT=8314., ABSOLUTE ZERO=0.",text,count=1)
 else:
  pos=text.upper().find("*MATERIAL")
  if pos<0: raise ValueError("No model-data insertion point for physical constants")
  text=text[:pos]+"*PHYSICAL CONSTANTS, UNIVERSAL GAS CONSTANT=8314., ABSOLUTE ZERO=0.\n"+text[pos:]
 text=re.sub(r"(?ims)^\*FLUID PRESSURE[^\n]*\n.*?(?=^\*|\Z)","",text)
 refname=ref.group(1)
 text=re.sub(r"(?im)^"+re.escape(refname)+r"\s*,\s*8\s*,\s*8\s*,[^\n]*\n","",text)
 initial="*INITIAL CONDITIONS, TYPE=FLUID PRESSURE\n"+refname+"\n0.0\n*INITIAL CONDITIONS, TYPE=TEMPERATURE\n"+refname+"\n"+str(temp)+"\n"
 table="*FLUID INFLATOR PROPERTY, NAME=R71_PUMP_PROP, TYPE=TEMPERATURE AND MASS\n"
 fe_duration=0.3; ramp_duration=0.003; source_duration=rows[-1][0]
 time_scale=fe_duration/source_duration
 mass_correction=fe_duration/(fe_duration-0.5*ramp_duration)
 for t,md in rows: table+="%.9g, %.8g, %.12g\\n"%(t*time_scale,temp,(md/time_scale)*mass_correction/1000.0)
 table+="*FLUID INFLATOR, NAME=R71_PUMP, PROPERTY=R71_PUMP_PROP\n"+ref.group(1)+"\n"
 pos=text.upper().find("*STEP")
 if pos<0: raise ValueError("No *STEP")
 amp="*AMPLITUDE, NAME=R71_SMOOTH_MASS, DEFINITION=SMOOTH STEP\n0.0, 0.0, 0.003, 1.0, 0.3, 1.0\n"
 text=text[:pos]+initial+table+amp+text[pos:]
 sm=re.search(r"(?im)^\*STEP[^\n]*$",text)
 if not sm: raise ValueError("Cannot locate first *STEP")
 text=text[:sm.end()]+"\n*FLUID INFLATOR ACTIVATION, MASS FLOW AMPLITUDE=R71_SMOOTH_MASS\nR71_PUMP\n"+text[sm.end():]
 out="\n*OUTPUT, FIELD, NUMBER INTERVAL=40\n*NODE OUTPUT\nU\n*ELEMENT OUTPUT\nS, LE, PEEQ\n*CONTACT OUTPUT\nCPRESS, CDISP\n*OUTPUT, HISTORY, FREQUENCY=1\n*NODE OUTPUT, NSET="+refname+"\nPCAV, CVOL, CTEMP, CMASS, MINFL\n*ENERGY OUTPUT\nALLIE, ALLAE, ALLKE, ALLWK\n"
 end=text.upper().find("*END STEP")
 if end<0: raise ValueError("No *END STEP")
 return text[:end]+out+text[end:]
def main():
 p=argparse.ArgumentParser(); p.add_argument("--inp",required=True); p.add_argument("--gas-csv",required=True); p.add_argument("--station",choices=("18m","50m"),required=True); p.add_argument("--length-mm",type=float,default=300); p.add_argument("--wall-mesh-mm",type=float,default=20); p.add_argument("--elastic-contrast",action="store_true"); p.add_argument("--nu",type=float,default=.35); a=p.parse_args()
 rows=gas_rows(a.gas_csv)
 with open(a.inp,"r",encoding="utf-8",errors="replace") as f: base=f.read()
 base=material(base,a.elastic_contrast,a.nu)
 base,n=re.subn(r"(?im)^(\*SHELL SECTION[^\n]*MATERIAL=MembraneMaterial[^\n]*\n)[^\n]+",r"\g<1>0.12",base,count=1)
 if n!=1: raise ValueError("Could not set 0.12 mm shell thickness")
 wallgen=os.path.join(os.path.dirname(__file__),"generate_real_cavity_walls.py"); wallout="r71_walls_"+a.station+".inc"
 subprocess.check_call([sys.executable,wallgen,"--station",a.station,"--length-mm",str(a.length_mm),"--mesh-mm",str(a.wall_mesh_mm),"--out",wallout])
 wall=open(wallout,"r").read(); pos=base.upper().find("*END ASSEMBLY")
 if pos<0: raise ValueError("No *END ASSEMBLY")
 base=base[:pos]+wall+"\n*SURFACE, TYPE=ELEMENT, NAME=R71_BLADE_WALLS\nR71_ALL_WALLS, SPOS\n*SHELL SECTION, ELSET=R71_ALL_WALLS, MATERIAL=R71_RIGID_WALL\n5.0\n"+base[pos:]
 # Material is defined before the assembly; shell section follows the generated assembly element set.
 rigid="*MATERIAL, NAME=R71_RIGID_WALL\n*DENSITY\n7.85e-9\n*ELASTIC\n210000., 0.3\n"
 pos=base.upper().find("*ASSEMBLY")
 base=base[:pos]+rigid+base[pos:]
 base=gas_patch(base,rows)
 # Route new station walls through the wall-film friction property; self-contact remains IP_Self.
 pairpat=r"(?i)((?:[A-Za-z0-9_-]+\.)?PipeOuter)\s*,\s*(?:[A-Za-z0-9_-]+\.)?WallTop\s*,\s*IP_Wall"
 base,nassign=re.subn(pairpat,lambda m:m.group(1)+", R71_BLADE_WALLS, IP_Wall",base,count=1)
 if nassign!=1: raise ValueError("Could not redirect wall-film contact assignment to R71_BLADE_WALLS")
 for mu in (0,.2,.3,.4,.8):
  deck=friction(friction(base,"IP_Self",mu),"IP_Wall",mu)
  out="** R71 v0.3 mu wall-film=%.2f; mu film-film=%.2f; constant Coulomb\n"%(mu,mu)+deck
  name="R71_%s_mu%.2f.inp"%(a.station,mu)
  with open(name,"w") as f: f.write(out)
  print("WROTE",name)
 print("No solver run performed. Inspect generated keywords and station transform before submission.")
if __name__=="__main__": main()