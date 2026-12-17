#!/usr/bin/env python3
# R71 v0.3 plotting utility; never renders missing energy as zero.
"""Plot SI gas boundary curves, signed tip motion and energy summaries."""
import argparse,csv,json,os,math
import matplotlib.pyplot as plt
def read_csv(path):
    with open(path,"r",newline="",encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))
def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--gas",default="openmodelica/R71_gas_boundary.csv")
    ap.add_argument("--fields",default=None,help="Abaqus *_R71_fields.csv")
    ap.add_argument("--post",default=None,help="Abaqus *_R71_post.json")
    ap.add_argument("--out",default="R71_plots")
    a=ap.parse_args()
    if not os.path.isdir(a.out): os.makedirs(a.out)
    gas=read_csv(a.gas)
    t=[float(r["time_s"]) for r in gas]
    for col,label,name,scale in (
        ("p_gauge_Pa","Gauge pressure [kPa]","gas_pressure",1e-3),
        ("p_absolute_Pa","Absolute pressure [kPa]","gas_absolute_pressure",1e-3),
        ("mdot_kg_s","Mass flow [kg/s]","gas_mass_flow",1.0),
        ("v_growth_m_s","Growth velocity [m/s]","gas_growth_velocity",1.0)):
        y=[float(r[col])*scale for r in gas]
        plt.figure(); plt.plot(t,y); plt.xlabel("Time [s]"); plt.ylabel(label); plt.grid(True)
        plt.tight_layout(); plt.savefig(os.path.join(a.out,name+".png"),dpi=180); plt.close()
    if a.fields:
        rows=read_csv(a.fields); tt=[float(r["time_s"]) for r in rows]
        key="tip_U1_max_signed_mm"
        if rows and key in rows[0]:
            yy=[float(r[key]) if r.get(key) not in ("",None) else float("nan") for r in rows]
            plt.figure(); plt.plot(tt,yy); plt.axhline(0.0); plt.xlabel("Time [s]")
            plt.ylabel("Signed tip X displacement [mm]"); plt.grid(True)
            plt.tight_layout(); plt.savefig(os.path.join(a.out,"signed_tip_x.png"),dpi=180); plt.close()
    if a.post:
        with open(a.post,"r",encoding="utf-8") as f: d=json.load(f)
        vals=[d.get("max_ALLKE_ALLIE"),d.get("max_ALLAE_ALLIE")]
        if d.get("status")=="FAIL_MISSING_ENERGY_HISTORY" or any(v is None for v in vals):
            raise SystemExit("FAIL: energy history missing; refusing to plot missing ratios as zero")
        plt.figure(); plt.bar(["ALLKE/ALLIE","ALLAE/ALLIE"],[float(v) for v in vals])
        plt.axhline(.05,linestyle="--"); plt.ylabel("Maximum energy ratio")
        plt.tight_layout(); plt.savefig(os.path.join(a.out,"energy_ratios.png"),dpi=180); plt.close()
    print("Plots saved to",a.out)
if __name__=="__main__": main()
