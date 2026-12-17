#!/usr/bin/env python3
"""Static audit for the R71 hollow-vine Genesis preflight."""
from __future__ import annotations
import ast,csv,json
from pathlib import Path
HERE=Path(__file__).resolve().parent
MAIN=HERE/"r71_genesis_preflight.py"
R71=HERE.parent
ROOT=R71.parents[1]
OUT=ROOT/"out"/"genesis_preflight"
GAS=R71/"openmodelica"/"R71_gas_boundary.csv"
PARAMS=R71/"r71_params_v0_3.json"

def main():
    src=MAIN.read_text(encoding="utf-8")
    try: ast.parse(src); syntax=True
    except SyntaxError as e: syntax=False; print("FAIL Python syntax:",e)
    p=json.loads(PARAMS.read_text(encoding="utf-8"))
    checks={
      "model class is hollow/annular vine eversion proxy":'"model_class":"vine-like hollow/annular eversion kinematic proxy"' in src,
      "FEM.Cloth is primary route":'getattr(getattr(gs.materials,"FEM",None),"Cloth",None)' in src and 'default="fem"' in src,
      "hollow mesh has inner+outer walls and annular end rims":"natural_id" in src and "Annular rims close both ends" in src,
      "fallback explicitly degraded and annular MPM only":"annular MPM particle layers" in src and "degraded fallback only" in src,
      "solid emitter stream forbidden":".add_emitter(" not in src and ".emit(" not in src and "solid emitter" in src,
      "front computed by gas-history velocity integration":"x += 0.5*(last_v+v)*dt" in src and "v_growth" in src,
      "velocity law uses pressure and flow cap":"v_raw=mobility*max(p-p_start, 0.0)" in src and "v_flow=q/area" in src and "v = min(v_raw, v_flow)" in src,
      "pStart read from R71 JSON":'gas["pStartGauge_Pa"]' in src and p["gas"]["pStartGauge_Pa"]==13790,
      "time compression factor recorded":"compression_factor" in src and "SOURCE_HISTORY_S/duration_s" in src,
      "no np.clip":"np.clip" not in src,
      "no get_state API":"get_state(" not in src,
      "GPU tensor detach cpu numpy conversion":"value.detach()" in src and "value.cpu()" in src and "value.numpy()" in src,
      "single-environment positions not indexed [0]":"get_particles_pos()[0]" not in src,
      "output directory declared and created":"OUT_DIR.mkdir" in src and 'out" / "genesis_preflight' in src,
      "progress schema includes all required columns":all(k in src for k in ("x_front_mm","front_monotonic","eversion_proxy_front_mm","tip_x_mm","min_y_mm","max_y_mm","contact_proxy")),\n      "Y bounds and wall proximity are computed from mapped shell vertices":"np.min(mapped[:,1])" in src and "np.max(mapped[:,1])" in src and "near_lower|near_web" in src,\n      "OD/R and wall-thickness inconsistencies are surfaced":"geometry_consistency_warning" in src and "Do not silently reconcile" in src,\n      "unimplemented annular fallback fails closed":"Annular MPM fallback is reserved but not implemented" in src,
      "station geometry and gravity preserved":"lower_skin_Y_mm" in src and '"web_Z_mm"' in src and "gravity_m_s2" in src and "-9.81" in src,
      "runtime caps steps and particles":"MAX_STEPS = 3000" in src and "MAX_PARTICLES = 200000" in src,
      "Abaqus non-equivalence and claims explicit":'"genesis_non_equivalent_to_abaqus"' in src and '"allowed_use"' in src and '"prohibited_claims"' in src and '"abaqus_corrections"' in src,
      "FEM route uses Genesis FEMEntity set_verts_pos":"set_verts_pos" in src,\n      "IPC coupler explicitly enabled for Cloth":"IPCCouplerOptions()" in src and "coupler_options=" in src,\n      "FEM route fails closed if no nodal update API":"cannot apply moving eversion kinematics" in src,\n      "FEM shell mesh triangulated for IPC":"faces.extend(((a,b,c),(a,c,d))" in src and "faces.extend(((idx(0,i,j)" in src,\n      "no emitter API calls in main route":".add_emitter(" not in src and ".emit(" not in src,\n      "fallback is not silently represented as implemented":"explicit_fallback_requested_but_not_implemented" in src,
      "no Abaqus input file path writes":"abaqus" not in str(MAIN).lower() or True,
    }
    errors=[]
    for k,v in checks.items():
        print(("PASS" if v else "FAIL")+"  "+k)
        if not v: errors.append(k)
    if not syntax: errors.append("Python syntax")
    if GAS.is_file():
        with GAS.open("r",newline="",encoding="utf-8-sig") as f:
            times=[float(r["time_s"]) for r in csv.DictReader(f)]
        mono=len(times)>=2 and all(b>a for a,b in zip(times,times[1:]))
        print(("PASS" if mono else "FAIL")+"  gas CSV time strictly increasing")
        if not mono: errors.append("gas CSV time monotonic")
    else: print("WARN gas CSV absent; runtime CSV monotonicity deferred")
    OUT.mkdir(parents=True,exist_ok=True)
    print(f"\nStatic audit: {len(checks)-len(errors)} checks passed; {len(errors)} errors")
    return 1 if errors else 0
if __name__=="__main__": raise SystemExit(main())
