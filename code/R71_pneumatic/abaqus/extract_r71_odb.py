#!/usr/bin/env python
# R71 v0.3. Abaqus odbAccess post-processor; missing energy history is a hard FAIL.
from __future__ import print_function
import os,sys,csv,json
from odbAccess import openOdb
def find_set(repo,suffix):
    target=suffix.upper()
    for name in repo.keys():
        if name.upper()==target or name.upper().endswith("."+target): return repo[name]
    return None
def interp(series,t):
    if not series: return None
    if t<=series[0][0]: return series[0][1]
    if t>=series[-1][0]: return series[-1][1]
    for hi in range(1,len(series)):
        if series[hi][0]>=t:
            t0,v0=series[hi-1]; t1,v1=series[hi]
            if t1==t0: return v1
            return v0+(v1-v0)*(t-t0)/(t1-t0)
    return series[-1][1]
def max_ratio(num,den):
    if not num or not den: return None
    q=[]
    for t,v in num:
        d=interp(den,t)
        if d is not None and abs(d)>1e-12: q.append(abs(v)/abs(d))
    return max(q) if q else None
def collect_color_rows(frame,region,rows):
    if region is None: return
    bucket={}
    for field_name in ("S","LE","PEEQ"):
        if field_name not in frame.fieldOutputs: continue
        subset=frame.fieldOutputs[field_name].getSubset(region=region)
        for v in subset.values:
            label=int(getattr(v,"elementLabel",-1))
            ip=getattr(v,"integrationPoint",-1)
            try: ip=int(ip) if ip is not None else -1
            except Exception: ip=-1
            key=(int(frame.incrementNumber),float(frame.frameValue),label,ip)
            rec=bucket.setdefault(key,{"frame":key[0],"time_s":key[1],"element_label":label,"integration_point":ip})
            if field_name=="S" and hasattr(v,"minPrincipal"):
                rec["S_min_principal_MPa"]=float(v.minPrincipal)
            elif field_name=="LE":
                data=v.data
                try: vals=[float(x) for x in data]
                except TypeError: vals=[float(data)]
                rec["LE_components"]=";".join("%.9g"%x for x in vals)
                rec["LE_max_abs"]=max([abs(x) for x in vals]) if vals else None
            elif field_name=="PEEQ":
                rec["PEEQ"]=float(v.data)
    rows.extend(bucket.values())
def components(data):
    try: return [abs(float(x)) for x in data]
    except TypeError: return [abs(float(data))]
def main():
    if len(sys.argv)<2: raise RuntimeError("Usage: abaqus python extract_r71_odb.py job.odb")
    path=sys.argv[1]; odb=openOdb(path=path,readOnly=True)
    try:
        step=odb.steps[list(odb.steps.keys())[-1]]; asm=odb.rootAssembly
        tipset=asm.nodeSets["TIP"] if "TIP" in asm.nodeSets else None
        instances=list(asm.instances.values()); tube_inst=None
        for inst in instances:
            if find_set(inst.elementSets,"R71_ALL_MEMBRANE_ELSET") is not None:
                tube_inst=inst; break
        if tube_inst is None:
            for inst in instances:
                if "TUBE" in inst.name.upper(): tube_inst=inst; break
        all_membrane=find_set(tube_inst.elementSets,"R71_ALL_MEMBRANE_ELSET") if tube_inst else None
        inner_set=find_set(tube_inst.elementSets,"R71_INNER_WALL_TRACK_ELSET") if tube_inst else None
        fold_set=find_set(tube_inst.elementSets,"R71_FOLD_OUTER_TRACK_ELSET") if tube_inst else None
        rows=[]; hist={}; fold_colors=[]; inner_colors=[]
        for rn,reg in step.historyRegions.items():
            for key,h in reg.historyOutputs.items():
                ku=key.upper()
                if ku in ("ALLIE","ALLAE","ALLKE","ALLWK","PCAV","CVOL","CTEMP","CMASS","MINFL"):
                    if ku not in hist or "ASSEMBLY" in rn.upper():
                        hist[ku]=[(float(t),float(v)) for t,v in h.data]
        for i,fr in enumerate(step.frames):
            row={"frame":i,"time_s":float(fr.frameValue)}; fo=fr.fieldOutputs
            for key in ("S","LE","PEEQ","CPRESS","CDISP","U"): row[key+"_available"]=key in fo
            if "S" in fo:
                sv=fo["S"].getSubset(region=all_membrane).values if all_membrane is not None else fo["S"].values
                q=[float(v.minPrincipal) for v in sv if hasattr(v,"minPrincipal")]
                row["S_min_principal_min_MPa"]=min(q) if q else None
                if fold_set is not None:
                    fq=[float(v.minPrincipal) for v in fo["S"].getSubset(region=fold_set).values if hasattr(v,"minPrincipal")]
                    row["fold_S_min_principal_min_MPa"]=min(fq) if fq else None
            if "PEEQ" in fo:
                pv=fo["PEEQ"].getSubset(region=all_membrane).values if all_membrane is not None else fo["PEEQ"].values
                q=[float(v.data) for v in pv]
                row["PEEQ_max"]=max(q) if q else None
                row["PEEQ_status"]="N/A (hyperelastic-only proxy; no plastic strain expected)" if not q else "available but not constitutive acceptance metric"
            else:
                row["PEEQ_max"]=None
                row["PEEQ_status"]="N/A (hyperelastic-only proxy; no plastic strain expected)"
            if "CPRESS" in fo:
                q=[float(v.data) for v in fo["CPRESS"].values]
                row["CPRESS_max_MPa"]=max(q) if q else None
            if "CDISP" in fo:
                q=[max(components(v.data)) for v in fo["CDISP"].values]
                row["CDISP_max_abs_mm"]=max(q) if q else None
            if "U" in fo:
                uv=fo["U"].values; q=[float(v.data[0]) for v in uv]
                row["U1_min_signed_mm"]=min(q) if q else None
                row["U1_max_signed_mm"]=max(q) if q else None
                tv=fo["U"].getSubset(region=tipset).values if tipset is not None else []
                tq=[float(v.data[0]) for v in tv]
                row["tip_U1_min_signed_mm"]=min(tq) if tq else None
                row["tip_U1_max_signed_mm"]=max(tq) if tq else None
            collect_color_rows(fr,fold_set,fold_colors)
            collect_color_rows(fr,inner_set,inner_colors)
            rows.append(row)
        ke=max_ratio(hist.get("ALLKE",[]),hist.get("ALLIE",[]))
        ae=max_ratio(hist.get("ALLAE",[]),hist.get("ALLIE",[]))
        energy_missing=(ke is None or ae is None)
        positive=[r for r in rows if r.get("tip_U1_max_signed_mm") is not None and r["tip_U1_max_signed_mm"]>0]
        pcav=hist.get("PCAV",[])
        onset_p=interp(pcav,positive[0]["time_s"])*1000.0 if positive and pcav else None
        cmass=hist.get("CMASS",[])
        mass_change=None
        if len(cmass)>1 and abs(cmass[0][1])>1e-15:
            mass_change=(cmass[-1][1]-cmass[0][1])/abs(cmass[0][1])
        cvol=hist.get("CVOL",[])
        cvol_ok=bool(cvol) and all(v>0 for _,v in cvol)
        cmass_ok=bool(len(cmass)>1) and all(cmass[i+1][1]>=cmass[i][1]-1e-12 for i in range(len(cmass)-1)) and cmass[-1][1]>cmass[0][1]
        pcav_start=pcav[0][1] if pcav else None
        # Abaqus PCAV is gauge pressure. Absolute pressure = ambient + PCAV.
        pcav_start_ok=pcav_start is not None and abs(pcav_start)<=1e-5
        pcav_rises=bool(len(pcav)>1) and pcav[-1][1]>pcav[0][1]
        pcav_start_absolute_MPa=(pcav_start+0.101325) if pcav_start is not None else None
        gas_history_ok=cvol_ok and cmass_ok and pcav_start_ok and pcav_rises
        if energy_missing:
            status="FAIL_MISSING_ENERGY_HISTORY"
        elif not gas_history_ok:
            status="FAIL_GAS_HISTORY_CHECK"
        elif ke>=.05 or ae>=.05:
            status="FAIL_ENERGY_GATE"
        else:
            status="PASS_ENERGY_AND_GAS_GATES"
        result={"parameter_version":"v0.3","odb":os.path.basename(path),"frames":len(rows),"status":status,
            "max_ALLKE_ALLIE":ke,"max_ALLAE_ALLIE":ae,
            "quasi_static_pass":bool(not energy_missing and gas_history_ok and ke<.05 and ae<.05),
            "preferred_below_2pct":bool(not energy_missing and gas_history_ok and ke<.02 and ae<.02),
            "energy_missing_means_fail":True,
            "PEEQ_status":"N/A (hyperelastic-only proxy; absence is expected and is not a failure)",
            "CVOL_positive_all_frames":cvol_ok,"CMASS_monotonic_increase":cmass_ok,
            "PCAV_initial_gauge_MPa":pcav_start,"PCAV_initial_absolute_MPa":pcav_start_absolute_MPa,
            "PCAV_starts_at_zero_gauge":pcav_start_ok,"PCAV_total_pressure_starts_at_ambient_0.101325MPa":pcav_start_absolute_MPa is not None and abs(pcav_start_absolute_MPa-0.101325)<=1e-5,
            "PCAV_rises":pcav_rises,
            "gas_history_gate_pass":gas_history_ok,
            "tip_progression_mm":positive[-1]["tip_U1_max_signed_mm"] if positive else 0.0,
            "first_positive_tip_time_s":positive[0]["time_s"] if positive else None,
            "onset_pressure_kPa_gauge":onset_p,"CMASS_fractional_change":mass_change,
            "CMASS_fractional_change_is_gas_inflow_not_mass_scaling":True,
            "mass_scaling_added_mass":"not applied by generator; verify .sta/.msg",
            "inner_wall_tracking_set_found":inner_set is not None,
            "fold_outer_tracking_set_found":fold_set is not None,
            "fold_tracking_is_bounding_box_envelope_not_verified_exact_180deg_locus":True,
            "min_principal_stress_scope":"R71_ALL_MEMBRANE_ELSET when present; otherwise whole model",
            "history":hist,"field_rows":rows}
        stem=os.path.splitext(path)[0]
        with open(stem+"_R71_post.json","w") as f: json.dump(result,f,indent=2)
        with open(stem+"_R71_fields.csv","w") as f:
            keys=sorted(set(k for r in rows for k in r))
            w=csv.DictWriter(f,fieldnames=keys); w.writeheader(); w.writerows(rows)
        for name,data in (("fold_color",fold_colors),("inner_wall_color",inner_colors)):
            if data:
                keys=sorted(set(k for r in data for k in r))
                with open(stem+"_R71_"+name+".csv","w") as f:
                    w=csv.DictWriter(f,fieldnames=keys); w.writeheader(); w.writerows(data)
        print(json.dumps({k:v for k,v in result.items() if k not in ("history","field_rows")},indent=2))
        if energy_missing:
            raise RuntimeError("FAIL: ALLKE/ALLIE or ALLAE/ALLIE history missing; not quasi-static pass")
        if not gas_history_ok:
            raise RuntimeError("FAIL: require CVOL>0, monotonically increasing CMASS, PCAV initial gauge pressure 0.0 MPa (total absolute 0.101325 MPa), and rising PCAV")
        if not gas_history_ok:
            raise RuntimeError("FAIL: require CVOL>0, monotonically increasing CMASS, and PCAV initial absolute pressure 0.101325 MPa")
    finally: odb.close()
if __name__=="__main__": main()
