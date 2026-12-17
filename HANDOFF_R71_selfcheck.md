# HANDOFF R71 C1 — self-check and repair
Date: 2026-12-17
Base revision: a07756cd18aa628666938c5784514215f18228d8
Scope: static source/keyword review and repository edits only. No Abaqus or OpenModelica execution was performed.

## Verdict summary

| # | Check | Verdict | Evidence / remaining boundary |
|---|---|---|---|
| 1 | Parameter consistency | **已修** | Frozen R71 JSON and generated work-folder snapshot now agree on pressure, radius, film, Neo-Hookean constants, elastic contrast, and no plasticity/no 1 m target. |
| 2 | Abaqus keyword / cavity / contact | **已修（静态）** | Correct official ideal-gas keyword form; pressure/flux alternatives removed; DOF-8 rows stripped; reference node/surface and CHECK NORMALS retained; four-face source guard, S4R ENHANCED, IP_Self/IP_Wall checks. Actual CAE export, cavity closure and normals still require WorkBuddy runtime inspection. |
| 3 | OpenModelica gas circuit / units | **已修** | Pump curve, 1.5 L chamber, dV/dt chain, pressure references, CSV SI validation, kg/s→tonne/s conversion, 69× time scaling and ramp-weighted mass correction are explicit. |
| 4 | ODB postprocessing / gates | **已修（数据提取）** | Energy ratios, CPRESS, membrane Min Principal, inner-wall and fold-envelope contour CSVs are extracted. Missing energy history now exits FAIL. Fold set is still an approximate envelope, not a verified exact 180° locus. |
| 5 | WorkBuddy command paths | **已修** | Fixed the OpenModelica .mos comment/newline defect; builder now selects the known CAE INP filename and verifies five output decks. Commands below were path-audited, not executed. |
| 6 | Scope honesty | **已核对并修正快照** | N5 remains primary; no tip payload, no retraction, no 1 m/full-length claim, no “validated” wording. The 20.7→0.3 s mapping and growth mobility remain explicitly provisional. |

## 1. Parameter consistency — 已修

Confirmed the R71 v0.3 snapshot:
- Gauge working pressure 13.79 kPa + ambient absolute pressure 101.325 kPa = 115.115 kPa absolute.
- Tube natural radius R=24.25 mm; nominal diameter 50 mm / natural diameter 48.5 mm.
- Membrane thickness 0.12 mm.
- Main constitutive law: isotropic effective Neo-Hookean proxy, C10=50.3 MPa, D10=0.
- Elastic contrast: E=208 MPa, nu=0.35; nu=0.45 sensitivity remains an option.
- Plastic yield is null; no plastic material segment is generated. 1034 Pa is explicitly rejected and is not used as an onset criterion.

Repair: build_r71_from_r70.py previously copied the R70 constitutive sigma_y=10 MPa and 1 m target into its generated work-folder v1_params.json even though the CAE material override was hyperelastic. It now overwrites the constitutive snapshot as hyperelastic-only, sets C10/D10, clears the plastic yield value, and removes the stale L_target_m field. The R70 source and R70 parameter file remain unchanged.

## 2. Abaqus keyword / cavity / contact — 已修（静态）

### Ideal-gas keyword form

The valid keyword structure used by the patcher is:
- *FLUID BEHAVIOR, NAME=R71_IDEAL_AIR
- *MOLECULAR WEIGHT followed by 2.897e-5 tonne/mol
- *FLUID CAVITY with BEHAVIOR=R71_IDEAL_AIR, REF NODE, SURFACE, AMBIENT PRESSURE=0.101325 MPa, CHECK NORMALS=YES
- *PHYSICAL CONSTANTS with universal gas constant 8314 N mm/(mol K) and absolute zero 0 K.

The code intentionally does not invent a TYPE=GAS or IDEALGAS parameter on *FLUID BEHAVIOR. SIMULIA documents *FLUID BEHAVIOR with NAME and the ideal-gas molecular weight as a separate *MOLECULAR WEIGHT option. Sources:
- https://docs.software.vt.edu/abaqusv2025/English/SIMACAEKEYRefMap/simakey-r-fluidbehavior.htm
- https://docs.software.vt.edu/abaqusv2026/English/SIMACAEANLRefMap/simaanl-c-fluidcavities.htm
- https://docs.software.vt.edu/abaqusv2026/English/SIMACAEKEYRefMap/simakey-r-fluidcavity.htm

### Single actuation path

patch_r70_deck.py now removes:
- *FLUID PRESSURE blocks;
- *FLUID FLUX blocks;
- every *BOUNDARY data row prescribing DOF 8.

It then inserts exactly one *FLUID INFLATOR with TYPE=TEMPERATURE AND MASS property data and a mass-flow amplitude. It fails if a competing pressure/flux keyword or DOF-8 row remains. SIMULIA documents the temperature/mass data columns and MASS FLOW AMPLITUDE activation:
- https://docs.software.vt.edu/abaqusv2026/English/SIMACAEKEYRefMap/simakey-r-fluidinflatorproperty.htm
- https://docs.software.vt.edu/abaqusv2026/English/SIMACAEANLRefMap/simaanl-c-fluidinflator.htm

### Cavity closure and contact

- REF NODE and SURFACE are read from the CAE-exported cavity line and retained in the patched cavity line; CHECK NORMALS=YES is forced. The patcher also enforces the required empty data line for a 3D *FLUID CAVITY block.
- The R70 source still defines four distinct cavity faces (inner tail, inner fold, tail cap, root seal) and checks that the four findAt selections resolve to four unique faces. The builder now has a static guard against a changed/three-face source structure.
- This is not a substitute for running the 300 mm CAE geometry. WorkBuddy must confirm the four faces remain nondegenerate and closed and that the Abaqus normal check passes.
- S4R tube elements request hourglassControl=ENHANCED.
- Both IP_Self and IP_Wall definitions are required by the patcher. Each station build produces five friction decks, and the patcher checks the new blade-wall surface and contact properties.
- Rigid wall shell normals are oriented outward from the cavity; the contact surface is now explicitly the cavity-facing SNEG side. This corrects the earlier SPOS-side selection. The deck validator checks that the SNEG surface declaration survives.

Static checks do not establish that assembly-level S4R elements, rigid-body definitions, shell sections, and General Contact assignments are accepted by the installed Abaqus release.

## 3. OpenModelica gas circuit and unit chain — 已修

- Thomas 1620 pump curve: Q(p)=max(0, 16.5 − 11.25·p_bar) L/min.
- Initial chamber volume 1.5 L; vine nominal diameter 50 mm; A=pi·D²/4.
- The model defines V_vine=A·growthLength and dV/dt=A·v_growth, with mass and adiabatic energy balance.
- Growth-onset closure is now 13.79 kPa gauge. growthMobility=1e-5 m/(s Pa) remains a provisional numerical closure, not measured v(p).
- Export CSV validates finite values, nonnegative flow/velocity, positive absolute pressure and Kelvin temperature, strictly increasing time, and p_abs−p_gauge=101325 Pa.
- CSV carries mdot_kg_s and mdot_tonne_s; the exporter verifies tonne/s=kg/s÷1000. Abaqus patching uses tonne/s.
- OpenModelica uses SI (Pa, kg, m, s, K; R_air=287.05 J/(kg K)). Abaqus uses N-mm-tonne-s (MPa=N/mm², MW=2.897e-5 tonne/mol, universal R=8314 N mm/(mol K), T in K, mdot in tonne/s).
- The 20.7 s source history maps to 0.3 s Explicit time, factor 69. Mass flow is multiplied by 69. A numerical integral of the piecewise-linear source flow times the Smooth Step ramp is used to correct the 0.003 s startup ramp and preserve integrated mass. This is a quasi-static equivalent, not real-time transient equivalence.
- Inflator inlet temperature is fixed at 293.15 K as an explicit ambient-inlet assumption; it is not confused with the OpenModelica cavity bulk temperature.

## 4. ODB postprocessing and acceptance gates — 已修（数据提取）

extract_r71_odb.py now:
- computes max(ALLKE/ALLIE) and max(ALLAE/ALLIE), interpolating the denominator to numerator history times;
- writes status PASS_ENERGY_GATE / FAIL_ENERGY_GATE / FAIL_MISSING_ENERGY_HISTORY;
- raises a nonzero failure if either energy ratio cannot be calculated because required history is absent;
- extracts CPRESS maximum and membrane minimum principal stress using S.minPrincipal;
- extracts signed axial tip displacement without abs() or vector-magnitude substitution;
- writes combined per-element/per-integration-point contour CSVs for the inner-wall tracking set and fold-region tracking set, including S minimum principal, LE components and PEEQ where available.

PEEQ may legitimately be absent for a hyperelastic-only model. The fold tracking set is still a bounding-box envelope around the fold, not a mesh-verified exact 180-degree fold trace. WorkBuddy must inspect the ODB and contour CSVs before calling it fold-line coloring. The plotting script refuses to draw missing energy ratios as zero.

SIMULIA lists PCAV, CVOL, CTEMP, CMASS and MINFL as history variables for fluid cavities/inflators:
https://docs.software.vt.edu/abaqusv2026/English/SIMACAEOUTRefMap/simaout-c-exp-nodalvariables.htm

## 5. WorkBuddy command paths — 已修（路径静态复核）

From repository root:

~~~bash
cd code/R71_pneumatic/openmodelica
omc simulate_R71.mos
python export_gas_boundary.py R71GasCircuit_res.csv R71_gas_boundary.csv

cd ../abaqus
abaqus cae noGUI=build_r71_from_r70.py -- --station 18m --mesh 2
abaqus cae noGUI=build_r71_from_r70.py -- --station 50m --mesh 2
abaqus cae noGUI=build_r71_from_r70.py -- --station 18m --mesh 4
abaqus cae noGUI=build_r71_from_r70.py -- --station 50m --mesh 4

cd work_18m_m2.0
abaqus job=R71_18m_mu0.20 input=R71_18m_mu0.20.inp cpus=4 interactive
abaqus python ../extract_r71_odb.py R71_18m_mu0.20.odb
cd ../..
python plot_r71_results.py --gas openmodelica/R71_gas_boundary.csv --fields abaqus/work_18m_m2.0/R71_18m_mu0.20_R71_fields.csv --post abaqus/work_18m_m2.0/R71_18m_mu0.20_R71_post.json
~~~

Path audit:
- The OpenModelica commands run in code/R71_pneumatic/openmodelica and produce the CSV consumed by the builder.
- From that directory, cd ../abaqus lands in code/R71_pneumatic/abaqus. The builder resolves R70 sources relative to its own script and uses the gas CSV path relative to its own script.
- Work folders are work_<station>_m<mesh>, e.g. work_18m_m2.0. The known CAE source deck is F3Full360Fluid.inp; builder no longer counts every .inp file in a reused work folder. The generated copy also replaces stale R70 100 mm scope wording with the R71 300 mm local-segment boundary.
- From work_18m_m2.0, ../extract_r71_odb.py is the correct extractor path. cd ../.. returns to code/R71_pneumatic, where the plotting paths in the command resolve.
- Elastic contrast patch command is run from code/R71_pneumatic/abaqus/work_18m_m2.0 and uses ../../openmodelica/R71_gas_boundary.csv.

The .mos file had a literal escaped newline on its first line, which caused loadModel(Modelica) to remain part of the comment. This is fixed. Commands have been checked against repository paths and code flow only; no command has been run here.

## 6. Scope honesty — 已核对

Across the R71 parameter snapshot, README and handoff:
- N5 lower-wall sliding is the primary line; cantilever is comparison only.
- No tip payload / camera load is included in this structural model.
- No retraction model or retraction result is included.
- No 1 m validation claim, no 1 m extrapolation, and no full 18–50 m blade-length prediction.
- No statement that the model is validated or experimentally verified.
- R70 source and parameter files are reused but not modified; official SIMULIA and OpenModelica features are not claimed as self-developed.
- 1034 Pa is not used as an eversion threshold.
- The 20.7 s→0.3 s compression factor 69 is explicitly a quasi-static numerical mapping.
- growthMobility=1e-5 m/(s Pa) is explicitly provisional and requires bench calibration.
- Pump inlet temperature 293.15 K and reference-density conversion are assumptions requiring datasheet/bench confirmation.

## Files changed in C1

- code/R71_pneumatic/r71_params_v0_3.json
- code/R71_pneumatic/README.md
- code/R71_pneumatic/plot_r71_results.py
- code/R71_pneumatic/openmodelica/R71GasCircuit.mo
- code/R71_pneumatic/openmodelica/export_gas_boundary.py
- code/R71_pneumatic/openmodelica/simulate_R71.mos
- code/R71_pneumatic/abaqus/build_r71_from_r70.py
- code/R71_pneumatic/abaqus/patch_r70_deck.py
- code/R71_pneumatic/abaqus/generate_real_cavity_walls.py
- code/R71_pneumatic/abaqus/extract_r71_odb.py
- code/R71_pneumatic/abaqus/r71_gas_inflator_template.inp
- HANDOFF_R71_selfcheck.md

## Residual risks / WorkBuddy no-go checklist

1. No Abaqus or OpenModelica execution was performed in C1. Python/CAE API calls, keyword parsing, solver behavior and generated ODB are not validated.
2. Confirm the R70 four-face cavity remains closed and nondegenerate after the 300 mm segment transformation; confirm CHECK NORMALS=YES passes.
3. Confirm assembly-level S4R wall elements, *SHELL SECTION scope, rigid-body reference nodes, contact surface side SNEG, and General Contact inclusion are accepted by the actual Abaqus version.
4. Confirm all five mu decks for both stations retain IP_Self, IP_Wall, R71_BLADE_WALLS, one inflator, no DOF-8 pressure boundary and no *FLUID FLUX.
5. Confirm generated fold/inner tracking sets are nonempty and inspect their physical coverage. Fold set is an envelope, not a proven 180-degree locus.
6. Confirm ALLKE/ALLIE and ALLAE/ALLIE exist and meet <5% (prefer <1–2%); confirm .sta/.msg added mass due to mass scaling remains <1–2%. Do not confuse CMASS gas inflow with mass-scaling added mass.
7. Growth mobility, pump volumetric-flow reference density, inflator inlet temperature, friction coefficients, and membrane isotropic effective material proxy require bench/data-sheet validation.
8. The one-way OpenModelica→Abaqus boundary transfer is not bidirectional strong coupling. The 0.3 s Explicit run is not a real-time response prediction.

Do not call the model validated until the above checks pass and physical bench evidence supports the assumed parameters.
