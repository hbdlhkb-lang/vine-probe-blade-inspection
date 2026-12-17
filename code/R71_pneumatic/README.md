# R71 Pneumatic Eversion — v0.3 / C3 dual-review revision

This is a source-code and handoff revision only. No Abaqus or OpenModelica run is claimed.
N5 lower-skin wall sliding remains the primary path; suspended cantilever is comparison only.
No tip payload, no retraction model, no 1 m claim, and no 18–50 m full-length prediction.
Use off-the-shelf components, standard parts and 3D-printed fixtures; no custom parts.

## C3 changes

- Unified frame: X=axial, Y=blade height, Z=blade width. Lower skin is Y=-(R+0.30 mm);
  webs are Z=±half_width. R70 tube axis is X and gravity is -Y. Fixed a real bug in the
  left-web generator: its Z coordinate was an unbound variable. Generator now writes a JSON
  assembly-frame report; builder writes R71_initial_assembly_check.json. The nominal gap is
  0.30 mm (tube bottom Y=-24.25 mm, skin Y=-24.55 mm), not literal zero-clearance contact.
- Explicit duration is configurable (0.3/1.0/3.0 s). Default builder duration is 3.0 s
  (6.9x mapping of the 20.7 s source); 0.3 s (69x) is retained only as a comparison case,
  not the default or a physical pump-flow prediction. 1.0 s is 20.7x. All are numerical
  time mappings; formal physical pump transient results require a real-time/near-real-time
  Standard or otherwise calibrated analysis. Compare the three Explicit durations and require
  ALLKE/ALLIE<5% and ALLAE/ALLIE<5% (prefer each <2%) before calling any case quasi-static.
- The Modelica mobility closure is explicitly first-order and system-level only. Parameter
  growthMobility remains 1e-5 m/(s Pa), with 0.5x/1x/2x sensitivity exposed; it is not a
  measured constitutive law and not bidirectional strong coupling. Replace with bench v(p).
- Abaqus uses the Celsius input scale with ABSOLUTE ZERO=-273.15: OpenModelica stays in K,
  293.15 K is passed to Abaqus as 20.0 degC. Gas constants remain R=8314 N mm/(mol K),
  MW=2.897e-5 tonne/mol, pressure in MPa, mass flow in tonne/s. Fluid behavior remains
  official *FLUID BEHAVIOR, NAME=... + *MOLECULAR WEIGHT; do not add TYPE=GAS/IDEALGAS.
- Extractor marks PEEQ N/A for the hyperelastic-only proxy. It hard-fails if energy history is
  missing, if CVOL is not positive, if CMASS does not increase monotonically, or if PCAV does
  not start at 0.101325 MPa absolute. These are runtime acceptance gates, not already-passed
  results.

## Frozen parameters (not changed by C3)

Ø50 nominal / Ø48.5 natural / R=24.25 mm; membrane thickness 0.12 mm; gauge working pressure
13.79 kPa; ambient absolute pressure 101.325 kPa; working absolute pressure 115.115 kPa;
Neo-Hookean isotropic effective proxy C10=50.3 MPa, D10=0; elastic contrast E=208 MPa,
nu=0.35 (nu=0.45 sensitivity); density 1417 kg/m3. No plastic yield segment. 1034 Pa is not
an eversion threshold. Literature vine growth pressure 11.5–23.7 kPa is context only.
Friction scan remains {0, 0.20, 0.30, 0.40, 0.80}; all numeric physical/material parameters
from the frozen R71 v0.3 set are retained.

## Coordinates and station geometry

- X=axial (R70 revolve axis); Y=blade height and gravity -Y; Z=blade width.
- 18 m: half-width 269.5 mm (webs Z=±269.5), half-height 1625 mm; clear 539×3250 mm.
- 50 m: half-width 274.6 mm (webs Z=±274.6), half-height 476.5 mm; clear 549.2×953 mm.
- Lower skin Y=-(24.25+0.30)=-24.55 mm; tube centre Y=0, bottom Y=-24.25 mm.
- WorkBuddy must open the generated wall include and R71_initial_assembly_check.json and confirm
  lower skin lies beneath the tube and gravity points toward -Y before any solver submission.
- The station cross-sections are rectangular local approximations, not imported blade CAD.
  Web thickness/skin thickness are modelling assumptions; geometry source is the R02 structured
  station table and 2SW INP node-coordinate inspection.

## Gas circuit and provisional closure

OpenModelica uses a 1.5 L chamber, D=50 mm, Thomas 1620 pump curve
Q(p)=max(0,16.5−11.25·p_bar) L/min, ideal-gas mass/energy balance and dV/dt=A·v_growth.
Pump Q(p) is labelled direct datasheet value. Ambient reference density is used to convert
volumetric flow to mass flow; confirm the pump datasheet's reference conditions.
Growth onset at 13.79 kPa gauge and mobility 1e-5 m/(s Pa) are provisional system-level
numerical closures. Mobility multipliers 0.5, 1.0, 2.0 are exposed in
simulate_R71_mobility_sensitivity.mos; all must be compared and later replaced by measured v(p).

The source gas history is 20.7 s. The Explicit mapping options are:
| Explicit duration | Time mapping | mdot multiplier before ramp correction |
|---:|---:|---:|
| 0.3 s | 69.0x | 69.0x |
| 1.0 s | 20.7x | 20.7x |
| 3.0 s | 6.9x | 6.9x |

The transformed mass-flow history is numerically accelerated and ramp-corrected to preserve
integrated injected mass. It is not the physical pump curve at those accelerated timestamps.
Default is 3.0 s, not 0.3 s. Do not describe any accelerated Explicit curve as measured or
physical pump delivery. Formal physical transient results require a real-time or near-real-time
analysis; this C3 pass does not rebuild the model in Abaqus/Standard.

## Abaqus ideal-gas convention

- N-mm-tonne-s: pressure MPa (=N/mm²), mass tonne, time s, length mm.
- Universal gas constant 8314 N·mm/(mol·K); molecular weight 2.897e-5 tonne/mol.
- *PHYSICAL CONSTANTS uses ABSOLUTE ZERO=-273.15 because Abaqus input temperatures are
  Celsius in this deck. 20.0 degC corresponds to 293.15 K. OpenModelica data and exporter
  remain in Kelvin; the patcher performs K→degC for Abaqus temperature input.
- Ambient absolute pressure 0.101325 MPa; initial fluid pressure is 0.0 gauge. Abaqus PCAV is gauge pressure: raw PCAV must start at 0.0 MPa gauge and rise; total absolute pressure = 0.101325 MPa ambient + PCAV, so absolute pressure starts at 0.101325 MPa and rises.
- One actuation only: one *FLUID INFLATOR mass-flow path. No competing *FLUID PRESSURE,
  *FLUID FLUX or DOF-8 pressure boundary.
- Official ideal-gas syntax is *FLUID BEHAVIOR, NAME=R71_IDEAL_AIR plus *MOLECULAR WEIGHT; cavity is explicitly ADIABATIC.
  Do not write TYPE=GAS or IDEALGAS on *FLUID BEHAVIOR.
  SIMULIA references:
  - https://docs.software.vt.edu/abaqusv2025/English/SIMACAEKEYRefMap/simakey-r-fluidbehavior.htm
  - https://docs.software.vt.edu/abaqusv2026/English/SIMACAEANLRefMap/simaanl-c-fluidcavities.htm
  - https://docs.software.vt.edu/abaqusv2026/English/SIMACAEKEYRefMap/simakey-r-fluidcavity.htm
  - https://docs.software.vt.edu/abaqusv2026/English/SIMACAEKEYRefMap/simakey-r-fluidinflatorproperty.htm
  - https://docs.software.vt.edu/abaqusv2026/English/SIMACAEANLRefMap/simaanl-c-fluidinflator.htm

## Source classifications and retained review fields

- Friction: TPU/GFRP industry proxy informed by ASTM D1894-type friction data; vine literature
  coefficient 0.31–0.34; TPU self-friction approx. 0.84. These are industry/literature proxies,
  not project measurements. Retain static proxy 0.3–0.5 and dynamic proxy 0.2–0.4 for review;
  actual friction must be measured. The five friction scan levels remain unchanged.
- Geometry: R02 structured geometry table and 2SW INP node-coordinate inspection are model
  measurements; wall thickness remains an explicit geometry assumption.
- Effective density 1417 kg/m3: converted from TPU-coated nylon datasheet areal density and
  nominal thickness; not a direct bulk-density measurement.
- nu=0.45 is a literature estimate and remains a sensitivity case.
- Thomas 1620 pump curve is labelled direct datasheet value, not “as transcribed”.
- Retained Y-direction lower sensitivity range: 6.9–11.5 kPa.
- Backup pump candidate: KNF NMP850 HP, approx. 6.5–7 L/min at 13.79 kPa; candidate only,
  confirm datasheet curve and bench performance before selection.
- Numerical-assumption labels: 300 mm segment, 90 mm inner tail, 69x/0.3 s historical
  acceleration reference, and mu=0 frictionless comparison. Mobility remains a provisional
  numerical closure as stated above.

## WorkBuddy commands — run from repository root

### 1) Generate nominal 20.7 s OpenModelica gas history

~~~bash
cd code/R71_pneumatic/openmodelica
omc simulate_R71.mos
python export_gas_boundary.py R71GasCircuit_res.csv R71_gas_boundary.csv
~~~

### 2) Run mobility sensitivity (0.5x / 1x / 2x)

~~~bash
omc simulate_R71_mobility_sensitivity.mos
python export_gas_boundary.py R71GasCircuit_mob0p5_res.csv R71_gas_boundary_mob0p5.csv
python export_gas_boundary.py R71GasCircuit_mob1p0_res.csv R71_gas_boundary_mob1p0.csv
python export_gas_boundary.py R71GasCircuit_mob2p0_res.csv R71_gas_boundary_mob2p0.csv
~~~

### 3) Generate decks for duration sensitivity

From code/R71_pneumatic/openmodelica:
~~~bash
cd ../abaqus
abaqus cae noGUI=build_r71_from_r70.py -- --station 18m --mesh 2 --duration-s 0.3
abaqus cae noGUI=build_r71_from_r70.py -- --station 18m --mesh 2 --duration-s 1.0
abaqus cae noGUI=build_r71_from_r70.py -- --station 18m --mesh 2 --duration-s 3.0
abaqus cae noGUI=build_r71_from_r70.py -- --station 50m --mesh 2 --duration-s 3.0
abaqus cae noGUI=build_r71_from_r70.py -- --station 18m --mesh 4 --duration-s 3.0
abaqus cae noGUI=build_r71_from_r70.py -- --station 50m --mesh 4 --duration-s 3.0
~~~

Each build exports and patches five friction decks; it does not submit a solver job.
For a full station/mesh duration matrix, repeat 0.3/1.0/3.0 s for the other three station/mesh
combinations. Default duration if omitted is 3.0 s.

### 4) Inspect and run the first comparison case only after reviewing the INP

~~~bash
cd work_18m_m2.0
# First inspect R71_initial_assembly_check.json and R71_18m_T3.00s_mu0.20.inp.
abaqus job=R71_18m_T3.00s_mu0.20 input=R71_18m_T3.00s_mu0.20.inp cpus=4 interactive
abaqus python ../extract_r71_odb.py R71_18m_T3.00s_mu0.20.odb
cd ../..
python plot_r71_results.py --gas openmodelica/R71_gas_boundary.csv --fields abaqus/work_18m_m2.0/R71_18m_T3.00s_mu0.20_R71_fields.csv --post abaqus/work_18m_m2.0/R71_18m_T3.00s_mu0.20_R71_post.json
~~~

Repeat same station/mesh/friction case at T=0.3 and 1.0 s and compare energy ratios, progression,
PCAV, CVOL and CMASS. Run the other four friction values only after the first deck passes review.
Elastic contrast E=208 MPa, nu=0.45 remains a separate sensitivity, generated with
patch_r70_deck.py --elastic-contrast --nu 0.45 and inspected before submission.

## Mandatory runtime acceptance (must be checked, not assumed)

1. Assembly: X axial, Y height, Z width; lower skin Y=-24.55 mm; tube bottom Y=-24.25 mm;
   gravity -Y; left and right webs Z=±half-width. Confirm lower skin is the support face.
2. Cavity: exactly one closed fluid cavity with retained REF NODE and SURFACE, four distinct
   boundary faces and CHECK NORMALS=YES passing.
3. Actuation: one Fluid Inflator at the cavity RP; no competing DOF-8, *FLUID PRESSURE or
   *FLUID FLUX. Inspect all generated INP files.
4. Gas thermodynamics: confirm R=8314, MW=2.897e-5 tonne/mol, ABSOLUTE ZERO=-273.15 and
   20.0 degC input (equivalent to 293.15 K). Confirm no mixed Kelvin/Celsius input.
5. History: CVOL>0 throughout; CMASS monotonically increases; PCAV starts at 0.0 MPa gauge and rises; derived total absolute pressure starts at 0.101325 MPa. Extractor hard-fails if any of these conditions is not met.
6. Dynamics: ALLKE/ALLIE<5% and ALLAE/ALLIE<5% (prefer both <2%) for each duration. Missing
   energy history is FAIL. Check .sta/.msg for mass-scaling added mass <1–2%; do not confuse
   CMASS gas mass with mass-scaling added mass.
7. PEEQ is N/A for the hyperelastic-only effective proxy; its absence is not a failure.
   CPRESS, S minimum principal, LE and inner-wall/fold-envelope contours remain outputs.
8. Fold set is a bounding-box envelope, not a verified exact 180° fold trace; inspect ODB.
9. Growth mobility, friction, pump reference-density conversion, and isotropic effective material
   proxy require bench/datasheet validation. Coupling is one-way, not strong two-way.

## Output files

- R71_gas_boundary.csv and mobility sensitivity CSVs.
- R71_*_T*.inp decks; r71_walls_<station>.inc and matching .json orientation summary.
- R71_initial_assembly_check.json in each Abaqus work folder.
- *_R71_post.json, *_R71_fields.csv, *_R71_fold_color.csv, *_R71_inner_wall_color.csv.
- plot_r71_results.py PNG plots.

R70 source and parameter files are not modified. No Abaqus or OpenModelica execution was performed
for this C3 pass. This repository is not validated until WorkBuddy runtime checks and bench evidence
pass. Do not describe reused official/open-source components as self-developed.
