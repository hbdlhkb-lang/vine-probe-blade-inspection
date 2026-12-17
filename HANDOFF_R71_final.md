# HANDOFF R71 Final — C3 dual-review adjudication and second repair
Date: 2026-12-17
Base: C1 self-check commit 46903fd0f50d4fe059b77ec99109cf3bc9d7f79d
Scope: repository source edits and static review only. No Abaqus or OpenModelica execution was performed.

## Decision summary

| Review item | C3 result | What changed / what remains |
|---|---|---|
| F1 — coordinate frame conflict | **已改** | One frame now everywhere: X=axial, Y=blade height, Z=blade width. Lower skin Y=-(R+0.30); webs Z=±half-width. Corrected a real unbound-variable bug in left-web Z coordinate. R70 revolve axis is X and its dominant radial gravity component is -Y (R70 tilt also has a small -X component). Builder emits an assembly-check JSON. |
| F2 — fixed 69x time compression | **已改（未重构 Standard）** | Removed hard-coded 0.3 s/69x as the only run. Explicit duration is configurable at 0.3/1/3 s; default is 3 s (6.9x). 0.3 s/69x remains only a sensitivity comparison. Mass-flow acceleration is explicitly labelled numerical, not physical pump flow. All durations must pass energy gates. Formal physical transient prediction still needs Standard real-time/near-real-time or calibrated analysis. |
| C1 — growth mobility | **已改** | Retained 1e-5 m/(s Pa); added 0.5x/1x/2x sensitivity multiplier and runner. Labelled first-order system-level numerical closure, not measured constitutive law, not bidirectional strong coupling; bench v(p) remains required. |
| C2 — gas thermodynamics / runtime audit | **已改（静态与硬门槛）** | One inflator only; DOF-8 / pressure / flux competitors stripped and checked. Ideal gas uses official FLUID BEHAVIOR + MOLECULAR WEIGHT syntax. R=8314, MW=2.897e-5, ABSOLUTE ZERO=-273.15 with Celsius input 20.0 degC (=293.15 K). Extractor now hard-checks CVOL, CMASS, PCAV. Runtime success remains unverified until WorkBuddy executes. |
| C3 — PEEQ | **已改** | PEEQ is no longer requested as an acceptance output for the hyperelastic-only material; extractor records N/A, not missing-data failure. |
| Muse source/annotation item 1 — coordinates | **已改** | JSON, wall generator, builder manifest, README and this handoff use the same X/Y/Z mapping. |
| Muse item 2 — provenance classifications | **已改** | Added friction proxy sources, R02 + 2SW INP geometry evidence, datasheet areal-density conversion, nu=0.45 literature estimate; Thomas 1620 now labelled direct datasheet value. |
| Muse item 3 — retained fields | **已改** | Added Y lower sensitivity [6.9,11.5] kPa, static/dynamic friction proxy ranges, KNF NMP850 HP backup candidate flow. |
| Muse item 4 — numerical assumption labels | **已改** | 300 mm segment, 90 mm inner tail, 69x/0.3 s reference and mu=0 comparison explicitly classified as numerical assumptions. |

## F1 — unified coordinate system and real geometry repair

Unified frame:
- X = blade axial / R70 revolution axis.
- Y = blade height; lower skin is Y=-(R+0.30 mm) = -24.55 mm.
- Z = blade width; side webs at Z=±half_width.
- R70 tube cross-section is in the Y-Z plane; tube centre is (Y,Z)=(0,0), bottom is Y=-24.25 mm. Nominal lower-skin clearance is 0.30 mm.
- R70 gravity is applied as comp1=-g*sin(tilt), comp2=-g*cos(tilt), comp3=0. Therefore -Y is the dominant radial/support direction; the existing tilt introduces a small -X component.

Station dimensions:
- 18m: half-width 269.5 mm, half-height 1625 mm, clear width 539 mm, clear height 3250 mm.
- 50m: half-width 274.6 mm, half-height 476.5 mm, clear width 549.2 mm, clear height 953 mm.

Actual source correction:
- generate_real_cavity_walls.py already generated lower/upper skins at Y and side webs at Z, but the left-web node generator referenced an unbound variable z. It now explicitly uses z=-half_width. Right web remains z=+half_width.
- Shell connectivity keeps outward normals: lower -Y, upper +Y, left -Z, right +Z. Contact surface is the cavity-facing SNEG side.
- The builder continues to reuse the R70 X-axis revolve geometry and its -Y-dominant gravity convention; the legacy R70 wall is displaced outside the new station slice. It inserts the generated four-wall local slice into the exported deck.
- generate_real_cavity_walls.py now writes a matching JSON geometry report. build_r71_from_r70.py writes R71_initial_assembly_check.json with tube bottom, lower/upper skin elevations, web planes, gravity convention and time mapping. WorkBuddy must inspect this file and the generated include before solving.

Verdict: **已改**. This repairs the actual wall geometry generator as well as JSON/documentation; it is not a doc-only axis rename. Still require WorkBuddy to visually inspect the initial assembly in CAE because no CAE execution was performed here.

## F2 — time compression / explicit-duration sensitivity

Abaqus/Standard conversion was **not** reconstructed in C3. Instead:
- build_r71_from_r70.py exposes --duration-s with choices 0.3, 1.0, 3.0; default 3.0 s.
- patch_r70_deck.py exposes --explicit-duration-s and scales the gas history to the selected duration.
- Deck filenames include the duration (for example R71_18m_T3.00s_mu0.20.inp), so different cases do not overwrite one another.
- Source history remains 20.7 s. Mapping and ideal mass-flow acceleration factors are:
  - 0.3 s: 69.0x;
  - 1.0 s: 20.7x;
  - 3.0 s: 6.9x.
- Smooth-step ramp correction is integrated against the actual piecewise-linear source mdot history to preserve total injected mass. This is a numerical accelerated boundary history, **not** the physical Thomas pump curve at the accelerated timestamps.
- 3.0 s is the default compromise for the first Explicit check. It is not a declaration that 6.9x is physically accurate.
- Compare T=0.3/1.0/3.0 s on the same station, mesh and friction level. Every case must have max(ALLKE/ALLIE)<5% and max(ALLAE/ALLIE)<5%; preferred <2%. If a case fails, do not call it quasi-static and do not promote it as a physical pump result.
- Formal physical transient conclusions remain conditional on a real-time/near-real-time Standard run or a separately validated acceleration method. No 69x flow is to be labelled “real pump flow”.

Verdict: **已改（接口与敏感性已提供；Standard 未重构）**.

## C1 — growth mobility sensitivity

- Keep growthMobility=1e-5 m/(s Pa), with new growthMobilityScale parameter.
- Sensitivity multipliers are 0.5, 1.0 and 2.0. New runner: code/R71_pneumatic/openmodelica/simulate_R71_mobility_sensitivity.mos.
- Description is now “first-order system-level numerical closure”; it is not measured TPU/nylon constitutive behaviour, not an experimentally established v(p), and not bidirectional strong coupling.
- Bench v(p) measurement must replace the closure before treating growth speed as predictive.

Verdict: **已改**. The numerical mobility value itself is unchanged.

## C2 — single inflator, gas units and runtime history checks

### Keyword and unit contract

- One and only one *FLUID INFLATOR is inserted.
- patch_r70_deck.py strips *FLUID PRESSURE, *FLUID FLUX and DOF-8 boundary rows; it rejects a remaining competing pressure/flux keyword and checks exactly one inflator.
- Official Abaqus ideal-gas form remains *FLUID BEHAVIOR, NAME=R71_IDEAL_AIR plus *MOLECULAR WEIGHT. Do not add TYPE=GAS or IDEALGAS to *FLUID BEHAVIOR.
- N-mm-tonne-s: universal R=8314 N·mm/(mol·K); MW=2.897e-5 tonne/mol; pressure MPa; mass tonne; flow tonne/s.
- ABSOLUTE ZERO=-273.15 is used with the Celsius input scale in the Abaqus deck. The Modelica/export CSV remains Kelvin; patcher converts 293.15 K to 20.0 degC for the initial cavity temperature and Fluid Inflator table. Do not pass 293.15 as Celsius.
- Ambient absolute pressure is 0.101325 MPa; initial fluid pressure is 0.0 gauge. Important correction to the requested check: official Abaqus defines PCAV as hydrostatic fluid **gauge** pressure. Therefore raw PCAV must start at 0.0 MPa gauge and rise; total absolute pressure is ambient + PCAV, so it starts at 0.101325 MPa absolute and rises. The extractor enforces this gauge/absolute relationship. Do not compare raw PCAV directly with 0.101325 MPa.

SIMULIA references:
- PCAV is explicitly documented as gauge pressure; total pressure = ambient + PCAV: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEOUTRefMap/simaout-c-exp-nodalvariables.htm
- Fluid Behavior: https://docs.software.vt.edu/abaqusv2025/English/SIMACAEKEYRefMap/simakey-r-fluidbehavior.htm
- Fluid cavities: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEANLRefMap/simaanl-c-fluidcavities.htm
- Fluid cavity keyword: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEKEYRefMap/simakey-r-fluidcavity.htm
- Fluid inflator property: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEKEYRefMap/simakey-r-fluidinflatorproperty.htm
- Fluid inflator: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEANLRefMap/simaanl-c-fluidinflator.htm

### Required ODB runtime checks (now enforced by extractor)

1. CVOL exists and is strictly positive throughout.
2. CMASS exists, is monotonically nondecreasing, and final CMASS exceeds initial CMASS.
3. PCAV exists and starts at 0.0 MPa gauge; derived total pressure ambient+PCAV starts at 0.0 MPa gauge (derived total pressure starts at 0.101325 MPa absolute) and PCAV rises.
4. ALLKE/ALLIE and ALLAE/ALLIE both exist; missing history is FAIL. Both ratios must be <5% (prefer <2%).

Extractor writes explicit flags for each gas-history gate and raises a nonzero failure if the gas history or energy history fails. Check the generated ODB history region keys in the installed Abaqus release; if the expected variables are absent, the run is a FAIL until the output request is corrected.

Verdict: **静态代码已改，实跑尚未通过**. WorkBuddy must verify the actual RP, keyword parse, PCAV units and history outputs.

## C3 — PEEQ handling

- The constitutive model remains hyperelastic-only Neo-Hookean.
- Patcher no longer requests PEEQ as an element output.
- Extractor labels PEEQ as N/A (hyperelastic-only proxy; no plastic strain expected) when absent.
- PEEQ absence is not a failure and is not a material acceptance metric. S, LE, CPRESS, CDISP, signed tip U1 and energy gates remain.

Verdict: **已改**.

## Muse four documentation/provenance additions

1. **Coordinates:** corrected everywhere as described in F1. JSON station dimensions now distinguish web Z planes from skin Y extents measured from the lower-skin datum.
2. **Source classifications:**
   - Friction proxy: TPU/GFRP industry information using ASTM D1894-type friction data, vine literature mu=0.31–0.34, TPU self-friction approx. 0.84. Classification: industry/literature proxy; must be measured.
   - Cavity geometry: R02 structured geometry table plus 2SW INP node-coordinate inspection. Classification: model measurement; wall thickness is a modelling assumption.
   - Effective density 1417 kg/m3: TPU-coated nylon datasheet areal-density conversion. Classification: datasheet-derived effective density estimate.
   - nu=0.45: literature estimate / sensitivity case.
   - Thomas 1620 curve: labelled direct datasheet value, no longer “as transcribed”.
3. **Retained review fields:** Y lower sensitivity [6.9,11.5] kPa; static friction proxy [0.3,0.5]; dynamic friction proxy [0.2,0.4]; backup KNF NMP850 HP candidate approx. 6.5–7 L/min at 13.79 kPa. Backup pump remains candidate only.
4. **Numerical assumption labels:** 300 mm segment, 90 mm inner tail, 69x/0.3 s historical mapping, and mu=0 frictionless comparison are explicitly labelled numerical assumptions. Mobility retains its provisional closure label.

Verdict: **四项已改**. These additions do not alter the frozen friction scan or any frozen material/physical parameter values.

## PASS items preserved without numerical change

- Friction scan: mu={0,0.20,0.30,0.40,0.80}.
- Neo-Hookean C10=50.3 MPa, D10=0; elastic contrast E=208 MPa, nu=0.35; nu=0.45 sensitivity.
- Membrane thickness 0.12 mm; effective density 1417 kg/m3; radius 24.25 mm.
- Working gauge pressure 13.79 kPa; ambient 101.325 kPa absolute; working absolute 115.115 kPa.
- Plasticity remains deleted; 1034 Pa remains rejected as onset criterion.
- No tip payload, no retraction, no 1 m validation claim, no full-blade prediction, no “validated” claim.
- 50m clear width remains 549.2 mm. Existing pump and vine-speed parameter values are not changed.

## Files changed in C3

- code/R71_pneumatic/r71_params_v0_3.json
- code/R71_pneumatic/README.md
- code/R71_pneumatic/abaqus/generate_real_cavity_walls.py
- code/R71_pneumatic/abaqus/build_r71_from_r70.py
- code/R71_pneumatic/abaqus/patch_r70_deck.py
- code/R71_pneumatic/abaqus/extract_r71_odb.py
- code/R71_pneumatic/abaqus/r71_gas_inflator_template.inp
- code/R71_pneumatic/openmodelica/R71GasCircuit.mo
- code/R71_pneumatic/openmodelica/simulate_R71_mobility_sensitivity.mos (new)
- HANDOFF_R71_final.md (new)

## Final WorkBuddy commands

Run from repository root.

### A. OpenModelica nominal gas history and mobility sensitivity

~~~bash
cd code/R71_pneumatic/openmodelica
omc simulate_R71.mos
python export_gas_boundary.py R71GasCircuit_res.csv R71_gas_boundary.csv
omc simulate_R71_mobility_sensitivity.mos
python export_gas_boundary.py R71GasCircuit_mob0p5_res.csv R71_gas_boundary_mob0p5.csv
python export_gas_boundary.py R71GasCircuit_mob1p0_res.csv R71_gas_boundary_mob1p0.csv
python export_gas_boundary.py R71GasCircuit_mob2p0_res.csv R71_gas_boundary_mob2p0.csv
~~~

### B. Export and patch the first station/mesh at all three durations

~~~bash
cd ../abaqus
abaqus cae noGUI=build_r71_from_r70.py -- --station 18m --mesh 2 --duration-s 0.3
abaqus cae noGUI=build_r71_from_r70.py -- --station 18m --mesh 2 --duration-s 1.0
abaqus cae noGUI=build_r71_from_r70.py -- --station 18m --mesh 2 --duration-s 3.0
~~~

Then inspect work_18m_m2.0/R71_initial_assembly_check.json, the wall include/JSON, and all three T decks. Verify:
- lower skin Y=-24.55 mm, tube bottom Y=-24.25 mm;
- webs Z=±269.5 mm for 18m;
- R70 gravity is -Y-dominant;
- cavity is four-face closed and CHECK NORMALS passes;
- exactly one RP inflator, no DOF-8, no *FLUID PRESSURE and no *FLUID FLUX;
- R=8314, MW=2.897e-5, ABSOLUTE ZERO=-273.15, 20.0 degC input.

### C. First solver comparison only after B passes

~~~bash
cd work_18m_m2.0
abaqus job=R71_18m_T3.00s_mu0.20 input=R71_18m_T3.00s_mu0.20.inp cpus=4 interactive
abaqus python ../extract_r71_odb.py R71_18m_T3.00s_mu0.20.odb
~~~

If the extractor exits FAIL, do not proceed to friction sweep. First resolve missing energy/gas history or PCAV unit convention. After T=3.0 s passes, run the same station/mesh/mu case at T=1.0 and T=0.3 s and compare energy ratios and gas histories. Only then expand to mu={0,0.20,0.30,0.40,0.80}, then other station/mesh combinations.

## Remaining risks / no-go boundaries

1. No local Abaqus or OpenModelica run was performed in C3. Code changes and command paths have been statically reviewed only.
2. R70 CAE export and four-face fluid-cavity closure must be confirmed in the actual Abaqus release. Geometry wall generator output is a local rectangular approximation, not imported blade CAD.
3. Confirm generated assembly-level rigid S4R shell walls, shell section scope, rigid-body reference nodes, SNEG contact side, and General Contact behavior.
4. PCAV gauge-vs-absolute convention is now grounded in the official output definition: raw PCAV is gauge, and absolute total pressure is ambient+PCAV. WorkBuddy must still verify actual history values/region names; extractor fails if the expected PCAV/CVOL/CMASS/energy checks cannot be established.
5. Explicit duration sensitivity is a numerical acceleration study. No result from a 6.9x/20.7x/69x time mapping is automatically a physical pump transient.
6. Growth mobility, pump volumetric-flow reference density, friction, membrane isotropic effective proxy, and wall thickness remain assumptions requiring bench/datasheet validation.
7. Fold tracking remains a bounding-box envelope, not a verified exact 180-degree fold trace.
8. No result should be called validated until WorkBuddy runtime checks and physical bench evidence pass.

**Current execution permission:** WorkBuddy may start the OpenModelica runs and Abaqus deck-export/patch steps above. WorkBuddy must NOT launch the Explicit solver until the assembly, cavity, inflator, unit and keyword inspections in section B pass. The first solver case is only T=3.0 s / 18m / 2mm / mu=0.20; compare 1.0 s and 0.3 s before expanding the sweep.
