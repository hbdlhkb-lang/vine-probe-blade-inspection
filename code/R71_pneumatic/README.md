# R71 Pneumatic Eversion — parameter set v0.3 (C1 self-check revision)

This is a code handoff, not a validated simulation. No Abaqus or OpenModelica run is claimed.
N5 wall-sliding is the primary working line; suspended cantilever is comparison only. No tip
payload, no retraction model, no 1 m claim, and no full-length 18–50 m prediction. Use existing
components, standard parts and 3D-printed fixtures; no custom parts.

## C1 corrections

- Corrected the frozen coordinate map to X=axial, Y=blade height, Z=blade width. The lower skin
  is at Y=-(R+0.30 mm), tangent to the R70 tube centered at Y=0; upper/lower and left/right
  shell element connectivity is reversed as needed so shell normals point outward; the cavity-facing contact surface is SNEG.
- Corrected the generated work-folder parameter snapshot: C10=50.3 MPa, D10=0, no plasticity,
  and no stale 1 m target field copied from R70.
- Corrected the OpenModelica .mos first-line escaped newline that previously commented out
  loadModel(Modelica). Added SI CSV checks for pressure consistency, Kelvin, kg/s and tonne/s.
- Corrected inflator mass conversion and replaced the approximate linear-ramp mass correction
  with numerical integration of the actual Smooth Step ramp against the piecewise-linear source
  mass-flow curve. Abaqus mass flow is tonne/s in N-mm-tonne-s.
- The Abaqus gas syntax intentionally uses *FLUID BEHAVIOR, NAME=... plus *MOLECULAR WEIGHT;
  Abaqus does not require a made-up TYPE=GAS / IDEALGAS keyword. The cavity uses BEHAVIOR,
  REF NODE, SURFACE, AMBIENT PRESSURE and CHECK NORMALS=YES.
- The extractor now writes fold-envelope and inner-wall element color CSVs and hard-fails when
  ALLKE/ALLIE or ALLAE/ALLIE history is missing. The fold set remains a bounding-box envelope,
  not a verified exact 180-degree fold locus.

## Locked parameters

v0.3; Ø50 nominal / Ø48.5 natural / R=24.25 mm; membrane thickness 0.12 mm; gauge working
pressure 13.79 kPa; ambient absolute pressure 101.325 kPa; working absolute pressure 115.115 kPa;
temperature 293.15 K; Neo-Hookean isotropic effective proxy C10=50.3 MPa, D10=0; density
equivalent 1417 kg/m3. Elastic contrast E=208 MPa, nu=0.35 (nu=0.45 sensitivity available).
No plastic yield segment; 1034 Pa is not used as an eversion criterion. Literature growth pressure
11.5–23.7 kPa is context only, not a project measurement.

Friction scan {0, 0.20, 0.30, 0.40, 0.80} is constant Coulomb at both wall-film and film-film
interfaces; static/dynamic friction is not distinguished and must be measured. Mesh options 2/4 mm;
wall mesh 20 mm; station slices are local rectangular approximations, not imported blade CAD.

## Physics and solver interpretation

OpenModelica uses a 1.5 L initial chamber, D=50 mm, Thomas 1620 curve
Q(p)=max(0,16.5-11.25*p_bar) L/min, ideal-gas mass/energy balance, and dV/dt=A*v_growth.
The 13.79 kPa growth-onset closure and mobility 1e-5 m/(s Pa) are provisional; mobility is not
measured and must be replaced by bench v(p). The pump volumetric-flow reference-density conversion
is also an assumption to compare against the actual pump datasheet.

The OpenModelica history is 20.7 s. It is mapped to a 0.3 s Explicit quasi-static equivalent
(time-compression factor 69); mass flow is scaled by 69, converted kg/s to tonne/s, and numerically
ramp-corrected to preserve integrated inflow under the 0.003 s Smooth Step. This is not a real-time
transient prediction. Inflator inlet temperature is held at 293.15 K as an explicit assumption;
it is not taken from the OpenModelica cavity bulk temperature. Coupling is one-way, not strong
two-way co-simulation.

Abaqus ideal-gas units are N-mm-tonne-s: universal gas constant 8314 N mm/(mol K), molecular
weight 2.897e-5 tonne/mol, absolute pressure in MPa, temperature in K, and mass flow in tonne/s.
Initial fluid pressure is zero gauge; ambient absolute pressure is 0.101325 MPa. Fluid inflator
mass flow is the only actuation: the patcher removes DOF-8 pressure boundary rows and *FLUID FLUX
before inserting one *FLUID INFLATOR. No global mass scaling is added; verify added mass in
.sta/.msg remains below 1–2%. CMASS change is cavity gas mass, not mass-scaling mass.

## WorkBuddy commands

Run commands from the repository root unless the command explicitly changes directory.

1. Generate the 20.7 s gas history:
   ~~~bash
   cd code/R71_pneumatic/openmodelica
   omc simulate_R71.mos
   python export_gas_boundary.py R71GasCircuit_res.csv R71_gas_boundary.csv
   ~~~

2. Generate each station/mesh family (this exports and patches decks only; it does not submit):
   ~~~bash
   cd ../abaqus
   abaqus cae noGUI=build_r71_from_r70.py -- --station 18m --mesh 2
   abaqus cae noGUI=build_r71_from_r70.py -- --station 50m --mesh 2
   abaqus cae noGUI=build_r71_from_r70.py -- --station 18m --mesh 4
   abaqus cae noGUI=build_r71_from_r70.py -- --station 50m --mesh 4
   ~~~

3. Inspect the generated INP before any solve. Example for 18m / 2 mm / mu=0.20:
   ~~~bash
   cd work_18m_m2.0
   abaqus job=R71_18m_mu0.20 input=R71_18m_mu0.20.inp cpus=4 interactive
   abaqus python ../extract_r71_odb.py R71_18m_mu0.20.odb
   cd ../..
   python plot_r71_results.py --gas openmodelica/R71_gas_boundary.csv --fields abaqus/work_18m_m2.0/R71_18m_mu0.20_R71_fields.csv --post abaqus/work_18m_m2.0/R71_18m_mu0.20_R71_post.json
   ~~~
   Repeat for mu = 0, 0.20, 0.30, 0.40, 0.80 in each station/mesh work folder.

4. Elastic contrast E=208 MPa, nu=0.45 (run from code/R71_pneumatic):
   ~~~bash
   cd abaqus/work_18m_m2.0
   python ../patch_r70_deck.py --inp F3Full360Fluid.inp --gas-csv ../../openmodelica/R71_gas_boundary.csv --station 18m --elastic-contrast --nu 0.45
   ~~~
   Inspect the five generated decks before submitting any solver job.

## Outputs

R71_gas_boundary.csv; R71_18m_mu*.inp / R71_50m_mu*.inp; r71_walls_18m.inc /
r71_walls_50m.inc; *_R71_post.json; *_R71_fields.csv; *_R71_fold_color.csv;
*_R71_inner_wall_color.csv; plot_r71_results.py PNG plots.

## Required WorkBuddy checks before solving

- Confirm CAE exports one *FLUID CAVITY retaining the correct REF NODE and SURFACE, plus
  four distinct R70 cavity faces after the 300 mm geometry transformation; run CHECK NORMALS=YES.
- Confirm exactly one inflator, no DOF-8 boundary row and no *FLUID FLUX; inspect the full
  *FLUID BEHAVIOR / molecular-weight / physical-constants / initial-condition blocks.
- Confirm generated assembly-level S4R wall elements, rigid bodies, shell sections, outward-oriented shell normals and cavity-facing SNEG
  sides and General Contact inclusion in the Abaqus release used.
- Confirm IP_Self and IP_Wall assignments and R71_BLADE_WALLS appear in all five decks for
  both stations; check contact side and N5 lower-skin contact.
- Confirm energy history exists, both energy ratios <5% (prefer <1–2%), and .sta/.msg show
  mass-scaling added mass <1–2%. A missing energy channel is FAIL.
- Review fold and inner-wall color CSVs in ODB/CAE. The fold region is an approximate bounding-box
  envelope and must not be called an exact 180-degree fold trace until visually verified.

## Sources

- SIMULIA Fluid Cavity: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEANLRefMap/simaanl-c-fluidcavities.htm
- SIMULIA Fluid Cavity keyword: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEKEYRefMap/simakey-r-fluidcavity.htm
- SIMULIA Fluid Behavior: https://docs.software.vt.edu/abaqusv2025/English/SIMACAEKEYRefMap/simakey-r-fluidbehavior.htm
- SIMULIA Fluid Inflator: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEANLRefMap/simaanl-c-fluidinflator.htm
- SIMULIA Inflator Property: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEKEYRefMap/simakey-r-fluidinflatorproperty.htm
- SIMULIA Explicit nodal output variables: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEOUTRefMap/simaout-c-exp-nodalvariables.htm
- Pasquier et al. 2023: https://arxiv.org/abs/2306.04048
- Agharese & Okamura 2023: https://arxiv.org/abs/2306.01166

R70 source files and parameter snapshot are not modified. Abaqus and OpenModelica were not executed for
this C1 pass; this package remains unvalidated. Do not describe reused official/open-source components
as self-developed.
