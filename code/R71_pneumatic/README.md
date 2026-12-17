# R71 Pneumatic Eversion — parameter set v0.3

Initial code handoff only. No Abaqus or OpenModelica run is claimed and no result is validated.
N5 wall-sliding is the primary working line; suspended cantilever is comparison only. No tip
payload, no retraction model, no 1 m claim, and no full-length 18–50 m prediction. Use existing
components, standard parts and 3D-printed fixtures; no custom parts.

## Six-task map

| Task | Files / implementation | Source and limitation |
|---|---|---|
| T1 gas | abaqus/r71_gas_inflator_template.inp documents the official keyword block; abaqus/patch_r70_deck.py converts the R70 cavity to ideal-gas cavity plus Explicit *FLUID INFLATOR with temperature/mass-flow table. Absolute ambient pressure 0.101325 MPa; CHECK NORMALS=YES. | Official SIMULIA cavity/inflator workflow. *FLUID FLUX is unsupported in Explicit, so inflator mass flow is used. No DOF8 pressure BC is paired with it. |
| T2 cavity | generate_real_cavity_walls.py generates four rigid S4R shell walls for 18m and 50m rectangular slices; tube S4R explicitly requests ENHANCED hourglass control. | Gurit dimensions from dispatch. Local axes X=axial, Y=height, Z=width; source station height maps to Y and spar-web width to Z. Lower skin is y=-(R+0.30), aligned with R70 gravity -Y so N5 contact is physically the lower-skin contact. Verify transform against station CAD. |
| T3 friction | five decks μ=0/0.20/0.30/0.40/0.80; both wall-film and film-film interactions are assigned each scan value. | Constant Coulomb approximation only; static/dynamic not distinguished; values need bench measurement. |
| T4 film | Neo-Hookean C10=50.3 MPa, D10=0, t=0.12 mm; no yield/plasticity. Elastic contrast E=208 MPa, ν=0.35 available through patcher option. | Pasquier et al., RA-L 2023, arXiv:2306.04048 Table I. ν=0.45 elastic sensitivity can be generated with --elastic-contrast --nu 0.45; not yet run. |
| T5 fields | S4R uses ENHANCED hourglass control; General Contact ALL EXTERIOR retains shell thickness. S/LE/PEEQ/CPRESS/CDISP and ALLIE/ALLAE/ALLKE/ALLWK are requested; ODB postprocessor computes max energy ratios. | PEEQ may be absent for hyperelastic-only material. CAE adapter creates separate inner-wall and fold-region NSET/ELSET tracking sets; verify them and CMASS/mass increase in ODB; missing energy history is FAIL. |
| T6 gas | OpenModelica 1.5 L chamber, Thomas 1620 pump curve, adiabatic ideal-gas mass/energy balance and dV/dt=A*v_growth; CSV includes gauge/absolute p, mdot and v. The growth-mobility closure remains provisional. | Growth mobility is provisional numerical closure, not measured. Replace with measured v(p). One-way boundary transfer only, not bidirectional strong coupling. |

## Locked parameters

v0.3; nominal Ø50 / natural Ø48.5 / R=24.25 mm; film 0.12 mm; gauge pressure 13.79 kPa;
absolute reference 115.115 kPa at 293.15 K; density equivalent 1417 kg/m³. Literature growth
pressure cited in dispatch is 11.5–23.7 kPa; 1034 Pa is not used as a criterion. Friction
scan {0,0.20,0.30,0.40,0.80}. Mesh options 2/4 mm; wall mesh 20 mm.

## Solver rationale and energy gate

Abaqus/Explicit ideal-gas inflation uses the official FLUID INFLATOR workflow. Explicit does
not support *FLUID FLUX; therefore this implementation uses *FLUID INFLATOR PROPERTY with
direct temperature and mass-flow history. The 20.7 s OpenModelica history is mapped to a 0.3 s Explicit quasi-static equivalent (time factor 69); mass flow is multiplied by the inverse time factor to preserve integrated mass, with a 0.003 s Smooth Step ramp. This is not real-time transient prediction. No global large mass scaling is added. Require max(ALLKE/ALLIE)<5% and
max(ALLAE/ALLIE)<5% (preferably both <1–2%); mass-scaling added mass must remain <1–2% (the generator adds no mass scaling; verify .sta/.msg). CMASS change is gas inflow, not mass scaling.

## WorkBuddy commands

1. OpenModelica:
   cd code/R71_pneumatic/openmodelica
   omc simulate_R71.mos
   python export_gas_boundary.py R71GasCircuit_res.csv R71_gas_boundary.csv

2. Abaqus deck generation:
   cd ../abaqus
   abaqus cae noGUI=build_r71_from_r70.py -- --station 18m --mesh 2
   Repeat with station 50m and mesh 4. This exports and patches decks; it does not submit jobs.

3. Primary friction scan:
   cd work_18m_m2.0
   Inspect generated INP, then run:
   abaqus job=R71_18m_mu0.20 input=R71_18m_mu0.20.inp cpus=4 interactive
   Repeat five μ values, both stations and both mesh densities in their respective work folders.
   abaqus python ../extract_r71_odb.py R71_18m_mu0.20.odb
   cd ../..
   python plot_r71_results.py --gas openmodelica/R71_gas_boundary.csv --fields abaqus/work_18m_m2.0/R71_18m_mu0.20_R71_fields.csv --post abaqus/work_18m_m2.0/R71_18m_mu0.20_R71_post.json

4. Elastic sensitivity:
   cd abaqus/work_18m_m2.0
   Generate the E=208 MPa, nu=0.45 comparison family:
   python ../patch_r70_deck.py --inp F3Full360Fluid.inp --gas-csv ../../openmodelica/R71_gas_boundary.csv --station 18m --elastic-contrast --nu 0.45
   This creates five friction decks; inspect them before running.

## Outputs

R71_gas_boundary.csv; R71_18m_mu*.inp / R71_50m_mu*.inp; r71_walls_18m.inc /
r71_walls_50m.inc; *_R71_post.json and *_R71_fields.csv; plot_r71_results.py PNG plots.

## Sources

- SIMULIA Fluid Cavity: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEANLRefMap/simaanl-c-fluidcavities.htm
- SIMULIA Fluid Inflator: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEANLRefMap/simaanl-c-fluidinflator.htm
- SIMULIA Inflator Property: https://docs.software.vt.edu/abaqusv2026/English/SIMACAEKEYRefMap/simakey-r-fluidinflatorproperty.htm
- Pasquier et al. 2023: https://arxiv.org/abs/2306.04048
- Agharese & Okamura 2023: https://arxiv.org/abs/2306.01166

R70 is reused and modified; SIMULIA keywords and OpenModelica are official/open-source components,
not claimed as self-developed. This is a first-pass package, not a validated simulation.