# R71 Genesis 1.6 — U-fold FEM.Cloth + IPC hybrid proxy

## Run on Windows

From the repository root:

~~~bat
D:\Genesis\venv\Scripts\python.exe -m py_compile code\R71_pneumatic\genesis\r71_genesis_cloth.py code\R71_pneumatic\genesis\r71_cloth_check.py
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_cloth_check.py
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_cloth_check.py --require-genesis
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_genesis_cloth.py --duration-s 20.7 --steps 207
~~~

The script expects the real six-column OpenModelica history at:
code/R71_pneumatic/openmodelica/R71_gas_boundary.csv

The default solver step is 0.0002 s. If --time-compression is omitted, the code derives the compression factor as solver_dt / source_sample_interval. With the default 207 steps over 20.7 source seconds, the numerical replay is compressed to 0.0414 s; this is not the physical pump supply duration. Use --steps 2070 for finer source-history sampling. The chosen factor and solver dt are written to report.json.

If the local CSV is elsewhere, pass --gas-csv D:\path\R71_gas_boundary.csv. It will stop on a missing or malformed source file. No synthetic gas history is generated.

## Five difficult parts — what is and is not implemented

| Difficulty | Current implementation | Status |
|---|---|---|
| 1. Hollow thin-wall tube | Swept triangulated midsurface around a lumen, with a U-shaped return path; FEM.Cloth thickness 0.12 mm | Real shell surface mesh, but no through-thickness solid and no calibrated R71 C10/D1 material |
| 2. U-turn fold front | Explicit semicircular fold band; fixed tail ring; FEMEntity set_vertex_constraints and update_constraint_targets are called using inspected method signatures | Kinematic U-fold proxy. Mesh geometry is prescribed/morphed; Genesis does not discover or spontaneously propagate the fold |
| 3. Gas-pressure coupling | Reads the real 0–20.7 s history; least-squares pressure-to-v_growth gain followed by a first-order lag drives the prescribed front speed | Calibrated input mapping, not a shell pressure traction law or validated gas–membrane constitutive model |
| 4. Blade cavity/contact | Rigid lower/upper skins and two side webs from station-18m dimensions; IPC contact/friction enabled; gravity -Y | Contact scene is run if local solver accepts it; no verified contact-count extraction |
| 5. Extend/photo/retract and evidence | Extend, photo hold, prescribed return; CSV, report.json; BatchRenderer-first keyframe attempt with camera fallback | Return is not motor/reel dynamics; camera success depends on installed renderer API |

## Genesis-calculated

If the local run completes, these values come from Genesis:
- FEM.Cloth shell state after each scene.step().
- IPC/contact response to the imposed shell geometry.
- Finite-value check of returned vertex state.

## Assumed or mapped

- U-fold path and fold-front trajectory are prescribed by a kinematic mesh morph.
- Pressure-to-speed gain is fitted against the supplied OpenModelica v_growth_m_s trace, then filtered by a first-order lag.
- In default r71-e-proxy mode, a rough E value is derived from C10 only to populate the FEM.Cloth E field. This is not a constitutive equivalence.
- e-contrast mode uses E_contrast=208 MPa as a separate comparison, not the primary R71 material.
- Rigid blade cavity is represented using the 18 m station dimensions.

## Cannot be claimed

- Direct pressure traction on shell faces.
- Fully dynamic, solver-emergent, mass-conserving vine eversion.
- Material feed/storage or correct membrane mass transport during extension.
- A validated U-fold topology transition or a physical 180-degree fold mechanism.
- Measured contact count, camera tracking through a physically simulated growth cycle, or motor-driven retraction.
- Full blade-scale performance, structural qualification, or physical validation.

## Known parameter conflict

The frozen inputs state OD=50 mm and natural ID=48.5 mm, implying 0.75 mm radial wall thickness, while the film thickness is 0.12 mm. The code preserves the explicit R=24.25 mm and 0.12 mm inputs separately and reports the conflict; it does not silently reconcile them.

## Outputs

Under out/genesis_cloth/:
- r71_u_fold_thin_shell.obj
- r71_cloth_process.csv
- r71_cloth_report.json
- keyframe_000_initial.png and phase/final PNGs when the renderer works

Read the report's constraint_api, keyframes, degradation, warnings and not_claimable fields. A successful run is not proof of physical eversion.

## Repository note

At the time this revision was prepared, GitHub main exposed only the main branch and the contents API returned 404 for code/R71_pneumatic/openmodelica/R71_gas_boundary.csv. The local copy can still be used with --gas-csv. The CSV itself has not been invented, regenerated, or added to the repository.
