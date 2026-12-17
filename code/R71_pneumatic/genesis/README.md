# R71 Genesis 1.6 — conservative single-shell FEM.Cloth + IPC fallback

## Why this revision is a downgrade

The prior U-turn shell failed during scene.build():
- IPC reported cloth self-distance 7.92e-05 m below its reported thickness distance 2.4e-04 m.
- Four rigid cavity boxes intersected at their corners.
- Genesis did not initialize a valid UIPC world, so zero solver steps completed.

This revision removes the U-turn geometry entirely for the first recovery run. It is deliberately a single open-ended cylindrical shell with a fixed tail-ring constraint. Do not describe this fallback as vine eversion or U-fold simulation.

## Windows run

From repository root:

~~~bat
D:\Genesis\venv\Scripts\python.exe -m py_compile code\R71_pneumatic\genesis\r71_genesis_cloth.py code\R71_pneumatic\genesis\r71_cloth_check.py
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_cloth_check.py
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_cloth_check.py --require-genesis
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_genesis_cloth.py --duration-s 20.7 --steps 207
~~~

The run reads the actual six-column source file:
code/R71_pneumatic/openmodelica/R71_gas_boundary.csv

If it is elsewhere, add --gas-csv D:\path\R71_gas_boundary.csv. The code never synthesizes a replacement CSV.

## Geometry and IPC recovery changes

1. U-fold and inner/outer return sleeve are removed from the active run. The previous fold's 79.2 μm self-distance failed the UIPC thickness-distance sanity check.
2. Active membrane is one open-ended cylindrical midsurface mesh. FEM.Cloth thickness is 0.12 mm.
3. Four cavity walls remain fixed Rigid bodies. Top/bottom skins are inset from the webs; webs are shortened vertically. A 0.10 mm clearance is left at each skin/web seam to prevent corner intersection and coplanar contact.
4. IPCCouplerOptions uses the locally reported Genesis 1.6 option names enable_rigid_rigid_contact=False and enable_rigid_ground_contact=False. Cloth/rigid IPC contact and friction remain enabled.
5. The code calls scene.build(n_envs=0) before entering the requested step loop. A build exception terminates the run; it does not write a success report.
6. Tail-ring constraints are attempted with set_vertex_constraints, followed by update_constraint_targets. NumPy arguments are tried first; if rejected, device tensors are tried. The report records each method's signature, acceptance, and error.
7. Exactly the requested number of scene.step() calls is attempted. Any step failure raises immediately; no completed-run report is written.

## Five difficult parts — implementation status

| Difficulty | This revision | Status |
|---|---|---|
| 1. Hollow thin-wall membrane | Open-ended cylindrical midsurface; FEM.Cloth with 0.12 mm thickness | Implemented as a shell surface, not a volumetric solid |
| 2. U-turn fold front | Removed from active scene; only tail-ring anchoring remains | Not implemented; no U-fold success claim |
| 3. Pressure/gas coupling | Reads and samples real 0–20.7 s CSV; logs pressure and mass flow | Input history only; no pressure traction or pressure-to-fold actuation |
| 4. Blade cavity and contact | Four fixed walls, non-overlapping corner layout, IPC cloth/rigid contact | Build/contact solver execution must be confirmed by local run |
| 5. Extend/photo/retract | Source-history phases are recorded; optional initial/photo/retract/final render attempts | Phases are labels only; no physical extension, camera tracking, or motor retraction |

## What Genesis actually calculates if the run completes

- scene.build() initializes the FEM.Cloth + IPC scene.
- The shell FEM state is advanced by each scene.step().
- Returned shell vertex positions are checked for finite values.
- The fixed wall bodies and cloth/rigid IPC coupling participate in the solver.

The report records completed_steps, the per-step finite-state result, actual set_vertex_constraints / update_constraint_targets acceptance, and rendering outcomes. fold_constraints_accepted is intentionally false, because there is no fold in this fallback. anchor_constraints_accepted reflects the actual return path of both constraint calls.

## Assumptions and limitations

- In default r71-e-proxy mode, an effective E is assigned only to populate the FEM.Cloth API. It is not a C10/D1 Neo-Hookean equivalence.
- e-contrast mode is a separate 208 MPa comparison, not the R71 baseline.
- Gas pressure is sampled and written to CSV but is not applied as a shell load.
- The four rigid walls use station-18m dimensions.
- Rigid-rigid and rigid-ground contact are disabled because all cavity walls are fixed and should not collide with each other.

## Cannot be claimed

- U-shaped fold, 180-degree eversion, or solver-emergent fold propagation.
- Pressure-driven growth or validated gas–membrane coupling.
- Mass-conserving membrane feed/storage.
- Physical extend/photo/retract behavior or motor dynamics.
- Measured contact counts, validated blade-scale prediction, or experimental validation.

## Known frozen-parameter conflict

OD=50 mm and natural ID=48.5 mm imply 0.75 mm radial thickness, while the frozen film thickness is 0.12 mm. This revision preserves both inputs and does not silently reconcile them.

## Outputs

Written under out/genesis_cloth/:
- r71_single_cylinder_shell.obj
- r71_cloth_process.csv
- r71_cloth_report.json
- keyframe_*.png when a renderer succeeds

A successful fallback run is a prerequisite for reintroducing a fold, not proof that the vine robot's growth mechanism works.
