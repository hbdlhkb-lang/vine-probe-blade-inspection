# R71 Genesis FEM.Cloth thin-wall vine preflight

This folder now contains a **thin-shell FEM.Cloth + IPC API preflight**, not an MPM particle emitter. The primary source is r71_genesis_cloth.py; static and optional local API checks are in r71_cloth_check.py.

## Important engineering truth before running

The inspected Genesis FEM.Cloth material interface accepts E, nu, rho, thickness, bending_stiffness, friction_mu and optional contact_resistance. It does not accept the R71 Neo-Hookean parameters C10 and D1.

The inspected IPC Cloth implementation uses StrainLimitingBaraffWitkinShell. This preflight does not convert C10=50.3 MPa into a made-up equivalent E. E_contrast=208 MPa is available only as a separately labelled contrast run.

The inspected public FEM.Cloth / FEMEntity API does not expose a public distributed internal-pressure traction entry point. set_verts_pos and set_verts_vel are kinematic setters, not pressure loads. Consequently this preflight does not call them to fake a pressure-driven fold. It writes the OpenModelica v_growth_m_s integral as a reference trajectory, with genesis_fold_locus_mm left blank.

This is a deliberate fail-closed boundary. A future true eversion implementation needs one of:
1. A verified IPC/UIPC shell surface-pressure load path.
2. A custom force-field/solver extension that applies pressure consistently to shell faces and lumen.
3. A separately validated reduced-order pressure/fold model coupled to shell contact, explicitly reported as a hybrid model.

## Geometry and frozen R71 data

The script reads ../r71_params_v0_3.json and does not edit it. It creates a single open-ended cylindrical shell midsurface, with FEM.Cloth.thickness = 0.12 mm, and uses the explicit R=24.25 mm / lower-tube datum Y=-24.25 mm with the lower blade skin at Y=-24.55 mm (nominal gap 0.30 mm). It adds rigid lower and upper skins and both webs at the 18 m station, gravity -Y, and friction mu=0.20.

There is an unresolved frozen-parameter conflict: OD=50 mm and ID=48.5 mm imply a radial wall of 0.75 mm, not 0.12 mm. The code does not silently change any parameter. The mesh radius follows the explicit R=24.25 mm datum; the OD/ID/thickness conflict is preserved in r71_cloth_report.json.

The current mesh is a cylindrical shell surface only. It is not yet a continuous inner-tail → 180-degree U-turn fold → outer-sleeve topology. That topology, pressure traction, physical extension, camera keyframes during growth, and retraction remain unimplemented and are explicitly marked in the report.

## Commands (Windows)

```bat
cd <repository-root>
D:\Genesis\venv\Scripts\python.exe -m py_compile code\R71_pneumatic\genesis\r71_genesis_cloth.py code\R71_pneumatic\genesis\r71_cloth_check.py
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_cloth_check.py
```

Run local Genesis 1.6 API introspection (requires the user's own venv):

```bat
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_cloth_check.py --require-genesis
```

Generate the shell OBJ, pressure-history reference CSV and report only:

```bat
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_genesis_cloth.py --duration-s 3.0 --steps 600
```

Optional E_contrast-only Genesis FEM.Cloth/IPC scene build, one-step smoke test and initial camera frame:

```bat
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_genesis_cloth.py --duration-s 3.0 --steps 600 --material-mode e-contrast --api-smoke-test
```

This command is not the R71 C10/D1 baseline and does not perform pressure-driven eversion. Do not describe it as a successful vine-robot simulation.

## Outputs

Created under out/genesis_cloth/:

- r71_thin_wall_shell.obj — single thin shell surface, no particles.
- r71_cloth_process.csv — interpolated gas history, pump curve, source-time mass/volume integrals, input growth-velocity integral, blank Genesis fold locus and blank contact count.
- r71_cloth_report.json — exact parameter mapping, compression factor, supported/unsupported APIs, assumptions and prohibited claims.
- r71_genesis_initial_shell.png — initial state only, if camera rendering succeeds in the installed Genesis build.

## What this does and does not validate

| Item | Status |
|---|---|
| Hollow tubular thin-shell surface mesh | Built as one cylindrical shell surface |
| FEM.Cloth material/API fields | Runtime-introspected on local machine |
| IPC rigid walls / shell scene | Optional one-step smoke test |
| 0.12 mm shell thickness passed to Cloth | Yes, in E_contrast-only smoke test |
| R71 C10/D1 Neo-Hookean constitutive model | Not supported directly by this Cloth interface |
| Distributed internal gas pressure traction | Not implemented / no verified public API |
| Pressure-driven physical fold locus | Not implemented |
| Full vine eversion topology | Not implemented |
| Camera keyframes during eversion | Not implemented; initial frame only |
| Retraction / rewinding | Not implemented |
| Abaqus Fluid Cavity or energy acceptance | Not tested |

## Genesis source/API references

- genesis/engine/materials/FEM/cloth.py: Cloth material fields and IPC shell description.
- genesis/engine/entities/fem_entity.py: surface-triangle FEMEntity construction, set_verts_pos and set_verts_vel.
- genesis/engine/couplers/ipc_coupler/coupler.py: IPC Cloth is registered as a shell surface and its contact/constitutive path is initialized.

The local Genesis 1.6 installation is authoritative for the user's runtime. The --require-genesis check reports its actual version and runtime field availability; GitHub source inspection is not a substitute for running it.
