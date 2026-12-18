# R71 Stage 1 self-check ledger

Branch: `r71-stage1-freeze-2026-12-18`
Scope: repository-side static checks and tests that do not require the user's Windows/Genesis installation.

## Status legend
- **STATIC_PASS**: verified by source inspection or pure NumPy test in this implementation.
- **PENDING_LOCAL**: requires Python/Genesis 1.6/OpenModelica runtime on the user's workstation.
- **NOT_CLAIMABLE**: explicitly outside Stage 1 evidence.

## Static checks

| Check | Status | Evidence / command |
|---|---|---|
| Python syntax compile (`py_compile`) | PENDING_LOCAL | Run `python -m py_compile code/R71_pneumatic/genesis/r71_vine_stage1.py` on Windows; no local repository runtime is available in this session. |
| Frozen geometry numbers preserved | STATIC_PASS | Config retains OD 50 mm, natural diameter 48.5 mm, R 24.25 mm, film 0.12 mm. Conflict explicitly recorded. |
| Tip topology | STATIC_PASS (source-level) | Single continuous full-circumference surface; U-fold lip face tag; no cap. Mesh closure/contact still PENDING_LOCAL. |
| Pressure face tags | STATIC_PASS (source-level) | Tags 0/1/2: outer wall, U-fold lip, inner tail. Root fixed ring is not a pressure-face tag. |
| Remesh mapping | STATIC_PASS (source-level) | Mapping API accepts post-remesh vertices/faces and rejects unmatched vertices. Genesis extraction bridge PENDING_LOCAL. |
| Divergence-theorem cylinder unit test | STATIC_PASS (implementation included; run locally) | `--selfcheck` invokes analytic closed-cylinder volume and outward-normal check. Actual execution here is PENDING_LOCAL. |
| Pressure sign and triangle load | STATIC_PASS (source-level) | `F=p A n`, equal one-third nodal distribution; Custom callback returns acceleration after division by particle mass. |
| Gas equation / pump curve | STATIC_PASS (source-level) | Explicit gauge/absolute names, ambient free-air density, mass balance, isothermal state equation. Coupled OpenModelica CSV is PENDING_LOCAL. |
| Zero pressure, no gravity | STATIC_PASS (criteria defined) | Expect lip displacement approximately zero (numerical drift baseline); dynamic Genesis run PENDING_LOCAL. |
| Zero pressure, gravity | STATIC_PASS (criteria defined) | Gravity sag allowed; reject source-free sustained eversion; dynamic Genesis run PENDING_LOCAL. |
| Report flags | STATIC_PASS | `not_claimable`, `resolution_proxy`, `leakage_modeled=false`. |
| Forbidden kinematic shortcut | STATIC_PASS (source-level) | New Stage 1 module does not call `set_verts_pos` or apply a prescribed extension trajectory. |
| No blanket C-source ignore | STATIC_PASS | `.gitignore` uses targeted output/cache patterns; does not contain `*.c`. |

## Required local commands

```powershell
python -m py_compile code/R71_pneumatic/genesis/r71_vine_stage1.py
python code/R71_pneumatic/genesis/r71_vine_stage1.py --selfcheck
python code/R71_pneumatic/genesis/r71_vine_stage1.py --gas-csv code/R71_pneumatic/openmodelica/R71_gas_boundary.csv
```

Then run the Genesis 1.6 adapter after confirming the installed API's post-remesh face/particle accessors, particle mass array, and Custom callback signature. Record the measured particle areal density and verify it against 0.170 kg/m². Do not mark Genesis runtime PASS until the scene is built, pressure-only motion is observed, both zero-pressure controls are run, and the output report is inspected.

## Local-only items (PENDING_LOCAL)

1. `py_compile` on the committed files.
2. Genesis 1.6 scene build, PBD cloth remesh extraction, stable face-to-particle mapping, and particle mass audit.
3. Pressure callback registration and pressure-only motion direction.
4. Zero-pressure no-gravity drift baseline and gravity-only sag control.
5. Existing OpenModelica CSV export: the file `R71_gas_boundary.csv` is not present in the branch tree at commit time. Export it locally; do not fabricate it.
6. Mesh/contact convergence over particle_size 1.5–2.5 mm, dt 1e-4–2e-4 s, substeps 5–10, iterations >=20.
7. Tensile specimen calibration for E≈208 MPa; self-friction and wall friction bench measurement.

## Explicit non-claims

- No physical leak-rate prediction; `leakage_modeled=false`.
- No sub-mm contact claim; particle size is a `resolution_proxy`.
- No full-blade operation or experimental validation.
- No claim that C10=50.3 MPa is equivalent to E=208 MPa without uniaxial calibration.
- No claim that this commit completes or validates Genesis runtime coupling.
