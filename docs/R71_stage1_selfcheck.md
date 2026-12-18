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
| Python syntax compile (`py_compile`) | PENDING_LOCAL (WorkBuddy reports PASS); CI_STATIC_PASS | WorkBuddy independently ran `python -m py_compile code/R71_pneumatic/genesis/r71_vine_stage1.py` successfully. GitHub Actions also compiled Stage 1 plus all four moved legacy scripts. This execution environment does not claim a local Windows run. |
| Frozen geometry numbers preserved | STATIC_PASS | Config retains OD 50 mm, natural diameter 48.5 mm, R 24.25 mm, film 0.12 mm. Conflict explicitly recorded. |\n| Inner-tail axial span | STATIC_PASS (source selfcheck) | Final inner-tail path segment is asserted to span exactly `inner_tail_length_m=0.09 m`; it no longer spans the full 0.30 m outer wall. |
| Tip topology | STATIC_PASS (source-level) | Single continuous full-circumference surface; U-fold lip face tag; no cap. Mesh closure/contact still PENDING_LOCAL. |
| Pressure face tags | STATIC_PASS (source-level) | Tags 0/1/2: outer wall, U-fold lip, inner tail. Root fixed ring is not a pressure-face tag. |
| Remesh mapping | STATIC_PASS (source-level) | Mapping API accepts post-remesh vertices/faces and rejects unmatched vertices. Genesis extraction bridge PENDING_LOCAL. |
| Divergence-theorem cylinder unit test | CI_NUMPY_PASS; LOCAL_RETEST_REQUIRED | GitHub Actions executes the pure-NumPy analytic-cylinder test. It checks signed volume, outward side normals component-wise (both arrays N×2), zero axial normal component, and positive pressure traction on every side face. The 4554ee0 snapshot had an N×3 vs N×2 `einsum` broadcast bug; the current regression test guards dimensions and signs. WorkBuddy reproduced `py_compile PASS`; WorkBuddy's earlier `--selfcheck` failed at this assertion and must be rerun after this fix. |
| Pressure sign and triangle load | STATIC_PASS (source-level) | `F=p A n`, equal one-third nodal distribution; Custom callback returns acceleration after division by particle mass. |
| Gas equation / pump curve | PREVIEW_ONLY / NOT_CLAIMABLE | `integrate_gas(..., V_mesh=...)` accepts scalar, per-step sequence, or callable mesh volume; initial mass uses `rho_ambient * V_mesh(0)`, and selfcheck requires first gauge pressure within 1e-6 Pa of zero. First preview row is emitted for inspection. Current Stage 1 passes one static `divergence_volume` only: `constant_volume_preview_only`, NOT physical, pressure curve not claimable. CSV remains PENDING_LOCAL. |
| Zero pressure, no gravity | STATIC_PASS (criteria defined) | Expect lip displacement approximately zero (numerical drift baseline); dynamic Genesis run PENDING_LOCAL. |
| Zero pressure, gravity | STATIC_PASS (criteria defined) | Gravity vector is flat `[0, -9.81, 0]`; selfcheck asserts list type and length. Gravity sag allowed; dynamic Genesis run PENDING_LOCAL. |\n| Pressure callback configuration | SOURCE_LEVEL_FIX / RUNTIME_PENDING | Callback selects remesh vertices from current `pos` and recomputes triangle areas/normals every invocation. It does not use `mesh.vertices` as current state. Actual Genesis callback registration/runtime remains PENDING_LOCAL. |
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

1. WorkBuddy must rerun `--selfcheck` on this exact commit; the earlier `4554ee0` local run failed due to the now-fixed dimension mismatch. WorkBuddy has already confirmed `py_compile` PASS; keep Windows runtime retest pending until it is repeated on this commit.
2. Genesis 1.6 scene build, PBD cloth remesh extraction, stable face-to-particle mapping, and particle mass audit.
3. Pressure callback registration and pressure-only motion direction.
4. Zero-pressure no-gravity drift baseline and gravity-only sag control.
5. OpenModelica CSV: remote GitHub `main` and this branch's tracked tree both do not contain `code/R71_pneumatic/openmodelica/R71_gas_boundary.csv`. WorkBuddy reports a 2071-row file in its local `main` working tree; that local file is not visible/tracked in the remote Git tree and must be preserved, not regenerated. If it already exists locally, validate it directly with `python code/R71_pneumatic/genesis/r71_vine_stage1.py --gas-csv code/R71_pneumatic/openmodelica/R71_gas_boundary.csv`. If only the genuine OpenModelica raw export `R71GasCircuit_res.csv` exists, from repository root run `python code/R71_pneumatic/openmodelica/export_gas_boundary.py code/R71_pneumatic/openmodelica/R71GasCircuit_res.csv code/R71_pneumatic/openmodelica/R71_gas_boundary.csv`, then run the validation command above. The export script converts the actual model output; never synthesize replacement rows.
6. Mesh/contact convergence over particle_size 1.5–2.5 mm, dt 1e-4–2e-4 s, substeps 5–10, iterations >=20.
7. Tensile specimen calibration for E≈208 MPa; self-friction and wall friction bench measurement.

## Muse + Gemini review fixes\n\n- Inner-tail path now spans configured 0.09 m; outer wall remains 0.30 m.\n- Gravity-only vector now emits a flat three-element list and is asserted in selfcheck.\n- Gas integrator accepts scalar, per-step sequence, or callable `V_mesh`; initial gas mass is initialized from the exact same `V_mesh(0)` used for the first pressure evaluation, so the selfcheck asserts `abs(rows[0][1]) < 1e-6 Pa`. The first preview row and its initial gauge pressure are emitted in the report. Current Stage 1 passes a single static divergence volume only: `constant_volume_preview_only`, NOT physical, pressure curve not claimable. `gas_csv_status` remains PENDING_LOCAL; no CSV is generated.\n- Pressure callback uses post-remesh vertex-to-particle indices to extract current `pos` and recomputes face geometry each callback. Genesis runtime integration remains PENDING_LOCAL.\n\n## Regression bug record

- **Fixed in this commit:** the reported `np.einsum` broadcast mismatch (`side_normals` N×3 versus `radial` N×2) in the `4554ee0` snapshot. The corrected check compares `side_normals[:, 1:]` with the y/z radial vectors, verifies exact matching N×2 shapes, checks every side-face normal points radially outward, checks the axial normal component is approximately zero, and checks positive pressure traction points outward.
- **WorkBuddy retest command:** `python code/R71_pneumatic/genesis/r71_vine_stage1.py --selfcheck` (run from repository root in the Windows Genesis 1.6 venv). `python -m py_compile code/R71_pneumatic/genesis/r71_vine_stage1.py` was independently reported PASS by WorkBuddy; this remote environment does not replace that local result.

## Explicit non-claims

- No physical leak-rate prediction; `leakage_modeled=false`.
- No sub-mm contact claim; particle size is a `resolution_proxy`.
- No full-blade operation or experimental validation.
- No claim that C10=50.3 MPa is equivalent to E=208 MPa without uniaxial calibration.
- No claim that this commit completes or validates Genesis runtime coupling.\n- No claim that the constant-volume gas preview is physical or that its pressure curve is claimable.


## Appendix — implementation observations (local Genesis 1.6 acceptance)

1. **Zero-pressure particle-size control:** the frozen `particle_size_mm=[1.5,2.5]` upper endpoint (2.5 mm) exceeds the approximately 1.59 mm circumferential mesh edge at `n_theta=96`. Native PBD self-collision can separate adjacent particles: reported zero-pressure/zero-gravity drift was 1.58 mm at 30 steps and 3.59 mm at 300 steps. With 1.5 mm particles, reported 100-step drift was 0.65 mm and lip drift 0.052 mm. Therefore, zero-pressure controls must use particle sizes no larger than the mesh edge length. Results using 2.5 mm particles are labeled `resolution_proxy_drift` only, not physical drift.

2. **Stage 2 explicit gas–solid coupling stability:** the reported explicit integration oscillated in pressure/volume and produced a false blow-up at `dt=2e-4 s`, while `dt=5e-5 s` was stable. Stage 2 reports must record this time-step stability criterion and identify the tested `dt`; stability at one step size must not be generalized to untested values.
