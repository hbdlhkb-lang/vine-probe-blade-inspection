# R71 Stage 2 — contact-aware pressure-driven U-fold runner

## Deliverables and lineage

- Entry point: code/R71_pneumatic/genesis/r71_vine_stage2.py
- Config: code/R71_pneumatic/genesis/r71_vine_stage2_config.json
- Runtime report: artifacts/R71_stage2_report.json
- Per-step audit CSV: artifacts/r71_stage2_gas_contact.csv
- Stage 1 is imported as a frozen geometry/helper dependency and is not edited by this branch.

## Frozen implementation inputs

| Item | Formal default | Classification |
|---|---:|---|
| n_path / n_theta | 60 / 48 | geometry resolution |
| Circumferential edge length | about 3.17 mm | derived from 2*pi*R/n_theta |
| Genesis particle size | 2.5 mm | resolution_proxy; <= circumferential edge |
| Expected remeshed particle count | 9,749 | local benchmark reference; actual count is reported |
| stretch_compliance | 1e-12 | resolution_proxy calibration, not C10/D1 recovery |
| scene dt / PBD substeps | 1e-4 s / 5 (PBD substep 2e-5 s) | aligned to user-local harness; must be retested |
| Duration | 3.0 s | requested benchmark duration |
| Areal mass density | 0.17 kg/m2 | Stage 1 target carried forward |

The runner does not prescribe p(t), lip_x(t), diameter(t), or a growth velocity. The lip coordinate is measured from current particle positions.

## Contact and topology strategy

Genesis PBD's native collision pass uses spatial hashing and particle-particle separation. Its collision predicate excludes pairs whose rest distance is not greater than the particle diameter; this is the solver's topology-neighbour filter. The Stage 2 runner enables this native path through one PBD Cloth entity, a particle size no greater than the circumferential mesh edge, a tight hash-grid domain, dt=1e-4 s per scene step, and five PBD substeps (2e-5 s each).

The runner explicitly activates the Genesis Custom pressure force field after scene build; Genesis force fields are inactive by default. It adds a fail-closed audit of nonlocal particle pairs. The v3 diagnostic continues to the requested duration even when residual pairs remain, so OD and tail failure modes can be measured over the full window. Any nonzero residual fails the contact acceptance gate and requires a separate visual penetration review.

Important limitation: Genesis native PBD particle collision is not vertex-triangle / edge-edge continuous collision detection. Triangle-level CCD and a full XPBD contact projection are explicitly DEFERRED. Therefore this version does not claim guaranteed elimination of every triangle intersection. A positive particle-contact audit is necessary but not sufficient for a no-self-intersection claim.

The initial membrane remains one continuous full-circumference U-fold surface with an open tip. The virtual annulus between the two open boundary loops is constructed only for divergence-volume audit. It is never included in pressure-force faces.

## Pressure and gas closure

The pressure control volume is independent of the divergence-theorem volume:

V_axial = V0 + pi*R^2*(lip_x - lip_x0)

where lip_x is measured from the current U-fold particle ring. The divergence-theorem volume is recomputed at audit intervals and written to CSV for topology diagnostics only; it is never passed into the gas state or pressure feedback.

The gas state uses:
- Q = max(0, 16.5 - 11.25*p_bar_gauge) L/min
- dm = rho_ambient * Q_free_air * dt
- p_absolute = m*R_specific*T/V_axial
- p_gauge = p_absolute - ambient_pressure

Initial mass is rho_ambient*V0, so the initial gauge pressure is approximately zero. Pressure is not capped at 13.79 kPa; the report only records whether the measured state exceeded the frozen working-pressure reference.

Pressure traction is recomputed from the current remeshed triangle geometry. Each triangle contributes p*A*n, distributed equally to its three vertices, following the SOFA SurfacePressureForceField convention. The root virtual annulus receives no pressure force.

## Running on Windows / Genesis 1.6

From the repository root, in the same Genesis 1.6 environment used for Stage 1:

    python -m py_compile code/R71_pneumatic/genesis/r71_vine_stage2.py
    python code/R71_pneumatic/genesis/r71_vine_stage2.py --selfcheck
    python code/R71_pneumatic/genesis/r71_vine_stage2.py

Optional GPU run:

    python code/R71_pneumatic/genesis/r71_vine_stage2.py --gpu

The default run is 3.0 s at dt=1e-4 s with 5 PBD substeps per scene step (solver dt=2e-5 s). Output report and CSV are local runtime artifacts; they are not committed by the runner.

## Acceptance gates for local review

1. py_compile and --selfcheck pass.
2. Genesis 1.6 builds the PBD scene; actual remeshed particle count is recorded (expected reference 9,749, not hard asserted).
3. Outer root ring alone is fixed; inner tail remains free.
4. Initial gauge pressure is approximately zero.
5. Lip displacement is inspected for sustained forward growth and negative-increment count.
6. Outer diameter is inspected against the 48.4–49.4 mm local target; inner-tail diameter and axial span are inspected for tail recruitment rather than ballooning.
7. Pressure is inspected against the 13.79 kPa reference; no artificial pressure clamp is used.
8. Nonlocal particle-contact audit has no unresolved pairs. The audit must not be described as triangle-level CCD.
9. Divergence volume is inspected only as an audit signal; any jump is not allowed to perturb axial gas volume.
10. CSV rows, report values, and runtime wall time are retained for review.

## Report contract

The JSON report always includes not_claimable, resolution_proxy, leakage_modeled=false, and gas_csv_status=PENDING_LOCAL.

gas_csv_status=PENDING_LOCAL means the generated local run output still requires inspection and acceptance. It does not mean a synthetic or external OpenModelica CSV was created.

## Design references and implementation boundaries

- Genesis PBD solver: native spatial-hash particle collision and rest-distance topology exclusion.
- SOFA SurfacePressureForceField: pressure on triangle/quad surfaces; a triangle's pressure contribution is distributed one-third to each vertex. This runner follows that force-distribution rule but does not copy SOFA source.
- RViMLab 2022-RAL SOFA soft-growing-robots: reference for soft-growing/everting sheath modelling and open-source plugin architecture. No source code is copied.
- XPBD / Small Steps: used as numerical design guidance for small time steps and contact stability; this Genesis runner is still Genesis PBD, not a reimplementation of XPBD.

References:
- Genesis PBD solver: https://github.com/Genesis-Embodied-AI/genesis-world/blob/main/genesis/engine/solvers/pbd_solver.py
- Genesis PBD options: https://genesis-world.readthedocs.io/en/latest/api_reference/engine/solvers/pbd_solver.html
- Genesis PBD cloth material: https://genesis-world.readthedocs.io/en/v1.2.1/api_reference/material/pbd/cloth.html
- SOFA SurfacePressureForceField: https://www.sofa-framework.org/api/master/sofa/html/classsofa_1_1component_1_1mechanicalload_1_1_surface_pressure_force_field.html
- RViMLab soft-growing robots: https://github.com/RViMLab/2022-RAL-SOFA-soft-growing-robots
- XPBD paper: https://mmacklin.com/xpbd.pdf
- Small Steps in Physics Simulation: https://diglib.eg.org/bitstream/handle/10.1145/3309486-3340247/02-14-macklin.pdf

## Explicit status

This is a formal Stage 2 implementation candidate, not a successful physical simulation claim. The previous local 5e-5 s stability observation is superseded for this harness-alignment branch by the user's 1e-4 s / 5-substep baseline. This repository runner has not yet been executed in the user's Windows Genesis 1.6 environment. Triangle-level CCD remains deferred.


## Six-item disposition for the dispatch

1. **stretch compliance — FIXED in formal defaults:** 1e-12 is set and reported as a resolution-proxy calibration only; no C10/D1 equivalence is claimed.
2. **particle / mesh resolution — FIXED in formal defaults:** n_path=60, n_theta=48, particle size=2.5 mm; the selfcheck verifies particle size is no greater than the approximately 3.17 mm circumferential edge. The remeshed count is measured at runtime against 9,749 as a benchmark, not hard-coded.
3. **control-volume closure — FIXED in implementation:** pressure feedback uses only V0 + pi*R^2*(lip_x-lip_x0). Divergence volume is an audit-only output.
4. **continuous eversion / diameter / tail recruitment — DEFERRED for acceptance:** the code now supplies dynamic face pressure, native Genesis particle self-contact, a measured lip coordinate, and OD/tail metrics, but it cannot promise monotonic eversion, constant OD, or tail recruitment before the Genesis 1.6 run passes. Triangle-level CCD is still deferred.
5. **friction hypothesis — FIXED as scope, not as a new calibration:** mu_self remains the supplied 0.84 proxy; friction is not used as a tuning lever to conceal contact/topology failure.
6. **open-source contact / force / sheath references — PARTIALLY FIXED:** Genesis native PBD particle collision and SOFA one-third triangle force distribution are used; RViMLab sheath topology informs the continuous U-fold. Full XPBD vertex-triangle / edge-edge CCD is deferred, and no LGPL source is copied.


## 2026-12-18 harness-alignment correction (commit pending)

The user's Windows Genesis 1.6 diagnostic run exposed physical divergence despite the previous code-level fixes. The six requested comparisons are dispositioned as follows:

1. **Pressure faces — WORKS-AS-INTENDED, made explicit:** `close_for_audit` returns the membrane faces separately from the virtually closed audit surface. The pressure callback now receives only `membrane_faces`; the virtual annulus is never loaded. A runtime assertion checks that the pressure-face count equals the original membrane-face count.
2. **Particle mass — FIXED:** the previous runner inferred a uniform mass from summed triangle area. The runner now reads Genesis' actual `cloth._particle_mass`, the per-particle mass calculated by `PBD2DEntity.sample()`. It also records the prior area-based estimate and their ratio for direct comparison. Genesis' cloth entity computes total mass as remeshed surface area times areal density and divides by particle count. See the Genesis source and cloth material documentation.
3. **Gravity — WORKS-AS-INTENDED before; now explicitly aligned:** PBDOptions gravity already overrode the global default and was zero, so the previous PBD cloth was already configured weightless. To remove ambiguity and match the local harness, both `SimOptions.gravity` and `PBDOptions.gravity` are now explicitly `(0,0,0)`.
4. **Air resistance — FIXED to harness:** changed from 0.001 to 0.0. Bending compliance remains 1e-5; bending iterations remain 10. Genesis documents air_resistance as a damping/air-drag parameter, so it is no longer active in this baseline.
5. **Lip tracking — FIXED:** removed the moving radius-band + percentile detector. The runner identifies the distal initial lip ring by its axial tip coordinate once, freezes those particle IDs, and tracks the median current x of that same ring throughout the run.
6. **Substeps — FIXED to harness:** changed the scene step to dt=1e-4 s and 5 substeps; the PBD solver interval is dt/substeps=2e-5 s. Gas and pressure state still update once per scene step, and no pressure/lip/diameter trajectory is prescribed.

No gas law, axial control-volume definition, pressure limit reference, stretch compliance, particle size, geometry, or leakage assumption was changed. This correction aligns implementation inputs; it does not itself establish physical eversion.


## 2026-12-18 v3 failure-driven audit update

The user's 1.5 s local Genesis 1.6 run is classified **FAIL**, not successful eversion:
- OD rose from 48.43 mm to 52.21 mm (maximum 52.69 mm).
- The lip advanced only 5.98 mm net, with 6,954 negative increments in 15,000 steps.
- Inner-tail axial span increased from 86.42 mm to 177.86 mm.
- Gas/pump bookkeeping remained consistent with the configured pump curve and axial control volume.
- Contact audit still reported 393 residual pairs; minimum nonlocal distance was 2.469 mm.

The v3 implementation update adds:
1. **Pressure-face decomposition:** each pressure audit reports triangle area, sum(Fx), and sum(Fradial) separately for outer wall, lip and inner tail. The virtual root annulus is explicitly reported with zero pressure force. Initial gas-side sign checks require outer radial force outward, lip resultant forward, and inner-tail radial force inward.
2. **Material-region tracking:** remeshed particles are mapped once to the initial Stage-1 mesh to freeze outer/lip/inner-tail material tags. The lip coordinate uses at least 20 fixed initial candidates and a median. Tail axial span is measured from the same frozen inner-tail material particles, not a moving spatial mask.
3. **Recruitment audit:** CSV records outer advance, inner-tail shortening and their mismatch. The acceptance gate allows at most 0.5 mm growth in tail span; recruitment mismatch tolerance is max(1.0 mm, 25% of the larger displacement).
4. **Numerical convergence probe:** stretch iterations are increased to 64 while the scene dt, five PBD substeps, bending compliance, stretch compliance, geometry, membrane density, gas law and pump curve remain unchanged. This is a solver-convergence experiment only.
5. **Pressure-field activation correction:** Genesis Custom force fields default inactive. The runner now explicitly activates the pressure field after scene build and fails closed if it is not active.
6. **Acceptance gates:** OD 48.4–50.0 mm (0.1 mm measurement tolerance below the 48.5 mm nominal lower edge); at least 95% of lip increments nonnegative within the configured tolerance; tail span growth <= 0.5 mm; material recruitment balance within the stated tolerance; pressure sourced only from pump flow plus pV=mRT. Particle contact audit does not replace a required visual penetration review or triangle-level CCD.

### Pressure-field activation audit

The v3 source previously registered `gs.force_fields.Custom(pressure_accel)` but did not explicitly call `activate()`. Genesis documents force fields as inactive when created. Therefore the prior 1.5 s run must be repeated before treating its cloth motion as a pressure-loaded result. The current runner explicitly activates the Custom field after `scene.build()`, checks its active state, and records that state in the JSON report. This is a code-path correction, not proof that the new pressure-loaded run will pass.

### Important constitutive limitation

**Genesis PBD.Cloth remains blocked for physical acceptance.** Its exposed membrane controls are edge stretch and bending compliance. They do not implement the frozen C10=50.3 MPa, D1=0 membrane constitutive law, nor a user-configurable triangle-area XPBD constraint. Raising edge-solver iterations can reduce numerical constraint residuals, but it cannot make the PBD cloth material equivalent to the specified hyperelastic membrane. The 64-iteration setting is therefore a convergence probe, not a claim that ballooning or material recruitment has been repaired.

### Minimum viable physical replacement if the PBD probe fails

Use a genuine implicit membrane FEM route (SOFA or equivalent):
- preserve the same open U-fold surface, material regions, root constraint and non-capped tip;
- use a membrane/shell constitutive model calibrated to the frozen C10/D1/thickness/density inputs;
- apply pressure as current-triangle surface traction, with no virtual root closure load;
- integrate with an implicit time integrator and sparse nonlinear solve;
- use triangle-level self-contact/CCD or a documented contact method, and retain the same gas-state coupling and acceptance CSV.
This is a solver replacement, not an animation or prescribed-trajectory workaround. A Genesis PBD-only path cannot honestly satisfy the C10/D1 constitutive requirement through compliance tuning alone.

The runtime JSON continues to preserve `not_claimable`, `resolution_proxy`, `leakage_modeled=false`, and `gas_csv_status=PENDING_LOCAL`. Local Genesis 1.6 physical acceptance remains pending.
