# R71 Stage 3 — Genesis 1.6 FEM/IPC index and force-buffer correction

## Revision status

- Branch: `r71-stage3-fem-shell`
- Base lineage remains Stage 2 v4: `956c5cffd0794628db9ee204f4040787df15c47c`
- This revision fixes the local Genesis 1.6 hotfixes reported against `841ccd4`.
- No frozen geometry, material, pump curve, gas model, or 20.7 s input is intentionally changed.
- A local Genesis 1.6 CUDA run is still required. Repository edits and static checks are not evidence that the 100-step or 1.5 s runtime gates pass.

## Frozen inputs retained

- Nominal OD 50 mm; natural OD 48.5 mm; natural radius 24.25 mm.
- Inner diameter 48.5 mm as frozen in the Stage 3 surface geometry; film thickness 0.12 mm.
- C10=50.3 MPa; D1=0; density 1417 kg/m^3.
- Pump curve: `Q=max(0,16.5-11.25*p_bar_gauge) L/min`.
- Gas law: `p_absolute=m*R*T/V_axial`; `V_axial=V0+pi*R^2*(lip_x-lip_x0)`.
- Divergence volume remains audit-only and is never pressure feedback.
- Stage duration remains the frozen 20.7 s; the 1.5 s diagnostic is an explicit shortened local run.
- Open continuous U-fold tip; no cap, no prescribed front trajectory, no `set_verts_pos`.

The Stage 1 areal-density input is now derived from the actual Stage 3 fields:
`rho_area_kg_m2_target = rho_kg_m3 * thickness_m = 0.17004 kg/m^2`.
This removes the stale `rho_area_kg_m2` key lookup without changing density or thickness.

## Genesis 1.6 integration fixes

1. Import `IPCCoupler` from `genesis.engine.simulator`, avoiding the reported `genesis.engine.couplers` circular import.
2. FEM options use `use_implicit_solver=False` for the FEM.Cloth + IPC path, matching the locally verified Genesis 1.6 compatibility setting.
3. `_ipc_objects.find("cloth_0_0")` may return a list; the first object is selected before registering the Animator.
4. The force attribute is handled as a flattened per-vertex 3-vector view, so (N,3,1) and equivalent exposed shapes are supported.
5. The force buffer is initialized to exact zeros at `patched_trimesh` time, using the actual incoming IPC mesh vertex count, before Animator build callbacks can run.
6. The actual Genesis 1.6 cloth shell is reported and checked as `StrainLimitingBaraffWitkinShell`, obtained from `_ipc_strain_limiting_shell`. No `NeoHookeanShell` claim is made.

## Persistent material identity and topology correspondence

The previous implementation treated the numeric index in `cloth.get_verts_pos()` as a persistent material ID. That assumption is removed.

- At initialization, current Genesis vertices are matched one-to-one to the frozen Stage 1 rest-geometry anchors by spatial coordinates.
- The Genesis surface triangle indices are transformed into the same stable rest-anchor ID space.
- On every step, current Genesis positions are matched one-to-one to the previous stable material positions. Duplicate assignments or anchor drift above 0.75 particle spacing fail closed; no silent index fallback is permitted.
- The mapped current triangle list is also checked against the frozen rest-mesh triangle adjacency in stable-ID space on every step. A vertex map that is spatially plausible but changes material-neighbor connectivity is rejected.
- Lip candidates, outer/lip/inner-tail material regions, OD, inner-tail OD/span, recruitment, and pressure face tags all use this same stable ID space.
- Pressure nodal forces are assembled on the stable-ID surface topology, then mapped back into the current Genesis array order before being passed to the IPC hook.
- Inside the IPC Animator, live IPC vertex positions are matched one-to-one to the current Genesis source positions. The force vector is reordered into the actual IPC vertex order before writing the native attribute.
- Both maps record maximum geometric matching error. Ambiguous or non-bijective mappings raise an error rather than producing a plausible-looking but invalid CSV.

This is a geometry-anchor correspondence, not a claim that Genesis exposes a universal persistent vertex-ID API. The mapping tolerance is deliberately strict and must be verified in the local runtime.

## Pressure-force buffer and zero-pressure behavior

- The IPC mesh receives `FiniteElementExternalForce` and an explicitly enabled `external_force/is_constrained` mask.
- Force storage is initialized to `zeros((N,3))` when the actual IPC mesh is created.
- The IPC Animator reads the current IPC position attribute and reorders the source nodal forces by a one-to-one geometric map.
- Each membrane triangle contributes `p*A*n/3` to each of its three vertices; virtual root closure triangles are excluded.
- At exactly zero gauge pressure, the assembled nodal force must be exactly all-zero. The main run now raises immediately if this invariant is violated.
- The one-triangle force probe still checks that a positive known +Z load produces a positive +Z response through the actual IPC hook.

## New mandatory selfcheck: 100-step zero-load invariance

Before the normal 1.5 s or 20.7 s simulation is accepted, selfcheck builds the full FEM.Cloth + IPC membrane with:
- zero gauge pressure;
- zero gravity;
- zero external nodal forces;
- no kinematic vertex updates;
- root boundary constraint unchanged.

It advances 100 simulation steps and measures displacement against the initial stable material IDs. Hard thresholds:
- maximum displacement of every vertex < 0.01 mm;
- maximum displacement of the frozen lip material IDs < 0.01 mm;
- force buffer remains exactly zero;
- every per-step material correspondence remains one-to-one and within its geometric tolerance.

Any failure blocks selfcheck. The test does not replace the separate positive-pressure force-direction probe.

## Required local verification

Run from repository root in the Genesis 1.6 GPU environment:

```powershell
python -m py_compile code/R71_pneumatic/genesis/r71_vine_stage3_fem.py
python code/R71_pneumatic/genesis/r71_vine_stage3_fem.py --selfcheck
python code/R71_pneumatic/genesis/r71_vine_stage3_fem.py --duration-s 1.5 --report "D:/Genesis/r71_stage3_check/run_1p5_fem3.json" --csv "D:/Genesis/r71_stage3_check/run_1p5_fem3.csv"
```

The 1.5 s CSV must explicitly compare step 0 and step 1 for:
- `lip_x_m` and `lip_increment_m`;
- `p_applied_Pa` (the pressure actually used for that step) and `p_gauge_Pa` (post-step gas state);
- `V_axial_control_m3`;
- `Q_free_air_L_min`;
- `material_mapping_max_error_m` and `force_mapping_max_error_m` (stable material map and live IPC force-buffer map).

A step-1 lip displacement cannot be accepted as physical unless the zero-load gate passes and the live material correspondence is bijective. The initial ambient gauge pressure is normalized to exactly 0 when its floating-point residual is below 1e-8 Pa. The CSV includes `p_applied_Pa` separately from the post-step `p_gauge_Pa`, so step 1 cannot be misread as having been driven by pressure calculated after the step. The CSV is the decision artifact; do not infer a successful 1.5 s run from a successful compile or selfcheck.

## Current evidence boundary

This commit contains the code/config/report corrections. The repository environment cannot execute the user's local Windows Genesis 1.6 CUDA installation or access `D:/Genesis`; therefore it does not claim:
- that the 100-step zero-load invariance test has passed;
- that the positive-pressure probe passes on the local GPU;
- that the corrected 1.5 s run has been produced;
- that step 0/step 1 lip continuity has been demonstrated.

The run remains `NOT_CLAIMABLE` until the user supplies the local selfcheck JSON and the 1.5 s CSV/JSON. Keep `not_claimable`, `resolution_proxy`, `leakage_modeled=false`, and `gas_csv_status=PENDING_LOCAL` in the runtime report.


## IPC contact activation distance

The runner derives `contact_d_hat` from the frozen film thickness using
`contact.contact_d_hat.thickness_ratio`. The current default ratio is 0.4,
so for a 0.12 mm film the derived value is 0.048 mm (4.8e-5 m). The allowed
configuration band is 0.2–0.5 times film thickness. This is an IPC contact
barrier activation-distance/resolution proxy, **not** a new physical material
parameter and not a replacement for the shell's physical thickness. The value
is passed explicitly to `gs.options.IPCCouplerOptions(contact_d_hat=...)`
in both the production runner and the zero-load invariance probe. Genesis
documents `contact_d_hat` as the contact distance threshold; its default is
much larger than this thin membrane's scale, so leaving it unspecified is not
acceptable for this model.

## Physical acceptance now requires working pressure

The pump/gas gate additionally requires the simulated gauge pressure to reach
the frozen 13.79 kPa working-pressure target during the requested run. A run
that completes its requested duration but never reaches the target cannot pass
the pressure gate. This is independent of the OD, lip advancement, inner-tail
span, recruitment, contact residual, and material correspondence gates. A
mapping failure remains a hard stop: do not relax one-to-one correspondence
tolerances or continue with guessed material IDs to manufacture a pressure
trace. The local 1.5 s run and its CSV/JSON remain mandatory physical evidence.


The retained vertex-distance proximity audit now uses the derived `contact_d_hat`
as its current-position proximity threshold, while retaining particle spacing
only to exclude pairs that were local neighbors in the rest mesh. Its output
records both distances explicitly. This is still a **vertex-distance proxy**,
not a count of native IPC contact constraints and not triangle-level CCD; a
zero result is therefore necessary but not sufficient for visual contact
acceptance. Do not interpret the former 2.5 mm audit threshold as the IPC
barrier distance.


## R72 — pressure-work consistency, gas-side face audit, and physical ablations

### Failure interpretation from the 1.5 s local evidence

The run is **numerically stable but physically FAIL**. Reaching 25.31 kPa does not demonstrate eversion. The reported 0.494 mm lip advance, 4277 negative lip increments, almost unchanged inner-tail axial span, and collapse of inner-tail OD are retained as failure evidence.

A key inconsistency was found between the pressure-loaded surface and the gas control-volume derivative:

- The continuous U-fold model applies pressure to the outer wall, fold lip, and inner tail. The outer wall receives outward radial traction; the inner tail receives inward radial traction; the lip receives forward axial traction.
- With r_inner_tail = R - 2*lip_radius, the axial pressure virtual-work area is the annulus pi*(R^2-r_inner_tail^2), not the full disk pi*R^2.
- For R=24.25 mm and r_inner_tail=18.25 mm, the annular area is approximately 8.011e-4 m^2; the full disk is 1.847e-3 m^2.
- At 25.31 kPa, these imply approximately 20.28 N and 46.76 N, respectively. The user-reported 21.54 N lip axial force is consistent with the annular pressure area, not the full disk.
- The gas volume increment is therefore now dV = A_annulus * lip_increment. Frozen OD, ID/natural radius, film thickness, material, pump curve, V0, and 20.7 s duration are not altered. Only the derived pressure-volume cross-section is made consistent with the actual pressurized annular surface.

This is an energy-consistency correction, not a parameter fit. The new pressure history must be rerun; the old 25.31 kPa trace is not carried forward as a validated result.

### SOFA reference comparison

Reference source: RViMLab/2022-RAL-SOFA-soft-growing-robots, SofaMAMMOBOT/python3/src/SofaMAMMOBOT/nodes/sheath.py, and SofaMAMMOBOT/examples/SheathAlone.py.

The reference creates a triangular sheath surface and attaches SurfacePressureForceField to that surface without selecting a separate lip-only patch. It uses a negative scalar pressure (-7e4 Pa) with its mesh winding. SOFA documentation states that the force is applied in the direction of each surfel normal. Therefore the sign in the reference cannot be copied without matching its mesh orientation.

The Stage-3 implementation keeps pressure on the full physical membrane surface (outer + fold lip + inner tail), excludes only the virtual root closure, and checks the expected directions. It now transfers the frozen Stage-1 face tags by canonical triangle vertex IDs instead of majority-voting nearby particle tags; this prevents boundary lip triangles from being silently reclassified as outer-wall faces.

The inner-tail inward radial traction is retained: for the annular gas region between the two folded layers, it is the opposite-facing boundary traction to the outer-wall outward traction. A future change to outward pressure on the inner tail would represent a different gas-side topology, not a harmless sign tweak.

### Per-step work and elastic-energy audit

The CSV now includes:

- dV_m3 and gas_pressure_work_J = p_applied * dV;
- gas_pressure_work_full_bore_counterfactual_J, retained only to expose the former area mismatch;
- lip_axial_force_work_J, lip_pressure_vector_work_J, outer/inner-tail pressure work, total pressure-surface work, and their balance residual;
- per-step Green-strain membrane stretching-energy estimate and dihedral-hinge bending-energy estimate.

The stretch and bending values are explicitly audit proxies, not the native libuipc shell potential. They are suitable for locating whether deformation energy rises sharply, but must not be described as exact Genesis solver energy or material calibration.

The report contains step-0/step-1 rows, cumulative gas work and surface work, and the final energy estimates. The CSV remains the authoritative per-step trace.

### Physical ablation controls

All ablations continue to run the real Genesis FEM + IPC solver; none prescribes vertex positions or a lip trajectory.

- Contact disabled: --diagnostic-disable-contact
- Contact friction disabled, contact retained: --diagnostic-disable-contact-friction
- Zero material friction: --diagnostic-friction-mu 0
- One-tenth bending stiffness: --diagnostic-bending-scale 0.1

These flags are diagnostic overrides only. The baseline configuration remains the frozen one. An ablation run is not eligible for physical acceptance unless it uses the baseline parameters and passes all independent geometry/contact/eversion gates.

### Mapping report-generation hardening

mapping_gate and force_mapping_gate are initialized before the runtime loop, so a completed CSV cannot be followed by an UnboundLocalError while building the acceptance report. Identity-first and Hungarian fallback calls/vertex counts are reported separately for both material mapping and live IPC force-buffer mapping. The existing maximum-drift gate is unchanged.

### Local verification still required

This repository environment does not have the user's Windows Genesis 1.6 CUDA/libuipc runtime or access to D:/Genesis. Static syntax checks can run in CI, but they do not substitute for the requested local GPU validation.

Run baseline first:

```powershell
python -m py_compile code/R71_pneumatic/genesis/r71_vine_stage3_fem.py
python code/R71_pneumatic/genesis/r71_vine_stage3_fem.py --selfcheck
python code/R71_pneumatic/genesis/r71_vine_stage3_fem.py --duration-s 1.5 --report "D:/Genesis/r72_baseline/run_1p5.json" --csv "D:/Genesis/r72_baseline/run_1p5.csv"
```

Then run each ablation into a separate output directory, changing only the named flag. Compare lip growth, lip negative-step fraction, inner-tail OD/span, pressure history, contact residuals, work balance, and stretch/bending estimates. Do not use a no-contact result as a physical success claim.


### Follow-up acceptance safeguards and diagnostic scale

- The default contact ratio is set to 0.4166666667, so a 0.12 mm film derives exactly 5.0e-5 m d_hat, matching the reported local diagnostic. The same derived d_hat is now explicitly passed into the zero-load selfcheck as well as the force probe and production run.
- A lip-growth gate requires at least one particle spacing (2.5 mm) over the requested diagnostic interval. This is only a minimum resolvability/failure detector, not a performance pass criterion.
- A conservative inner-tail OD retention warning/gate flags retention below 80% of its initial value. This is a diagnostic threshold, not a material specification. Even if all numeric gates pass, the report status remains pending bench validation and is never labeled a physical pass.
- The total gas-work minus total surface-work residual includes radial pressure work. For the axial area consistency check, use the separate gas-work minus lip-axial-work residual.
- A Stage-1 triangulated surface calculation gives a lip projected-area / analytic annulus-area ratio of about 0.964; the selfcheck allows an 8% discretization band.


### Reference support/contact geometry caveat

The SOFA SheathAlone scene also creates a guide collision object under the sheath; the FullSystem scene additionally creates a catheter with its own collision surface. Stage 3 currently contains only the continuous membrane shell and its self-contact, with no separate guide/catheter collision partner. Thus the inward pressure direction on the inner tail is consistent with the reference, but the amount of inner-tail collapse is not validated against an equivalent support/contact environment. The contact/friction ablations should be followed by a separate support-sensitivity study only if the baseline/contact results indicate that the unsupported inner tail is the limiting mode; do not silently add a rigid mandrel or catheter to the frozen design.
