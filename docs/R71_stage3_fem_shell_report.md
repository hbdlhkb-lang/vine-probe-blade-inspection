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
