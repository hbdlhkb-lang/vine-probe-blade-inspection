# R71 Stage 3 — Genesis FEM shell + IPC

## Status and lineage

- New branch: `r71-stage3-fem-shell`
- Base: Stage 2 v4 commit `956c5cffd0794628db9ee204f4040787df15c47c`
- Runner: `code/R71_pneumatic/genesis/r71_vine_stage3_fem.py`
- Config: `code/R71_pneumatic/genesis/r71_vine_stage3_fem_config.json`
- This branch stops the Stage 2 PBD route. It does not modify or claim Stage 2 passed.

## Frozen inputs retained

The Stage 2 geometry, open U-fold tip, continuous surface, nominal OD/ID/radius, film thickness, gas volume model, ambient gas state, pump curve, pressure limit, scene dt/substeps, and duration axis are copied without change. In particular:
- nominal OD 50 mm; natural OD 48.5 mm; natural radius 24.25 mm;
- film thickness 0.12 mm;
- pump curve Q=max(0,16.5-11.25*p_bar_gauge) L/min;
- V=V0+A_cross*(lip_x-lip_x0), p_abs=m*R*T/V;
- divergence volume remains audit-only and never feeds pressure;
- tip remains open; no end cap or virtual-root pressure surface.

## Material parameter proxy

Genesis FEM.Cloth receives:
- C10 = 50.3 MPa (frozen input);
- D1 = 0 (frozen input; recorded, not claimed to be recovered by E/nu);
- small-strain shear proxy mu=2*C10=100.6 MPa;
- nu=0.49;
- E=2*mu*(1+nu)=299.788 MPa;
- rho=1417 kg/m^3;
- thickness=0.00012 m;
- bending coefficient kappa=E*h^3/[24*(1-nu^2)]=2.840470588235294e-5 N m.

This is explicitly a **C10/D1-to-Genesis E/nu calibration proxy, not constitutive equivalence**. D1=0 incompressibility is not exactly represented by nu=0.49, and this parameter conversion is not a fitted material test.

## Pressure load path and activation

A Genesis `Custom` force field is not used for FEM/IPC loading. In Genesis source, the FEM solver skips its own FEM stepping when IPCCoupler is active; therefore a PBD-style force field must not be assumed to reach IPC cloth vertices.

The runner instead installs libuipc `FiniteElementExternalForce` on the triangle mesh before IPC world initialization. It explicitly enables the dedicated `external_force/is_constrained` vertex mask, then registers an IPC Animator callback to update the per-vertex `external_force` array every frame. Each current membrane triangle receives p*A*n and its contribution is distributed equally to its three vertices. The virtual root annulus is not in the loaded face array and receives zero force.

The selfcheck creates a one-triangle Genesis FEM.Cloth + IPCCoupler scene, applies a known nonzero nodal force through this exact hook, advances one step, and requires a measurable vertex displacement. A registration flag alone is not accepted as proof of load activation.

Runtime report fields include:
- `pressure_force.active`;
- `animator_calls`;
- `units = N per vertex`;
- `force_constitution = FiniteElementExternalForce`;
- the virtual-root force remains exactly zero.

## FEM and IPC implementation

- `gs.materials.FEM.Cloth(E, nu, rho, thickness, bending_stiffness, friction_mu)`;
- `gs.options.IPCCouplerOptions()`;
- CUDA backend required by IPC;
- only a surface mesh morph is passed to FEM.Cloth;
- root ring is fixed through libuipc FEM `is_fixed` vertex attributes;
- open distal tip is not capped;
- IPC's native contact/CCD path is active; a separate vertex-distance contact audit is retained as a diagnostic proxy and does not replace visual review.

The runner records the actual runtime IPC shell constitution class and makes the NeoHookeanShell check explicit. If the installed Genesis 1.6 build selects a different shell constitution, the report fails that constitutive-backend gate rather than silently relabeling it NeoHookeanShell.

## Retained diagnostics and gates

Retained from Stage 2 v4:
- outer/lip/inner-tail pressure-face area, sum(Fx), sum(Fradial);
- 36 fixed initial lip candidates and median tracking;
- fixed material-region tags transferred from the initial surface;
- outer advance, inner-tail shortening, recruitment mismatch;
- pump/gas CSV and axial control volume;
- divergence-volume audit only;
- contact audit and visual penetration review.

Acceptance thresholds:
- OD 48.4–50.0 mm;
- lip nonnegative increments >=95%;
- inner-tail axial span growth <=0.5 mm;
- recruitment mismatch <=max(1.0 mm, 25% of the larger displacement);
- any residual contact pairs require visual review;
- pressure only from pump curve plus pV=mRT.

The JSON preserves `not_claimable`, `resolution_proxy`, `leakage_modeled=false`, and `gas_csv_status=PENDING_LOCAL`. No prescribed front_x(t), diameter, or pressure trajectory is introduced. No `set_verts_pos` call exists in the runner.

## Local commands (Windows / Genesis 1.6 / GPU)

From repository root:

```powershell
python -m py_compile code/R71_pneumatic/genesis/r71_vine_stage3_fem.py
python code/R71_pneumatic/genesis/r71_vine_stage3_fem.py --selfcheck
python code/R71_pneumatic/genesis/r71_vine_stage3_fem.py --duration-s 1.5 --report "D:/Genesis/r71_stage3_fem_check1/run_1p5_fem.json" --csv "D:/Genesis/r71_stage3_fem_check1/run_1p5_fem.csv"
```

The `--selfcheck` runtime force probe requires Genesis 1.6, libuipc, and a working CUDA GPU. A static geometry/material check is not a substitute for this one-triangle load-effect test. The 1.5 s diagnostic is not run or claimed by this repository change; it must be produced on the user's local GPU environment.

## Known implementation risks

1. Genesis versions may differ in the actual IPC cloth constitution selected behind `gs.materials.FEM.Cloth`. The runtime constitution class is recorded and checked; if it is not NeoHookeanShell, do not claim the requested hyperelastic shell model is active.
2. The runner uses the private Genesis IPCCoupler integration point `_add_fem_entities_to_ipc` to attach the libuipc external-force constitution and animator. This is version-sensitive by design; a changed private API fails loudly during selfcheck/build rather than silently dropping pressure.
3. The material conversion is a calibration proxy. A uniaxial/biaxial membrane coupon calibration is still needed before asserting physical C10/D1 equivalence.
4. IPC contact does not remove the need to inspect the 1.5 s mesh and contact diagnostics visually.

## Alternative if the local IPC hook or Genesis runtime is unavailable

Use a standalone libuipc/pyuipc CUDA scene with a triangle mesh, a native shell constitution (NeoHookeanShell if the installed binding exposes it), FiniteElementExternalForce, and an Animator callback. This remains a real implicit IPC/FEM solve and can reuse the same surface mesh, pressure nodal-force assembly, gas state, and acceptance CSV. It is preferable to returning to PBD or prescribing a kinematic front trajectory.
