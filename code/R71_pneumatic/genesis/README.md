# R71 Genesis 1.6 — FEM.Cloth + IPC kinematic shell fallback

## Latest visual-framing revision

The 207-step FEM.Cloth+IPC trajectory, scene geometry, wall layout, solver settings, and kinematic schedule are unchanged. This revision changes camera framing only:
- Two cameras are registered before `scene.build(n_envs=0)`.
- The primary camera is an inside-cavity side-oblique close-up, looking across the cavity width toward the tube. It is intended to make both the tube cross-section and the full axial extent legible in the 16:9 frame.
- A second inside-cavity near top-down camera gives an overview of the full axial extent.
- The five existing close-up keyframe names are retained; additional overview images are saved for initial and final states.
- Wall material/color and IPC settings are not changed. Camera rendering is observational only and does not affect the 207 solver steps.

The camera framing is a proposed improvement, not yet locally verified on the user's machine. Each render still records its own `saved`, path, dimensions, or actual error in the JSON report.

## Control method: kinematic setter, not IPC constraint

Genesis 1.6 IPC rejects `set_vertex_constraints` and `update_constraint_targets`; neither is called. The active motion control uses the locally probed public `FEMEntity.set_verts_pos(vertices)` method:

~~~python
initial = shell.get_verts_pos()
x_tail = initial[:, 0].min()
target = initial.copy()
target[:, 0] = x_tail + (initial[:, 0] - x_tail) * axial_scale
shell.set_verts_pos(target)
~~~

The loop advances `scene.step()`, applies prescribed coordinates using `set_verts_pos`, reads positions back, and checks finiteness. These are distinct operations:
- FEM.Cloth+IPC solver step: advances the shell/contact simulation.
- `set_verts_pos`: directly prescribes the mesh coordinates after the solver step.
- The setter is **not** a fixed-vertex IPC constraint, a contact law, or a solver-emergent boundary condition.

The preset trajectory is:
- extend: axial scale 1.0 → 1.50 over the first 68% of the source interval;
- photo: hold at 1.50 from 68% to 82%;
- retract: reverse 1.50 → 1.0 over the final 18%.

It creates visible mesh-coordinate motion. It is **not** material feed, a rigid plug, pressure-driven eversion, a U-fold, or motorized retraction.

## Gas history, time compression, and constitutive mapping

- The 20.7 s OpenModelica CSV is sampled for pressure and mass-flow logging. Pressure is not applied as surface traction and does not drive the preset coordinates.
- CSV `v_growth_m_s` is not used to set the mesh/front trajectory. No least-squares `v_growth ~ pressure` fit or first-order pressure-lag model is used as a growth law. There is no pressure-to-growth or bidirectional gas–membrane coupling.
- The solver clock is compressed relative to the 20.7 s source history. The JSON records the compression factor and simulated duration. This is numerical time mapping, not a faster real pump.
- In `r71-e-proxy` mode, the code sets `E_proxy = 2*C10*(1+nu)` to populate `FEM.Cloth.E`. This is only an explicit numerical proxy, not a Neo-Hookean constitutive equivalence; C10/D1 are not passed directly to Genesis. The 208 MPa `e-contrast` option remains a separate comparison.
- OD=50 mm and natural ID=48.5 mm imply 0.75 mm radial thickness, conflicting with the frozen 0.12 mm film parameter. Both values remain unchanged and the report records the inconsistency.

## Outputs

Under `out/genesis_cloth/`:
- `r71_single_cylinder_shell.obj`
- `r71_cloth_process.csv` (207 rows for the default run)
- `r71_cloth_report.json`
- `keyframe_000_initial.png`, `keyframe_*_extend_mid.png`, `keyframe_*_photo.png`, `keyframe_*_retract.png`, `keyframe_*_final.png` (close-up)
- `keyframe_000_initial_overview.png` and `keyframe_*_final_overview.png` (overview)

## Windows run

~~~bat
git pull origin main
D:\Genesis\venv\Scripts\python.exe -m py_compile code\R71_pneumatic\genesis\r71_genesis_cloth.py code\R71_pneumatic\genesis\r71_cloth_check.py
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_cloth_check.py --require-genesis
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_genesis_cloth.py --duration-s 20.7 --steps 207
~~~

## Explicit limitations

- Single open-ended cylindrical midsurface; no U-turn return sleeve, U-fold, or 180-degree eversion.
- No pressure traction, pressure-driven growth, mass-conserving membrane feed, or bidirectional gas–membrane coupling.
- No motor/reel retraction or solver-emergent extension/retraction.
- IPC vertex constraints are unsupported in this tested coupler path and are not called; no FEM vertex anchor is claimed.
- Rigid-rigid and rigid-ground contact remain disabled; cloth/rigid IPC contact remains enabled.
- The FEM material mapping is not a constitutive equivalence; the OD/ID/thickness inconsistency remains unresolved.
- Full blade-scale prediction and experimental validation are not claimed.
