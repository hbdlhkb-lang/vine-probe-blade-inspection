# R71 Genesis 1.6 — FEM.Cloth + IPC kinematic shell fallback

## Fixes in this revision

The previous local run completed 207 FEM.Cloth+IPC steps, but:
- Genesis 1.6 IPC rejects `set_vertex_constraints` and `update_constraint_targets`; both calls are removed.
- Genesis rejects `scene.add_camera()` after `scene.build()`; the camera is registered before build and reused for each `camera.render()`.

## Control method and exact API

The active control method is the locally probed public `FEMEntity.set_verts_pos(vertices)`. The active script applies a full vertex-position array to the built FEM entity. It does not call IPC vertex constraints.

~~~python
initial = shell.get_verts_pos()
x_tail = initial[:, 0].min()
target = initial.copy()
target[:, 0] = x_tail + (initial[:, 0] - x_tail) * axial_scale
shell.set_verts_pos(target)
~~~

The loop advances `scene.step()`, applies the prescribed coordinates using `set_verts_pos`, reads `get_verts_pos()` back, and checks finiteness. This is a kinematic coordinate override, not a dynamic boundary constraint.

Trajectory schedule:
- extend: axial scale 1.0 → 1.50 over the first 68% of the source interval;
- photo: hold at 1.50 from 68% to 82%;
- retract: reverse 1.50 → 1.0 over the final 18%.

It creates visible front-coordinate motion and changes the shell mesh coordinates. It is **not** material feed, a rigid plug, pressure-driven eversion, a U-fold, or motorized retraction. The FEM solver does not discover this trajectory.

## Camera and keyframes

One camera is created before `scene.build(n_envs=0)`. After build, the same camera renders initial, extension-midpoint, photo, retract, and final states. Each report record contains `saved`, image path and shape, or the actual rendering error. No camera is created after build.

## Windows run

~~~bat
git pull origin main
D:\Genesis\venv\Scripts\python.exe -m py_compile code\R71_pneumatic\genesis\r71_genesis_cloth.py code\R71_pneumatic\genesis\r71_cloth_check.py
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_cloth_check.py --require-genesis
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_genesis_cloth.py --duration-s 20.7 --steps 207
~~~

Outputs under `out/genesis_cloth/`: shell OBJ, process CSV, report JSON, and five PNG keyframes when rendering succeeds.

## Model boundaries

- Four fixed cavity walls retain the tested 0.10 mm seam clearance.
- IPC rigid-rigid and rigid-ground contact remain disabled; cloth/rigid contact remains enabled.
- The active geometry remains one open-ended cylindrical midsurface; no U-turn or return sleeve.
- `r71-e-proxy` is an assumed FEM.Cloth E input, not a C10/D1 Neo-Hookean equivalence. `e-contrast` is a separate 208 MPa comparison.
- Gas pressure and mass flow are logged only. Pressure is not applied as traction and does not drive the prescribed trajectory.
- Time compression is reported; the real pump history remains 20.7 s.

## Cannot be claimed

- IPC vertex constraints or a fixed FEM vertex anchor.
- U-fold, 180-degree eversion, or solver-emergent fold propagation.
- Pressure-driven growth, fluid–membrane coupling, or mass-conserving material feed.
- Motor/reel retraction, full blade-scale prediction, or experimental validation.

## Frozen parameter inconsistency retained

OD=50 mm and natural ID=48.5 mm imply 0.75 mm radial thickness, while the frozen film thickness is 0.12 mm. Both remain unchanged and separately reported.
