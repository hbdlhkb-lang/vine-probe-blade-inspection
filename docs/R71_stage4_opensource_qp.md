# R71 Stage 4 — gas-driven reduced-order QP time integration

## Status and claim boundary

Stage 4 now has a runnable reduced-order time integrator:
`r71_stage4_opensource_qp.py` exposes `run_simulation(config)`, a CLI,
CSV/JSON output, and an automated 1.5 s CI diagnostic. It is an independent
discrete-chain QP implementation informed by DiffVineSimPy's constrained
configuration update. It is **not** a Genesis FEM/IPC simulation, not a
faithful reproduction of DiffVineSimPy, and not evidence of physical eversion.

## Frozen gas boundary and area closure

The runtime loads the Stage-3 frozen file
`r71_vine_stage3_fem_config.json`, including:
- R=0.02425 m;
- r_inner=R-2*r_lip=0.01825 m, using the Stage-3 configured r_lip=0.003 m (a geometry sensitivity, not a measured/final fold radius);
- V0=0.0015 m^3;
- p_start=13.79 kPa gauge (the Stage-3 frozen working-pressure acceptance target; a start-pressure proxy, not a measured eversion onset);
- T=293.15 K, p_atm=101325 Pa, R_air=287.05 J/(kg K);
- Q_free=max(0,16.5-11.25*p_bar,gauge) L/min.

The two area quantities retain separate physical roles:
- A_tip: open-tip axial pressure-resultant area;
- A_gas=dV_eff/dL: derivative of the Stage-3 pressure-work control volume.

For the current Stage-3 annular closure they have the same numerical value,
pi(R^2-r_inner^2) approximately 8.011e-4 m^2 (conditional on the configured 3 mm lip-radius sensitivity), but are not interchangeable
definitions. The full-bore area is not used for the gas growth volume. The
Stage-3 source defines V_eff=V0+A_gas*L_growth.

## Self-consistent gas/startup/growth equations

Before eversion starts, the control volume is the fixed initial volume V0.
The pump pressurizes it according to the ideal-gas equation and the pump curve.
The fixed-volume pressure ODE has the exact solution implemented in
_pressure_after_fixed_volume_fill:

dp_g/dt = (p_atm/V0) * Q_free(p_g)

Growth starts when p_g reaches 13.79 kPa. This number comes from Stage-3
frozen_working_pressure_Pa, i.e. the existing working-pressure acceptance
target. It is used as a provisional start-pressure clamp because no measured
eversion-onset pressure has been supplied. It is not a measured material or
fold property and remains not_claimable pending pressure-onset measurement.

After onset:

dm/dt = rho_ambient * Q_free_air(p_g)

dL/dt = Q_free_air(p_g) * p_atm / (A_gas * p_abs)

V_eff = V0 + A_gas * L_growth

p_abs * V_eff = m * R_air * T

With no leakage and isothermal gas, the two flow terms balance:
dm*R_air*T = p_atm*Q_free*dt = p_abs*dV_eff. Thus pressure is held
approximately at the onset pressure during steady growth. The earlier
"cancellation" was not a reason to invent a second reservoir: it is the
expected steady-growth pressure balance. The code explicitly handles the
within-step transition from fixed-volume filling to growth, including the mass
that entered during the filling portion of that step.

This closure assumes the pump curve is truly free-air flow referenced to ambient
conditions, the gas is well mixed/isothermal, the effective annular volume is
the Stage-3 control volume, and leakage/line losses are negligible. The 3 mm fold radius and 13.79 kPa start
threshold are inherited model proxies, not independently measured physical
values. Those assumptions remain unvalidated; leakage_modeled=false.

## QP, contact and friction

Each time step:
1. Evaluate pump flow at current gauge pressure.
2. Fill at fixed V0 until onset if needed.
3. Compute growth rate from current absolute pressure and A_gas.
4. Update gas mass and expanding volume consistently.
5. Assemble and solve the discrete-chain QP using the current distal tangent.
6. Record pressure, flow, growth, chain geometry, segment-length residuals and
   contact diagnostics.

The QP includes root fixation, proximal inextensibility, distal growth equality,
curvature regularization, and normal wall half-space constraints for the leaf
lower wall and spar-web planes. No future centerline trajectory is scripted.

**Wall friction mu_wall=0.20 is not solved.** It is retained as a target
parameter and emitted with wall_friction_status=NOT_SOLVED_NOT_CLAIMABLE.
The current contact implementation is normal-only. A follow-up friction stage
must first validate stable active normal constraints/reactions, then add a
sequentially linearized Coulomb cone/tangent-force bound ||f_t||<=mu*f_n
(or its polygonal QP approximation), with stick/slip tests and
energy-dissipation checks. Do not interpret the current
contact_normal_reaction_proxy as Newtons: it is an optimizer multiplier
proxy, not a calibrated physical contact force.

## Wrinkling alpha and C10

wrinkling_alpha_per_pa remains configurable and defaults to zero.
The pressure-softening relation is a phenomenological calibration proxy.
C10=50.3 MPa is a hyperelastic material parameter; it is **not** alpha and
cannot be converted directly into alpha. Calibration requires measured or
high-fidelity computed fold moment versus pressure for the actual film,
thickness, fold geometry and boundary conditions. The report keeps
material-calibrated wrinkling moment in not_claimable.

## Run commands

From code/R71_pneumatic/genesis:

```powershell
python -m py_compile r71_stage4_opensource_qp.py test_r71_stage4_opensource_qp.py
python r71_stage4_opensource_qp.py --selfcheck
python -m unittest -v test_r71_stage4_opensource_qp.py
python r71_stage4_opensource_qp.py --duration-s 1.5 --dt-s 0.01 --csv artifacts/stage4/run_1p5s.csv --report artifacts/stage4/run_1p5s.json
python r71_stage4_opensource_qp.py --duration-s 20.7 --dt-s 0.01 --csv artifacts/stage4/run_20p7s.csv --report artifacts/stage4/run_20p7s.json
```

The reduced-order integration step defaults to 0.01 s for this small QP chain.
It is **not** a replacement for or modification of the frozen Genesis FEM
solver step (Stage-3 config dt=0.0001 s).

CSV includes step/time, gauge and absolute pressure, free-air flow, growth rate,
total chain length, tip coordinates, segment-length error, A_tip, A_gas,
effective gas volume, active wall constraints and a clearly named
QP contact-reaction proxy. JSON includes the closure equations, files, final
state, leakage_modeled=false, and not_claimable.

## Automated CI

.github/workflows/stage4-gas-qp.yml runs py_compile, selfcheck, unittest,
and the 1.5 s diagnostic on pushes to this branch, then uploads the CSV/JSON
artifact. This checks the reduced-order Python implementation in Ubuntu CI;
it does not execute the user's local Genesis 1.6 CUDA installation.

## Open-source provenance

| Reference | Use | License state |
|---|---|---|
| CoMMALab/DiffVineSimPy sim/vine.py, sim/solver.py | Primary constrained-QP architecture reference | No root LICENSE found in inspected snapshot; unverified; no code copied |
| CoMMALab/ActVineSimPy pbd_vine.py | PBD comparison/backup | No root LICENSE found in inspected snapshot; unverified; no code copied |
| charm-lab/Vine_Simulator | Contact/growth organization comparison | No root LICENSE found in inspected snapshot; unverified; no code copied |
| Ahsoka/VinePlanner | Pressure/friction propagation plausibility only | MIT; LDPE-fitted constants not transplanted |
| SPROUT-MITLL/sprout | Hardware/control reference | MIT |
| xxm19/panovine | Distributed sensing/data reference | MIT |
| SOFA soft-growing-robots | Local fold geometry comparison | MIT |

Do not copy upstream source unless its license is verified and compatible.


## 1.5 s automated diagnostic snapshot

GitHub Actions run 5 (head code commit `8ec81e4`) completed successfully:
- py_compile: PASS;
- selfcheck: PASS (9 checks);
- unittest: PASS (10 tests);
- 1.5 s reduced-order run: completed, 150 steps at 0.01 s.

The generated trace reports final gauge pressure 13.790 kPa, final growth
0.19721 m, final chain length 0.49721 m, and maximum segment-length residual
2.78e-17 m. The wall constraints were inactive throughout this straight-chain
diagnostic, so the reported normal-contact reaction proxy is zero; this run
does not exercise friction or contact loading. The run status remains
`REDUCED_QP_TIME_INTEGRATION_COMPLETED_NOT_PHYSICAL_PASS`.

The diagnostic artifact is attached to workflow run
`50257266216` (artifact `stage4-1p5s-diagnostic`). CI ran on Ubuntu/Python
3.11 and is not the user's local Genesis 1.6 GPU validation.
