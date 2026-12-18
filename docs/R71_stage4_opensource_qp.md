# R71 Stage 4 — open-source-informed gas-driven QP chain

Status: **code scaffold pushed; local Genesis/physics validation pending**.

## Main solver choice

Stage 4 uses a discrete-chain QP formulation as the primary direction, guided by
the architecture described in CoMMALab/DiffVineSimPy (`sim/vine.py`): solve a
constrained next configuration rather than prescribing a centerline trajectory.
ActVineSimPy's PBD implementation remains a comparison/backup reference. This
repository contains an independent adapter, not copied upstream solver code
and not a claim of bit-for-bit or experimentally validated reproduction.

The current kernel assembles a small dense QP with:
- proximal-segment inextensibility;
- a distal growth-length equality driven by the current distal tangent;
- a fixed root node;
- discrete curvature regularization;
- blade leaf/web wall half-space inequalities.

The distal segment is the growth coordinate; it is not simultaneously frozen
by an inextensibility equality. No future path, time-indexed trajectory, or
kinematic vertex setter is used.

## Gas-driven growth boundary

The exogenous upstream `grow_rate` input is replaced by:

`dL/dt = Q_free_air(p_gauge) * p_atm / (A_gas * p_abs)`

with `Q_free_air=max(0,16.5-11.25*p_bar) L/min`, where
`p_bar=p_gauge_Pa/1e5` and `p_abs=p_atm+p_gauge`.

- `A_gas=dV_gas/dL` is the gas-volume growth area.
- `A_tip=pi*(R_outer^2-R_inner^2)` is the open-tip axial pressure-resultant area.
- These are separate quantities and must not be silently equated.
- The conversion assumes the pump curve is standard/free-air flow referenced
  to ambient pressure. If the source curve is actual outlet volumetric flow,
  the pressure conversion must be changed.
- Gas update is isothermal ideal-gas mass balance with ambient-reference density.
  `leakage_modeled=false`.

The code deliberately requires the caller to supply `A_gas`; its physical
control-volume value remains to be confirmed from the adopted gas boundary.

**Important coupling caveat:** do not update pressure by using the same
`dV=A_gas*dL` volume increment and the growth-rate equation simultaneously.
With free-air mass inflow `dm/dt=rho_ambient*Q_free_air`, that substitution
makes the ideal-gas pressure derivative cancel identically. The growth law is
therefore a pressure-to-growth boundary; pressure must come from an independent
pneumatic plenum/reservoir model, measured pressure, or validated gas solver.
`gas_mass_update` accordingly accepts an independently computed
`volume_new_m3` rather than silently closing this loop.

## Contact and bending status

Frozen geometric contact references are leaf lower wall
`Y=-(R+0.30 mm)` and spar-web planes `Z=±269.5 mm`. `MU_WALL=0.20` is
recorded as the target wall-friction coefficient. The present QP kernel only
uses normal half-space inequalities: Coulomb friction is **not yet solved**.
Likewise, curvature regularization is a numerical placeholder, not a calibrated
pressure-dependent wrinkling moment. These must not be reported as completed.

## Upstream reference and licensing register

| Reference | Use in Stage 4 | License check |
|---|---|---|
| CoMMALab/DiffVineSimPy, `sim/vine.py` and `sim/solver.py` | Primary QP architecture and constraint organization reference | No root LICENSE file was found in the inspected repository snapshot; license unverified. No source code copied. |
| CoMMALab/ActVineSimPy, `pbd_vine.py` | PBD alternative and contact/growth comparison | No root LICENSE file was found in the inspected repository snapshot; license unverified. No source code copied. |
| charm-lab/Vine_Simulator, `contact.jl`, `dynamics.jl`, `growth.jl` | Contact/growth constraint organization comparison | No root LICENSE file was found in the inspected repository snapshot; license unverified. No source code copied. |
| Ahsoka/VinePlanner | Pressure/friction propagation plausibility reference only | MIT; its LDPE-specific fitted constants are not transplanted. |
| SPROUT-MITLL/sprout | Hardware/control architecture reference, not forward solver | MIT. |
| xxm19/panovine | Distributed camera/data/policy reference, not forward solver | MIT. |
| SOFA soft-growing-robots | Local U-fold geometry comparison only | MIT. Not the Stage 4 main solver. |

A missing/unverified license is not permission to copy code. Stage 4 is a clean,
independent implementation of a generic gas boundary and chain-QP adapter.
Recheck upstream license files before any future source-code import.

## Local checks

From `code/R71_pneumatic/genesis`:

```powershell
python -m py_compile r71_stage4_opensource_qp.py test_r71_stage4_opensource_qp.py
python -m unittest -v test_r71_stage4_opensource_qp.py
python r71_stage4_opensource_qp.py
```

These tests cover pump-curve units/cutoff, absolute-pressure use, distinct
`A_tip`/`A_gas`, mass update, chain constraint dimensions, and the
no-scripted-path contract. They do **not** validate the local Genesis API,
DiffVineSimPy numerical equivalence, friction, wrinkling calibration, leakage,
1.5 s behavior, or 20.7 s behavior.

## Claim boundary

`not_claimable` remains active for physical eversion, Genesis runtime,
blade-scale operation, material-calibrated wrinkling moment, and frictional
contact solve. `resolution_proxy` and `leakage_modeled=false` remain mandatory
in generated reports. Do not mark Stage 4 physically validated until the
user's local selfcheck and runtime runs have been inspected.
