# R71 Genesis Stage 1 — pressure-driven U-fold implementation

Current entry point: `r71_vine_stage1.py`; config: `r71_vine_stage1_config.json`.

This is the Stage 1 pressure-driven continuous U-fold model. It separates mesh generation, post-remesh topology mapping, pressure traction, gas bookkeeping and validation. The new module does not use a kinematic vertex setter as an eversion law.

## Legacy scripts (deprecated)

The following files were moved to `legacy_kinematic/` without deleting their Git blobs/history:
- `r71_genesis_cloth.py`
- `r71_cloth_check.py`
- `r71_genesis_preflight.py`
- `r71_preflight_check.py`

They remain as historical kinematic/particle proxies only. They are not physical eversion, pressure-driven growth, a U-fold, or a validated gas–membrane coupling. Do not use their trajectories as Stage 1 evidence.

## Run static checks

```powershell
python -m py_compile code/R71_pneumatic/genesis/r71_vine_stage1.py
python code/R71_pneumatic/genesis/r71_vine_stage1.py --selfcheck
```

Pass `--gas-csv` with the existing OpenModelica export to validate/import it. The current branch does not contain `R71_gas_boundary.csv`; do not invent a substitute.

Genesis-specific runtime integration remains PENDING_LOCAL until the installed Genesis 1.6 API is probed for remeshed particle/face connectivity, particle masses and Custom callback registration. See `docs/R71_stage1_selfcheck.md` and `docs/R71_stage1_provenance.md`.

Important: report `not_claimable`, `resolution_proxy`, and `leakage_modeled=false`. The 50 mm OD / 48.5 mm natural diameter / 0.12 mm thickness inconsistency is retained, not silently repaired.


## Stage 4 — open-source-informed QP chain

New numerical kernel: `r71_stage4_opensource_qp.py`; regression tests:
`test_r71_stage4_opensource_qp.py`; design/provenance register:
`docs/R71_stage4_opensource_qp.md`.

The Stage 4 branch adds a gas-flow-driven growth boundary and a discrete-chain
QP adapter. The current QP includes proximal inextensibility, distal growth,
root fixation, curvature regularization, and wall normal inequalities. Wall
friction (target mu=0.20) and material-calibrated wrinkling are not yet validated;
the pressure-softening closure is exposed but its coefficient requires fitting.
Run:

```powershell
python -m py_compile r71_stage4_opensource_qp.py test_r71_stage4_opensource_qp.py
python -m unittest -v test_r71_stage4_opensource_qp.py
python r71_stage4_opensource_qp.py
```

Do not treat these pure-Python checks as a Genesis runtime or physical pass.
