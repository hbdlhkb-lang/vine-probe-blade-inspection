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


## Stage 4 — gas-driven reduced-order QP time integration

Entry point: `r71_stage4_opensource_qp.py`; tests:
`test_r71_stage4_opensource_qp.py`; provenance/physics:
`docs/R71_stage4_opensource_qp.md`.

Stage 4 now includes `run_simulation(config)`, fixed-volume pressure startup
to the frozen 13.79 kPa onset, steady gas-flow-driven growth, a discrete-chain
QP step, CSV/JSON outputs and CLI duration options (1.5 s / 20.7 s).
It loads the Stage-3 frozen gas/geometry values from
`r71_vine_stage3_fem_config.json`.

Run from this directory:

```powershell
python -m py_compile r71_stage4_opensource_qp.py test_r71_stage4_opensource_qp.py
python r71_stage4_opensource_qp.py --selfcheck
python -m unittest -v test_r71_stage4_opensource_qp.py
python r71_stage4_opensource_qp.py --duration-s 1.5 --dt-s 0.01 --csv artifacts/stage4/run_1p5s.csv --report artifacts/stage4/run_1p5s.json
python r71_stage4_opensource_qp.py --duration-s 20.7 --dt-s 0.01 --csv artifacts/stage4/run_20p7s.csv --report artifacts/stage4/run_20p7s.json
```

This is a reduced-order QP chain, not Genesis FEM/IPC. Wall friction
(mu=0.20) is not solved; its status is explicitly NOT_CLAIMABLE. The contact
reaction is an optimizer multiplier proxy, not Newtons. The pressure-dependent
wrinkling alpha is a calibration proxy, not derived from C10=50.3 MPa.
`leakage_modeled=false` and the full `not_claimable` list remain in JSON.
The GitHub Actions workflow runs compile, selfcheck, unittest and a 1.5 s
diagnostic, then uploads CSV/JSON artifacts. This does not validate local
Genesis 1.6 CUDA runtime or physical eversion.
