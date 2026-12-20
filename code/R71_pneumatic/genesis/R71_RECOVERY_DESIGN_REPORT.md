# R71 complete recovery mechanism — L1 catalog screening

## Scope and evidence boundary

This deliverable adds the recovery hardware manifest, a parametric prototype-part source, and a coupled comparison of the existing R11 direct-drive reference against the DCX22L + GPX22HP 111:1 option.

The highest evidence level is **L1-CATALOG / SCREENING**. Catalog data and model-derived inputs are not physical measurements. The overall mechanism remains **BLOCKED** until the listed missing evidence is supplied. No PASS, L2, L3, material-level eversion FEM, or bench acceptance is claimed.

The R11 aggregate line-resistance input of 0.249 N is explicitly MODEL_DERIVED_FROM_PRIOR_RUN, not MEASURED. It remains in the feedback path; it is not removed to force recovery.

## Mechanical and electrical chain

1. NodeMCU-32S runs the position controller and fault/telemetry logic.
2. TI DRV8871 provides the H-bridge power stage. Its 3.6 A peak device rating is not treated as a continuous breakout-board rating.
3. maxon DCX22L drives either the direct-drive baseline or the GPX22HP 111:1 gearbox.
4. The gearbox drives the reel through a parametric timing-pulley and belt pair.
5. The reel shaft is supported by two SKF 625-2Z bearings.
6. The reel core and two end flanges store the inspection tether.
7. A guide pulley redirects the tether; an adjustable pinch roller maintains contact; a parametric anti-jam guide restrains slack and edge snag.

## Catalog component provenance

| Component | Catalog values represented | Source classification | Missing evidence |
|---|---|---|---|
| maxon DCX22L | kt 9.73 mNm/A; R 0.335 ohm; Jrotor 9.06e-7 kg m²; continuous torque about 30.5 mNm | CATALOG_MANUAL, maxon p.114 as supplied in Muse receipt | installed thermal duty, measured torque-speed/current behavior |
| maxon GPX22HP 111:1 | ratio 111:1; efficiency 65%; continuous output torque about 3.3 Nm | CATALOG_MANUAL, user-provided Muse receipt | backlash, input inertia, load-dependent efficiency and installed thermal duty |
| SKF 625-2Z | 5 mm bore, 16 mm OD, 5 mm width; basic dynamic rating 1.14 kN; static rating 0.38 kN | CATALOG_MANUAL, [SKF official 625-2Z page](https://www.skf.com/uk/products/rolling-bearings/ball-bearings/deep-groove-ball-bearings/productid-625-2Z) | bearing drag, seat fit and installed load distribution |
| TI DRV8871 | 6.5–45 V recommended supply; 3.6 A peak current drive | CATALOG_MANUAL, [TI official product page](https://www.ti.com/product/DRV8871) | board continuous current, current-sense calibration, cooling |
| NodeMCU-32S | module identity, 3.3 V logic, 5 V input, 51.4 × 25.4 mm Waveshare board variant | CATALOG_MANUAL, [Waveshare NodeMCU-32S page](https://www.waveshare.com/nodemcu-32s.htm) | exact installed board revision, pin map, firmware watchdog/fault validation |

ke=kt is used as SI reciprocity, marked MODEL_DERIVED_FROM_PRIOR_RUN rather than a separate catalog measurement. #4868 and #4888 remain separate catalog entries and are not mixed with DCX22L electrical constants.

## Parametric custom parts

r71_recovery_parts_parametric.scad contains prototype geometry modules for:

- reel core and two end flanges;
- printed 625-2Z bearing carriers;
- guide pulley, pinch roller and adjustable pinch-roller bracket;
- anti-snag guide body and pivoting slack-retention finger;
- schematic drive and reel timing pulleys;
- flat-loop belt envelope.

These are self-made, non-standard, non-certified printed parts. Their geometry values are design assumptions, not MEASURED. Printer tolerances, material properties, fit, fatigue and retention are unverified.

The timing pulley and belt are deliberately marked as schematic substitutes. They are not represented as a Misumi catalog part or a verified GT2 tooth profile. The supplied record says Misumi CAD requires login; no vendor geometry has been fabricated or claimed.

## Coupled model

The motor, gearbox, spool and contact feedback are solved in one time-stepped state loop:

- I = clip((V - ke*omega_motor)/R, +/- current_limit)
- tau_motor = kt*I
- total_ratio = gearbox_ratio * belt_ratio
- J_eq = J_rotor + J_spool / total_ratio^2
- alpha_motor = (tau_motor - tau_load - b_ref*omega_motor) / J_eq
- omega_spool = omega_motor / total_ratio
- v_line = r(L) * omega_spool
- r(L) = sqrt(r_core^2 + k_pack*L*A_wound/(pi*width))

The reel ledger integrates angular travel through the changing radius. It does not use a prescribed speed curve or time-to-length lookup table. The line-resistance term remains active. The aggregate prior-run estimate and pressure/bending/capstan ledger force are combined using the existing envelope rule max(prior_run_line_resistance, ledger_line_force) to avoid double-counting overlapping aggregate line-force terms.

The gearbox output torque is bounded by both the catalog gearbox limit and the DCX22L continuous torque limit. At catalog continuous motor torque, the motor-side limit maps to about 2.20 Nm at the gearbox output (0.0305*111*0.65), below the stated 3.3 Nm gearbox rating. With the present 2 A current-limit scenario, the electrical cap is about 1.404 Nm at the reel output (0.00973*2*111*0.65*1.0); the 2 A value is not a verified continuous driver-board rating. The belt ratio and efficiency are explicit 1:1 / 1.0 screening assumptions and remain MISSING evidence.

The gearbox input inertia is missing and omitted from the stated J_eq; this is explicitly a model limitation and keeps the evidence gate BLOCKED.

## Direct-drive and gearbox controller setup

- Direct-drive case retains the R11 replay gains (kp=12, ki=1, kd=0.15) and does not enable back-EMF feedforward, preserving the R11 reference.
- Gearbox case uses a slower PI tuning assumption (kp=0.2, ki=1, kd=0.15) and enables V_ff=ke*omega_motor. This is controller tuning, not a fitted speed or time-distance schedule. The parametric belt pair is a 1:1 screening assumption (20T:20T) with assumed efficiency 1.0; both are explicitly MISSING evidence and must be replaced by the selected belt/pulley data.
- Both cases use the same electrical equations, torque balance, reflected spool inertia, variable-radius integration, contact-force feedback and ledger.

A completed gearbox trajectory is still a model-only dynamic result. It does not clear missing measurements.

## Evidence gates and limitations

The manifest and runner remain BLOCKED for missing or non-measured items, including:

- bearing dynamic/static catalog ratings do not replace measurement of installed bearing drag and housing fit;

- R11 line resistance is model-derived, not bench measured;
- spool pack factor, film friction, yield behavior and winding thickness need measurement/verification;
- gearbox backlash, input inertia and load-dependent efficiency are missing;
- bearing drag, load rating and seat fit are missing;
- pinch-roller preload/gap and anti-jam spring rate/preload/clearance are missing;
- belt length, tensile rating, tooth compatibility and installed tension are missing;
- DRV8871 board thermal current and current-sense calibration are missing;
- NodeMCU pin map, fault handling and watchdog behavior are unvalidated;
- custom printed-part dimensions, tolerances, material and strength are unvalidated;
- assembly CAD interference checks and physical recovery tests have not been performed.

## Reproduction

From code/R71_pneumatic/genesis, run:

    python -m pip install "numpy==2.3.5" "pyelastica==0.3.3.post2"
    python r71_full_recovery_runner.py --out r71_full_recovery_report.json
    python -m unittest -v test_r71_l1_engineering.py test_r71_round12.py test_r71_recovery_full.py
    python r71_pyelastica_benchmark.py --out r71_pyelastica_comparison.json

The JSON report contains the direct-drive and gearbox telemetry, reel-radius/current/torque curves, recovery distance/time, ledger residuals, hardware manifest, evidence gates and limitations. Do not interpret the report as a physical bench result.
