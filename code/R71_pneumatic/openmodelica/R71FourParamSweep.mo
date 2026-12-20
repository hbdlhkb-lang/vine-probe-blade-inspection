within ;
model R71FourParamSweep
  // R71 four-factor screening model, sourced from the frozen
  // code/R71_pneumatic/r71_params_v0_3.json (v0.3).
  // All sweeps are MODEL_DERIVED / numerical assumptions, never MEASURED.
  // Lumped gas-path sensitivity model; not a pump identification model.
  // Friction is a mobility attenuation proxy, not a Coulomb-force closure.
  // Film thickness is reported only; it does NOT alter gas-path area here.
  // Tail unwind speed is a kinematic boundary output only; no spool/retraction dynamics.
  import Modelica.Constants.pi;

  // Direct v0.3 values, explicitly overridden in the companion .mos.
  parameter Real Vchamber_m3=1.5e-3 "v0.3 gas.chamber_L=1.5; m3";
  parameter Real DgasNominal_m=0.050 "v0.3 gas.D_nominal_m=0.05; m";
  parameter Real Tamb_K=293.15 "v0.3 gas.T_K=293.15; K";
  parameter Real pamb_Pa=101325 "v0.3 pressure.ambient_absolute_kPa=101.325; Pa abs";
  parameter Real Rair_J_kgK=287.05 "J/(kg.K)";
  parameter Real gamma=1.4;
  parameter Real cv_J_kgK=Rair_J_kgK/(gamma-1);
  parameter Real cp_J_kgK=gamma*cv_J_kgK;
  parameter Real rhoRef_kg_m3=pamb_Pa/(Rair_J_kgK*Tamb_K);
  parameter Real pumpQ0_L_min=16.5 "v0.3 Thomas 1620 curve intercept; input assumption";
  parameter Real pumpSlope_L_min_bar=11.25 "v0.3 Thomas 1620 curve slope; input assumption";
  parameter Real growthMobility_m_s_Pa=1e-5 "v0.3 first-order numerical closure; not measured";

  // Four independent sweep controls.
  parameter Real mu=0.3 "v0.3 friction.mu; MODEL_DERIVED proxy input";
  parameter Real pWorkingGauge_Pa=13790 "v0.3 pressure.working_gauge_kPa=13.79; Pa gauge";
  parameter Real filmThickness_mm=0.12 "v0.3 tube.film_thickness_mm; reported only in this layer";
  parameter Real tailUnwindSpeed_m_s=0.0 "Numerical boundary assumption; not retraction dynamics";

  // MODEL_DERIVED numerical assumptions; not measured constitutive properties.
  parameter Real frictionDragGain=0.75 "Dimensionless mobility attenuation gain";
  parameter Real growthOnsetFraction=0.90 "Growth onset as fraction of selected working gauge pressure";
  parameter Boolean loadLeakEnabled=true "Switchable lumped load/leak closure";
  parameter Real loadLeakFraction=0.80 "MODEL_DERIVED pump-flow fraction allocated to load/leak at target";
  parameter Real growthMobilityScale=1.0 "v0.3 baseline sensitivity multiplier";
  parameter Real duration_s=20.7 "v0.3 gas.duration_s";

  final parameter Real A_m2=pi*DgasNominal_m^2/4;
  final parameter Real loadLeakConductance_L_min_bar=
    loadLeakFraction*max(0,pumpQ0_L_min-pumpSlope_L_min_bar*(pWorkingGauge_Pa/1e5))
    /max(1e-9,pWorkingGauge_Pa/1e5)
    "MODEL_DERIVED conductance calibrated to a fraction of pump flow at target pressure";

  Real mGas_kg(start=rhoRef_kg_m3*Vchamber_m3,fixed=true);
  Real growthLength_m(start=0,fixed=true);
  Real Vvine_m3;
  Real Vtotal_m3;
  Real Tgas(start=Tamb_K,fixed=true) "K";
  Real pAbs(start=pamb_Pa) "Pa absolute";
  Real pGauge "Pa gauge; exact pAbs-pamb identity";
  Real pumpQ_Lmin "L/min; pump curve is an input assumption";
  Real pumpQ_m3s "m3/s";
  Real loadLeakQ_Lmin "L/min";
  Real loadLeakQ_m3s "m3/s";
  Real mDotIn_kg_s "kg/s";
  Real mDotLeak_kg_s "kg/s";
  Real mDotNet_kg_s "kg/s";
  Real qNetAvailable_m3_s "m3/s";
  Real frictionMobilityFactor;
  Real pGrowthOnsetGauge_Pa;
  Real vRaw_m_s;
  Real vGrowth_m_s;
  Real dVdt_m3_s;
  Real tailSpeedMismatch_m_s "boundary only: unwind speed minus growth speed";

equation
  Vvine_m3=A_m2*growthLength_m;
  Vtotal_m3=Vchamber_m3+Vvine_m3;
  pAbs=mGas_kg*Rair_J_kgK*Tgas/Vtotal_m3;
  pGauge=pAbs-pamb_Pa;

  pumpQ_Lmin=max(0,pumpQ0_L_min-pumpSlope_L_min_bar*max(0,pGauge/1e5));
  pumpQ_m3s=pumpQ_Lmin*1e-3/60;
  loadLeakQ_Lmin=if loadLeakEnabled then
    min(pumpQ_Lmin,max(0,loadLeakConductance_L_min_bar*max(0,pGauge/1e5))) else 0;
  loadLeakQ_m3s=loadLeakQ_Lmin*1e-3/60;

  mDotIn_kg_s=rhoRef_kg_m3*pumpQ_m3s;
  mDotLeak_kg_s=rhoRef_kg_m3*loadLeakQ_m3s;
  mDotNet_kg_s=max(0,mDotIn_kg_s-mDotLeak_kg_s);
  qNetAvailable_m3_s=mDotNet_kg_s*Rair_J_kgK*Tgas/max(1,pAbs);

  frictionMobilityFactor=max(0,1-frictionDragGain*mu);
  pGrowthOnsetGauge_Pa=growthOnsetFraction*pWorkingGauge_Pa;
  vRaw_m_s=growthMobility_m_s_Pa*growthMobilityScale*
    max(0,pGauge-pGrowthOnsetGauge_Pa)*frictionMobilityFactor;
  vGrowth_m_s=min(vRaw_m_s,qNetAvailable_m3_s/A_m2);
  dVdt_m3_s=A_m2*vGrowth_m_s;
  tailSpeedMismatch_m_s=tailUnwindSpeed_m_s-vGrowth_m_s;

  der(mGas_kg)=mDotIn_kg_s-mDotLeak_kg_s;
  der(growthLength_m)=vGrowth_m_s;
  der(Tgas)=(mDotIn_kg_s*(cp_J_kgK*Tamb_K-cv_J_kgK*Tgas)
    -mDotLeak_kg_s*(cp_J_kgK-cv_J_kgK)*Tgas-pAbs*dVdt_m3_s)
    /(mGas_kg*cv_J_kgK);

  annotation(experiment(StartTime=0,StopTime=20.7,Interval=0.01,Tolerance=1e-7,Algorithm="Dassl"));
end R71FourParamSweep;
