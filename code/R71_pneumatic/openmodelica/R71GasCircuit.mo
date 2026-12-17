within ;
model R71GasCircuit
  // R71 v0.3; SI lumped gas circuit. Pump flow is referenced to ambient density.
  // First-order system-level numerical closure only; not a measured constitutive law or bidirectional coupling.
  // Run growthMobilityScale = 0.5, 1.0, 2.0 for sensitivity; replace with bench-measured v(p).
  import Modelica.Constants.pi;
  parameter Real Vchamber=1.5e-3 "m3";
  parameter Real Dvine=0.050 "m";
  parameter Real A=pi*Dvine^2/4 "m2";
  parameter Real Tamb=293.15 "K";
  parameter Real pamb=101325 "Pa absolute";
  parameter Real Rair=287.05 "J/(kg.K)";
  parameter Real gamma=1.4;
  parameter Real cv=Rair/(gamma-1);
  parameter Real cp=gamma*cv;
  parameter Real rhoRef=pamb/(Rair*Tamb) "kg/m3 at ambient reference";
  parameter Real pStartGauge=13790 "Pa; v-growth onset closure aligned to 13.79 kPa working gauge target";
  parameter Real growthMobility=1e-5 "m/(s.Pa); provisional first-order closure, not measured";
  parameter Real growthMobilityScale=1.0 "dimensionless sensitivity multiplier: 0.5/1/2";
  parameter Real pumpQ0=16.5 "L/min";
  parameter Real pumpSlope=11.25 "L/min/bar";
  Real mGas(start=rhoRef*Vchamber,fixed=true) "kg";
  Real growthLength(start=0,fixed=true) "m";
  Real Vvine "m3";
  Real Vtotal "m3";
  Real Tgas(start=Tamb,fixed=true) "well-mixed cavity bulk temperature [K]";
  Real pAbs(start=pamb) "Pa absolute";
  Real pGauge "Pa gauge";
  Real pumpQ_Lmin "L/min";
  Real pumpQ_m3s "m3/s";
  Real mDot "kg/s";
  Real vRaw "m/s";
  Real vGrowth "m/s";
  Real qCavity_m3s "m3/s";
  Real dVdt "m3/s";
equation
  Vvine=A*growthLength;
  Vtotal=Vchamber+Vvine;
  pAbs=mGas*Rair*Tgas/Vtotal;
  pGauge=max(0,pAbs-pamb);
  pumpQ_Lmin=max(0,pumpQ0-pumpSlope*(pGauge/1e5));
  pumpQ_m3s=pumpQ_Lmin*1e-3/60;
  mDot=rhoRef*pumpQ_m3s;
  vRaw=(growthMobility*growthMobilityScale)*max(0,pGauge-pStartGauge);
  qCavity_m3s=mDot*Rair*Tgas/pAbs;
  vGrowth=min(vRaw,qCavity_m3s/A);
  dVdt=A*vGrowth;
  der(mGas)=mDot;
  der(growthLength)=vGrowth;
  der(Tgas)=(mDot*(cp*Tamb-cv*Tgas)-pAbs*dVdt)/(mGas*cv);
  annotation(experiment(StartTime=0,StopTime=20.7,Interval=0.01,Tolerance=1e-7,Algorithm="Dassl"));
end R71GasCircuit;