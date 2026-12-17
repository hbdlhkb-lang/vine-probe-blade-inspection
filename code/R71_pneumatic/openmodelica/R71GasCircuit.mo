within ;
model R71GasCircuit
  // R71 parameter set v0.3. Thomas 1620 curve; reduced-order isothermal gas balance.
  // growthMobility is provisional numerical closure, not a measured material law.
  import Modelica.Constants.pi;
  parameter Real Vchamber=1.5e-3;
  parameter Real Dvine=0.050;
  parameter Real A=pi*Dvine^2/4;
  parameter Real Tamb=293.15;
  parameter Real pamb=101325;
  parameter Real Rair=287.05;
  parameter Real rhoRef=pamb/(Rair*Tamb);
  parameter Real pStartGauge=11500;
  parameter Real growthMobility=1e-5 "Replace with measured v(p)";
  parameter Real pumpQ0=16.5;
  parameter Real pumpSlope=11.25;
  Real mGas(start=rhoRef*Vchamber,fixed=true);
  Real growthLength(start=0,fixed=true);
  Real Vvine;
  Real Vtotal;
  Real pAbs(start=pamb);
  Real pGauge;
  Real pumpQ_Lmin;
  Real pumpQ_m3s;
  Real mDot;
  Real vRaw;
  Real vGrowth;
  Real qCavity_m3s;
equation
  Vvine=A*growthLength;
  Vtotal=Vchamber+Vvine;
  pAbs=mGas*Rair*Tamb/Vtotal;
  pGauge=max(0,pAbs-pamb);
  pumpQ_Lmin=max(0,pumpQ0-pumpSlope*(pGauge/1e5));
  pumpQ_m3s=pumpQ_Lmin*1e-3/60;
  mDot=rhoRef*pumpQ_m3s;
  vRaw=growthMobility*max(0,pGauge-pStartGauge);
  qCavity_m3s=mDot*Rair*Tamb/pAbs;
  vGrowth=min(vRaw,qCavity_m3s/A);
  der(mGas)=mDot;
  der(growthLength)=vGrowth;
  annotation(experiment(StartTime=0,StopTime=20.7,Interval=0.01,Tolerance=1e-7,Algorithm="Dassl"));
end R71GasCircuit;