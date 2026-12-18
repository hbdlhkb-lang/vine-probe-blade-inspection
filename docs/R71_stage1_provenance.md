# R71 Stage 1 provenance and adaptation register

Status: approved source register; implementation in this branch is an independent adaptation, not a wholesale import of LGPL source.

| Module | Upstream source file / implementation | License | Adaptation in R71 |
|---|---|---|---|
| Genesis PBD cloth lifecycle and remesh semantics | Genesis official examples/tutorials/pbd_cloth.py; genesis/engine/entities/pbd_entity.py | Apache-2.0 (Genesis repository) | Use Genesis as particle/cloth runtime; Stage 1 explicitly reads the *post-remesh* particle and face topology. Do not assume pre-remesh indices remain valid. |
| Custom acceleration callback | Genesis genesis/engine/force_fields.py, ForceFields.Custom | Apache-2.0 | Pressure nodal forces are divided by verified particle masses and returned as acceleration; callback output is not force. |
| U-fold soft-growing-robot geometry reference | RViMLab/2022-RAL-SOFA-soft-growing-robots: SofaMAMMOBOT/python3/src/SofaMAMMOBOT/nodes/sheath.py; examples/SheathAlone.py; meshes/Sheath/sheath_v5_3.obj | MIT | Geometry/topology and sheath modelling are references only. R71 constructs its own full-circumference continuous membrane surface and explicit face tags; verify topology against upstream before claiming equivalence. |
| Triangle surface pressure traction | sofa-framework/sofa: Sofa/Component/MechanicalLoad/src/sofa/component/mechanicalload/SurfacePressureForceField.inl | LGPL-2.1-or-later | Independently implement the triangle traction F=p A n and equal nodal lumping. No LGPL source code copied. This, not SoftRobots SurfacePressureConstraint, is the force-distribution reference. |
| Gas pressure/volume constitutive reference | sofa-framework/sofa: Sofa/Component/MechanicalLoad/src/sofa/component/mechanicalload/TaitSurfacePressureForceField.{h,inl} | LGPL-2.1-or-later | Use only the enclosed-volume/pressure-state concept as a reference. R71 uses its own isothermal ideal-gas mass balance and divergence-theorem volume calculation. |
| Pressure-volume growth constraint (not copied as pressure traction) | SofaDefrost/SoftRobots: SurfacePressureConstraint.cpp/.inl | LGPL-3.0 repository; source header indicates LGPL-2.1-or-later | Reference only for pressure/volume growth constraint semantics. Explicitly not used as the F=pAn triangle force implementation. |
| XPBD cloth/self-collision comparison | steampower33/XPBD-Cloth: shaders/simulation/solve_area.comp, solve_self_collision.comp; shaders/hash/build_hash.comp, build_cell.comp, build_neighbor.comp | MIT | Algorithmic comparison/fallback reference only. No second solver imported into Genesis Stage 1. |

## Adaptation boundaries

- SOFA's sealed-balloon topology is not copied. The R71 control volume is bounded by the outer-wall inner surface, fold lip, inner-wall outer surface, and an analytical root virtual closure disk. The disk contributes to volume only and receives no force. The inner-liner central hole is excluded.
- The tip is a continuous membrane U-fold lip with membrane self-contact sealing; no cap and no leakage model. Report `leakage_modeled=false`.
- Pressure traction uses gauge pressure. Gas state uses absolute pressure. Names are distinct in code/data.
- Pump curve: Q(p)=max(0,16.5-11.25*p_bar) L/min, with p_bar=p_gauge_Pa/1e5. Default free-air mass flow uses ambient reference density (101325 Pa, 293.15 K); outlet-state density is sensitivity only.
- Particle mass is checked against rho_area≈0.170 kg/m² after remesh. PBD particle-size is a `resolution_proxy`, not sub-mm contact fidelity.
- OD=50 mm, natural diameter=48.5 mm, R=24.25 mm and film thickness=0.12 mm remain frozen even though their implied radial thickness is inconsistent. The report retains `not_claimable`; no silent correction.
- No kinematic vertex setter or pressure-to-growth fit is used as the eversion law.
