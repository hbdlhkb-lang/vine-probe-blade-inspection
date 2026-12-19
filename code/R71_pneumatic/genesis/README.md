# R71 Genesis 1.6 — FEM.Cloth + IPC kinematic shell fallback

## Latest visual-framing revision

The 207-step FEM.Cloth+IPC trajectory, scene geometry, wall layout, solver settings, and kinematic schedule are unchanged. This revision changes camera framing only:
- Two cameras are registered before `scene.build(n_envs=0)`.
- The primary camera is an inside-cavity side-oblique close-up, looking across the cavity width toward the tube. It is intended to make both the tube cross-section and the full axial extent legible in the 16:9 frame.
- A second inside-cavity near top-down camera gives an overview of the full axial extent.
- The five existing close-up keyframe names are retained; additional overview images are saved for initial and final states.
- Wall material/color and IPC settings are not changed. Camera rendering is observational only and does not affect the 207 solver steps.

The camera framing is a proposed improvement, not yet locally verified on the user's machine. Each render still records its own `saved`, path, dimensions, or actual error in the JSON report.

## Control method: kinematic setter, not IPC constraint

Genesis 1.6 IPC rejects `set_vertex_constraints` and `update_constraint_targets`; neither is called. The active motion control uses the locally probed public `FEMEntity.set_verts_pos(vertices)` method:

~~~python
initial = shell.get_verts_pos()
x_tail = initial[:, 0].min()
target = initial.copy()
target[:, 0] = x_tail + (initial[:, 0] - x_tail) * axial_scale
shell.set_verts_pos(target)
~~~

The loop advances `scene.step()`, applies prescribed coordinates using `set_verts_pos`, reads positions back, and checks finiteness. These are distinct operations:
- FEM.Cloth+IPC solver step: advances the shell/contact simulation.
- `set_verts_pos`: directly prescribes the mesh coordinates after the solver step.
- The setter is **not** a fixed-vertex IPC constraint, a contact law, or a solver-emergent boundary condition.

The preset trajectory is:
- extend: axial scale 1.0 → 1.50 over the first 68% of the source interval;
- photo: hold at 1.50 from 68% to 82%;
- retract: reverse 1.50 → 1.0 over the final 18%.

It creates visible mesh-coordinate motion. It is **not** material feed, a rigid plug, pressure-driven eversion, a U-fold, or motorized retraction.

## Gas history, time compression, and constitutive mapping

- The 20.7 s OpenModelica CSV is sampled for pressure and mass-flow logging. Pressure is not applied as surface traction and does not drive the preset coordinates.
- CSV `v_growth_m_s` is not used to set the mesh/front trajectory. No least-squares `v_growth ~ pressure` fit or first-order pressure-lag model is used as a growth law. There is no pressure-to-growth or bidirectional gas–membrane coupling.
- The solver clock is compressed relative to the 20.7 s source history. The JSON records the compression factor and simulated duration. This is numerical time mapping, not a faster real pump.
- In `r71-e-proxy` mode, the code sets `E_proxy = 2*C10*(1+nu)` to populate `FEM.Cloth.E`. This is only an explicit numerical proxy, not a Neo-Hookean constitutive equivalence; C10/D1 are not passed directly to Genesis. The 208 MPa `e-contrast` option remains a separate comparison.
- OD=50 mm and natural ID=48.5 mm imply 0.75 mm radial thickness, conflicting with the frozen 0.12 mm film parameter. Both values remain unchanged and the report records the inconsistency.

## Outputs

Under `out/genesis_cloth/`:
- `r71_single_cylinder_shell.obj`
- `r71_cloth_process.csv` (207 rows for the default run)
- `r71_cloth_report.json`
- `keyframe_000_initial.png`, `keyframe_*_extend_mid.png`, `keyframe_*_photo.png`, `keyframe_*_retract.png`, `keyframe_*_final.png` (close-up)
- `keyframe_000_initial_overview.png` and `keyframe_*_final_overview.png` (overview)

## Windows run

~~~bat
git pull origin main
D:\Genesis\venv\Scripts\python.exe -m py_compile code\R71_pneumatic\genesis\r71_genesis_cloth.py code\R71_pneumatic\genesis\r71_cloth_check.py
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_cloth_check.py --require-genesis
D:\Genesis\venv\Scripts\python.exe code\R71_pneumatic\genesis\r71_genesis_cloth.py --duration-s 20.7 --steps 207
~~~

## Explicit limitations

- Single open-ended cylindrical midsurface; no U-turn return sleeve, U-fold, or 180-degree eversion.
- No pressure traction, pressure-driven growth, mass-conserving membrane feed, or bidirectional gas–membrane coupling.
- No motor/reel retraction or solver-emergent extension/retraction.
- IPC vertex constraints are unsupported in this tested coupler path and are not called; no FEM vertex anchor is claimed.
- Rigid-rigid and rigid-ground contact remain disabled; cloth/rigid IPC contact remains enabled.
- The FEM material mapping is not a constitutive equivalence; the OD/ID/thickness inconsistency remains unresolved.
- Full blade-scale prediction and experimental validation are not claimed.


---

## R71 双轨工作编号与新增工具（2026-12-19）

本目录的系统仿真归属 **S-v1/S-v2**；硬件支线 **H1/H2** 在独立编号下管理，不得把 H1 官方复现与系统级仿真混为一个 V1。编号为工作标识，不是冻结结论。

- **S-v1**：既有气体闭合与中心线优化主线历史编号。
- **S-v2**：本次敏感性扫描、扫掠几何审计和报告接口。
- **H1**：几何接口、装配和无干涉校验。
- **H2**：材料/部件实测与 Abaqus 支线；本次 schema 不等于已完成有限元。

主线学术定位：基于集中参数气体闭合与约束中心线优化的藤蔓式管体系统级运动学/准静态包络仿真，包含双层扫掠几何与 Genesis 虚拟相机；非材料级 FEM，不声称逐点材料外翻。回收模型为集中参数直流电机动力学真解算（电压/电流/转矩/线速度/张力逐步求解，卷筒转角由电机状态积分）；触发仍按时间分段，张力参数待 H2 台架标定，未含卷筒绕层与齿隙。

### 新增工具

- r71_h1_geometry_contract.json + r71_h1_clearance_check.py：H1 几何交接与 AABB 无干涉初筛；最终仍需 CAD 原生干涉检查。
- r71_sensitivity_scan.py：弯曲平滑权重、泵流量扰动、障碍偏心扫描；μ 参数仅登记，当前未耦合中心线优化。
- r71_geometry_audit.py：输入 NPZ 的 nodes[frame,9,3]（m），审计 960 顶点扫掠几何、曲率、简化壁面间隙和中心线非邻近段距离代理。中心线近邻指标为 proxy；可用 `--spotcheck` 对高曲率/小净空/回收过渡附近的选定帧调用 trimesh 网格自交接口，写 `spotcheck.json`，范围严格为 `selected_frames_only`，不代表全轨迹无自交。
- r71_h2_param_schema.json：LDPE/TPU 实测数据结构，未知值为 null；不覆盖 code/R71_pneumatic/r71_params_v0_3.json。
- r71_h2_data_check.py：检查 H2 回填数值和测量溯源，生成校验 JSON；因材料字段尚无经验证的 solver adapter，明确阻止将数据伪装成已应用的一键重跑。
- r71_report_template.py：生成包含 Boundary/Limitations 的 JSON/Markdown 报告模板。

运行示例：

~~~bat
python code\R71_pneumatic\genesis\r71_vine_system_runner.py --duration 3.0 --dt 0.02 --out out\system_s_v2
python code\R71_pneumatic\genesis\r71_sensitivity_scan.py --out out\r71_sensitivity
python code\R71_pneumatic\genesis\r71_geometry_audit.py --trajectory-npz out\system_s_v2\centerline_trajectory.npz --out out\r71_geometry_audit
python code\R71_pneumatic\genesis\r71_report_template.py --track S-v2 --run-id actual-run-id
~~~

敏感性扫描为 1.0 s 预热后的单步 screening，不等于全时域响应。主 runner 已导出 centerline_trajectory.npz（nodes[frame,9,3]，单位 m），可直接运行几何审计。无 LICENSE 文献仓仅作方法对照，不复制/打包/微改源码。冻结 Thomas 1620 泵曲线、ROS2 暂停和版本不冻结的约束保持不变。
\n\n## P0/P1 补强说明（2026-12-19）\n\n- **回收动力学**：`r71_vine_system_runner.py` 每个回收步调用 `r71_retraction_motor.step_motor`，电压、电流、转矩、线速度与张力来自电机状态解算；回收量回灌气体体积/质量和中心线更新。触发仍为时间分段，不是物理条件触发；张力待台架标定；未含卷筒绕层/齿隙。\n- **几何 spot-check**：运行 `python .../r71_geometry_audit.py --trajectory-npz ... --out ... --spotcheck --spotcheck-count 5`。`spotcheck.json` 明确标注 `scope=selected_frames_only`；若当前 trimesh 版本缺少自交 API，会记录 UNAVAILABLE/ERROR，不会伪报 PASS。\n- **H2 schema**：增加摩擦副/方向/法向载荷、泄漏测试压力/方法、面密度、爆破位置、起翻判据；仍为 `DATA_SCHEMA_ONLY`，无材料适配器，不触发求解器重跑。\n- **H1**：增加 BOM 来源、质量、质心、300×230×150 mm 包络目标、高度链和采购/打印路径字段；缺项或超限时不 PASS。20 步装配证据见 `r71_h1_assembly_checklist.md`。\n- **报告追溯**：`r71_report_template.py` 生成 `manifest.json`，包含 run-id、Git SHA（无法读取时 UNKNOWN）和 `r71_params_v0_3.json` SHA-256。该 manifest 是追溯记录，不是验收结论。\n\n## 编号与学术边界\n\n仅使用 S-v1/S-v2（系统仿真）与 H1/H2（硬件/部件）双轨编号；不使用未加轨道前缀的 V1/V2 作为混合版本名。无 LICENSE 仓库仅用于 Clean-room 算法/方法对照，不复制、移植或再分发其源码。\n