# R71 Genesis 场景 runner 替换可行性评估（第8棒）

- 评估基线：branch `gpt/r71-engineering-upgrade-round3-20261219`，parent `467dba27830404d8a2311718addb404ae279a222`
- 范围：仅评估 L1 中心线/卷盘输出对现有 Genesis Kinematic 网格的驱动可行性；未修改 `r71_vine_system_runner.py`、`r71_genesis_vine_system.py` 或任何场景构建逻辑。
- 能力等级：L1 reduced-order centerline physical representation。不是材料级外翻，不是部署态壳体 FEM，不是 L3 台架闭环。

## 1. 现有场景 runner 的网格更新链

`r71_vine_system_runner.py` 当前链路：
1. `V.initial_centerline()` 生成固定 9 节点中心线。
2. `V.advance_gas()` 给出每步生长增量；`V.solve_centerline()` 用约束优化更新中心线。
3. `V.build_vine_mesh(nodes, grown_x, retract)` 将中心线扫掠成固定拓扑的双层圆截面管网格（`N_PATH × NR`）。
4. `vine.set_vverts(verts)` 将顶点写入 Genesis 的 `Kinematic(dynamic_vertices=...)` 实体。
5. 卷盘实体通过 `spool.set_quat(...)` 更新姿态；目前其角度来自现有 runner 的 motor.theta 或 retract/R_SPOOL 近似。

关键接口/数据结构：
- 场景实体：`vine`（Kinematic + DynamicVertices）、`spool`（Kinematic cylinder）。
- 网格接口：`build_vine_mesh(nodes, grown_x, retract) -> (verts, faces)`；更新接口 `vine.set_vverts(verts)`。
- 中心线：形状为 `(N,3)` 的米制节点数组；场景当前固定节点数，L1 插入节点后 N 可变。
- 卷盘：当前场景只消费角度，不消费卷盘半径、余料长度、角速度、转矩裕度等完整状态。

## 2. L1 输出是否足够

当前 `r71_l1_coupled_runner.py` 内存中有 `CenterlineState.positions_m` 和 `SpoolState`，但现有文件输出主要是 CSV 标量；没有逐步中心线节点序列，也没有完整逐步卷盘状态。因此**当前输出文件不能直接接入**场景 runner。

在 L1 内可补齐的数据接口（后续获批实施时）：
- 每个时间步的 `time_s`；
- `centerline_nodes_m`: float64 数组，逐步保存 `(N_t,3)`，需允许 N_t 变化；建议 ragged offsets + flat node buffer，或逐帧独立数组；
- `rest_lengths_m`：与每帧节点拓扑对应，避免网格重建/质量账本错配；
- `spool_wound_length_m`、`spool_theta_rad`、`spool_omega_rad_s`、`spool_radius_m`、`paid_out_m`；
- `evidence_level=L1`、`run_status`、校准 provenance 与单位元数据。

场景侧建议的对接点：
- 在 `main()` 初始化后，以 L1 轨迹帧替换 `V.advance_gas/V.solve_centerline` 的在线中心线驱动；不可同时叠加两套增长量。
- 在现有 `build_vine_mesh` 前，将 L1 的 `centerline_nodes_m` 作为 nodes 输入；对变节点数做弧长重采样，保持输出网格顶点数/面索引恒定，才能继续使用 `set_vverts`。
- 卷盘姿态由 `spool_theta_rad` 驱动；卷盘视觉半径可用 `spool_radius_m` 更新几何，但不将它解释为壳层真实接触/压紧状态。
- `grown_x/retract` 应由 L1 的部署长度账本导出，不得继续与旧 runner 的 `dl/retract_step` 混算。
- 相机跟随仍可复用 `ring_frame_center`、`tip_tangent`，但必须用同一帧的 L1 节点/网格。

## 3. 风险与约束

| 风险 | 说明 | L1 内可控措施 |
|---|---|---|
| 拓扑/性能 | L1 节点数随材料插入增长；每帧扫掠网格前需重采样，轨迹存储可能膨胀 | 固定 N_PATH/NR 输出拓扑；分块写轨迹；限制采样频率 |
| 稳定性 | L1 节点可能过密、局部段长不均；Genesis 动态顶点更新要求顶点数和索引稳定 | 检查有限值、弧长单调、最小段长；失败帧停止更新并记录 BLOCKED |
| 物理一致性 | L1 是中心线降阶模型，不能描述膜厚、褶皱、壳体屈曲、层间接触或外翻前沿 | 仅将网格视作 L1 中心线的几何可视化，不宣称壳体/材料响应 |
| 卷盘一致性 | 被动退绕当前不求解张力/保持力矩；卷盘角度与中心线伸长可能只满足运动学账本 | 显示卷盘状态，不将其作为驱动可行性/摩擦接触验证 |
| 场景边界 | 现有扫掠截面仍是固定 R_OUT/R_IN 的双层圆管，非可变形膜片 | 可替换“中心线运动驱动”，不能凭 L1 消除圆管壳体假设 |

## 4. 结论

**部分可行，完整替换 BLOCKED。**

- L1 边界内可行：让 L1 节点序列驱动现有固定拓扑扫掠网格，替换旧 runner 的中心线增长/运动学驱动；让 L1 卷盘角度驱动现有卷盘视觉姿态。这属于 L1 几何可视化耦合。
- L1 边界内不可行：把现有双层圆管彻底替换成真实柔性膜材部署态、动态折返唇、厚度/褶皱/层间接触结构。现有 `build_vine_mesh` 仍然是固定圆截面扫掠结构；L1 中心线不包含足够的截面/材料状态。
- 若“彻底换掉圆管”意指不再使用固定圆管截面，必须另有壳体/膜材状态描述；若要求真实材料外翻和接触，则需要 L2/L3 能力，超出本棒授权，标记 **BLOCKED，暂缓**。
- 本报告是接口可行性评估，不是实施承诺；本棒未修改 Genesis 场景 runner。

## 5. 冻结与声明

- 未修改冻结输入 `r71_params_v0_3.json`。
- 未修改 main `61da52a` 或冻结基线 `7197255f`；本提交仅在指定工作分支追加。
- 不存在 L2 部署态壳体 FEM 或 L3 外翻/台架闭环实现。
- SCREENING 仅表示 L1 判据通过当前筛查；FAIL 表示有证据的阈值失败；BLOCKED 表示缺少必需证据/输入。不存在 PASS 输出。
