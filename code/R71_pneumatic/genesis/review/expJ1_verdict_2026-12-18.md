# expJ1 判决（修正锚定 + 内尾喂料）

时间：2026-12-18　运行：expJ1_anchored_feed.json，0.6 s / 1200 步 / dt=0.0005 s

## 配置要点
- `boundary.outer_wall_anchor = whole_outer_wall`（path index 0..~45% 整段外壁锚定，fold+tail 自由）
- `ipc.load_model = cavity_drive`
- `ipc.outer_radial_pressure = false`（外壁不再受压）
- `ipc.inner_feed_pressure = true`（内尾 tag2 受 -p*A*n，径向）
- 修正了初版半径阈值误锚定内尾的 bug → 改用 path index

## 结果（**仍判定失败：弹性拉伸，不是募集外翻**）

| 指标 | 值 | 判据 | 结论 |
|---|---|---|---|
| lip_growth_mm | +0.118 | 前进量 | 前进极小 |
| inner_tail_shortening_mm | **-0.402**（即跨度增长 0.402 mm） | 应缩短且≈唇口前进 | **失败**：内尾被拉长 |
| recruitment_mismatch_mm | 0.520 | 应≈0 | 失败 |
| outer_OD_mm | 48.5（恒定） | 基本恒定 | 通过 |
| unresolved_nonlocal_pairs | 96 | 0 | 接触残差 |
| pressure_exceeded_frozen_13_79kPa | true | — | 压力触及冻结上限（CSV 尾部 p=23.7 kPa） |
| acceptance_numeric_gates_pass | **false** | true | 失败 |

## 力分解揭示的关键矛盾
- 配置已设 `outer_radial_pressure=false`，但审计分解里 final 外壁径向力仍达 **+1062 N**、内尾 **-1081 N**，几乎成对抵消。
- 说明审计用的 `pressure_force_decomposition`（对全部膜面 p*A*n）**不随 load_model 开关变化**，它只是诊断量；真正施加的 nodal force 由 `cavity_drive_nodal_forces` 生成。两者不能混读。
- 内尾 tag2 受到的是径向力（-p*A*n），**没有沿轴向把内尾材料推过折返唇的分量**；唇口 live_lip 受轴向前力，只把外壁唇缘往前拽 → 膜被拉伸，内尾跨度同步增长。

## 结论与下一步
- J1 与 E/F/G/H/DIAG 结论一致：**换集中力作用点/锚定方式，只要缺少"让内尾材料沿膜坐标越过唇口"的机制，结果都是拉伸**。
- 待 GPT / Muse / Gemini 基于代码复检回答：固定拓扑 Lagrangian 壳下，是否必须让"当前唇口"沿材料坐标后退（tag1→tag0、tag2→tag1 的材料标签迁移或等效的滚动接触），以及具体 API 改法。
- 复检请求已发 Muse，要求把代码提交到 GitHub 供 ChatGPT 读取（ChatGPT 未连云盘）。
