# R71 代码复检请求（发给 Muse，转 GitHub 供 ChatGPT 复检）

时间：2026-12-18

## 0. 代码位置与 GitHub 交接（重要）

- 代码在本机共享云盘目录：`R71_eversion_review/`
  - `r71_vine_stage3_fem.py`（核心仿真运行器，力模型 / IPC hook / 主循环）
  - `r71_vine_stage1.py`（U-fold 连续膜几何生成）
  - `r71_rebuild_softshell.json`（冻结输入 + 当前配置）
- **ChatGPT 没有连接云盘，只连 GitHub**。请 Muse 把这三个文件上传/提交到一个 ChatGPT 能通过 GitHub 访问的仓库，并把仓库 URL 与文件 raw 链接发回来，让 ChatGPT 读到同一份代码复检。
- 若 Muse 没有写 GitHub 的能力，请明确说明它有哪些可用工具，不要假装已提交。

## 1. 背景（冻结输入，不得改动）

Ø50 藤蔓式风电叶片内腔探头外翻仿真：OD50 / ID48.5 mm、R=24.25 mm、膜厚 0.12 mm、C10=50.3 MPa、rho=1417 kg/m³、壁面摩擦 μ_wall=0.20、Thomas 1620 泵曲线、真实 20.7 s、尖端开口、全圆、尾料折回内腔、外壁直径基本恒定。

禁止：set_verts_pos、预设 front_x(t)/压力/直径上界、封闭尖端、粒子气体、气球冒充外翻、np.clip 伪物理。

引擎：Genesis 1.6 `FEM.Cloth` + `IPCCoupler`，运行时壳模型 `StrainLimitingBaraffWitkinShell`，固定拓扑、无 remesh，IPC barrier/CCD 禁止材料穿越。

## 2. 判据与当前卡点

**真外翻判据**：内尾材料点轴向跨度缩短，且缩短量 ≈ 唇口前进量；若内尾跨度增长，只是弹性拉伸，不是募集。

**当前结果**：所有 load_model（projection_front / tail_feed / cavity_drive）都只让唇口前进 0.1–2.9 mm，而内尾跨度同步增长，mismatch ≈ 0.5 mm。

**最新 J1**（整段外壁 path-index 锚定 + cavity_drive，outer_radial_pressure=false，inner_feed_pressure=true）：
- lip +0.118 mm
- inner_tail_span +0.402 mm（增长）
- recruitment_mismatch 0.520 mm
- 96 个未解接触对、OD 恒定 48.5 mm

## 3. 请回答（每条标注【确定】/【推测】，给出具体函数/参数/API 改法，不要泛泛而谈）

1. 在固定拓扑 Lagrangian FEM.Cloth + IPC 里，要让内尾材料真正绕过唇口募集为外壁，轴向/径向力应施加在哪些材料点、什么方向？为什么现在的 `cavity_drive`（轴向力加在 live_lip、径向力加在 inner_tail tag2）只拉伸不募集？
2. 是否必须让"当前唇口"沿材料坐标后退（tag1 唇口材料逐个变外壁、tag2 内尾材料逐个补成唇口）？在固定顶点编号下具体怎么实现？
3. 给出你【确定】的最小可运行改法（具体到函数/参数/行），以及必须台架实测才能定的量（如 P_y）。
