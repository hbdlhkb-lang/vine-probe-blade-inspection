# R71 Vine Probe — research workspace

本仓库是大学生项目的研究与原型验证工作区。所有编号均为工作编号，不代表冻结或验收结论。

## 双轨编号

| 编号 | 轨道 | 用途 |
|---|---|---|
| S-v1 | 系统仿真 | 既有集中参数气体闭合 + 约束中心线优化主线历史编号 |
| S-v2 | 系统仿真 | 扫描、几何审计和报告接口工作线 |
| H1 | 硬件/部件 | 几何接口、装配与无干涉校验 |
| H2 | 硬件/部件 | 材料与部件实测、Abaqus 支线 |

不得将 H1 官方原样复现与 S 轨系统级仿真合并称为一个 V1。最终版本冻结由项目负责人决定。

## 学术边界

当前中心线约束由 SLSQP 求解，含非线性障碍约束，不应严格称为纯 QP。腹板中心线约束已按管体外半径预留净空（WEB_Z−R_OUT）。

主线定位为基于集中参数气体闭合与约束中心线优化的藤蔓式管体系统级运动学/准静态包络仿真，包含双层扫掠几何与 Genesis 虚拟相机。不是材料级 FEM，不声称逐点材料外翻。回收侧为集中参数直流电机动力学真解算（电压/电流/转矩/线速度/张力由电机状态逐步求解）；触发仍按时间分段，张力参数待 H2 台架标定，未含卷筒绕层与齿隙，不代表材料级外翻或已验证柔性体动力学。

- r71_h1_geometry_contract.json + r71_h1_clearance_check.py：H1 几何交接 schema 与 AABB 无干涉初筛；不是 CAD/B-rep 最终干涉认证。

## Clean-room 与许可证

无 LICENSE 的文献/代码仓仅作算法与方法对照。不得复制、打包、微改其源码或冒充本项目实现。学术写作区分文献方法、Clean-room 独立重实现对照、本项目自建基线。

## R71 Genesis 工具

见 [Genesis 工具说明](code/R71_pneumatic/genesis/README.md)：
- r71_sensitivity_scan.py：降阶模型单步敏感性筛查；μ 当前未耦合到中心线求解。
- r71_geometry_audit.py：960 顶点扫掠几何与中心线净空/曲率审计；中心线近邻指标为 proxy，`--spotcheck` 可用 trimesh 对按风险选出的少量帧做网格自交抽检，结果仅适用于 selected_frames_only，不能推出全轨迹无自交。
- r71_h2_param_schema.json：LDPE/TPU 实测数据合同，未知值为 null，不会覆盖冻结输入。
- r71_h2_data_check.py：验证 H2 回填数据与溯源；在材料映射未经验证前阻止伪称一键重跑已消费实测值。
- r71_report_template.py：生成 Boundary/Limitations、Git SHA 和冻结输入 SHA-256 的 manifest；取不到 Git SHA 时记录 UNKNOWN。

冻结输入 r71_params_v0_3.json 的 Thomas 1620 泵曲线不在本次修改范围内；ROS2 暂停；S-v1/S-v2/H1/H2 均未冻结。

## 第3棒交付记录

[review/R71_第3棒出码说明_2026-12-19.md](review/R71_第3棒出码说明_2026-12-19.md)
\n\n## 回收模型边界（2026-12-19 P0 补强）\n\nrunner 真正调用 `r71_retraction_motor.step_motor`，每个回收步解算电压、电流、转矩、线速度和张力，并以电机状态积分卷筒转角；回收步长反馈到气体体积/质量与中心线更新。因此应称为**集中参数直流电机动力学真解算**，不再称为回收 mock。仍须注明：回收触发由时间分段控制；张力参数为量级假设、待 H2 台架标定；模型未包含卷筒绕层和齿隙。\n\nH1 300 × 230 × 150 mm 包络是整机设计目标；只有真实 BOM、质量/质心、统一坐标系 AABB 和采购/打印路径填齐后，脚本才可能给出 envelope/height-chain PASS。`r71_h1_assembly_checklist.md` 提供 20 步装配证据清单。\n