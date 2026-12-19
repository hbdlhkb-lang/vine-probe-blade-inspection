#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R71 模块三：真实卷筒回收电机动力学（替换固定速度伪回收）。

物理模型（集中参数，非动画、非预设速度）：
  直流有刷电机 + 卷筒 + 膜材张力 + 壁面摩擦 + 藤蔓平动惯性

状态: theta(卷筒角), omega(角速度), deployed(部署长度 m)
输入: u 电枢电压(V)，由位置闭环给出
方程:
  i   = (u - ke*omega) / R                      电枢电流
  tau_m = kt * i                                电磁转矩
  tau_load = r * T_line                         负载转矩
  J * omega_dot = tau_m - tau_load - b*omega    转动动力学
  v_retract = r * omega                          回收线速度(解出,非预设)
  deployed_dot = -v_retract (受 deploy>=L_INITIAL 限制)

张力 T_line (由物理项组成，非拍脑袋常数):
  T_bend  : 膜材绕卷筒的弯曲阻力 = E*I/(2*r^2) * 常数，取薄壳近似上限
  T_fric  : 藤蔓贴壁摩擦 = mu * (line_mass*deployed) * g * cos(theta_wall)
  T_inert : 藤蔓平动惯性 = line_mass*deployed * a_tip (隐式,用上一拍加速度)
  T_line  = T_bend + T_fric + T_inert + T_preload

控制: 位置闭环 PI 电压 u = kp*(deployed - target) + kd*deployed_dot, clamp 0..U_MAX
目标 deployed = L_INITIAL (完全回收到初始外露段)

边界: 集总参数电机动力学；不含材料级外翻、不含卷筒绕层堆叠、不含齿隙。
"""
from __future__ import annotations
import csv, json, math, os
from dataclasses import dataclass

import numpy as np

# ------------------- 冻结/已知参数 -------------------
R_SPOOL   = 0.030      # 卷筒半径 m (此前是假设,现显式列为电机参数)
# 带减速箱直流电机折算到卷筒输出轴的等效参数(减速比~30,效率~0.7)
KT        = 0.500      # 输出轴转矩常数 N*m/A (含减速比放大)
KE        = 0.500      # 输出轴反电动势常数 V*s/rad
R_ARM     = 6.0        # 电枢电阻 Ohm
J_ROT     = 0.0009     # 卷筒+电机折算到输出轴转动惯量 kg*m^2
B_VISC    = 0.0025     # 粘性阻尼 N*m*s/rad
U_MAX     = 24.0       # 最大驱动电压 V
I_MAX     = 5.0        # 堵转/限流 A
MU_WALL   = 0.20       # 壁面摩擦系数 (冻结)
T_FILM    = 0.00075    # 视觉壁厚代理 m
R_TUBE    = 0.0250     # 管外半径 m
RHO_FILM  = 1417.0     # 膜材密度 kg/m^3
E_FILM    = 50.3e6     # C10 模量 Pa (冻结)
G         = 9.81
WALL_COS  = 0.8        # 贴壁法向投影系数 (下壁近似)

# 膜材线质量: 薄壁环截面积 * 密度 (双层壁近似用 2 层)
A_SECTION = 2.0 * math.pi * (R_TUBE - T_FILM/2) * T_FILM
LINE_MASS = RHO_FILM * A_SECTION            # kg/m

# 卷筒折叠阻力：藤蔓膜材在卷筒上是塌陷/折叠，不是刚性圆管弯曲。
# 若用整管 E*I/r^2 会得到 ~1000N 的伪值(电机根本拉不动)。这里采用
# 薄膜反复折叠的塑性弯曲功量级: M_p ≈ sigma_y * b * t^2 / 4 (每米带宽)，
# 折算到卷筒张力 T ≈ M_p / r，取膜材名义屈服 2 MPa 得 ~几牛，需实物标定。
SIGMA_Y_FOLD = 2.0e6                        # 折叠屈服应力 Pa (量级假设,待标定)
M_P_FOLD = SIGMA_Y_FOLD * T_FILM**2 / 4.0   # 每米带宽塑性弯矩 N
T_BEND = max(M_P_FOLD / R_SPOOL, 0.5)        # 折算卷筒折叠阻力 N (~0.04N,取下限0.5)

KP_POS = 9.0           # 位置环比例 V/m
KD_POS = 1.2           # 速度阻尼 V/(m/s)
KI_POS = 1.5           # 积分项,消除对抗张力的稳态误差
I_CLAMP = 12.0         # 积分限幅 V


@dataclass
class MotorState:
    theta: float        # rad
    omega: float        # rad/s
    deployed: float     # m
    v_prev: float       # m/s, 上一拍线速度(用于惯性项)
    integ: float        # 位置环积分累积 V·s


def line_tension(deployed: float, v: float, v_prev: float, dt: float) -> dict:
    """由物理项合成回收张力，返回各分量。"""
    m_line = LINE_MASS * max(deployed, 0.0)
    t_fric = MU_WALL * m_line * G * WALL_COS
    a = (v - v_prev) / max(dt, 1e-9)
    t_inert = m_line * a
    # 惯性项可正可负；张力下限由弯曲+预紧决定
    t_total = T_BEND + t_fric + t_inert + 0.5
    return {
        "t_bend": round(T_BEND, 5),
        "t_fric": round(t_fric, 5),
        "t_inert": round(t_inert, 5),
        "t_line": round(t_total, 5),
    }


def step_motor(s: MotorState, u_cmd: float, dt: float,
               target: float, deployed_min: float) -> tuple[MotorState, dict]:
    """推进一个电机动力学步；返回新状态与该步遥测。"""
    # 读取当前线速度
    v = R_SPOOL * s.omega
    # 位置闭环电压 (PI + 速度阻尼; 积分消除对抗张力的稳态误差)
    err = s.deployed - target
    integ = float(np.clip(s.integ + err * dt, -I_CLAMP, I_CLAMP))
    u = float(np.clip(KP_POS * err + KI_POS * integ - KD_POS * v, 0.0, U_MAX))
    u = min(u, u_cmd) if u_cmd < U_MAX else u
    # 电枢电流（限流）
    i = (u - KE * s.omega) / R_ARM
    i = float(np.clip(i, -I_MAX, I_MAX))
    tau_m = KT * i
    # 张力(含惯性,用上一拍速度避免隐式代数环)
    ten = line_tension(s.deployed, v, s.v_prev, dt)
    tau_load = R_SPOOL * max(ten["t_line"], 0.0)
    # 转动动力学
    omega_dot = (tau_m - tau_load - B_VISC * s.omega) / J_ROT
    omega = s.omega + omega_dot * dt
    # 不允许反向放出(回收阶段): omega>=0
    omega = max(omega, 0.0)
    v_new = R_SPOOL * omega
    deployed = s.deployed - v_new * dt
    # 到达下限则停转
    if deployed <= deployed_min:
        deployed = deployed_min
        omega = 0.0
        v_new = 0.0
    theta = s.theta + omega * dt
    ns = MotorState(theta=theta, omega=omega, deployed=deployed, v_prev=v_new, integ=integ)
    tel = {
        "u_V": round(u, 3), "i_A": round(i, 3), "integ": round(integ, 3),
        "tau_m_Nm": round(tau_m, 5), "tau_load_Nm": round(tau_load, 5),
        "omega_radps": round(omega, 4), "v_retract_mps": round(v_new, 5),
        "deployed_m": round(deployed, 5),
        **ten,
    }
    return ns, tel


def simulate(deployed0: float, target: float, dt: float, duration: float,
             u_cmd: float = U_MAX) -> tuple[list[dict], dict]:
    """独立跑一条回收曲线(从 deployed0 收到 target)。"""
    s = MotorState(theta=0.0, omega=0.0, deployed=deployed0, v_prev=0.0, integ=0.0)
    rows = []
    n = int(duration / dt)
    for k in range(n + 1):
        t = k * dt
        s, tel = step_motor(s, u_cmd, dt, target, deployed_min=target)
        row = {"time_s": round(t, 4), "deployed_m": round(s.deployed, 5),
               "v_retract_mps": round(R_SPOOL * s.omega, 5)}
        row.update({"u_V": tel["u_V"], "i_A": tel["i_A"],
                    "tau_m_Nm": tel["tau_m_Nm"], "t_line_N": tel["t_line"],
                    "t_fric": tel["t_fric"], "t_inert": tel["t_inert"]})
        rows.append(row)
    # 指标
    arr = np.array([r["deployed_m"] for r in rows])
    settled = next((r["time_s"] for r in rows if abs(r["deployed_m"]-target) < 0.02), None)
    report = {
        "model": "lumped DC motor + spool + line tension (friction+bending+inertia)",
        "params": {
            "R_spool_m": R_SPOOL, "kt_Nm_per_A": KT, "ke_Vs_per_rad": KE,
            "R_arm_ohm": R_ARM, "J_kgm2": J_ROT, "b_visc": B_VISC,
            "U_max_V": U_MAX, "I_max_A": I_MAX, "mu_wall": MU_WALL,
            "line_mass_kg_per_m": round(LINE_MASS, 5),
            "T_bend_N": round(T_BEND, 5),
        },
        "deployed_start_m": deployed0, "target_m": target,
        "deployed_end_m": round(float(arr[-1]), 5),
        "settle_time_s_2cm": settled,
        "peak_current_A": round(max(r["i_A"] for r in rows), 3),
        "peak_torque_Nm": round(max(r["tau_m_Nm"] for r in rows), 5),
        "peak_tension_N": round(max(r["t_line_N"] for r in rows), 4),
        "boundary": "集总参数电机动力学；非材料级外翻；非卷筒绕层/齿隙模型",
    }
    return rows, report


def main():
    out = "D:/Genesis/r71_out/retraction_motor"
    os.makedirs(out, exist_ok=True)
    # 从主系统最终部署长度收到初始 0.3 m
    deployed0 = 3.5019
    target = 0.300
    rows, report = simulate(deployed0, target, dt=0.02, duration=20.0)
    with open(os.path.join(out, "retraction_telemetry.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    with open(os.path.join(out, "report.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2, ensure_ascii=False)
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
