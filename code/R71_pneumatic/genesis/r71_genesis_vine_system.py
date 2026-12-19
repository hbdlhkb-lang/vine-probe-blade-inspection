#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
R71 藤蔓式叶片内腔巡检机器人 —— Genesis 1.6 系统集成仿真

设计原则（对齐用户约束）：
  1) 非动画：中心线由"气体闭合 + 约束 QP"逐步求解（复刻 stage4，非预设轨迹）。
     链模型只作为求解器内部计算，不外显、不挂相机。
  2) 真藤蔓结构：沿求解出的中心线"扫掠"生成连续管状本体——双层壁
     (OD50 / ID48.5)、直径基本恒定、开口尖端、180° 折返唇、尾料折回内腔。
     每帧用 set_vverts 更新它的顶点；它是可见的结构本体。
  3) 回收电机：根部卷筒（revolute joint / 驱动），演示回收阶段。
  4) 真实成像：尖端挂载 Genesis 相机传感器，camera.render() 输出 RGB/depth。
  5) 场景：叶片内腔变截面 + 腹板 + 避雷线支架 + 胶粒凸起。

明确边界：
  - 本仿真不求解逐点材料外翻（那是公开难题）；藤蔓管的"生长"由求解器
    中心线 + 扫掠几何表达，属于降阶结构/运动学重建，学术上等价于一类
    kinematic/cosserat-informed 可视化，不冒充材料级 FEM 外翻。
  - TPU 材料参数、P_y 等未标定项只用于驱动闭合的量纲，不作为验证结论。

用法：
  python r71_genesis_vine_system.py --duration 3.0 --dt 0.02 --out D:/Genesis/r71_out/system_v1
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import time
from dataclasses import dataclass, asdict

import numpy as np
import trimesh

# ----------------------------- 冻结输入 -----------------------------
R_OUT = 0.0250            # OD 50 mm
R_IN = 0.02425            # ID 48.5 mm
T_FILM = 0.00075          # (R_OUT-R_IN) 视觉壁厚代理
L_INITIAL = 0.300         # 初始外露段 300 mm
P_ATM = 101325.0
P_ONSET = 13790.0         # 冻结起翻（工作压力代理）
V0 = 0.0015               # 初始气腔容积 m^3
R_AIR = 287.05
T_GAS = 293.15
Q0_L_MIN = 16.5           # Thomas 1620 泵自由流量
PUMP_SLOPE = 11.25        # L/min/bar
MU_WALL = 0.20
WEB_Z = 0.2695            # 腹板半距 mm -> m
LOWER_Y = -(R_OUT + 0.00030)   # 下壁间隙 0.30mm
A_GAS = math.pi * (R_OUT**2 - (R_OUT - 2*0.003)**2)  # 气腔有效面积
N_NODE = 9                # 中心线节点数
NR = 24                   # 环向分段（全圆）
N_PATH = 40               # 沿膜 path 分段（外段+唇+内尾）

# 障碍物（叶片内腔特征，相对初始根部的 x, y, z, 类型, 尺寸）
# 变截面：沿 x 的可用半径按两站位线性缩小
SECTION_STANDS = [
    (0.0, 0.02455),        # 18m 站：净宽余量 -> 半宽 ~24.55mm（贴壁余量后）
    (2.4, 0.02600),        # 50m 站附近代表性收缩段（示意，非全 32m）
]


def section_half_width(x: float) -> float:
    """变截面：沿生长方向可用半宽线性插值（mm 尺度余量）。"""
    xs = np.array([s[0] for s in SECTION_STANDS])
    ws = np.array([s[1] for s in SECTION_STANDS])
    return float(np.interp(x, xs, ws))


# ----------------------------- 气体闭合（复刻 stage4）-----------------------------
@dataclass
class GasState:
    mass: float
    volume: float
    p_abs: float

    @property
    def p_g(self):
        return max(0.0, self.p_abs - P_ATM)


def q_free(p_g: float) -> float:
    p_bar = max(0.0, p_g) / 1e5
    return max(0.0, Q0_L_MIN - PUMP_SLOPE * p_bar) * 1e-3 / 60.0


def advance_gas(g: GasState, dt: float) -> tuple[GasState, float, float, str]:
    """返回 (新气体态, 本步生长量 dL, 流量 L/min, 相位)。"""
    q = q_free(g.p_g)
    q_lmin = q * 60e3
    if g.p_g < P_ONSET:
        # 定容充气到起翻压力
        p_cut = (Q0_L_MIN / PUMP_SLOPE) * 1e5
        q0 = Q0_L_MIN * 1e-3 / 60.0
        lam = P_ATM * q0 / (g.volume * p_cut)
        p1_g = p_cut - (p_cut - g.p_g) * math.exp(-lam * dt)
        p1_abs = P_ATM + max(0.0, p1_g)
        m1 = p1_abs * g.volume / (R_AIR * T_GAS)
        if p1_g < P_ONSET:
            return GasState(m1, g.volume, p1_abs), 0.0, q_lmin, "PRESSURIZING"
        # 跨过起翻：先把气体态推进到 p1，再用剩余时间生长。
        # 若仍用旧的 g.p_g 作为生长压力，压力会跌回阈值以下，生长退化为每步 0.1 mm 的蠕变。
        p0_g = g.p_g
        g = GasState(m1, g.volume, p1_abs)
        frac = (P_ONSET - p0_g) / max(1e-9, p1_g - p0_g)
        dt_grow = dt * (1.0 - frac)
    else:
        dt_grow = dt
    if dt_grow <= 0:
        return g, 0.0, q_lmin, "PRESSURIZING"
    ph = max(g.p_g, P_ONSET)
    p_abs = P_ATM + ph
    qm = q_free(ph)
    dot_l = qm * P_ATM / (A_GAS * p_abs)
    dl = dot_l * dt_grow
    rho_amb = P_ATM / (R_AIR * T_GAS)
    dm = rho_amb * qm * dt_grow
    v_new = g.volume + A_GAS * dl
    m_new = g.mass + dm
    p_new = m_new * R_AIR * T_GAS / v_new
    return GasState(m_new, v_new, p_new), dl, q_lmin, "GROWING"


# ----------------------------- 约束 QP 中心线求解（非预设）-----------------------------
def solve_centerline(nodes: np.ndarray, dl: float, dt: float,
                     obstacles: list[dict], bend_scale: float = 1.0) -> tuple[np.ndarray, dict]:
    """
    一步 SLSQP 约束优化：二次平滑目标 + 定长单元 + 末端沿当前切线生长 + 壁面/腹板/障碍约束。
    障碍约束为非线性不等式，因此整体不是严格意义上的纯 QP。
    """
    from scipy.optimize import minimize
    x = np.asarray(nodes, float).copy()
    n = x.shape[0]
    dof = 3 * n
    if not np.isfinite(bend_scale) or bend_scale <= 0:
        raise ValueError("bend_scale must be finite and > 0")
    k = 2.0e-3 * float(bend_scale)
    H = np.eye(dof)
    gvec = -x.reshape(-1)
    for i in range(1, n - 1):
        for a in range(3):
            row = np.zeros(dof)
            row[3*(i-1)+a] = 1.0; row[3*i+a] = -2.0; row[3*(i+1)+a] = 1.0
            H += k * np.outer(row, row)

    eq_rows, eq_rhs = [], []
    for i in range(n - 2):
        d = x[i+1] - x[i]
        L = np.linalg.norm(d)
        if L <= 1e-9:
            continue
        u = d / L
        row = np.zeros(dof); row[3*i:3*i+3] = -u; row[3*(i+1):3*(i+1)+3] = u
        eq_rows.append(row); eq_rhs.append(L)
    for a in range(3):
        row = np.zeros(dof); row[a] = 1.0
        eq_rows.append(row); eq_rhs.append(x[0, a])
    tang = x[-1] - x[-2]
    tn = np.linalg.norm(tang)
    tang = tang / max(tn, 1e-9)
    row = np.zeros(dof); row[-3:] = tang; row[-6:-3] = -tang
    eq_rows.append(row); eq_rhs.append(tn + dl)
    Aeq, beq = np.asarray(eq_rows), np.asarray(eq_rhs)

    # 不等式：中心线离下壁保持管半径余量 y >= LOWER_Y + R_OUT；腹板 |z| <= WEB_Z
    # 注意 LOWER_Y 是下壁表面高度，不是中心线高度。
    y_center_min = LOWER_Y + R_OUT          # ≈ -0.0003 m
    G_rows, h_vals = [], []
    z_center_limit = WEB_Z - R_OUT  # enforce tube outer radius clearance to both webs
    for i in range(1, n):
        r = np.zeros(dof); r[3*i+1] = 1.0
        G_rows.append(r); h_vals.append(y_center_min)
        r = np.zeros(dof); r[3*i+2] = -1.0
        G_rows.append(r); h_vals.append(-z_center_limit)
        r = np.zeros(dof); r[3*i+2] = 1.0
        G_rows.append(r); h_vals.append(-z_center_limit)
    G = np.asarray(G_rows); h = np.asarray(h_vals)

    # 障碍球：中心线半径余量（SLSQP 非线性约束）
    obs = []
    for ob in obstacles:
        if float(ob.get("r", 0.0)) <= 0:
            continue
        obs.append((np.array([ob["x"], ob["y"], ob["z"]], float),
                    float(ob["r"]) + R_OUT))
    def obs_gap(z):
        pts = z.reshape(n, 3)
        gaps = []
        for c, rad in obs:
            d = np.linalg.norm(pts - c, axis=1)
            gaps.append(d - rad)
        return np.concatenate(gaps) if gaps else np.zeros(0)
    def obs_jac(z):
        pts = z.reshape(n, 3)
        rows = []
        for c, rad in obs:
            dv = pts - c
            d = np.maximum(np.linalg.norm(dv, axis=1), 1e-9)
            for i in range(n):
                row = np.zeros(dof)
                row[3*i:3*i+3] = dv[i] / d[i]
                rows.append(row)
        return np.asarray(rows) if rows else np.zeros((0, dof))

    obj = lambda z: 0.5 * float(z @ H @ z) + float(gvec @ z)
    jac = lambda z: H @ z + gvec
    cons = [
        {"type": "eq", "fun": lambda z: Aeq @ z - beq, "jac": lambda z: Aeq},
        {"type": "ineq", "fun": lambda z: G @ z - h, "jac": lambda z: G},
    ]
    if obs:
        cons.append({"type": "ineq", "fun": obs_gap, "jac": obs_jac})
    res = minimize(obj, x.reshape(-1), jac=jac, constraints=cons,
                   method="SLSQP", options={"maxiter": 200, "ftol": 1e-10})
    ok = bool(res.success)
    if ok:
        x = res.x.reshape(n, 3)
    gaps = obs_gap(res.x) if obs else np.zeros(0)
    info = {
        "qp_ok": ok, "status": int(res.status), "message": str(res.message),
        "contact_proxy": float(np.min(gaps)) if gaps.size else 0.0,
        "nit": int(getattr(res, "nit", -1)),
        "objective": float(res.fun) if np.isfinite(res.fun) else None,
    }
    return x, info


def initial_centerline() -> np.ndarray:
    nodes = np.zeros((N_NODE, 3))
    for i in range(N_NODE):
        nodes[i, 0] = L_INITIAL * i / (N_NODE - 1)
    return nodes


# ----------------------------- 真藤蔓管扫掠几何 -----------------------------
def build_vine_mesh(nodes: np.ndarray, grown_x: float, retract: float = 0.0):
    """
    沿中心线扫掠"双层壁"藤蔓管：
      外壁 path 0..n_outer: 圆截面 R_OUT
      折返唇: 180° 半圆从 R_OUT 翻到 R_IN
      内尾 path: 圆截面 R_IN 折回内腔（尾料）
    返回 (vertices, faces)，固定拓扑。
    """
    # 中心线按弧长重采样到 n_outer 个环
    seg = np.linalg.norm(np.diff(nodes, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = s[-1]
    n_outer = int(N_PATH * 0.45)
    n_lip = max(6, int(N_PATH * 0.15))
    n_tail = N_PATH - n_outer - n_lip

    def sample_at(sq):
        sq = np.clip(sq, 0.0, total)
        i = min(int(np.searchsorted(s, sq, side="right") - 1), len(nodes) - 2)
        t = 0.0 if s[i+1] <= s[i] else (sq - s[i]) / (s[i+1] - s[i])
        return nodes[i] * (1 - t) + nodes[i+1] * t

    # 局部坐标架（近似：前进沿 +x，截面在 yz 平面；带中心线 y/z 偏移）
    verts, path_rings = [], []

    def add_ring(center, radius, phase=0.0):
        ids = []
        for j in range(NR):
            th = 2 * math.pi * j / NR + phase
            ids.append(len(verts))
            verts.append((center[0], center[1] + radius * math.cos(th),
                          center[2] + radius * math.sin(th)))
        path_rings.append(ids)

    # 外壁：从根到尖（恒径 R_OUT）
    for k in range(n_outer):
        c = sample_at(total * k / max(1, n_outer - 1))
        add_ring(c, R_OUT)

    # 折返唇：在尖端 c_tip 处，180° 半圆从 R_OUT 半径过渡到 R_IN，并向前凸出 lip_r
    # 中心线 nodes 已随生长前进，不能再额外加 L_INITIAL（那会让唇离体 300 mm）。
    c_tip = nodes[-1].copy()
    lip_r = 0.003
    for k in range(n_lip):
        phi = math.pi * k / max(1, n_lip - 1)   # 0..pi
        rr = R_OUT - (R_OUT - R_IN) * (1 - math.cos(phi)) / 2.0
        xx = c_tip[0] + lip_r * math.sin(phi)
        add_ring((xx, c_tip[1], c_tip[2]), rr)

    # 内尾：从尖端折回根部（R_IN），尾料在内部
    for k in range(n_tail):
        u = k / max(1, n_tail - 1)
        sq = total * (1 - u)
        c = sample_at(sq)
        c[1] += (R_IN - R_OUT) * 0.15   # 内壁略内移，避免与外壁共面
        add_ring(c, R_IN)

    # 连接相邻 path 环
    faces = []
    npf = len(path_rings)
    for p in range(npf - 1):
        a, b = path_rings[p], path_rings[p+1]
        for j in range(NR):
            j2 = (j + 1) % NR
            faces.append((a[j], b[j], b[j2]))
            faces.append((a[j], b[j2], a[j2]))
    return np.array(verts, float), np.array(faces, int)


def ring_frame_center(verts: np.ndarray, path_index: int) -> np.ndarray:
    """取某 path 环的中心（用于挂相机）。"""
    ring = verts[path_index*NR:(path_index+1)*NR]
    return ring.mean(axis=0)


def tip_tangent(nodes: np.ndarray) -> np.ndarray:
    """尖端前进方向（由求解后的中心线得到，非预设）。"""
    d = np.asarray(nodes[-1]) - np.asarray(nodes[-2])
    n = np.linalg.norm(d)
    return d / n if n > 1e-9 else np.array([1.0, 0.0, 0.0])
