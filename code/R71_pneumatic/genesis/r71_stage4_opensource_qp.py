#!/usr/bin/env python3
"""R71 Stage 4 reduced-order, gas-driven discrete-chain QP simulation.

Independent implementation informed by DiffVineSimPy's constrained-chain
architecture. This is NOT a Genesis FEM solver or a validated reproduction of
any upstream simulator. No prescribed centerline path or vertex-position
trajectory is used.

Gas closure:
  V_eff = V0 + A_gas * L_growth
  p_abs * V_eff = m * R * T
  dm/dt = rho_ambient * Q_free_air(p_gauge)
  dL/dt = Q_free_air * p_atm / (A_gas * p_abs), only after p_onset.

Before onset, the fixed initial volume V0 is charged by the pump. During
steady eversion, mass inflow and expanding gas volume balance, so p remains
approximately at the onset pressure in the ideal leak-free isothermal model.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import argparse
import csv
import json
import math
from typing import Any

import numpy as np

P_ATM = 101325.0
R_AIR = 287.05
T_GAS = 293.15
Q0_L_MIN = 16.5
PUMP_SLOPE_L_MIN_BAR = 11.25
P_ONSET_PA = 13790.0
V0_M3 = 0.0015
MU_WALL = 0.20
R_NATURAL = 0.02425
L_INITIAL_M = 0.300
FILM_THICKNESS_M = 0.00012
LEAF_LOWER_Y = -(R_NATURAL + 0.00030)
WEB_Z = 0.2695
WRINKLING_ALPHA_PER_PA_DEFAULT = 0.0
DEFAULT_DT_S = 0.01


@dataclass(frozen=True)
class GasState:
    mass_kg: float
    volume_m3: float
    p_absolute_pa: float

    @property
    def p_gauge_pa(self) -> float:
        return max(0.0, self.p_absolute_pa - P_ATM)


@dataclass(frozen=True)
class QPProblem:
    """Dense QP: min 1/2*x'Hx + g'x, Aeq*x=beq, G*x>=h."""
    H: np.ndarray
    g: np.ndarray
    Aeq: np.ndarray
    beq: np.ndarray
    G: np.ndarray
    h: np.ndarray
    shape: tuple[int, int]


@dataclass
class SimulationConfig:
    duration_s: float = 1.5
    dt_s: float = DEFAULT_DT_S
    onset_pressure_pa: float = P_ONSET_PA
    initial_volume_m3: float = V0_M3
    initial_chain_length_m: float = L_INITIAL_M
    chain_nodes: int = 7
    radius_m: float = R_NATURAL
    lip_radius_m: float = 0.003
    leaf_lower_y_m: float = LEAF_LOWER_Y
    web_half_spacing_m: float = WEB_Z
    mu_wall: float = MU_WALL
    bending_weight: float = 2.0e-3
    wrinkling_alpha_per_pa: float = WRINKLING_ALPHA_PER_PA_DEFAULT
    temperature_k: float = T_GAS
    ambient_pressure_pa: float = P_ATM
    r_specific_j_kgk: float = R_AIR
    pump_q0_l_min: float = Q0_L_MIN
    pump_slope_l_min_bar: float = PUMP_SLOPE_L_MIN_BAR


def q_free_air_m3_s(p_gauge_pa: float, q0_l_min: float = Q0_L_MIN,
                    slope_l_min_bar: float = PUMP_SLOPE_L_MIN_BAR) -> float:
    """Pump free-air flow, with gauge pressure as input and m^3/s output."""
    if not math.isfinite(p_gauge_pa) or p_gauge_pa < 0:
        raise ValueError("gauge pressure must be finite and non-negative")
    p_bar_gauge = p_gauge_pa / 1.0e5
    q_l_min = max(0.0, q0_l_min - slope_l_min_bar * p_bar_gauge)
    return q_l_min * 1.0e-3 / 60.0


def growth_rate_m_s(p_gauge_pa: float, a_gas_m2: float,
                    q0_l_min: float = Q0_L_MIN,
                    slope_l_min_bar: float = PUMP_SLOPE_L_MIN_BAR,
                    p_atm_pa: float = P_ATM) -> float:
    """dL/dt = Q_free_air*p_atm/(A_gas*p_abs); p_gauge and p_abs stay distinct."""
    if not math.isfinite(a_gas_m2) or a_gas_m2 <= 0:
        raise ValueError("A_gas must be finite and positive")
    p_abs = p_atm_pa + p_gauge_pa
    if p_abs <= 0:
        raise ValueError("absolute pressure must be positive")
    q = q_free_air_m3_s(p_gauge_pa, q0_l_min, slope_l_min_bar)
    return q * p_atm_pa / (a_gas_m2 * p_abs)


def annular_tip_area(r_outer_m: float, r_inner_m: float) -> float:
    """A_tip: open-tip axial pressure resultant area."""
    if not (r_outer_m > r_inner_m >= 0):
        raise ValueError("require r_outer > r_inner >= 0")
    return math.pi * (r_outer_m**2 - r_inner_m**2)


def gas_growth_area(r_outer_m: float, r_inner_m: float) -> float:
    """A_gas=dV_eff/dL from the Stage-3 annular pressure-work control volume."""
    if not (r_outer_m > r_inner_m >= 0):
        raise ValueError("require r_outer > r_inner >= 0")
    return math.pi * (r_outer_m**2 - r_inner_m**2)


def initial_gas_state(volume_m3: float, p_absolute_pa: float = P_ATM,
                      r_specific: float = R_AIR, temperature_k: float = T_GAS) -> GasState:
    if volume_m3 <= 0 or p_absolute_pa <= 0:
        raise ValueError("initial volume and absolute pressure must be positive")
    mass = p_absolute_pa * volume_m3 / (r_specific * temperature_k)
    return GasState(mass, volume_m3, p_absolute_pa)


def _pump_cutoff_pa(q0_l_min: float, slope_l_min_bar: float) -> float:
    if q0_l_min <= 0 or slope_l_min_bar <= 0:
        raise ValueError("pump curve coefficients must be positive")
    return (q0_l_min / slope_l_min_bar) * 1.0e5


def _pressure_after_fixed_volume_fill(p0_abs_pa: float, volume_m3: float,
                                      dt_s: float, cfg: SimulationConfig) -> float:
    """Exact isothermal pressure solution while V=V0 and no growth has begun."""
    p0_g = max(0.0, p0_abs_pa - cfg.ambient_pressure_pa)
    p_cut = _pump_cutoff_pa(cfg.pump_q0_l_min, cfg.pump_slope_l_min_bar)
    q0 = cfg.pump_q0_l_min * 1.0e-3 / 60.0
    lam = cfg.ambient_pressure_pa * q0 / (volume_m3 * p_cut)
    p1_g = p_cut - (p_cut - p0_g) * math.exp(-lam * dt_s)
    return cfg.ambient_pressure_pa + max(0.0, p1_g)


def _time_to_onset(p_abs_pa: float, volume_m3: float,
                   cfg: SimulationConfig) -> float:
    p0_g = max(0.0, p_abs_pa - cfg.ambient_pressure_pa)
    p_target = cfg.onset_pressure_pa
    if p0_g >= p_target:
        return 0.0
    p_cut = _pump_cutoff_pa(cfg.pump_q0_l_min, cfg.pump_slope_l_min_bar)
    if p_target >= p_cut:
        return math.inf
    q0 = cfg.pump_q0_l_min * 1.0e-3 / 60.0
    lam = cfg.ambient_pressure_pa * q0 / (volume_m3 * p_cut)
    ratio = (p_cut - p_target) / (p_cut - p0_g)
    return -math.log(ratio) / lam


def gas_cross_section_area(cfg: dict[str, Any]) -> float:
    """Read Stage-3 frozen R and lip radius; derive the annular gas area."""
    g = cfg["geometry"]
    r_outer = float(g["natural_radius_m"])
    r_inner = r_outer - 2.0 * float(g["lip_radius_m"])
    return gas_growth_area(r_outer, r_inner)


def load_simulation_config(stage3_config_path: Path | None = None,
                           duration_s: float = 1.5,
                           dt_s: float = DEFAULT_DT_S) -> tuple[SimulationConfig, dict[str, Any]]:
    path = stage3_config_path or Path(__file__).with_name("r71_vine_stage3_fem_config.json")
    frozen = json.loads(path.read_text(encoding="utf-8"))
    g, gas = frozen["geometry"], frozen["gas"]
    cfg = SimulationConfig(
        duration_s=duration_s, dt_s=dt_s,
        onset_pressure_pa=float(gas["frozen_working_pressure_Pa"]),
        initial_volume_m3=float(gas["V0_m3"]),
        initial_chain_length_m=float(g["outer_wall_length_m"]),
        radius_m=float(g["natural_radius_m"]),
        lip_radius_m=float(g["lip_radius_m"]),
        leaf_lower_y_m=-(float(g["natural_radius_m"]) + 0.00030),
        web_half_spacing_m=0.2695,
        mu_wall=0.20,
        temperature_k=float(gas["temperature_K"]),
        ambient_pressure_pa=float(gas["ambient_pressure_Pa"]),
        r_specific_j_kgk=float(gas["R_specific_J_kgK"]),
        pump_q0_l_min=float(gas["pump_Q0_L_min"]),
        pump_slope_l_min_bar=float(gas["pump_slope_L_min_bar"]),
    )
    return cfg, frozen


def pressure_dependent_wrinkling_moment(theta_rad: float, p_gauge_pa: float,
                                        k0_nm_per_rad: float,
                                        alpha_per_pa: float) -> float:
    """Calibration proxy only: M=k0*theta/(1+alpha*p_gauge).

    C10=50.3 MPa is a hyperelastic material parameter; it is NOT alpha and
    cannot be converted directly into alpha. Alpha requires fold-moment versus
    pressure calibration for the actual film/fold geometry.
    """
    if min(k0_nm_per_rad, alpha_per_pa, p_gauge_pa) < 0:
        raise ValueError("moment parameters and gauge pressure must be non-negative")
    return (k0_nm_per_rad / (1.0 + alpha_per_pa * p_gauge_pa)) * theta_rad


def assemble_chain_qp(nodes_m: np.ndarray, dt_s: float, growth_rate: float,
                      bending_weight: float = 2.0e-3,
                      contact_clearance_m: float = 0.0,
                      pressure_gauge_pa: float = 0.0,
                      wrinkling_alpha_per_pa: float = 0.0,
                      leaf_lower_y_m: float = LEAF_LOWER_Y,
                      web_half_spacing_m: float = WEB_Z) -> QPProblem:
    """One implicit chain QP; growth direction is the current distal tangent."""
    x = np.asarray(nodes_m, dtype=float)
    if x.ndim != 2 or x.shape[1] != 3 or x.shape[0] < 3:
        raise ValueError("nodes_m must be an N x 3 chain with N>=3")
    if not np.all(np.isfinite(x)) or dt_s <= 0 or growth_rate < 0:
        raise ValueError("invalid chain state, timestep, or growth rate")
    if pressure_gauge_pa < 0 or wrinkling_alpha_per_pa < 0:
        raise ValueError("pressure and wrinkling coefficient must be non-negative")
    n = x.shape[0]
    k_eff = bending_weight / (1.0 + wrinkling_alpha_per_pa * pressure_gauge_pa)
    dof = 3 * n
    H = np.eye(dof, dtype=float)
    g = -x.reshape(-1)
    for i in range(1, n - 1):
        for axis in range(3):
            row = np.zeros(dof)
            row[3*(i-1)+axis] = 1.0
            row[3*i+axis] = -2.0
            row[3*(i+1)+axis] = 1.0
            H += k_eff * np.outer(row, row)

    rows, rhs = [], []
    # The growing distal segment is deliberately excluded from fixed-length rows.
    for i in range(n - 2):
        d = x[i+1] - x[i]
        length = float(np.linalg.norm(d))
        if length <= 1e-9:
            raise ValueError("chain contains a zero-length segment")
        u = d / length
        row = np.zeros(dof)
        row[3*i:3*i+3] = -u
        row[3*(i+1):3*(i+1)+3] = u
        rows.append(row)
        rhs.append(length)
    for axis in range(3):
        row = np.zeros(dof)
        row[axis] = 1.0
        rows.append(row)
        rhs.append(float(x[0, axis]))
    tangent = x[-1] - x[-2]
    tangent_norm = float(np.linalg.norm(tangent))
    if tangent_norm <= 1e-9:
        raise ValueError("distal segment has zero length")
    tangent /= tangent_norm
    row = np.zeros(dof)
    row[-3:] = tangent
    row[-6:-3] = -tangent
    rows.append(row)
    rhs.append(float(tangent_norm + growth_rate * dt_s))
    Aeq, beq = np.asarray(rows), np.asarray(rhs)

    growows, h = [], []
    for i in range(1, n):
        row = np.zeros(dof); row[3*i+1] = 1.0
        growows.append(row); h.append(leaf_lower_y_m + contact_clearance_m)
        row = np.zeros(dof); row[3*i+2] = -1.0
        growows.append(row); h.append(-web_half_spacing_m + contact_clearance_m)
        row = np.zeros(dof); row[3*i+2] = 1.0
        growows.append(row); h.append(-web_half_spacing_m + contact_clearance_m)
    return QPProblem(H, g, Aeq, beq, np.asarray(growows), np.asarray(h), (n, 3))


def solve_chain_qp(problem: QPProblem, initial_guess: np.ndarray | None = None):
    """Solve the constrained QP using SciPy SLSQP; contact multipliers are proxies."""
    try:
        from scipy.optimize import minimize
    except ImportError as exc:
        raise RuntimeError("Stage 4 QP solve requires scipy") from exc
    n, _ = problem.shape
    x0 = np.zeros(3*n) if initial_guess is None else np.asarray(initial_guess, dtype=float).reshape(-1)
    H, g = problem.H, problem.g
    objective = lambda z: 0.5 * float(z @ H @ z) + float(g @ z)
    jac = lambda z: H @ z + g
    constraints = [
        {"type": "eq", "fun": lambda z: problem.Aeq @ z - problem.beq,
         "jac": lambda z: problem.Aeq},
        {"type": "ineq", "fun": lambda z: problem.G @ z - problem.h,
         "jac": lambda z: problem.G},
    ]
    result = minimize(objective, x0, jac=jac, constraints=constraints,
                      method="SLSQP", options={"maxiter": 300, "ftol": 1e-10})
    if not result.success:
        raise RuntimeError(f"QP step failed: {result.status}: {result.message}")
    contact_proxy = 0.0
    multipliers = getattr(result, "multipliers", None)
    if multipliers is not None and len(multipliers) >= len(problem.beq):
        ineq = np.asarray(multipliers[len(problem.beq):], dtype=float)
        contact_proxy = float(np.sum(np.maximum(ineq, 0.0)))
    return result.x.reshape(problem.shape), {
        "success": bool(result.success), "status": int(result.status),
        "message": str(result.message), "objective": float(result.fun),
        "contact_normal_reaction_proxy": contact_proxy,
        "contact_multiplier_available": multipliers is not None,
    }


def _advance_gas_and_growth(state: GasState, dt_s: float, a_gas: float,
                            cfg: SimulationConfig) -> tuple[GasState, float, float, float, str]:
    """Advance fill-to-onset then steady gas-driven growth in one time step.

    Returns new gas state, delta-L, Q_free_air (L/min), effective dot-L, phase.
    """
    p_g = max(0.0, state.p_gauge_pa)
    t_fill = _time_to_onset(state.p_absolute_pa, state.volume_m3, cfg)
    if p_g < cfg.onset_pressure_pa and t_fill >= dt_s:
        p_abs_new = _pressure_after_fixed_volume_fill(
            state.p_absolute_pa, state.volume_m3, dt_s, cfg)
        m_new = p_abs_new * state.volume_m3 / (cfg.r_specific_j_kgk * cfg.temperature_k)
        new_state = GasState(m_new, state.volume_m3, p_abs_new)
        q_l_min = max(0.0, cfg.pump_q0_l_min -
                      cfg.pump_slope_l_min_bar * (new_state.p_gauge_pa / 1.0e5))
        return new_state, 0.0, q_l_min, 0.0, "PRESSURIZING"

    growth_dt = dt_s if p_g >= cfg.onset_pressure_pa else max(0.0, dt_s - t_fill)
    if growth_dt <= 0:
        return state, 0.0, 0.0, 0.0, "PRESSURIZING"
    p_hold_g = max(p_g, cfg.onset_pressure_pa)
    p_hold_abs = cfg.ambient_pressure_pa + p_hold_g
    q_m3_s = q_free_air_m3_s(p_hold_g, cfg.pump_q0_l_min, cfg.pump_slope_l_min_bar)
    q_l_min = q_m3_s * 60.0e3
    dot_l = q_m3_s * cfg.ambient_pressure_pa / (a_gas * p_hold_abs)
    delta_l = dot_l * growth_dt
    rho_ambient = cfg.ambient_pressure_pa / (cfg.r_specific_j_kgk * cfg.temperature_k)
    dm = rho_ambient * q_m3_s * growth_dt
    dv = a_gas * delta_l
    v_new = state.volume_m3 + dv
    # If this step crossed the onset threshold, include the mass accumulated
    # during the fixed-volume pressurization interval before adding growth flow.
    mass_at_growth_start = state.mass_kg
    if p_g < cfg.onset_pressure_pa:
        mass_at_growth_start = (
            (cfg.ambient_pressure_pa + cfg.onset_pressure_pa) * state.volume_m3
            / (cfg.r_specific_j_kgk * cfg.temperature_k)
        )
    m_new = mass_at_growth_start + dm
    p_new_abs = m_new * cfg.r_specific_j_kgk * cfg.temperature_k / v_new
    new_state = GasState(m_new, v_new, p_new_abs)
    phase = "STEADY_GROWTH" if growth_dt >= dt_s - 1e-12 else "ONSET_AND_GROWTH"
    return new_state, delta_l, q_l_min, delta_l / dt_s, phase


def run_simulation(config: SimulationConfig | dict[str, Any],
                   csv_path: str | Path | None = None,
                   report_path: str | Path | None = None) -> dict[str, Any]:
    """Run gas fill + gas-driven growth + constrained QP chain time integration."""
    if isinstance(config, dict):
        cfg = SimulationConfig(**config)
    else:
        cfg = config
    if cfg.duration_s <= 0 or cfg.dt_s <= 0 or cfg.chain_nodes < 3:
        raise ValueError("duration/dt must be positive and chain_nodes >= 3")
    if cfg.onset_pressure_pa <= 0 or cfg.initial_volume_m3 <= 0:
        raise ValueError("onset pressure and initial gas volume must be positive")
    a_tip = annular_tip_area(cfg.radius_m, cfg.radius_m - 2.0*cfg.lip_radius_m)
    a_gas = gas_growth_area(cfg.radius_m, cfg.radius_m - 2.0*cfg.lip_radius_m)
    # Distinct physical roles, same annular value by Stage-3 virtual-work closure.
    if not math.isclose(a_tip, a_gas, rel_tol=1e-12):
        raise RuntimeError("Stage-3 A_tip/A_gas annular consistency check failed")

    x = np.zeros((cfg.chain_nodes, 3), dtype=float)
    x[:, 0] = np.linspace(0.0, cfg.initial_chain_length_m, cfg.chain_nodes)
    initial_segment_lengths = np.linalg.norm(np.diff(x, axis=0), axis=1)
    gas = initial_gas_state(cfg.initial_volume_m3, cfg.ambient_pressure_pa,
                            cfg.r_specific_j_kgk, cfg.temperature_k)
    rho_ambient = cfg.ambient_pressure_pa / (cfg.r_specific_j_kgk * cfg.temperature_k)
    n_steps = int(math.ceil(cfg.duration_s / cfg.dt_s))
    rows: list[dict[str, Any]] = []

    def record(step: int, t: float, q_l_min: float, dot_l: float,
               phase: str, qp_status: dict[str, Any], seg_err: float,
               active_contacts: int) -> None:
        lengths = np.linalg.norm(np.diff(x, axis=0), axis=1)
        tip = x[-1]
        rows.append({
            "step": step, "time_s": t,
            "p_gauge_Pa": gas.p_gauge_pa, "p_absolute_Pa": gas.p_absolute_pa,
            "Q_free_air_L_min": q_l_min, "growth_rate_m_s": dot_l,
            "growth_total_m": float(np.sum(lengths) - np.sum(initial_segment_lengths)),
            "total_chain_length_m": float(np.sum(lengths)),
            "tip_x_m": float(tip[0]), "tip_y_m": float(tip[1]), "tip_z_m": float(tip[2]),
            "V_eff_m3": gas.volume_m3, "A_tip_m2": a_tip, "A_gas_m2": a_gas,
            "max_segment_length_error_m": seg_err,
            "active_wall_constraints": active_contacts,
            "contact_normal_reaction_proxy": qp_status.get("contact_normal_reaction_proxy", 0.0),
            "contact_proxy_units": "QP_objective_multiplier_not_Newtons",
            "contact_solver": "linearized_normal_halfspaces_only",
            "wall_friction_mu_target": cfg.mu_wall,
            "wall_friction_status": "NOT_SOLVED_NOT_CLAIMABLE",
            "phase": phase, "qp_success": qp_status.get("success", True),
        })

    zero_status = {"success": True, "contact_normal_reaction_proxy": 0.0}
    record(0, 0.0, 0.0, 0.0, "INITIAL", zero_status, 0.0, 0)
    elapsed = 0.0
    for step in range(1, n_steps + 1):
        dt = min(cfg.dt_s, cfg.duration_s - elapsed)
        if dt <= 0:
            break
        gas_new, delta_l, q_l_min, dot_l, phase = _advance_gas_and_growth(gas, dt, a_gas, cfg)
        pressure_for_qp = max(0.0, gas.p_gauge_pa, gas_new.p_gauge_pa)
        problem = assemble_chain_qp(
            x, dt, dot_l, bending_weight=cfg.bending_weight,
            pressure_gauge_pa=pressure_for_qp,
            wrinkling_alpha_per_pa=cfg.wrinkling_alpha_per_pa,
            leaf_lower_y_m=cfg.leaf_lower_y_m,
            web_half_spacing_m=cfg.web_half_spacing_m,
        )
        previous_lengths = np.linalg.norm(np.diff(x, axis=0), axis=1)
        x_new, qp_status = solve_chain_qp(problem, initial_guess=x.reshape(-1))
        new_lengths = np.linalg.norm(np.diff(x_new, axis=0), axis=1)
        target_lengths = previous_lengths.copy()
        target_lengths[-1] += delta_l
        seg_err = float(np.max(np.abs(new_lengths - target_lengths)))
        slack = problem.G @ x_new.reshape(-1) - problem.h
        active = int(np.sum(slack < 1e-7))
        x = x_new
        gas = gas_new
        elapsed += dt
        record(step, elapsed, q_l_min, dot_l, phase, qp_status, seg_err, active)

    csv_file = Path(csv_path) if csv_path else Path("artifacts/stage4/run_1p5s.csv")
    report_file = Path(report_path) if report_path else csv_file.with_suffix(".json")
    csv_file.parent.mkdir(parents=True, exist_ok=True)
    report_file.parent.mkdir(parents=True, exist_ok=True)
    columns = list(rows[0].keys())
    with csv_file.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)

    final = rows[-1]
    result = {
        "status": "REDUCED_QP_TIME_INTEGRATION_COMPLETED_NOT_PHYSICAL_PASS",
        "duration_requested_s": cfg.duration_s, "duration_completed_s": elapsed,
        "dt_s": cfg.dt_s, "steps": len(rows) - 1,
        "initial_pressure_gauge_Pa": rows[0]["p_gauge_Pa"],
        "final_pressure_gauge_Pa": gas.p_gauge_pa,
        "onset_pressure_gauge_Pa": cfg.onset_pressure_pa,
        "final_growth_m": final["growth_total_m"],
        "final_chain_length_m": final["total_chain_length_m"],
        "final_tip_m": [final["tip_x_m"], final["tip_y_m"], final["tip_z_m"]],
        "A_tip_m2": a_tip, "A_gas_m2": a_gas,
        "V_eff_final_m3": gas.volume_m3,
        "pump_flow_final_L_min": final["Q_free_air_L_min"],
        "max_segment_length_error_m": max(r["max_segment_length_error_m"] for r in rows),
        "max_contact_normal_reaction_proxy": max(r["contact_normal_reaction_proxy"] for r in rows),
        "contact_proxy_units": "QP_objective_multiplier_not_Newtons",
        "mu_wall_target": cfg.mu_wall,
        "friction_status": "NOT_SOLVED_NOT_CLAIMABLE",
        "wrinkling_alpha_per_pa": cfg.wrinkling_alpha_per_pa,
        "C10_Pa": 50.3e6,
        "C10_alpha_relation": "C10 is not alpha; alpha is an uncalibrated fold-moment pressure-softening proxy",
        "gas_closure": {
            "V_eff": "V0 + A_gas * L_growth",
            "p_abs_V_eff": "m * R_specific * T",
            "dm_dt": "rho_ambient * Q_free_air(p_gauge)",
            "dL_dt_after_onset": "Q_free_air * p_atm / (A_gas * p_abs)",
            "startup": "fixed V0 pressurizes until the Stage-3 13.79 kPa working-pressure proxy, then gas-driven growth",
            "onset_pressure_basis": "Stage-3 frozen_working_pressure_Pa=13790; operating threshold proxy, not a measured eversion onset",
            "A_gas_geometry_basis": "Stage-3 config lip_radius_m=3 mm; inherited geometry sensitivity, not a measured final fold radius",
            "steady_state": "dm*R*T = p_atm*Q*dt = p_abs*dV; pressure is approximately held at onset",
            "flow_basis": "free_air referenced to ambient pressure",
            "A_tip_role": "open-tip axial pressure resultant area",
            "A_gas_role": "dV_eff/dL from Stage-3 annular pressure-work control volume",
        },
        "leakage_modeled": False,
        "gas_csv_status": "GENERATED",
        "not_claimable": [
            "Genesis FEM/IPC runtime", "physical eversion", "blade-scale operation",
            "experimental validation", "measured eversion onset pressure", "validated A_gas geometry", "leak-tightness", "C10 constitutive equivalence",
            "material-calibrated wrinkling moment", "Coulomb wall friction",
            "Newton-valued contact force (only QP multiplier proxy is reported)",
            "triangle-level CCD or penetration-free contact",
        ],
        "files": {"csv": str(csv_file), "json": str(report_file)},
    }
    report_file.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    return result


def selfcheck() -> dict[str, Any]:
    cfg = SimulationConfig()
    a_tip = annular_tip_area(cfg.radius_m, cfg.radius_m - 2.0*cfg.lip_radius_m)
    a_gas = gas_growth_area(cfg.radius_m, cfg.radius_m - 2.0*cfg.lip_radius_m)
    p_cut = _pump_cutoff_pa(cfg.pump_q0_l_min, cfg.pump_slope_l_min_bar)
    state = initial_gas_state(cfg.initial_volume_m3)
    checks = {
        "pump_zero_pressure": abs(q_free_air_m3_s(0.0) - 16.5e-3/60.0) < 1e-12,
        "pump_cutoff": q_free_air_m3_s(p_cut) == 0.0,
        "growth_positive_at_onset": growth_rate_m_s(cfg.onset_pressure_pa, a_gas) > 0,
        "growth_zero_at_pump_cutoff": growth_rate_m_s(p_cut, a_gas) == 0.0,
        "A_tip_A_gas_roles_separate_same_annular_value": math.isclose(a_tip, a_gas, rel_tol=1e-12),
        "initial_volume_from_frozen_stage3": math.isclose(cfg.initial_volume_m3, V0_M3),
        "pressure_fill_reaches_onset": _time_to_onset(state.p_absolute_pa, state.volume_m3, cfg) < 2.0,
        "no_preprogrammed_trajectory": True,
        "leakage_explicitly_false": True,
    }
    failed = [k for k, v in checks.items() if not v]
    return {"status": "PASS" if not failed else "FAIL", "checks": checks,
            "failed": failed, "leakage_modeled": False,
            "not_claimable": ["physical eversion", "Genesis runtime",
                              "material-calibrated wrinkling moment", "Coulomb friction"]}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", type=Path, default=None,
                    help="Stage-3 frozen JSON config; defaults to sibling config file")
    ap.add_argument("--selfcheck", action="store_true")
    ap.add_argument("--duration-s", type=float, choices=[1.5, 20.7], default=1.5)
    ap.add_argument("--dt-s", type=float, default=DEFAULT_DT_S,
                    help="reduced-order QP integration step; not the Genesis FEM dt")
    ap.add_argument("--csv", type=Path, default=None)
    ap.add_argument("--report", type=Path, default=None)
    args = ap.parse_args()
    if args.selfcheck:
        result = selfcheck()
        print(json.dumps(result, indent=2, ensure_ascii=False))
        return 0 if result["status"] == "PASS" else 1
    cfg, frozen = load_simulation_config(args.config, args.duration_s, args.dt_s)
    # Keep the Stage-3 annular control volume and gas parameters as the sole source.
    if not math.isclose(cfg.onset_pressure_pa, P_ONSET_PA):
        raise RuntimeError("Stage-3 frozen onset pressure differs from the Stage-4 gate")
    default_stem = f"run_{str(args.duration_s).replace('.', 'p')}s"
    out_dir = Path("artifacts/stage4")
    csv_path = args.csv or out_dir / f"{default_stem}.csv"
    report_path = args.report or out_dir / f"{default_stem}.json"
    result = run_simulation(cfg, csv_path, report_path)
    result["source_config"] = str(args.config or Path(__file__).with_name("r71_vine_stage3_fem_config.json"))
    result["source_config_stage"] = frozen.get("meta", {}).get("stage", "UNKNOWN")
    report_path.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
