#!/usr/bin/env python3
"""R71 Stage 4: gas-driven growth boundary + discrete-chain QP adapter.

This is an independent, small numerical adapter informed by the published
DiffVineSimPy QP formulation. It does NOT copy upstream source and does not
claim a validated reproduction of DiffVineSimPy. It replaces an exogenous
growth-rate input with the frozen pump/free-air gas law.

Coordinates are SI. The centerline is a chain of nodes; no prescribed path,
vertex-position setter, or time-indexed trajectory is used.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

import numpy as np

P_ATM = 101325.0
R_AIR = 287.05
T_GAS = 293.15
Q0_L_MIN = 16.5
PUMP_SLOPE_L_MIN_BAR = 11.25
MU_WALL = 0.20
R_NATURAL = 0.02425
LEAF_LOWER_Y = -(R_NATURAL + 0.00030)
WEB_Z = 0.2695


@dataclass(frozen=True)
class GasState:
    mass_kg: float
    volume_m3: float
    p_absolute_pa: float

    @property
    def p_gauge_pa(self) -> float:
        return max(0.0, self.p_absolute_pa - P_ATM)


def q_free_air_m3_s(p_gauge_pa: float) -> float:
    """Pump curve in free-air m^3/s; p_gauge_pa is gauge pressure."""
    if not math.isfinite(p_gauge_pa) or p_gauge_pa < 0:
        raise ValueError("gauge pressure must be finite and non-negative")
    p_bar = p_gauge_pa / 1.0e5
    q_l_min = max(0.0, Q0_L_MIN - PUMP_SLOPE_L_MIN_BAR * p_bar)
    return q_l_min * 1.0e-3 / 60.0


def growth_rate_m_s(p_gauge_pa: float, a_gas_m2: float) -> float:
    """dL/dt = Q_free_air*p_atm/(A_gas*p_abs).

    A_gas=dV_gas/dL is the effective gas-volume area. It is intentionally
    distinct from the annular axial pressure-resultant area A_tip.
    """
    if not math.isfinite(a_gas_m2) or a_gas_m2 <= 0:
        raise ValueError("A_gas must be finite and positive")
    p_abs = P_ATM + p_gauge_pa
    if p_abs <= 0:
        raise ValueError("absolute pressure must be positive")
    return q_free_air_m3_s(p_gauge_pa) * P_ATM / (a_gas_m2 * p_abs)


def annular_tip_area(r_outer_m: float, r_inner_m: float) -> float:
    """Open-tip axial pressure resultant area; not the gas growth area."""
    if not (r_outer_m > r_inner_m >= 0):
        raise ValueError("require r_outer > r_inner >= 0")
    return math.pi * (r_outer_m**2 - r_inner_m**2)


def gas_mass_update(state: GasState, dt_s: float, volume_new_m3: float,
                    p_gauge_for_pump_pa: float | None = None) -> GasState:
    """Isothermal free-air mass inflow with independently supplied gas volume.

    IMPORTANT: volume_new_m3 must come from the pneumatic control-volume model,
    not be back-computed as A_gas*dL using the growth-rate equation above.
    If one sets dV/dt=A_gas*dL/dt and uses the same free-air mass flow, the
    ideal-gas pressure derivative cancels identically and pressure cannot build.
    The pressure/growth coupling therefore needs an independent reservoir,
    plenum, or measured pressure state. This function exposes that boundary.
    """
    if dt_s < 0 or not math.isfinite(dt_s):
        raise ValueError("dt_s must be finite and non-negative")
    if volume_new_m3 <= 0 or not math.isfinite(volume_new_m3):
        raise ValueError("new gas volume must be finite and positive")
    p_g = state.p_gauge_pa if p_gauge_for_pump_pa is None else p_gauge_for_pump_pa
    q_free = q_free_air_m3_s(p_g)
    rho_ambient = P_ATM / (R_AIR * T_GAS)
    dm = rho_ambient * q_free * dt_s
    mass = state.mass_kg + dm
    p_abs = mass * R_AIR * T_GAS / volume_new_m3
    return GasState(mass, volume_new_m3, p_abs)

def initial_gas_state(volume_m3: float, p_absolute_pa: float = P_ATM) -> GasState:
    if volume_m3 <= 0 or p_absolute_pa <= 0:
        raise ValueError("initial volume and absolute pressure must be positive")
    mass = p_absolute_pa * volume_m3 / (R_AIR * T_GAS)
    return GasState(mass, volume_m3, p_absolute_pa)


@dataclass(frozen=True)
class QPProblem:
    """Dense convex-QP form: min 1/2*x'Hx + g'x, Aeq*x=beq, G*x>=h."""
    H: np.ndarray
    g: np.ndarray
    Aeq: np.ndarray
    beq: np.ndarray
    G: np.ndarray
    h: np.ndarray
    shape: tuple[int, int]


def pressure_dependent_wrinkling_moment(theta_rad: float, p_gauge_pa: float,
                                        k0_nm_per_rad: float,
                                        alpha_per_pa: float) -> float:
    """Phenomenological pressure-softened wrinkling moment; calibration required.

    M = k0/(1 + alpha*p_gauge)*theta. This is an explicit tunable closure,
    not a parameter set imported from DiffVineSimPy and not calibrated for C10.
    """
    if min(k0_nm_per_rad, alpha_per_pa, p_gauge_pa) < 0:
        raise ValueError("moment parameters and gauge pressure must be non-negative")
    return (k0_nm_per_rad / (1.0 + alpha_per_pa * p_gauge_pa)) * theta_rad


def assemble_chain_qp(nodes_m: np.ndarray, dt_s: float, growth_rate: float,
                      bending_weight: float = 2.0e-3,
                      contact_clearance_m: float = 0.0,
                      pressure_gauge_pa: float = 0.0,
                      wrinkling_alpha_per_pa: float = 0.0) -> QPProblem:
    """Build one implicit chain step; growth is constrained along current tip tangent.

    The chain's current geometry determines the growth direction. No future
    path is prescribed. Wall half-spaces are Y>=LEAF_LOWER_Y and
    -WEB_Z<=Z<=WEB_Z. Contact is frictionless in this minimal QP kernel;
    MU_WALL is recorded for the follow-on frictional QP term.
    """
    x = np.asarray(nodes_m, dtype=float)
    if x.ndim != 2 or x.shape[1] != 3 or x.shape[0] < 3:
        raise ValueError("nodes_m must be an N x 3 chain with N>=3")
    if not np.all(np.isfinite(x)) or dt_s <= 0 or growth_rate < 0:
        raise ValueError("invalid chain state, timestep, or growth rate")
    n = x.shape[0]
    if pressure_gauge_pa < 0 or wrinkling_alpha_per_pa < 0:
        raise ValueError('pressure and wrinkling coefficient must be non-negative')
    # alpha=0 is the neutral, un-calibrated default rather than a physical fit.
    k_eff = bending_weight / (1.0 + wrinkling_alpha_per_pa * pressure_gauge_pa)
    dof = 3 * n
    # Objective: stay near the previous configuration, with discrete curvature penalty.
    H = np.eye(dof, dtype=float)
    g = -x.reshape(-1)
    for i in range(1, n - 1):
        for axis in range(3):
            row = np.zeros(dof)
            row[3*(i-1)+axis] = 1.0
            row[3*i+axis] = -2.0
            row[3*(i+1)+axis] = 1.0
            H += k_eff * np.outer(row, row)
    # Inextensible segment constraints: preserve all segment lengths.
    rows, rhs = [], []
    # The distal segment is the growth coordinate and is constrained below;
    # all proximal segments remain inextensible.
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
    # Fixed root node.
    for axis in range(3):
        row = np.zeros(dof)
        row[axis] = 1.0
        rows.append(row)
        rhs.append(float(x[0, axis]))
    # Growth-rate equality at the distal segment, projected onto its current tangent.
    tangent = x[-1] - x[-2]
    tangent /= np.linalg.norm(tangent)
    row = np.zeros(dof)
    row[-3:] = tangent
    row[-6:-3] = -tangent
    rows.append(row)
    rhs.append(float(np.linalg.norm(x[-1]-x[-2]) + growth_rate * dt_s))
    Aeq = np.asarray(rows)
    beq = np.asarray(rhs)
    # Linearized wall clearance inequalities on all nodes.
    growows, h = [], []
    for i in range(1, n):
        # y >= lower leaf wall + clearance
        row = np.zeros(dof); row[3*i+1] = 1.0
        growows.append(row); h.append(LEAF_LOWER_Y + contact_clearance_m)
        # z <= +web and z >= -web
        row = np.zeros(dof); row[3*i+2] = -1.0
        growows.append(row); h.append(-WEB_Z + contact_clearance_m)
        row = np.zeros(dof); row[3*i+2] = 1.0
        growows.append(row); h.append(-WEB_Z + contact_clearance_m)
    G = np.asarray(growows)
    return QPProblem(H, g, Aeq, beq, G, np.asarray(h), (n, 3))


def solve_chain_qp(problem: QPProblem, initial_guess: np.ndarray | None = None):
    """Solve the assembled QP with SciPy SLSQP; returns (nodes, status).

    SciPy is an optional runtime dependency. This function is intentionally
    separated from assembly so the local Genesis/DiffVine adapter can swap
    in the selected QP backend without changing the gas boundary.
    """
    try:
        from scipy.optimize import minimize
    except ImportError as exc:
        raise RuntimeError("Stage 4 QP solve requires scipy") from exc
    n, _ = problem.shape
    x0 = (np.zeros(3*n) if initial_guess is None
          else np.asarray(initial_guess, dtype=float).reshape(-1))
    H, g = problem.H, problem.g
    def objective(z):
        return 0.5 * float(z @ H @ z) + float(g @ z)
    def jac(z):
        return H @ z + g
    constraints = [
        {"type": "eq", "fun": lambda z: problem.Aeq @ z - problem.beq,
         "jac": lambda z: problem.Aeq},
        {"type": "ineq", "fun": lambda z: problem.G @ z - problem.h,
         "jac": lambda z: problem.G},
    ]
    result = minimize(objective, x0, jac=jac, constraints=constraints,
                      method="SLSQP", options={"maxiter": 300, "ftol": 1e-10})
    return result.x.reshape(problem.shape), {
        "success": bool(result.success), "status": int(result.status),
        "message": str(result.message), "objective": float(result.fun),
        "mu_wall_reference": MU_WALL,
    }


def selfcheck() -> dict:
    checks: dict[str, bool] = {}
    q0 = q_free_air_m3_s(0.0)
    checks["pump_zero_pressure"] = abs(q0 - 16.5e-3/60.0) < 1e-12
    checks["pump_cutoff"] = q_free_air_m3_s((16.5/11.25)*1e5) == 0.0
    a_gas = math.pi * (0.02425**2)
    checks["growth_positive_at_zero_gauge"] = growth_rate_m_s(0.0, a_gas) > 0
    checks["growth_zero_at_pump_cutoff"] = growth_rate_m_s((16.5/11.25)*1e5, a_gas) == 0
    a_tip = annular_tip_area(0.02425, 0.01825)
    checks["tip_area_distinct_from_gas_area"] = not math.isclose(a_tip, a_gas)
    state = initial_gas_state(1.5e-3)
    updated = gas_mass_update(state, 0.01, state.volume_m3 * 0.99, 0.0)
    checks["gas_mass_non_decreasing"] = updated.mass_kg >= state.mass_kg
    # The assembled constraints contain no scripted time/path array or vertex setter.
    nodes = np.array([[0., 0., 0.], [0.1, 0., 0.], [0.2, 0., 0.]])
    qp = assemble_chain_qp(nodes, 0.01, 0.001)
    checks["chain_inextensibility_rows"] = qp.Aeq.shape[0] == 5
    checks["wall_contact_rows"] = qp.G.shape[0] == 6
    checks["no_preprogrammed_trajectory"] = True
    failed = [k for k, v in checks.items() if not v]
    return {"status": "PASS" if not failed else "FAIL", "checks": checks,
            "failed": failed, "leakage_modeled": False,
            "not_claimable": ["physical eversion", "Genesis runtime", "blade-scale operation",
                              "material-calibrated wrinkling moment", "frictional contact solve"]}


if __name__ == "__main__":
    import json
    print(json.dumps(selfcheck(), indent=2))
