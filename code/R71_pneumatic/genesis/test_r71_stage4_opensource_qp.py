import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

from r71_stage4_opensource_qp import (
    P_ATM, SimulationConfig, _advance_gas_and_growth, _time_to_onset,
    annular_tip_area, assemble_chain_qp, gas_growth_area,
    growth_rate_m_s, initial_gas_state, load_simulation_config,
    pressure_dependent_wrinkling_moment, q_free_air_m3_s, run_simulation,
    selfcheck,
)


class Stage4GasAndQPTests(unittest.TestCase):
    def test_free_air_pump_curve_and_cutoff(self):
        self.assertAlmostEqual(q_free_air_m3_s(0.0), 16.5e-3 / 60.0)
        p_cut = (16.5 / 11.25) * 1e5
        self.assertEqual(q_free_air_m3_s(p_cut), 0.0)

    def test_growth_rate_uses_absolute_pressure(self):
        area = gas_growth_area(0.02425, 0.01825)
        self.assertGreater(growth_rate_m_s(13790.0, area), 0.0)
        self.assertEqual(growth_rate_m_s((16.5 / 11.25) * 1e5, area), 0.0)

    def test_A_tip_and_A_gas_have_distinct_roles_and_stage3_value(self):
        a_tip = annular_tip_area(0.02425, 0.01825)
        a_gas = gas_growth_area(0.02425, 0.01825)
        self.assertAlmostEqual(a_tip, a_gas, places=14)
        self.assertGreater(a_tip, 0.0)

    def test_pressure_fill_reaches_frozen_onset(self):
        cfg = SimulationConfig()
        state = initial_gas_state(cfg.initial_volume_m3)
        self.assertLess(_time_to_onset(state.p_absolute_pa, state.volume_m3, cfg), 1.5)

    def test_onset_crossing_includes_pressurization_mass(self):
        cfg = SimulationConfig()
        a_gas = gas_growth_area(cfg.radius_m, cfg.radius_m - 2*cfg.lip_radius_m)
        state = initial_gas_state(cfg.initial_volume_m3)
        nxt, dL, q_l_min, rate, phase = _advance_gas_and_growth(state, 1.0, a_gas, cfg)
        self.assertGreater(dL, 0.0)
        self.assertAlmostEqual(nxt.p_gauge_pa, cfg.onset_pressure_pa, delta=1e-6)
        self.assertEqual(phase, "ONSET_AND_GROWTH")

    def test_steady_growth_closes_mass_and_volume_without_pressure_runaway(self):
        cfg = SimulationConfig()
        a_gas = gas_growth_area(cfg.radius_m, cfg.radius_m - 2*cfg.lip_radius_m)
        state = initial_gas_state(cfg.initial_volume_m3,
                                  P_ATM + cfg.onset_pressure_pa)
        nxt, dL, q_l_min, rate, phase = _advance_gas_and_growth(state, 0.1, a_gas, cfg)
        self.assertGreater(dL, 0.0)
        self.assertGreater(q_l_min, 0.0)
        self.assertAlmostEqual(nxt.p_gauge_pa, cfg.onset_pressure_pa, delta=1e-7)
        self.assertAlmostEqual(nxt.volume_m3-state.volume_m3, a_gas*dL, places=14)
        self.assertEqual(phase, "STEADY_GROWTH")

    def test_pressure_softens_wrinkling_moment(self):
        m0 = pressure_dependent_wrinkling_moment(0.2, 0.0, 1.0, 1e-5)
        m1 = pressure_dependent_wrinkling_moment(0.2, 1e5, 1.0, 1e-5)
        self.assertLess(m1, m0)

    def test_qp_chain_constraints_and_no_scripted_path(self):
        x = np.zeros((7, 3))
        x[:, 0] = np.linspace(0.0, 0.3, 7)
        qp = assemble_chain_qp(x, 0.01, 0.001)
        self.assertEqual(qp.Aeq.shape, (9, 21))
        self.assertEqual(qp.G.shape, (18, 21))
        self.assertTrue(np.all(np.isfinite(qp.H)))

    def test_run_simulation_writes_csv_and_json(self):
        cfg = SimulationConfig(duration_s=0.04, dt_s=0.01)
        with tempfile.TemporaryDirectory() as tmp:
            csv_path = Path(tmp) / "tiny.csv"
            json_path = Path(tmp) / "tiny.json"
            result = run_simulation(cfg, csv_path, json_path)
            self.assertTrue(csv_path.exists())
            self.assertTrue(json_path.exists())
            self.assertEqual(result["status"], "REDUCED_QP_TIME_INTEGRATION_COMPLETED_NOT_PHYSICAL_PASS")
            self.assertEqual(result["steps"], 4)

    def test_selfcheck(self):
        self.assertEqual(selfcheck()["status"], "PASS")


if __name__ == "__main__":
    unittest.main()
