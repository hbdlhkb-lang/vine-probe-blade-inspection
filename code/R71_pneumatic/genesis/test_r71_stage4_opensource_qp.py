import math
import unittest
import numpy as np

from r71_stage4_opensource_qp import (
    P_ATM, annular_tip_area, assemble_chain_qp, gas_mass_update,
    growth_rate_m_s, initial_gas_state, q_free_air_m3_s, selfcheck,
)


class Stage4GasAndQPTests(unittest.TestCase):
    def test_free_air_pump_curve_and_cutoff(self):
        self.assertAlmostEqual(q_free_air_m3_s(0.0), 16.5e-3 / 60.0)
        p_cut = (16.5 / 11.25) * 1e5
        self.assertEqual(q_free_air_m3_s(p_cut), 0.0)

    def test_growth_rate_uses_absolute_pressure(self):
        area = math.pi * 0.02425**2
        self.assertGreater(growth_rate_m_s(0.0, area), 0.0)
        self.assertEqual(growth_rate_m_s((16.5 / 11.25) * 1e5, area), 0.0)

    def test_open_tip_area_is_not_gas_area(self):
        a_tip = annular_tip_area(0.02425, 0.01825)
        a_gas = math.pi * 0.02425**2
        self.assertNotAlmostEqual(a_tip, a_gas)

    def test_mass_balance(self):
        state = initial_gas_state(1.5e-3, P_ATM)
        nxt = gas_mass_update(state, 0.01, math.pi * 0.02425**2, 0.0)
        self.assertGreaterEqual(nxt.mass_kg, state.mass_kg)
        self.assertGreater(nxt.volume_m3, state.volume_m3)

    def test_qp_chain_has_no_scripted_path(self):
        x = np.array([[0., 0., 0.], [0.1, 0., 0.], [0.2, 0., 0.]])
        qp = assemble_chain_qp(x, 0.01, 0.001)
        self.assertEqual(qp.Aeq.shape, (5, 9))
        self.assertEqual(qp.G.shape, (6, 9))
        self.assertTrue(np.all(np.isfinite(qp.H)))

    def test_pressure_softens_wrinkling_moment(self):
        m0 = pressure_dependent_wrinkling_moment(0.2, 0.0, 1.0, 1e-5)
        m1 = pressure_dependent_wrinkling_moment(0.2, 1e5, 1.0, 1e-5)
        self.assertLess(m1, m0)

    def test_selfcheck(self):
        self.assertEqual(selfcheck()["status"], "PASS")


if __name__ == "__main__":
    unittest.main()
