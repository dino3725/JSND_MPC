"""Checks for the standalone simulator; no ROS or vehicle required."""
import os
from pathlib import Path
import unittest

from run_c2fix_test0_baseline import run


class TestTest0Experiment(unittest.TestCase):
    def test_invalid_parameters(self):
        for options in ({"rate": 30}, {"horizon": 1}, {"prediction_s": 0.02},
                        {"grid_power": 4}, {"measured_laps": 0}, {"seed": -1},
                        {"max_time_s": float("nan")}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                run(**options)

    def test_custom_grid_and_timeout_are_reported_without_config_changes(self):
        config = Path(__file__).resolve().parents[2] / "stack_master/config/mpc.yaml"
        before = config.read_bytes()
        home = os.environ.get("HOME")
        report = run(rate=75, horizon=20, prediction_s=1.2, measured_laps=1,
                     max_time_s=0.03)
        self.assertFalse(report["completed"])
        self.assertEqual(report["laps_done_including_warmup"], 0)
        c = report["conditions"]
        self.assertEqual(c["control_hz"], 75)
        self.assertEqual(c["horizon"], 20)
        self.assertAlmostEqual(1/75 + 19*c["preview_dt_s"], 1.2)
        self.assertAlmostEqual(c["mpc_deadline_ms"], 1000/75)
        self.assertAlmostEqual(c["osqp_limit_ms"], 10)
        self.assertEqual(config.read_bytes(), before)
        self.assertEqual(os.environ.get("HOME"), home)

    def test_no_pp_report(self):
        report = run(no_pp=True, max_time_s=.04)
        self.assertFalse(report['conditions']['pp_recovery_enabled'])
        self.assertEqual(report['pp_recovery_calls_including_warmup'], 0)

    def test_pp_opt_out_stops_instead_of_creeping_and_holds_during_braking(self):
        from unittest.mock import patch
        import numpy as np
        # Initialize the same import paths and offline message stubs as the CLI.
        run(max_time_s=.02)
        import lap_sim_c2fix as lap
        pose = np.array([[0., .1, 0.]])
        path = np.column_stack([np.linspace(0., 3., 31), np.zeros(31)])
        for enabled in (False, True):
            ctrl, _ = lap.build('mpc', '7p0', {'sim_pp_recovery': enabled}, 50)
            failure = ctrl.lateral_mpc.reject('nonlinear_prediction_outside_envelope')
            with patch.object(ctrl.lateral_mpc, 'solve', return_value=failure):
                speed, *_ = ctrl.integrated_loop('GB_TRACK', pose, path, .0)
                self.assertEqual(speed, .5 if enabled else 0.)
                self.assertEqual(ctrl.pp_recovery_calls, int(enabled))
                ctrl.mpc_speed_cmd = 2.
                out = ctrl.integrated_loop('GB_TRACK', pose, path, 2.)
                self.assertLess(out[0], 2.)
                self.assertEqual(ctrl.pp_recovery_calls, 2 * int(enabled))
                if not enabled:
                    self.assertEqual(out[3], 0.)


if __name__ == "__main__":
    unittest.main()
