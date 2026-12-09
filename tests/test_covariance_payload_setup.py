import copy
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from perception_mpc.experiments import run_covariance_payload_setup as setup
from perception_mpc.paths import ROOT


class PayloadSetupGuards(unittest.TestCase):
    def setUp(self):
        self.config = setup.first.read(ROOT / 'configs/covariance_payload_setup_v3.json')

    def test_nominal_gate_requires_payload_activity_and_inactive_gripper(self):
        row = dict(strict_physical_success=True, optimizer_rejections=0, minimum_forbidden_clearance_mm=4.,
            setup_diagnostics=dict(active_obstacle_planning_updates=3),
            constraint_activity=dict(hand_obstacle=dict(minimum_m=.002)))
        self.assertTrue(setup.nominal_passes(row, self.config))
        row['constraint_activity']['hand_obstacle']['minimum_m'] = .0001
        self.assertFalse(setup.nominal_passes(row, self.config))
        row['constraint_activity']['hand_obstacle']['minimum_m'] = .002
        row['setup_diagnostics']['active_obstacle_planning_updates'] = 0
        self.assertFalse(setup.nominal_passes(row, self.config))

    def test_second_execution_cannot_start_plant(self):
        with tempfile.TemporaryDirectory() as name:
            output = Path(name)
            (output / 'execution_started.json').write_text('{}')
            with patch.object(setup, 'verify', return_value=dict(config=self.config, effective={}, kinematic_preflight=dict(passed=True))):
                with patch.dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'):
                    with patch.object(setup.first, 'run') as plant:
                        with self.assertRaises(FileExistsError):
                            setup.execute(output)
                        plant.assert_not_called()

    def test_failed_nominal_cannot_run_probes_or_fault_cases(self):
        config = copy.deepcopy(self.config)
        effective = dict(task={}, control={}, evaluator_sensor_settings=dict(S0={}), risk={}, pause={}, joint={}, scene={},
            pipelines={'G-F': dict(predictor=dict(grasp_prior_std_m=[.012, .012, .003]))})
        row = dict(strict_physical_success=False, optimizer_rejections=1, minimum_forbidden_clearance_mm=4.)
        with tempfile.TemporaryDirectory() as name:
            output = Path(name)
            frozen = dict(config=config, effective=effective, kinematic_preflight=dict(passed=True), motion_model={})
            with patch.object(setup, 'verify', return_value=frozen), patch.object(setup, 'sha256', return_value='test'), \
                 patch.object(setup, 'verify_archive', return_value={}), patch.dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'), \
                 patch.object(setup.first, 'run') as plant, patch.object(setup.first, 'margin_only_replay') as probes, \
                 patch.object(setup.first, 'analyze_episode', return_value=row), \
                 patch.object(setup.first, 'episode_diagnostics', return_value={}), patch.object(setup, 'nominal_passes', return_value=False):
                result = setup.execute(output)
                self.assertEqual(result['robot_episodes_started'], 1)
                self.assertEqual(result['status'], 'numerical_or_nominal_gate_failed')
                self.assertEqual(plant.call_count, 1)
                probes.assert_not_called()


if __name__ == '__main__':
    unittest.main()
