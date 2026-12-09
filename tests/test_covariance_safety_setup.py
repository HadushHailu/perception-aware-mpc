"""Setup execution guards; no optimizer calls or robot episodes."""
import copy
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from perception_mpc.experiments import run_covariance_safety_setup as setup
from perception_mpc.paths import ROOT


class SafetySetupTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((ROOT / 'configs/covariance_safety_setup_v1.json').read_text())

    def test_refuses_expanded_budget_duplicate_case_or_evaluation_permission(self):
        for key, value in [('maximum_robot_episodes', 240), ('fresh_evaluation_allowed', True),
                           ('case_order', [['S0', 'G-F']] * 6), ('retry_failed_cases', True)]:
            changed = copy.deepcopy(self.config)
            changed[key] = value
            with self.assertRaises(ValueError):
                setup.validate(changed)

    def test_existing_execution_marker_prevents_any_plant_call(self):
        with tempfile.TemporaryDirectory() as name:
            output = Path(name)
            (output / 'execution_started.json').write_text('{}')
            frozen = dict(config=self.config, effective={}, kinematic_preflight=dict(passed=True))
            with patch.object(setup, 'verify', return_value=frozen), patch.object(setup, 'run') as plant:
                with patch.dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'):
                    with self.assertRaises(FileExistsError):
                        setup.execute(output)
                plant.assert_not_called()

    def test_geometry_changes_preserve_solver_and_keep_object_below_wall_top(self):
        base = json.loads((ROOT / self.config['base_frozen_directory'] / 'frozen.json').read_text())
        original = copy.deepcopy(base)
        effective = setup.effective_settings(self.config, base)
        self.assertEqual(original, base)
        self.assertEqual(effective['control'], base['effective']['control'])
        self.assertEqual(effective['risk'], base['effective']['risk'])
        for key, value in base['effective']['joint'].items():
            self.assertEqual(effective['joint'][key], value)
        scene = effective['scene']
        self.assertLessEqual(scene['workspace']['object_center_max_z_m'] + scene['object']['size'][2] / 2,
                             scene['passage']['wall_top_z_m'])
        for condition, settings in effective['evaluator_sensor_settings'].items():
            self.assertEqual(settings['camera_delay_s'], 0)
            self.assertEqual(settings['process_force_std_n'], 0)


if __name__ == '__main__':
    unittest.main()
