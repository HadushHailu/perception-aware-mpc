"""Regression from real rejected plans; no optimization or plant stepping."""
import itertools
import json
import unittest

import mujoco
import numpy as np

from perception_mpc.analysis.whole_arm_clearance import ClearanceEvaluator
from perception_mpc.controllers.consistent_envelope_mpc import ConsistentEnvelopeNMPC
from perception_mpc.controllers.joint_directional_mpc import JointDirectionalNMPC
from perception_mpc.paths import ROOT
from perception_mpc.simulation.experiment import create_episode


class ConsistentEnvelopeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fixture = json.loads((ROOT / 'tests/fixtures/covariance_gripper_acceptance_v1.json').read_text())
        e = cls.fixture['effective']
        cls.model, cls.data, scene, reference, _ = create_episode(e['task'], scene_config=e['scene'])
        cls.policy = ConsistentEnvelopeNMPC(cls.model, scene, reference, e['task']['control_period'], e['control'],
            e['public_sensor_settings'], e['risk'], e['pipelines']['G-F']['predictor'], 'calibrated', cls.fixture['motion_model'],
            constraint_mode='directional', joint_settings={**e['joint'], 'comparison_mode': 'frozen_gaussian'})
        cls.evaluator = ClearanceEvaluator(cls.model, [o['name'] for o in scene['obstacles']])

    def test_saved_certificates_pass_and_native_mesh_clearance_is_retained(self):
        for row in self.fixture['candidates']:
            self.policy.selected_planes = np.array(row['separating_planes'])
            qs = np.array(row['joint_position']) + self.policy.dt * np.cumsum(row['candidate_controls'], axis=0)
            old_minimum = float('inf')
            for stage, q in enumerate(qs):
                mapping = np.zeros((7, self.policy.n * 7))
                for k in range(stage + 1):
                    mapping[:, 7 * k:7 * (k + 1)] = self.policy.dt * np.eye(7)
                old_minimum = min(old_minimum, min(JointDirectionalNMPC.gripper_constraints(self.policy, q, mapping)[0]))
                values, _ = self.policy.gripper_constraints(q, mapping)
                self.assertGreaterEqual(min(values), -1e-10)
                self.data.qpos[:7] = q
                for fingers in itertools.product([0., .04], repeat=2):
                    self.data.qpos[7:9] = fingers
                    mujoco.mj_forward(self.model, self.data)
                    actual = [r['distance_m'] for r in self.evaluator.measure(self.data)
                              if r['group'] == 'gripper' and r['environment'] == 'obstacle']
                    self.assertGreaterEqual(min(actual), .01 - 1e-8)
            self.assertLess(old_minimum, -1e-5)

    def test_fixed_plane_derivatives_match_finite_differences(self):
        row = self.fixture['candidates'][0]
        self.policy.selected_planes = np.array(row['separating_planes'])
        q = np.array(row['joint_position']) + self.policy.dt * np.sum(row['candidate_controls'], axis=0)
        mapping = np.tile(self.policy.dt * np.eye(7), (1, self.policy.n))
        values, jacobian = self.policy.gripper_constraints(q, mapping)
        numerical = np.zeros_like(jacobian)
        step = 1e-6
        for column in range(mapping.shape[1]):
            plus = np.array(self.policy.gripper_constraints(q + step * mapping[:, column], mapping)[0])
            minus = np.array(self.policy.gripper_constraints(q - step * mapping[:, column], mapping)[0])
            numerical[:, column] = (plus - minus) / (2 * step)
        np.testing.assert_allclose(jacobian, numerical, atol=1e-8, rtol=1e-6)

    def test_invalid_plane_certificate_is_rejected(self):
        self.policy.selected_planes = np.array(self.fixture['candidates'][0]['separating_planes'])
        self.policy.selected_planes[4:7, 0] *= 2
        with self.assertRaises(ValueError):
            self.policy.gripper_constraints(np.array(self.fixture['candidates'][0]['joint_position']),
                np.hstack([self.policy.dt * np.eye(7), np.zeros((7, 14))]))


if __name__ == '__main__':
    unittest.main()
