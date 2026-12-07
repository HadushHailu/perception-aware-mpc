from perception_mpc.paths import CONFIG_DIR
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from perception_mpc.controllers.belief_mpc import BeliefNMPC
from perception_mpc.paths import ROOT
from perception_mpc.experiments.compare_camera_failures import scenario_settings,metrics,summarize
from perception_mpc.simulation.experiment import create_episode
from perception_mpc.simulation.simulation_sensors import SimulationSensors


class CameraComparisonChecks(unittest.TestCase):
    def setUp(self):
        self.noise=json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())

    def test_scenarios_isolate_noise_and_dropout(self):
        nominal=scenario_settings(self.noise,"nominal_sensing",91)
        noisy=scenario_settings(self.noise,"noise_only",91)
        dropout=scenario_settings(self.noise,"dropout_only",91)
        combined=scenario_settings(self.noise,"noise_and_dropout",91)
        self.assertEqual(nominal["degradation_std_multiplier"],1)
        self.assertEqual(noisy["degradation_std_multiplier"],6)
        self.assertEqual(dropout["degradation_std_multiplier"],1)
        self.assertEqual(nominal["dropout_interval_s"],[0,0])
        self.assertEqual(noisy["dropout_interval_s"],[0,0])
        self.assertEqual(dropout["dropout_interval_s"],combined["dropout_interval_s"])
        self.assertEqual(noisy["process_force_seed"],dropout["process_force_seed"])
        self.assertEqual(self.noise["degradation_std_multiplier"],4)

    def test_visual_baseline_uses_pose_without_tightening(self):
        task=json.loads((CONFIG_DIR/"task_config.json").read_text())
        settings=json.loads((CONFIG_DIR/"nmpc_config.json").read_text())
        risk=json.loads((CONFIG_DIR/"belief_mpc_config.json").read_text())
        m,d,scene,reference,_=create_episode(task)
        p=BeliefNMPC(m,scene,reference,.02,settings,self.noise,"visual",risk)
        sensors=SimulationSensors(m,d,scene,self.noise,7)
        observation={"joint_position":d.qpos[:7].copy(),"joint_velocity":d.qvel[:7].copy(),
                     "camera_observations":sensors.observations(m,d,0,.02)}
        p.command(0,observation)
        self.assertTrue(p.filter.initialized)
        self.assertEqual(p.filter.mode,"fixed")
        self.assertTrue(p.records[-1]["accepted"])
        np.testing.assert_array_equal(p.clearance_tightening,np.zeros(p.n))
        self.assertGreater(np.linalg.norm(p.object_offset),0)

    def test_numerical_failure_remains_in_denominator(self):
        with tempfile.TemporaryDirectory() as directory:
            record=metrics(Path(directory),{"success":False,"numerical_failure":True},"noise_only",7,"belief-adaptive")
            summary=summarize([record])[0]
            self.assertEqual(summary["runs"],1)
            self.assertEqual(summary["numerical_failures"],1)
            self.assertEqual(summary["successful_runs"],0)
            self.assertIsNone(summary["placement_error_mm_mean"])


if __name__=="__main__":
    unittest.main()
