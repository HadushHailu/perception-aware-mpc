from perception_mpc.paths import CONFIG_DIR
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from perception_mpc.controllers.belief_mpc import BeliefNMPC
from perception_mpc.paths import ROOT
from perception_mpc.controllers.dropout_pause import DropoutPauseController
from perception_mpc.simulation.experiment import create_episode,run
from perception_mpc.simulation.simulation_sensors import SimulationSensors


class DropoutPauseChecks(unittest.TestCase):
    def setUp(self):
        self.task=json.loads((CONFIG_DIR/"task_config.json").read_text())
        self.task["control_period"]=.1
        self.noise=json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
        settings=json.loads((CONFIG_DIR/"nmpc_config.json").read_text())
        risk=json.loads((CONFIG_DIR/"belief_mpc_config.json").read_text())
        m,d,scene,reference,_=create_episode(self.task)
        base=BeliefNMPC(m,scene,reference,.1,settings,self.noise,"adaptive",risk)
        self.policy=DropoutPauseController(base,{"reacquisition_frames":3})
        sensors=SimulationSensors(m,d,scene,self.noise,7)
        self.visible={"joint_position":d.qpos[:7].copy(),"joint_velocity":d.qvel[:7].copy(),
                      "camera_observations":sensors.observations(m,d,0,.1)}
        self.missing={**self.visible,"camera_observations":[None,None]}

    def test_hold_clock_and_covariance_during_loss(self):
        initial,phase=self.policy.command(0,self.visible)
        trace=np.trace(self.policy.filter.P[:3,:3])
        for t in [.1,.2,.3,.4,.5]:
            command,current_phase=self.policy.command(t,self.missing)
            np.testing.assert_array_equal(command,initial)
            self.assertEqual(current_phase,phase)
            self.assertTrue(self.policy.paused)
            self.assertAlmostEqual(self.policy.task_time,.1)
        self.assertGreater(np.trace(self.policy.filter.P[:3,:3]),trace)
        self.assertAlmostEqual(self.policy.controller.last_elapsed,.5)
        self.assertEqual(self.policy.records[-1]["kind"],"observation_hold")
        self.assertIsNone(self.policy.records[-1]["accepted"])

    def test_reacquisition_requires_consecutive_frames(self):
        self.policy.command(0,self.visible)
        self.policy.command(.1,self.missing)
        self.policy.command(.2,self.visible)
        self.policy.command(.3,self.visible)
        self.assertTrue(self.policy.paused)
        self.policy.command(.4,self.missing)
        self.assertEqual(self.policy.valid_frames,0)
        for t in [.5,.6]:
            self.policy.command(t,self.visible)
            self.assertTrue(self.policy.paused)
        self.policy.command(.7,self.visible)
        self.assertFalse(self.policy.paused)
        self.assertAlmostEqual(self.policy.task_time,.1)
        self.policy.command(.8,self.visible)
        self.assertAlmostEqual(self.policy.task_time,.2)

    def test_no_release_when_missing_at_phase_boundary(self):
        command,_=self.policy.command(0,self.visible)
        self.policy.task_time=8.9
        self.policy.wall_time=8.9
        self.policy.last_phase="lower"
        self.policy.last_command=command.copy()
        held,phase=self.policy.command(9.,self.missing)
        self.assertEqual(phase,"lower")
        self.assertEqual(held[-1],160)

    def test_permanent_loss_times_out_without_false_completion(self):
        self.task["timeout_seconds"]=.5
        self.noise["dropout_interval_s"]=[0,2]
        with tempfile.TemporaryDirectory() as directory:
            result=run(self.task,Path(directory),controller="belief-paused",uncertainty_settings=self.noise)
            self.assertFalse(result["completed"])
            self.assertFalse(result["success"])
            self.assertEqual(result["optimizer"]["solves"],0)
            self.assertEqual(result["observation_hold_updates"],5)
            self.assertEqual(result["reference_progress_s"],0.)


if __name__=="__main__":
    unittest.main()
