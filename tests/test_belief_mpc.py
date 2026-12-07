from perception_mpc.paths import CONFIG_DIR
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from perception_mpc.controllers.belief_mpc import BeliefNMPC
from perception_mpc.paths import ROOT
from perception_mpc.simulation.experiment import create_episode,run
from perception_mpc.controllers.nmpc import KinematicNMPC
from perception_mpc.simulation.simulation_sensors import SimulationSensors


class BeliefMPCChecks(unittest.TestCase):
    def setUp(self):
        self.task=json.loads((CONFIG_DIR/"task_config.json").read_text())
        self.noise=json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
        self.settings=json.loads((CONFIG_DIR/"nmpc_config.json").read_text())
        self.risk=json.loads((CONFIG_DIR/"belief_mpc_config.json").read_text())
        self.m,self.d,self.scene,reference,_=create_episode(self.task)
        self.policy=BeliefNMPC(self.m,self.scene,reference,.02,self.settings,self.noise,"adaptive",self.risk)
        sensors=SimulationSensors(self.m,self.d,self.scene,self.noise,7)
        for obs in sensors.observations(self.m,self.d,0,.02):
            if obs is not None:
                self.policy.filter.update(obs)

    def test_covariance_controls_constraint_tightening(self):
        p=self.policy
        q0=self.d.qpos[:7].copy()
        p.filter.P=np.eye(12)*1e-6
        low=p.forecast(q0)
        p.filter.P=np.eye(12)*1e-4
        high=p.forecast(q0)
        low_margin=np.array([p.quantile*np.sqrt(np.max(np.linalg.eigvalsh(h["tracking"]))) for h in low])
        high_margin=np.array([p.quantile*np.sqrt(np.max(np.linalg.eigvalsh(h["tracking"]))) for h in high])
        self.assertTrue(np.all(high_margin>low_margin))
        p.clearance_tightening=low_margin
        low_problem,_=p.problem(0,q0)
        low_constraints=low_problem(np.zeros(p.n*7))[2]
        p.clearance_tightening=high_margin
        high_problem,_=p.problem(0,q0)
        high_constraints=high_problem(np.zeros(p.n*7))[2]
        self.assertGreater(np.max(low_constraints-high_constraints),.005)
        self.assertFalse(np.allclose(high[-1]["tracking"],high[-1]["estimation"]))

    def test_object_belief_changes_objective(self):
        p=self.policy
        q0=self.d.qpos[:7].copy()
        p.object_offset=np.zeros(3)
        f,_=p.problem(0,q0)
        nominal=f(np.zeros(p.n*7))[0]
        p.object_offset=np.array([.02,0,0])
        f,_=p.problem(0,q0)
        changed=f(np.zeros(p.n*7))[0]
        self.assertGreater(abs(nominal-changed),.1)

    def test_tightening_changes_applied_action_near_obstacle(self):
        p=self.policy
        q0=self.d.qpos[:7].copy()
        position=p.geometry(q0)[0]
        # Place a known obstacle close enough that increased uncertainty makes
        # its clearance constraint active. Keep mean estimate/reference identical.
        p.scene["obstacles"][0]["position_xy"]=[position[0]+.13,position[1]]
        observation={"joint_position":q0,"joint_velocity":np.zeros(7)}
        p.clearance_tightening[:]=.005
        low,_=KinematicNMPC.command(p,0,observation)
        self.assertTrue(p.records[-1]["accepted"])
        p.plan[:]=0
        p.clearance_tightening[:]=.04
        high,_=KinematicNMPC.command(p,0,observation)
        self.assertTrue(p.records[-1]["accepted"])
        self.assertGreater(np.linalg.norm(high[:7]-low[:7]),.001)

    def test_short_loop_saves_belief_and_solver_logs(self):
        self.task["timeout_seconds"]=.1
        with tempfile.TemporaryDirectory() as directory:
            output=Path(directory)
            result=run(self.task,output,controller="belief-adaptive")
            self.assertEqual(result["optimizer"]["solves"],5)
            self.assertEqual(result["optimizer"]["failures"],0)
            records=json.loads((output/"belief.json").read_text())
            self.assertEqual(len(records),5)
            self.assertGreater(max(records[0]["tightening_m"]),0)
            self.assertNotIn("degradation_interval_s",self.policy.filter.settings)


if __name__=="__main__":
    unittest.main()
