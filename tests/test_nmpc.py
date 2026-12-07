"""Check optimizer derivatives, feedback use, and explicit failure behavior."""

from perception_mpc.paths import CONFIG_DIR
import json
import unittest

import numpy as np

from perception_mpc.paths import ROOT
from perception_mpc.simulation.experiment import create_episode
from perception_mpc.controllers.nmpc import KinematicNMPC


class NMPCChecks(unittest.TestCase):
    def setUp(self):
        task=json.loads((CONFIG_DIR/"task_config.json").read_text())
        m,d,c,reference,_=create_episode(task)
        self.q0=d.qpos[:7].copy()
        self.settings=json.loads((CONFIG_DIR/"nmpc_config.json").read_text())
        self.policy=KinematicNMPC(m,c,reference,task["control_period"],self.settings)

    def test_analytical_derivatives(self):
        evaluate,u=self.policy.problem(.6,self.q0)
        x=u.reshape(-1)+np.linspace(-.003,.003,u.size)
        _,gradient,_,jacobian=evaluate(x)
        numeric_g=np.zeros_like(gradient)
        numeric_j=np.zeros_like(jacobian)
        for i in range(len(x)):
            delta=np.zeros_like(x)
            delta[i]=1e-6
            plus,minus=evaluate(x+delta),evaluate(x-delta)
            numeric_g[i]=(plus[0]-minus[0])/2e-6
            numeric_j[:,i]=(plus[2]-minus[2])/2e-6
        np.testing.assert_allclose(gradient,numeric_g,atol=2e-6,rtol=2e-5)
        np.testing.assert_allclose(jacobian,numeric_j,atol=2e-7,rtol=2e-5)

    def test_encoder_perturbation_changes_prediction(self):
        first,_=self.policy.problem(.6,self.q0)
        q=self.q0.copy()
        q[1]+=.05
        second,_=self.policy.problem(.6,q)
        zero=np.zeros(self.policy.n*7)
        self.assertGreater(abs(first(zero)[0]-second(zero)[0]),.01)

    def test_failed_solver_holds_and_logs(self):
        # Start below the configured table plane so the entire limited-velocity
        # horizon is infeasible; this must not silently execute a scripted action.
        self.policy.scene["table"]["height"]+=10
        observation={"joint_position":self.q0.copy(),"joint_velocity":np.zeros(7)}
        self.policy.settings["max_iterations"]=1
        command,_=self.policy.command(0,observation)
        self.assertFalse(self.policy.records[-1]["accepted"])
        np.testing.assert_array_equal(command[:7],self.q0)


if __name__ == "__main__":
    unittest.main()
