from perception_mpc.paths import CONFIG_DIR
import copy
import json
import unittest

import numpy as np
from scipy.optimize import minimize

from perception_mpc.paths import ROOT
from perception_mpc.simulation.experiment import create_episode
from perception_mpc.controllers.joint_mpc import JointBeliefNMPC
from perception_mpc.controllers.nmpc import KinematicNMPC
from perception_mpc.simulation.simulation_sensors import SimulationSensors
from perception_mpc.estimation.uncertainty import forecast_output_feedback


class JointMPCChecks(unittest.TestCase):
    def setUp(self):
        task=json.loads((CONFIG_DIR/"task_config.json").read_text());task["control_period"]=.1
        m,d,scene,reference,_=create_episode(task)
        noise=json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
        self.p=JointBeliefNMPC(m,scene,reference,.1,json.loads((CONFIG_DIR/"nmpc_config.json").read_text()),noise,
                             json.loads((CONFIG_DIR/"belief_mpc_config.json").read_text()),json.loads((CONFIG_DIR/"joint_mpc_config.json").read_text()))
        self.q0=d.qpos[:7].copy()
        for obs in SimulationSensors(m,d,scene,noise,7).observations(m,d,0,.1):
            if obs is not None:self.p.filter.update(obs)
        self.p.object_offset=self.p.filter.position-self.p.geometry(self.q0)[0]

    def test_full_objective_and_constraint_derivatives(self):
        evaluate,u=self.p.problem(.4,self.q0)
        x=u.reshape(-1)+np.linspace(-.005,.005,u.size)
        _,gradient,_,jacobian=evaluate(x)
        numeric_g=np.zeros_like(gradient);numeric_j=np.zeros_like(jacobian)
        for i in range(len(x)):
            dx=np.zeros_like(x);dx[i]=1e-6
            plus,minus=evaluate(x+dx),evaluate(x-dx)
            numeric_g[i]=(plus[0]-minus[0])/2e-6
            numeric_j[:,i]=(plus[2]-minus[2])/2e-6
        np.testing.assert_allclose(gradient,numeric_g,atol=2e-6,rtol=3e-5)
        np.testing.assert_allclose(jacobian,numeric_j,atol=3e-7,rtol=3e-5)

    def test_actions_change_future_covariance_without_mutating_belief(self):
        before=copy.deepcopy((self.p.filter.position,self.p.filter.P,self.p.filter.scales))
        first=self.p.rollout(np.zeros(self.p.n*7),self.q0)
        second=self.p.rollout(np.tile([.1,-.1,.05,0,.08,0,0],self.p.n),self.q0)
        self.assertGreater(abs(first[-1]["information"]-second[-1]["information"]),1.)
        self.assertGreater(np.linalg.norm(first[-1]["tracking"]-second[-1]["tracking"]),1e-10)
        np.testing.assert_array_equal(before[0],self.p.filter.position)
        np.testing.assert_array_equal(before[1],self.p.filter.P)
        for name,scale in before[2].items():np.testing.assert_array_equal(scale,self.p.filter.scales[name])

    def test_augmented_rollout_matches_existing_recursion(self):
        history=self.p.rollout(np.tile([.08,-.05,.03,0,.03,0,0],self.p.n),self.q0)
        e=self.p.filter.P[:3,:3]
        initial=np.block([[e+np.eye(3)*self.p.risk_settings["initial_servo_std_m"]**2,e],[e,e]])
        expected=forecast_output_feedback(initial,np.eye(3),self.p.dt*np.eye(3),
                  self.p.risk_settings["tracking_feedback_gain_s_inv"]*np.eye(3),np.eye(3),
                  [np.eye(3)*s["process_variance"] for s in history],
                  [np.eye(3)/s["information"] for s in history])
        for actual,reference in zip(history,expected):
            for key in ["tracking","estimation","cross"]:
                np.testing.assert_allclose(actual[key],reference[key],atol=1e-10,rtol=1e-6)

    def test_measurement_information_has_correct_feedback_delay(self):
        self.p.joint_settings["process_speed_weight"]=0.
        history=self.p.rollout(np.tile([.1,-.04,0,0,.03,0,0],self.p.n),self.q0)
        self.assertLess(np.linalg.norm(history[0]["dtracking"]),1e-12)
        self.assertGreater(np.linalg.norm(history[0]["destimation"]),1e-10)
        self.assertGreater(np.linalg.norm(history[-1]["dtracking"]),1e-10)

    def test_perception_cost_changes_selected_motion(self):
        x=np.zeros(self.p.n*7)
        solutions=[];uncertainties=[]
        for weight in [0.,1e6]:
            self.p.joint_settings["tracking_covariance_weight"]=weight
            self.p.joint_settings["estimation_covariance_weight"]=weight
            f,_=self.p.problem(.7,self.q0)
            result=minimize(lambda z:f(z)[0],x,jac=lambda z:f(z)[1],method="SLSQP",
                   bounds=[(-1.5,1.5)]*len(x),constraints=[{"type":"ineq","fun":lambda z:f(z)[2],"jac":lambda z:f(z)[3]}],
                   options={"maxiter":80,"ftol":1e-7})
            self.assertTrue(result.success,result.message)
            solutions.append(result.x)
            uncertainties.append(sum(np.trace(s["tracking"])+np.trace(s["estimation"]) for s in self.p.rollout(result.x,self.q0)))
        self.assertGreater(np.linalg.norm(solutions[1][:7]-solutions[0][:7]),.001)
        self.assertLess(uncertainties[1],uncertainties[0])

    def test_after_release_matches_nominal_motion_problem(self):
        self.p.joint_held=False
        self.p.clearance_tightening[:]=0
        joint,u=self.p.problem(10.,self.q0)
        nominal,_=KinematicNMPC.problem(self.p,10.,self.q0)
        for actual,expected in zip(joint(u.reshape(-1)),nominal(u.reshape(-1))):
            np.testing.assert_allclose(actual,expected,atol=1e-10)

    def test_smooth_field_of_view_gradient_at_edge(self):
        name="overview"
        tangent=np.tan(np.deg2rad(self.p.model.cam_fovy[self.p.model.camera(name).id])/2)
        point=np.array([.5*tangent*4/3,.01,-.5])
        def evaluate(position):
            return self.p.camera_information(position,np.eye(3),np.zeros(3),np.zeros((3,3)),np.eye(3),np.zeros((3,3)),0.,np.zeros(3),name)
        value,derivative,_=evaluate(point)
        numeric=np.zeros(3)
        for i in range(3):
            dx=np.zeros(3);dx[i]=1e-6
            numeric[i]=(evaluate(point+dx)[0]-evaluate(point-dx)[0])/2e-6
        self.assertGreater(value,0)
        np.testing.assert_allclose(derivative,numeric,rtol=1e-5,atol=.01)


if __name__=="__main__":unittest.main()
