from perception_mpc.paths import CONFIG_DIR
import json
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from perception_mpc.paths import ROOT
from perception_mpc.estimation.uncertainty import (PoseFilter,PoseObservation,PoseSensor,noise_shape,
                         augmented_covariance_step,forecast_output_feedback,forecast_candidate_path)


class UncertaintyChecks(unittest.TestCase):
    def setUp(self):
        self.settings=json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())

    def observation(self,position,angle=0):
        return PoseObservation("test",np.array(position,dtype=float),Rotation.from_rotvec([0,0,angle]).as_matrix(),
                               np.zeros(3),np.eye(3),0.,65.)

    def test_rotation_wrap_and_covariance(self):
        f=PoseFilter(self.settings,"predictive")
        f.update(self.observation([0,0,-.5],np.pi-.01))
        f.predict(.02)
        nis=f.update(self.observation([0,0,-.5],-np.pi+.01))
        self.assertLess(nis,10)
        np.testing.assert_allclose(f.rotation.T@f.rotation,np.eye(3),atol=1e-10)
        self.assertGreater(np.min(np.linalg.eigvalsh(f.P)),0)

    def test_dropout_prediction_increases_position_uncertainty(self):
        f=PoseFilter(self.settings,"fixed")
        f.update(self.observation([0,0,-.5]))
        old=np.trace(f.P[:3,:3])
        for _ in range(20):
            f.predict(.02)
        self.assertGreater(np.trace(f.P[:3,:3]),old)

    def test_geometry_changes_future_noise(self):
        near=noise_shape(np.array([0,0,-.3]),np.zeros(3),np.eye(3),0,65,self.settings)
        far=noise_shape(np.array([0,0,-1.5]),np.zeros(3),np.eye(3),0,65,self.settings)
        self.assertTrue(np.all(np.diag(far)>np.diag(near)))

    def test_orientation_transition_matches_local_perturbations(self):
        f=PoseFilter(self.settings,"fixed")
        f.omega=np.array([.4,-.2,.3])
        dt=.03
        transition,_=f.transition(dt)
        nominal=Rotation.from_rotvec(f.omega*dt).as_matrix()
        for index in range(6):
            perturb=np.zeros(6)
            perturb[index]=1e-6
            true=Rotation.from_rotvec((f.omega+perturb[3:])*dt).as_matrix()@Rotation.from_rotvec(perturb[:3]).as_matrix()
            error=Rotation.from_matrix(true@nominal.T).as_rotvec()/1e-6
            np.testing.assert_allclose(error,transition[6:9,6:12][:,index],atol=2e-7)

    def test_sensor_repeatability_and_hidden_regime(self):
        a,b=PoseSensor(self.settings,3),PoseSensor(self.settings,3)
        args=(0,"test",np.array([0,0,-.5]),np.eye(3),np.zeros(3),np.eye(3),0.,65.,4/3)
        oa,ob=a.observe(*args),b.observe(*args)
        np.testing.assert_array_equal(oa.position_camera,ob.position_camera)
        self.assertNotIn("covariance",vars(oa))
        self.assertNotIn("regime",vars(oa))
        self.assertIsNone(a.observe(5.2,*args[1:]))
        f=PoseFilter(self.settings,"predictive")
        self.assertNotIn("degradation_interval_s",f.settings)
        self.assertNotIn("degradation_std_multiplier",f.settings)

    def test_candidate_viewpoints_change_tracking_covariance(self):
        position=np.array([0,0,-.5])
        def camera(z):
            return {"name":"planned","position":np.array([0,0,z]),"rotation":np.eye(3),"speed":0.,"fovy":65.,"aspect":4/3}
        initial=np.kron(np.array([[.02,.01],[.01,.02]]),np.eye(3))
        kwargs=dict(initial_augmented=initial,nominal_positions=[position]*6,public_settings=self.settings,
                    process_covariance=np.eye(3)*.0001,dt=.1,feedback_gain=2.)
        near=forecast_candidate_path(camera_path=[[camera(0)]]*6,**kwargs)
        far=forecast_candidate_path(camera_path=[[camera(2)]]*6,**kwargs)
        self.assertLess(np.trace(near[-1]["tracking"]),np.trace(far[-1]["tracking"]))

    def test_augmented_covariance_matches_monte_carlo(self):
        # Cross covariance and shared process noise must both survive propagation.
        rng=np.random.default_rng(41)
        covariance=np.array([[.04,.012],[.012,.025]])
        A=np.array([[1.1]]);B=np.array([[.2]]);K=np.array([[.8]])
        L=np.array([[.6]]);H=np.eye(1);Q=np.array([[.003]]);R=np.array([[.008]])
        predicted=augmented_covariance_step(covariance,A,B,K,L,H,Q,R)
        sample=rng.multivariate_normal([0,0],covariance,size=100000)
        w=rng.normal(0,np.sqrt(Q[0,0]),len(sample))
        v=rng.normal(0,np.sqrt(R[0,0]),len(sample))
        tracking=(1.1-.2*.8)*sample[:,0]+.2*.8*sample[:,1]+w
        estimation=(1-.6)*(1.1*sample[:,1]+w)-.6*v
        empirical=np.cov(np.stack([tracking,estimation]))
        np.testing.assert_allclose(predicted,empirical,rtol=.025,atol=.00015)
        self.assertGreater(abs(predicted[0,0]-predicted[1,1]),.001)

    def test_future_measurements_change_tracking_after_feedback_delay(self):
        covariance=np.array([[.04,.02],[.02,.03]])
        common=(covariance,np.eye(1),np.array([[.1]]),np.array([[2.]]),np.eye(1),[np.array([[.001]])]*5)
        good=forecast_output_feedback(*common,[np.array([[.0001]])]*5)
        bad=forecast_output_feedback(*common,[np.array([[.1]])]*5)
        self.assertAlmostEqual(good[0]["tracking"][0,0],bad[0]["tracking"][0,0])
        self.assertLess(good[-1]["tracking"][0,0],bad[-1]["tracking"][0,0])
        dropout=forecast_output_feedback(*common,[None]*5)
        self.assertGreater(dropout[-1]["estimation"][0,0],good[-1]["estimation"][0,0])


if __name__=="__main__":
    unittest.main()
