"""Paired camera scale learning, capture-time replay and forecast consistency."""
import copy
import json
import unittest
import numpy as np
import casadi as ca
from perception_mpc.paths import CONFIG_DIR
from perception_mpc.estimation.grasp_prediction import PositionPredictor,PositionMeasurement,grasp_measurement
from perception_mpc.estimation.delayed_estimator import FixedLagPoseEstimator
from perception_mpc.controllers.joint_directional_model import build_graph
from tests import test_joint_directional_mpc as joint_checks


class AdaptiveNoiseChecks(unittest.TestCase):
    def make(self,adaptive=True,rate=.2):
        settings=json.loads((CONFIG_DIR/'grasp_prediction_config.json').read_text())
        settings['measurement_noise_adaptation']=dict(enabled=adaptive,rate=rate,variance_scale_bounds=[1.,100.])
        return PositionPredictor('grasp_motion',np.zeros(3),np.eye(3),settings)

    def pair(self,t,first,second):
        return [PositionMeasurement('a',t,np.asarray(first,dtype=float),np.eye(3)*1e-5),
                PositionMeasurement('b',t,np.asarray(second,dtype=float),np.eye(3)*1e-5)]

    def test_pair_statistic_cancels_unknown_state_and_rotates_invariantly(self):
        a,b=self.make(rate=1),self.make(rate=1)
        measurements=self.pair(0,[.01,-.02,.03],[-.02,.01,-.01])
        shifted=[PositionMeasurement(m.camera,m.capture_time_s,m.position+np.array([10,20,-30]),m.covariance) for m in measurements]
        a.update_batch(measurements);b.update_batch(shifted)
        self.assertAlmostEqual(a.measurement_noise_scale,b.measurement_noise_scale,places=10)
        rotation=np.array([[0,-1,0],[1,0,0],[0,0,1.]])
        c=self.make(rate=1)
        c.update_batch([grasp_measurement(m,np.array([3.,4.,5.]),rotation) for m in measurements])
        self.assertAlmostEqual(a.measurement_noise_scale,c.measurement_noise_scale,places=10)

    def test_delay_replay_matches_on_time_adaptation_without_double_counting(self):
        rng=np.random.default_rng(42);on,late=self.make(),self.make()
        direct=FixedLagPoseEstimator(on,1.);delayed=FixedLagPoseEstimator(late,1.)
        frames=[self.pair(i*.1,*rng.normal(0,.012,(2,3))) for i in range(20)]
        # Both estimators receive exactly the same captures by t=2.2 s.
        for i in range(23):
            direct.update(i*.1,frames[i] if i<20 else [])
            delayed.update(i*.1,frames[i-3] if 3<=i<23 else [])
        np.testing.assert_allclose(on.x,late.x,atol=1e-12)
        np.testing.assert_allclose(on.P,late.P,atol=1e-12)
        self.assertAlmostEqual(on.measurement_noise_scale,late.measurement_noise_scale)
        self.assertEqual(len(late.noise_adaptation_records),20)
        scale=late.measurement_noise_scale
        delayed.update(2.3,frames[-1]);self.assertEqual(len(late.noise_adaptation_records),20)
        self.assertAlmostEqual(scale,late.measurement_noise_scale)
        delayed.update(2.4,[]);self.assertAlmostEqual(scale,late.measurement_noise_scale)
        self.assertTrue(np.linalg.eigvalsh(late.P).min()>0)

    def test_learning_scale_does_not_use_process_or_estimator_residual(self):
        a,b=self.make(rate=1),self.make(rate=1);b.x[:]=100;b.P*=100
        pair=self.pair(0,[.01,.01,.01],[-.01,-.01,-.01])
        a.update_batch(pair);b.update_batch(pair)
        self.assertEqual(a.measurement_noise_scale,b.measurement_noise_scale)
        before=a.measurement_noise_scale;a.update_batch(pair[:1]);self.assertEqual(before,a.measurement_noise_scale)
        self.assertGreater(a.measurement_noise_scale,1.)
        disabled=self.make(False);disabled.update_batch(pair);self.assertEqual(disabled.measurement_noise_scale,1.)

    def test_shared_model_future_precision_uses_current_scale_and_frozen_parity(self):
        joint_checks.JointDirectionalChecks.setUpClass()
        helper=joint_checks.JointDirectionalChecks();p,_,_,_,_=helper.make(mode='task_space',horizon=3,delay=.1)
        p.predictor_settings['measurement_noise_adaptation']=dict(enabled=True)
        g=build_graph(p,p.definitions());f=ca.Function('adaptive_forecast',[g['z'],g['p']],[g['information'],g['object_covariances'],g['f'],g['g']])
        p.grasp_filter.measurement_noise_scale=1.;pars,*_=p.policy_parameters(helper.q,0.,np.zeros(21))
        z=np.r_[np.zeros(21),np.tile((2*np.eye(3)).reshape(-1,order='F'),2)]
        a=f(z,pars)
        p.grasp_filter.measurement_noise_scale=16.;scaled,*_=p.policy_parameters(helper.q,0.,np.zeros(21));b=f(z,scaled)
        np.testing.assert_allclose(np.asarray(a[0])/16,np.asarray(b[0]))
        self.assertGreater(np.linalg.norm(np.asarray(a[1])-np.asarray(b[1])),1e-10)
        p.joint_settings['comparison_mode']='frozen_gaussian';frozen=build_graph(p,p.definitions())
        ff=ca.Function('adaptive_frozen_parity',[frozen['z'],frozen['p']],[frozen['information'],frozen['object_covariances'],frozen['f'],frozen['g']])
        frozenpars,*_=p.policy_parameters(helper.q,0.,np.zeros(21))
        for x,y in zip(b,ff(z,frozenpars)):np.testing.assert_allclose(x,y,atol=1e-10,rtol=1e-10)


if __name__=='__main__':unittest.main()
