import unittest

import numpy as np

from perception_mpc.estimation.delayed_covariance import DelayedCovarianceForecast,delivery_steps
from perception_mpc.estimation.uncertainty import forecast_output_feedback


class DelayedCovarianceChecks(unittest.TestCase):
    def setUp(self):
        e=np.eye(3)*2e-4
        self.initial=np.block([[e+np.eye(3)*1e-5,e],[e,e]])
        self.q=np.eye(3)*2e-5

    def test_zero_delay_matches_previous_output_feedback(self):
        expected=forecast_output_feedback(self.initial,np.eye(3),.1*np.eye(3),2*np.eye(3),
                  np.eye(3),[self.q]*6,[np.eye(3)/9000]*6)
        model=DelayedCovarianceForecast(self.initial,.1,2,0)
        for reference in expected:
            actual=model.step(self.q,9000)
            np.testing.assert_allclose(actual["augmented"],reference["augmented"],atol=1e-12)

    def test_information_waits_for_delivery_and_then_feedback(self):
        delayed=DelayedCovarianceForecast(self.initial,.1,2,3)
        blind=DelayedCovarianceForecast(self.initial,.1,2,3)
        for k in range(6):
            actual=delayed.step(self.q,9000)
            missing=blind.step(self.q,0)
            if k<3:
                np.testing.assert_allclose(actual["estimation"],missing["estimation"])
                self.assertIsNone(actual["delivered_capture_step"])
            if k<=3:
                np.testing.assert_allclose(actual["tracking"],missing["tracking"])
            if k==3:
                self.assertLess(np.trace(actual["estimation"]),np.trace(missing["estimation"]))
            if k>=4:
                self.assertLess(np.trace(actual["tracking"]),np.trace(missing["tracking"]))

    def test_delayed_bank_matches_monte_carlo(self):
        rng=np.random.default_rng(42)
        count=90000
        samples=rng.multivariate_normal(np.zeros(6),self.initial,count)
        model=DelayedCovarianceForecast(self.initial,.1,2,2)
        for k in range(6):
            noise=rng.multivariate_normal(np.zeros(3),self.q,count)
            samples[:,:3]=.8*samples[:,:3]+.2*samples[:,3:6]+noise
            samples[:,3:6]+=noise
            samples=np.c_[samples,samples[:,3:6]]
            actual=model.step(self.q,9000)
            if k>=2:
                index=6+3*(k-2)
                # Recover current gain for all error-bank entries from empirical
                # covariance, independently of the analytic implementation.
                covariance=np.cov(samples,rowvar=False)
                gain=np.linalg.solve(covariance[index:index+3,index:index+3]+np.eye(3)/9000,
                                     covariance[index:index+3,3:]).T
                residual=samples[:,index:index+3]+rng.normal(0,np.sqrt(1/9000),(count,3))
                samples[:,3:]-=residual@gain.T
            np.testing.assert_allclose(np.cov(samples[:,:6],rowvar=False),actual["augmented"],atol=3e-6,rtol=.035)

    def test_covariance_sensitivities_include_captured_information(self):
        def rollout(x,derivatives):
            model=DelayedCovarianceForecast(self.initial,.1,2,2,2 if derivatives else 0)
            for k in range(6):
                q=self.q*(1+x[0]*(k+1))
                info=9000*(1+x[1]*(k+1))
                result=model.step(q,info,np.array([self.q*(k+1),np.zeros((3,3))]) if derivatives else None,
                                  np.array([0.,9000*(k+1)]) if derivatives else None)
            return result
        x=np.array([.04,.02]);analytic=rollout(x,True)
        for i in range(2):
            delta=np.eye(2)[i]*1e-6
            plus,minus=rollout(x+delta,False),rollout(x-delta,False)
            for key in ["tracking","estimation","cross"]:
                np.testing.assert_allclose(analytic['d'+key][i],(plus[key]-minus[key])/2e-6,atol=1e-10,rtol=1e-5)

    def test_delay_rounds_to_next_delivery_tick_and_validates(self):
        self.assertEqual(delivery_steps(.3,.1),3)
        self.assertEqual(delivery_steps(.25,.1),3)
        self.assertEqual(delivery_steps(0,.1),0)
        for value in [-1,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):delivery_steps(value,.1)

    def test_joint_objective_and_constraints_with_delayed_covariance(self):
        from tests.test_joint_mpc import JointMPCChecks
        fixture=JointMPCChecks();fixture.setUp()
        fixture.p.delivery_delay_steps=2
        fixture.test_full_objective_and_constraint_derivatives()


if __name__=="__main__":unittest.main()
