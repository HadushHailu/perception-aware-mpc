"""Curvature approximation preserves full-NLP values/gradients and has PSD form."""
import unittest
import casadi as ca
import numpy as np
from tests import test_joint_directional_mpc as checks
from perception_mpc.controllers.joint_gauss_newton import nominal_residuals,gauss_newton_hessian


class JointGaussNewtonChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):checks.JointDirectionalChecks.setUpClass()

    def test_residual_curvature_is_psd_and_nlp_first_order_data_unchanged(self):
        p,graph,_,pars,z=checks.JointDirectionalChecks().make(delay=.3,horizon=6,mode='task_space')
        z[42:]=np.tile((2*np.eye(3)).reshape(-1,order='F'),5)
        residuals=nominal_residuals(p,graph)
        jac=ca.Function('residual_jacobian',[graph['z'],graph['p']],[ca.jacobian(residuals,graph['z'])])
        h=gauss_newton_hessian(graph['z'],graph['p'],residuals,graph['f'],graph['g'])
        j=np.asarray(jac(z,pars));actual=np.asarray(h(z,pars,1,np.zeros(int(graph['g'].numel()))))
        actual=actual+actual.T-np.diag(actual.diagonal())
        np.testing.assert_allclose(actual,2*j.T@j+np.eye(len(z))*1e-8,atol=1e-10)
        self.assertGreater(np.linalg.eigvalsh(actual).min(),0.)
        self.assertGreater(np.linalg.norm(actual[42:,42:]),1e-6)
        grad=ca.Function('full_gradient',[graph['z'],graph['p']],[ca.gradient(graph['f'],graph['z'])])
        f=ca.Function('full_objective',[graph['z'],graph['p']],[graph['f']])
        value=np.asarray(grad(z,pars)).ravel()
        for k in [2,42,46,59,86]:
            step=np.eye(len(z))[k]*1e-6
            self.assertAlmostEqual(value[k],float(f(z+step,pars)-f(z-step,pars))/2e-6,places=5)


if __name__=='__main__':unittest.main()
