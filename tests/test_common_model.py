"""Common-model ablations: matching forecasts and separating mechanisms."""
import unittest
import numpy as np
import casadi as ca
from tests import test_joint_directional_mpc as joint_checks
from perception_mpc.controllers.joint_directional_model import build_graph
from perception_mpc.experiments.compare_common_model import required_gate_duration,paired_deltas


class CommonModelChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        joint_checks.JointDirectionalChecks.setUpClass()

    def graph(self, mode, delay=.0):
        helper=joint_checks.JointDirectionalChecks()
        p,_,_,_,_=helper.make(delay=delay,mode='task_space',horizon=3)
        p.joint_settings['comparison_mode']=mode
        graph=build_graph(p,p.definitions())
        names=['f','g','covariances','object_covariances','control_covariances','gains','information']
        function=ca.Function('common_test_'+mode,[graph['z'],graph['p']],[graph[n] for n in names])
        guess=np.zeros(21)
        parameters,*_=p.policy_parameters(p.reference.q[0],0.,guess)
        gains=np.tile((2*np.eye(3)).reshape(-1,order='F'),2) if mode!='deterministic' else np.zeros(18)
        return p,graph,function,parameters,np.r_[guess,gains]

    def test_frozen_forecast_matches_joint_at_anchor_including_delayed_updates(self):
        for delay in [0.,.1,.3]:
            p,g,f,parameters,z=self.graph('frozen_gaussian',delay)
            joint=build_graph(p,p.definitions(),comparison_mode='joint')
            names=['f','g','covariances','object_covariances','control_covariances','gains','information']
            jf=ca.Function('joint_anchor',[joint['z'],joint['p']],[joint[n] for n in names])
            count=int(joint['p'].numel())
            for a,b in zip(f(z,parameters),jf(z,parameters[:count])):
                np.testing.assert_allclose(a,b,rtol=1e-10,atol=1e-10)

    def test_frozen_forecast_stays_constant_as_candidate_changes(self):
        p,g,f,pars,z=self.graph('frozen_gaussian')
        before=p.grasp_filter.P.copy()
        changed=z.copy();changed[:21]=np.tile([.1,-.08,.05,0,.04,0,0],3)
        a,b=f(z,pars),f(changed,pars)
        for index in [2,3,4,5,6]:np.testing.assert_array_equal(a[index],b[index])
        self.assertNotEqual(float(a[0]),float(b[0]))
        np.testing.assert_array_equal(p.grasp_filter.P,before)
        jp,jg,jf,jpars,jz=self.graph('joint')
        moved=jz.copy();moved[:21]=changed[:21]
        self.assertGreater(np.linalg.norm(np.asarray(jf(jz,jpars)[3])-np.asarray(jf(moved,jpars)[3])),1e-10)

    def test_deterministic_mode_has_zero_uncertainty_without_disabling_estimator(self):
        p,g,f,pars,z=self.graph('deterministic')
        values=f(z,pars)
        for index in [2,3,4,5,6]:np.testing.assert_array_equal(values[index],np.zeros(values[index].shape))
        self.assertGreater(np.trace(p.grasp_filter.P),0.)
        p.held=True
        self.assertEqual(p.table_tightening(0),0.)
        self.assertEqual(p.obstacle_tightening(0,np.zeros(3),np.zeros(3),np.ones(3),np.ones(3))[0],0.)

    def test_unknown_mode_is_rejected(self):
        p,_,_,_,_=self.graph('joint')
        with self.assertRaises(ValueError):build_graph(p,p.definitions(),comparison_mode='unknown')

    def test_gate_window_includes_delayed_delivery_and_three_frame_reacquisition(self):
        self.assertAlmostEqual(required_gate_duration(.1,.3,3,3),.8)
        self.assertAlmostEqual(required_gate_duration(.1,.31,3,3),.9)
        self.assertGreater(required_gate_duration(.1,.3,3,3),.7)

    def test_paired_analysis_never_matches_different_seed_blocks(self):
        rows=[dict(mode='frozen_gaussian',scenario='nominal',grasp_seed=1,sensor_seed=2,
                   physical_task_success=True),
              dict(mode='joint',scenario='nominal',grasp_seed=1,sensor_seed=3,
                   physical_task_success=False)]
        self.assertEqual(paired_deltas(rows),[])
        rows[1]['sensor_seed']=2
        delta=paired_deltas(rows)
        self.assertEqual(len(delta),1)
        self.assertEqual(delta[0]['delta']['physical_task_success'],-1)


if __name__=='__main__':unittest.main()
