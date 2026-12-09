"""Causal sensing mechanism checks before information-choice task trials."""
import unittest
import casadi as ca
import numpy as np
from perception_mpc.estimation.uncertainty import spatial_variance_factor,PoseSensor,noise_shape
from perception_mpc.controllers.joint_directional_model import build_graph,camera_information
from tests.test_joint_directional_mpc import JointDirectionalChecks

LANE=dict(axis=0,center_m=.43,width_m=.025,poor_variance_multiplier=25.)


class InformationChoiceChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        JointDirectionalChecks.setUpClass()

    def test_public_lane_numeric_symbolic_parity_and_finite_derivatives(self):
        x=ca.SX.sym('position',3)
        factor=spatial_variance_factor(x,{'spatial_quality_lane':LANE},ca.exp)
        f=ca.Function('quality',[x],[factor,ca.gradient(factor,x)])
        for px in [.18,.38,.40,.43,.46]:
            value,gradient=f([px,0,1])
            self.assertAlmostEqual(float(value),spatial_variance_factor(np.array([px,0,1]),{'spatial_quality_lane':LANE}))
            self.assertTrue(np.isfinite(gradient).all())
        self.assertEqual(float(f([.43,0,1])[0]),1.)
        self.assertGreater(float(f([.38,0,1])[0]),20.)
        with self.assertRaises(ValueError):spatial_variance_factor(np.zeros(3),{'spatial_quality_lane':{**LANE,'width_m':0}})

    def test_realized_sensor_noise_and_public_R_use_same_variance_map(self):
        settings=JointDirectionalChecks.load('uncertainty_config.json')
        settings.update(dropout_interval_s=[0,0],degradation_interval_s=[0,0])
        mapped={**settings,'spatial_quality_lane':LANE}
        position=np.array([.40,0.,-1.]);cp=np.zeros(3);rot=np.eye(3)
        a=PoseSensor(settings,55).observe(0,'wrist_rgbd',position,rot,cp,rot,0,90,1)
        b=PoseSensor(mapped,55).observe(0,'wrist_rgbd',position,rot,cp,rot,0,90,1)
        factor=spatial_variance_factor(position,mapped)
        np.testing.assert_allclose(b.world_pose()[0]-position,(a.world_pose()[0]-position)*np.sqrt(factor))
        np.testing.assert_allclose(noise_shape(position,cp,rot,0,90,mapped),noise_shape(position,cp,rot,0,90,settings)*factor)

    def test_future_information_changes_under_lane_and_arrives_inside_extended_horizon(self):
        helper=JointDirectionalChecks()
        p,_,_,_,_=helper.make(delay=.3,horizon=6,mode='task_space')
        before=p.grasp_filter.P.copy()
        p.public_noise['spatial_quality_lane']=LANE
        graph=build_graph(p,p.definitions())
        self.assertEqual(graph['delivered_capture_steps'],[-1,-1,-1,1,2,3])
        x=np.r_[p.reference.q[0],p.grasp_filter.x]
        point,rotation,*_=p.fk(x[:7]);obj=np.asarray(point+rotation@x[7:]).ravel()
        mapped=float(camera_information(p)(x,x[:7])[0])
        p.public_noise.pop('spatial_quality_lane')
        plain=float(camera_information(p)(x,x[:7])[0])
        self.assertAlmostEqual(mapped*spatial_variance_factor(obj,{'spatial_quality_lane':LANE}),plain,places=6)
        p.public_noise['spatial_quality_lane']=LANE
        on=build_graph(p,p.definitions());p.joint_settings['future_information_scale']=0.
        off=build_graph(p,p.definitions())
        f=ca.Function('on',[on['z'],on['p']],[on['covariances']]);g=ca.Function('off',[off['z'],off['p']],[off['covariances']])
        pars,*_=p.policy_parameters(p.reference.q[0],0.,np.zeros(42))
        z=np.r_[np.zeros(42),np.tile((2*np.eye(3)).reshape(-1,order='F'),5)]
        a,b=map(np.asarray,[f(z,pars),g(z,pars)]);size=on['state_size']
        np.testing.assert_allclose(a[:,:4*size],b[:,:4*size],atol=1e-14)
        self.assertGreater(np.linalg.norm(a[:,4*size:]-b[:,4*size:]),1e-12)
        np.testing.assert_array_equal(p.grasp_filter.P,before)

    def test_frozen_and_joint_match_at_anchor_with_spatial_map_and_latency(self):
        p,_,_,_,_=JointDirectionalChecks().make(delay=.3,horizon=6,mode='task_space')
        p.public_noise['spatial_quality_lane']=LANE
        p.joint_settings['comparison_mode']='frozen_gaussian'
        frozen=build_graph(p,p.definitions())
        pars,*_=p.policy_parameters(p.reference.q[0],0.,np.zeros(42))
        joint=build_graph(p,p.definitions(),comparison_mode='joint')
        z=np.r_[np.zeros(42),np.tile((2*np.eye(3)).reshape(-1,order='F'),5)]
        names=['f','g','covariances','information']
        f=ca.Function('frozen_lane',[frozen['z'],frozen['p']],[frozen[n] for n in names])
        g=ca.Function('joint_lane',[joint['z'],joint['p']],[joint[n] for n in names])
        for a,b in zip(f(z,pars),g(z,pars[:joint['p'].numel()])):
            np.testing.assert_allclose(a,b,rtol=1e-10,atol=1e-10)


if __name__=='__main__' :unittest.main()
