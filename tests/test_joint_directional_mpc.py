"""Mechanism and numerical checks, not a task-performance or safety certificate."""
import importlib.util
import json
import unittest
import numpy as np
AVAILABLE=importlib.util.find_spec('casadi') is not None and importlib.util.find_spec('mujoco') is not None
if AVAILABLE:
    import casadi as ca
    from perception_mpc.paths import ROOT,CONFIG_DIR
    from perception_mpc.simulation.experiment import create_episode
    from perception_mpc.simulation.passage_scene import passage_scene,passage_task
    from perception_mpc.controllers.joint_directional_mpc import JointDirectionalNMPC
    from perception_mpc.controllers.joint_directional_model import build_graph,joint_covariance_step


@unittest.skipUnless(AVAILABLE,'Optional shared CasADi/MuJoCo runtime required')
class JointDirectionalChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.load=staticmethod(lambda n:json.loads((CONFIG_DIR/n).read_text()))
        passage=cls.load('passage_study_config.json');cls.task=passage_task(cls.load('task_config.json'),passage)
        cls.model,cls.data,cls.scene,cls.reference,_=create_episode(cls.task,scene_config=passage_scene(cls.load('scene_config.json'),.18,passage))
        cls.motion=json.loads((ROOT/passage['motion_covariance_model']).read_text());cls.q=cls.data.qpos[:7].copy()

    def make(self,delay=0.,information=1.,horizon=3,mode='full_joint'):
        sensor=self.load('uncertainty_config.json');sensor['camera_delay_s']=delay
        control=self.load('nmpc_config.json');control['horizon_steps']=horizon
        settings=self.load('joint_directional_config.json');settings.update(jit=False,future_information_scale=information,feedback_parameterization=mode)
        p=JointDirectionalNMPC(self.model,self.scene,self.reference,.1,control,sensor,self.load('belief_mpc_config.json'),self.load('grasp_prediction_config.json'),
                               'calibrated',self.motion,constraint_mode='directional',joint_settings=settings)
        p.update_estimate(0.,{'joint_position':self.q,'joint_velocity':np.zeros(7),'camera_observations':[]})
        definitions=p.definitions();g=build_graph(p,definitions)
        f=ca.Function('test_joint_rollout',[g['z'],g['p']],[g['f'],g['g'],g['covariances'],g['object_covariances'],g['information'],g['margins'],g['gains']])
        pars,*_=p.policy_parameters(self.q,0.,np.zeros(7*horizon));z=np.zeros(int(g['z'].numel()))
        return p,g,f,pars,z

    def test_all_future_feedback_entries_are_free_and_affect_prediction(self):
        p,g,f,pars,z=self.make(horizon=6)
        self.assertEqual(g['z'].numel(),42+350)
        altered=z.copy();altered[42:]=np.random.default_rng(1).normal(0,.2,350)
        first=f(z,pars);second=f(altered,pars)
        self.assertGreater(np.linalg.norm(np.asarray(first[3])-np.asarray(second[3])),1e-10)
        grad=ca.Function('test_joint_gain_gradient',[g['z'],g['p']],[ca.gradient(g['f'],g['z'])])
        self.assertGreater(np.linalg.norm(np.asarray(grad(altered,pars)).ravel()[42:]),1e-8)

    def test_candidate_motion_changes_information_and_covariance_without_mutating_filter(self):
        p,g,f,pars,z=self.make();before=p.grasp_filter.P.copy();a=f(z,pars)
        changed=z.copy();changed[:p.n*7]=np.tile([.1,-.08,.05,0,.04,0,0],p.n);b=f(changed,pars)
        self.assertGreater(np.linalg.norm(np.asarray(a[4])-np.asarray(b[4])),1.)
        self.assertGreater(np.linalg.norm(np.asarray(a[3])-np.asarray(b[3])),1e-9)
        np.testing.assert_array_equal(p.grasp_filter.P,before)

    def test_frozen_supporting_planes_conservatively_separate_boxes(self):
        p,g,f,pars,z=self.make(mode='task_space')
        planes=p.selected_planes.copy();rng=np.random.default_rng(23)
        for j,obstacle in enumerate(p.scene['obstacles']):
            center=np.r_[obstacle['position_xy'],p.scene['table']['height']+obstacle['size'][2]/2]
            half=np.array(obstacle['size'])/2
            corners=center+np.array(np.meshgrid(*[[-1,1]]*3)).T.reshape(-1,3)*half
            for k in range(p.n):
                for slot in [0,4]:
                    normal=planes[8*j+slot:8*j+slot+3,k];support=planes[8*j+slot+3,k]
                    self.assertAlmostEqual(np.linalg.norm(normal),1.)
                    self.assertLessEqual(float(np.max(corners@normal-support)),1e-12)
                    for point in rng.normal(size=(10,3))*.2+center:
                        distance,_=p.box_distance(point,center,half)
                        self.assertLessEqual(normal@point-support,distance+1e-12)
        a=f(z,pars);changed=z.copy();changed[:p.n*7]=.05;b=f(changed,pars)
        np.testing.assert_array_equal(planes,p.selected_planes)
        self.assertGreater(np.linalg.norm(np.asarray(a[5])-np.asarray(b[5])),1e-9)

    def test_structured_task_space_policy_optimizes_future_matrices(self):
        p,g,f,pars,z=self.make(mode='task_space',horizon=6)
        self.assertEqual(len(z),42+45);self.assertEqual(g['gain_rows'],9)
        altered=z.copy();altered[42:]=np.tile((3*np.eye(3)).reshape(-1,order='F'),5)
        a,b=f(z,pars),f(altered,pars);gains=np.asarray(b[6])
        self.assertGreater(np.linalg.norm(gains[:,1:]),1.)
        for k in range(1,6):self.assertLessEqual(np.linalg.matrix_rank(gains[:,k].reshape(7,10,order='F'),tol=1e-8),3)
        self.assertGreater(np.linalg.norm(np.asarray(a[3])-np.asarray(b[3])),1e-10)
        derivatives=ca.Function('structured_derivative',[g['z'],g['p']],[ca.gradient(g['f'],g['z']),ca.jacobian(g['g'],g['z'])])
        gradient,jacobian=map(np.asarray,derivatives(altered,pars))
        for i in [4,42,46,59,86]:
            step=np.zeros_like(z);step[i]=1e-6;plus=f(altered+step,pars);minus=f(altered-step,pars)
            np.testing.assert_allclose(gradient.ravel()[i],float(plus[0]-minus[0])/2e-6,atol=2e-5,rtol=3e-4)
            np.testing.assert_allclose(jacobian[:,i],np.asarray((plus[1]-minus[1])/2e-6).ravel(),atol=3e-7,rtol=3e-4)

    def test_future_updates_obey_known_delivery_delay(self):
        p,g,f,pars,z=self.make(delay=.2,horizon=4);_,g0,f0,pars0,z0=self.make(delay=.2,information=0.,horizon=4)
        a=np.asarray(f(z,pars)[2]);b=np.asarray(f0(z0,pars0)[2]);size=g['state_size']
        self.assertEqual(g['delivered_capture_steps'],[-1,-1,1,2])
        for node in [1,2]:np.testing.assert_allclose(a[10:13,node*size:node*size+13][:,10:13],b[10:13,node*size:node*size+13][:,10:13],atol=1e-14)
        self.assertLess(np.trace(a[10:13,3*size+10:3*size+13]),np.trace(b[10:13,3*size+10:3*size+13]))
        self.assertEqual(self.make(delay=.6,horizon=3)[1]['delivered_capture_steps'],[-1,-1,-1])

    def test_measurement_reduces_error_but_cannot_instantly_reduce_physical_covariance(self):
        step=joint_covariance_step(0,.1,.001);rng=np.random.default_rng(2);root=rng.normal(size=(13,13))*.003;cov=root@root.T
        a=step(cov,np.zeros((7,10)),np.eye(7)*.001,1.,0.);b=step(cov,np.zeros((7,10)),np.eye(7)*.001,1.,50000.)
        np.testing.assert_allclose(np.asarray(a[0])[:10,:10],np.asarray(b[0])[:10,:10],atol=1e-14)
        self.assertLess(np.trace(np.asarray(b[0])[10:,10:]),np.trace(np.asarray(a[0])[10:,10:]))
        self.assertGreaterEqual(np.linalg.eigvalsh(np.asarray(b[0])).min(),-1e-12)

    def test_future_camera_information_changes_tracking_only_after_delivery_and_feedback(self):
        p,g,f,pars,z=self.make(delay=.1,horizon=4,mode='task_space')
        _,_,f0,pars0,_=self.make(delay=.1,horizon=4,mode='task_space',information=0.)
        z[28:]=np.tile((3*np.eye(3)).reshape(-1,order='F'),3)
        visible=np.asarray(f(z,pars)[3]);missing=np.asarray(f0(z,pars0)[3])
        np.testing.assert_allclose(visible[:,:6],missing[:,:6],atol=1e-13)
        self.assertLess(np.trace(visible[:,6:9]),np.trace(missing[:,6:9]))

    def test_objective_and_constraint_derivatives_include_motion_and_gain_dependence(self):
        p,g,f,pars,z=self.make(delay=.1);rng=np.random.default_rng(4);z[:p.n*7]=.02;z[p.n*7:]=rng.normal(0,.1,len(z)-p.n*7)
        derivatives=ca.Function('joint_derivatives',[g['z'],g['p']],[ca.gradient(g['f'],g['z']),ca.jacobian(g['g'],g['z'])])
        grad,jac=map(np.asarray,derivatives(z,pars))
        for index in [0,8,p.n*7,p.n*7+19,len(z)-1]:
            step=np.zeros_like(z);step[index]=1e-6;plus=f(z+step,pars);minus=f(z-step,pars)
            np.testing.assert_allclose(grad.ravel()[index],float(plus[0]-minus[0])/2e-6,atol=2e-5,rtol=2e-4)
            np.testing.assert_allclose(jac[:,index],np.asarray((plus[1]-minus[1])/2e-6).ravel(),atol=2e-7,rtol=2e-4)

    def test_delayed_joint_recursion_matches_independent_numpy_and_monte_carlo(self):
        delay=1;dt=.1;diffusion=.001;size=16;fn=joint_covariance_step(delay,dt,diffusion);rng=np.random.default_rng(12)
        pb=np.diag([.012**2,.010**2,.003**2]);initial_map=np.vstack([np.zeros((7,3)),np.eye(3),np.eye(3),np.eye(3)])
        cov=initial_map@pb@initial_map.T;count=80000;samples=rng.multivariate_normal(np.zeros(3),pb,count)@initial_map.T
        root=np.eye(7)*.001
        for index,precision in enumerate([0.,20000.,30000.,25000.]):
            k=np.zeros((7,10)) if index==0 else rng.normal(0,.4,(7,10));estimate=np.hstack([np.eye(10),-np.vstack([np.zeros((7,3)),np.eye(3)]),np.zeros((10,3))])
            transition=np.zeros((size,size));transition[:10,:10]=np.eye(10);transition[:7]+=(dt*k@estimate)
            transition[10:13,10:13]=np.eye(3);transition[13:16,10:13]=np.eye(3)
            wb=np.vstack([np.zeros((7,3)),np.eye(3),np.eye(3),np.zeros((3,3))]);process=np.zeros((size,size));process[:7,:7]=root@root.T;process+=diffusion**2*dt*(wb@wb.T)
            prior=transition@cov@transition.T+process
            h=np.zeros((3,size));h[:,13:16]=np.eye(3);gain=np.zeros((size,3))
            if precision:
                gain[10:]=prior[10:,13:16]@np.linalg.inv(prior[13:16,13:16]+np.eye(3)/precision)
            correction=np.eye(size)-gain@h;expected=correction@prior@correction.T+(gain@gain.T/precision if precision else 0.)
            actual=np.asarray(fn(cov,k,root,1.,precision)[0]);np.testing.assert_allclose(actual,expected,atol=1e-13,rtol=1e-10)
            samples=samples@transition.T; samples[:,:7]+=rng.standard_normal((count,7))@root.T
            samples+=rng.standard_normal((count,3))@wb.T*diffusion*np.sqrt(dt)
            if precision:samples=samples@correction.T-rng.standard_normal((count,3))@gain.T/np.sqrt(precision)
            np.testing.assert_allclose(np.cov(samples,rowvar=False),actual,atol=1.5e-6,rtol=.04)
            self.assertGreaterEqual(np.linalg.eigvalsh(actual).min(),-1e-12);cov=actual


if __name__=='__main__':unittest.main()
