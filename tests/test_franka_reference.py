"""Optional checks for the published planner adaptation, not performance tests."""
import importlib.util
import json
import unittest
import tempfile
from pathlib import Path
from unittest.mock import patch
import numpy as np

AVAILABLE=importlib.util.find_spec('casadi') is not None and importlib.util.find_spec('mujoco') is not None
if AVAILABLE:
    import casadi as ca
    import mujoco
    from perception_mpc.paths import ROOT,CONFIG_DIR
    from perception_mpc.simulation.experiment import create_episode
    from perception_mpc.simulation.passage_scene import passage_scene,passage_task
    from perception_mpc.benchmarks.franka_output_feedback import FrankaOutputFeedback
    from perception_mpc.benchmarks.author_symbolics import matrix_graph_solver_class
    from perception_mpc.benchmarks.messerer import make_problem,solverOutputFeedbackSMPC,vecToSymm
    from robot_nl_probdef import get_cost_stage,get_cost_terminal,get_constr_state,get_constr_contr
    from ellipsoid_utils import symmToVec
    from perception_mpc.benchmarks.exact_encoder_covariance import exact_encoder_recursion
    from perception_mpc.benchmarks.mapped_hessian import mapped_lagrangian_hessian
    from perception_mpc.experiments.compare_franka_literature import case_metrics,make_report,integration_precheck


@unittest.skipUnless(AVAILABLE,'Optional shared MuJoCo/CasADi runtime required')
class FrankaReferenceChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        load=lambda name:json.loads((CONFIG_DIR/name).read_text());s=load('passage_study_config.json')
        task=passage_task(load('task_config.json'),s)
        m,d,scene,ref,_=create_episode(task,scene_config=passage_scene(load('scene_config.json'),.18,s))
        cls.q=d.qpos[:7].copy();cls.policy=FrankaOutputFeedback(m,scene,ref,.1,load('nmpc_config.json'),load('uncertainty_config.json'),load('belief_mpc_config.json'),
            load('grasp_prediction_config.json'),'calibrated',json.loads((ROOT/s['motion_covariance_model']).read_text()),constraint_mode='directional',reference_settings=load('franka_reference_config.json'))
        cls.definitions=cls.policy.definitions()

    def test_robot_poses_and_cameras_match_mujoco(self):
        p=self.policy
        for q in [self.q,self.q+np.linspace(-.1,.1,7),self.q+np.linspace(.05,-.05,7)]:
            actual=p.geometry(q);mujoco.mj_camlight(p.model,p.data);symbolic=p.fk(q)
            for index,expected in [(0,actual[0]),(1,actual[1]),(2,actual[4])]:
                np.testing.assert_allclose(np.asarray(symbolic[index]).reshape(expected.shape),expected,atol=1e-12)
            for i,name in enumerate(['wrist_rgbd','overview']):
                camera=p.model.camera(name).id
                np.testing.assert_allclose(np.asarray(symbolic[3+2*i]).ravel(),p.data.cam_xpos[camera],atol=1e-12)
                np.testing.assert_allclose(np.asarray(symbolic[4+2*i]),p.data.cam_xmat[camera].reshape(3,3),atol=1e-12)

    def test_mapped_hessian_matches_exact_lagrangian_derivative(self):
        x=ca.MX.sym('test_x',3);p=ca.MX.sym('test_p',2)
        f=ca.sin(x[0])*x[1]**2+ca.exp(x[2]*p[0]);g=ca.vertcat(x[0]*x[2],ca.cos(x[1])+p[1])
        lf=ca.MX.sym('lf');lg=ca.MX.sym('lg',2)
        exact=ca.Function('expected_hessian',[x,p,lf,lg],[ca.triu(ca.hessian(lf*f+ca.dot(lg,g),x)[0])])
        args=([.2,-.3,.5],[.7,-.2],1.3,[.2,-.4])
        for batch in [1,2,8]:
            mapped=mapped_lagrangian_hessian(x,p,f,g,batch)
            np.testing.assert_allclose(np.asarray(mapped(*args)),np.asarray(exact(*args)),atol=1e-12)

    def test_failed_or_incomplete_episodes_are_not_compute_compliant_success(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory=Path(temporary)
            for result in [{'success':False,'numerical_failure':True},{'success':False,'completed':False,'collision':False}]:
                row=case_metrics(result,directory,'nominal',1601,1701,'belief-grasp-author-of',.1)
                self.assertFalse(row['compute_compliant_strict_success']);self.assertFalse(row['task_success'])
                report=make_report([row]);self.assertEqual(report['pairs'],[])
                self.assertEqual(report['summary'][0]['strict_successes'],0)
                self.assertEqual(row['incomplete_no_observed_collision'],result.get('collision') is False)

    def test_unattempted_and_interrupted_cases_are_excluded_from_outcome_summaries(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory=Path(temporary)
            rows=[case_metrics({'benchmark_case_status':status},directory,'nominal',1801,1901,'belief-grasp-author-of',.1)
                  for status in ['not_attempted','interrupted','execution_error']]
            report=make_report(rows)
            self.assertEqual(report['summary'],[]);self.assertEqual(report['pairs'],[])
            self.assertEqual(len(report['unfinished_cases']),3)

    def test_precheck_rejects_feasible_nonconverged_stage_before_heldout_runs(self):
        load=lambda n:json.loads((CONFIG_DIR/n).read_text());p=self.policy
        manifest={'task':{'timeout_seconds':18.},'scene':p.scene,'reference':p.reference_settings,'source_sha256':{},'runtime':{},
                  'predictor':load('grasp_prediction_config.json'),'sensor_base':load('uncertainty_config.json'),'nmpc':p.settings,'risk':p.risk_settings}
        def fake_run(task,directory,**kwargs):
            directory.mkdir(parents=True);(directory/'result.json').write_text(json.dumps({'optimizer':{'failures':1},'collision':False}))
            records=[{'accepted':True,'solver_converged':True,'nlp_constraint_violation':0.,'minimum_augmented_covariance_eigenvalue':0.,'generic_author_covariance_residual':0.} for _ in range(5)]
            records[2].update(accepted=False,solver_converged=False)
            (directory/'author_optimizer.json').write_text(json.dumps(records))
        with tempfile.TemporaryDirectory() as temporary,patch('perception_mpc.experiments.compare_franka_literature.run',side_effect=fake_run):
            output=Path(temporary)/'study'
            with self.assertRaisesRegex(RuntimeError,'held-out comparison has not started'):integration_precheck(output,manifest,{})
            self.assertFalse(output.exists());self.assertTrue((Path(temporary)/'study_precheck/episode/result.json').exists())

    def test_full_task_gate_rejects_short_converged_commands_without_task_success(self):
        load=lambda n:json.loads((CONFIG_DIR/n).read_text());p=self.policy
        manifest={'settings':{'require_full_task_precheck':True},'task':{'timeout_seconds':18.},'scene':p.scene,
                  'reference':p.reference_settings,'source_sha256':{},'runtime':{},'predictor':load('grasp_prediction_config.json'),
                  'sensor_base':load('uncertainty_config.json'),'nmpc':p.settings,'risk':p.risk_settings}
        def fake_run(task,directory,**kwargs):
            self.assertEqual(task['timeout_seconds'],18.)
            directory.mkdir(parents=True);(directory/'result.json').write_text(json.dumps({'success':False,'optimizer':{'failures':0},'collision':False}))
            records=[{'accepted':True,'solver_converged':True,'nlp_constraint_violation':0.,'minimum_augmented_covariance_eigenvalue':0.,'generic_author_covariance_residual':0.} for _ in range(5)]
            (directory/'author_optimizer.json').write_text(json.dumps(records))
        with tempfile.TemporaryDirectory() as temporary,patch('perception_mpc.experiments.compare_franka_literature.run',side_effect=fake_run):
            output=Path(temporary)/'study'
            with self.assertRaisesRegex(RuntimeError,'held-out comparison has not started'):integration_precheck(output,manifest,{})
            self.assertFalse(output.exists())

    def test_symbolic_object_jacobian_matches_robot_and_grasp(self):
        p=self.policy;x=ca.SX.sym('test_state',10);point,r,*_=p.fk(x[:7]);obj=point+r@x[7:]
        derivative=ca.Function('object_derivative',[x],[ca.jacobian(obj,x)])
        state=np.r_[self.q,[.012,-.008,.002]];analytic=np.asarray(derivative(state));numeric=np.zeros((3,10))
        value=ca.Function('object_position',[x],[obj])
        for i in range(10):
            delta=np.eye(10)[i]*1e-6;numeric[:,i]=(np.asarray(value(state+delta))-np.asarray(value(state-delta))).ravel()/2e-6
        np.testing.assert_allclose(analytic,numeric,atol=1e-9)

    def test_matrix_graph_preserves_original_author_covariance_recursion(self):
        params,dynamics,measurement,_=make_problem();args=(dynamics,measurement,get_cost_stage(params),get_cost_terminal(params),params)
        kwargs=dict(constr_state=get_constr_state(params),constr_contr=get_constr_contr(params))
        original=solverOutputFeedbackSMPC(*args,**kwargs);adapted=matrix_graph_solver_class()(*args,**kwargs)
        rng=np.random.default_rng(4);a=rng.normal(size=(6,6));sigma=a@a.T*.001
        vector=np.asarray(symmToVec(sigma)).ravel();gain=rng.normal(size=6)*.02;x=params['x0bar'];u=[.1,-.1];xp=np.asarray(dynamics(x,u,0,0)).ravel()
        for a,b in zip(original.dyn_unc(vector,gain,x,u,xp,0),adapted.dyn_unc(vector,gain,x,u,xp,0)):
            np.testing.assert_allclose(np.asarray(a),np.asarray(b),atol=1e-11,rtol=1e-10)
        for name in ['__init__','create_solver','solve','set_value_P0']:
            self.assertIs(getattr(type(adapted),name).__code__,getattr(solverOutputFeedbackSMPC,name).__code__)

    def test_mean_task_cost_matches_existing_controller(self):
        p=self.policy
        if p.last_elapsed is None:p.update_estimate(0.,{'joint_position':self.q,'joint_velocity':np.zeros(7),'camera_observations':[]})
        p.grasp_filter.x[:]=[.004,-.003,.001];p.prediction_covariances=p.forecast_covariances(self.q)[0]
        p.clearance_tightening=np.zeros(p.n);evaluate,_=p.problem(0.,self.q)
        velocity=np.linspace(-.01,.01,p.n*7).reshape(p.n,7);qs=self.q+p.dt*np.cumsum(velocity,axis=0)
        refs=np.array([p.reference.command(k*p.dt,{'joint_position':self.q,'joint_velocity':np.zeros(7)})[0][:7] for k in range(p.n+1)])
        urefs=np.diff(refs,axis=0)/p.dt;pars=np.zeros((63,p.n+1));pars[:7]=refs.T;pars[7:14]=np.vstack([urefs,urefs[-1]]).T
        states=np.column_stack([np.r_[q,p.grasp_filter.x] for q in np.vstack([self.q,qs])]);_,_,_,stage,terminal,*_=self.definitions
        cost=sum(float(stage(states[:,k],velocity[k],np.zeros(153),[],[],pars[:,k])) for k in range(p.n))
        cost+=float(terminal(states[:,-1],np.zeros(55),[],[],pars[:,-1]))
        cost-=float(stage(states[:,0],urefs[0],np.zeros(153),[],[],pars[:,0]))
        self.assertAlmostEqual(cost,evaluate(velocity.ravel())[0],places=9)

    def test_matrix_graph_native_nlp_matches_original_author(self):
        params,dynamics,measurement,_=make_problem();args=(dynamics,measurement,get_cost_stage(params),get_cost_terminal(params),params)
        kwargs=dict(constr_state=get_constr_state(params),constr_contr=get_constr_contr(params))
        values=[]
        for kind in [solverOutputFeedbackSMPC,matrix_graph_solver_class()]:
            solver=kind(*args,**kwargs);solver.create_solver();solver.set_value_x0(params['x0bar']);solver.set_value_P0(params['P0bar'])
            solver.set_initial_guess_primal(np.repeat(params['x0bar'][:,None],params['N']+1,axis=1),np.zeros((2,params['N'])),K_fb=.1,
                                           beta=np.full(int(solver.beta.numel()),.001))
            values.append([np.asarray(solver.solver.get_function(name)(solver.init_guess,solver.pars_val)) for name in ['nlp_f','nlp_g']])
        for original,adapted in zip(*values):np.testing.assert_allclose(original,adapted,atol=1e-10,rtol=1e-10)

    def test_exact_encoder_specialization_matches_generic_author_recursion(self):
        params,dynamics,measurement,stage,terminal,hx,hu,_=self.definitions
        generic=matrix_graph_solver_class()(dynamics,measurement,stage,terminal,params,constr_state=hx,constr_contr=hu).dyn_unc
        fast=exact_encoder_recursion(dynamics,measurement,params);rng=np.random.default_rng(17)
        root=rng.normal(size=(20,13))*.003;root[10:17]=0.;sigma=root@root.T
        par=np.zeros(63);par[:7]=self.q;par[14:]=(np.eye(7)*.001).reshape(-1,order='F')
        state=np.r_[self.q,[.01,-.008,.001]];gain=rng.normal(size=70)*.1
        for k in range(4):
            u=rng.normal(size=7)*.01;next_=dynamics(state,u,np.zeros(10),par)
            a=generic(symmToVec(sigma),gain,state,u,next_,par);b=fast(symmToVec(sigma),gain,state,u,next_,par)
            for original,specialized in zip(a,b):np.testing.assert_allclose(np.asarray(original),np.asarray(specialized),atol=1e-10,rtol=1e-9)
            sigma=np.asarray(ca.evalf(vecToSymm(b[0],20)));state=np.asarray(next_).ravel()
            np.testing.assert_allclose(sigma[10:17],0.,atol=1e-14)

    def test_measurement_model_uses_public_geometry_and_is_finite(self):
        p=self.policy;_,d,h,*_=self.definitions;x=np.r_[self.q,[.01,-.01,.001]];par=np.zeros(63)
        expected=np.r_[self.q,np.asarray(p.fk(self.q)[0]).ravel()+np.asarray(p.fk(self.q)[1])@x[7:]]
        np.testing.assert_allclose(np.asarray(h(x,np.zeros(10),par)).ravel(),expected,atol=1e-12)
        self.assertTrue(np.isfinite(np.asarray(h(x,np.ones(10),par))).all())
        np.testing.assert_allclose(np.asarray(d(x,np.zeros(7),np.zeros(10),par)).ravel(),x,atol=1e-12)

    def test_reference_deterministic_geometry_matches_shared_problem(self):
        p=self.policy
        if p.last_elapsed is None:p.update_estimate(0.,{'joint_position':self.q,'joint_velocity':np.zeros(7),'camera_observations':[]})
        p.prediction_covariances=p.forecast_covariances(self.q)[0];p.clearance_tightening=np.zeros(p.n)
        evaluate,_=p.problem(0.,self.q);_,_,_,_,_,hx,_,hard=self.definitions
        state=np.r_[self.q,p.grasp_filter.x];par=np.zeros(63)
        values=evaluate(np.zeros(p.n*7))[2].reshape(p.n,-1)
        for row in values:np.testing.assert_allclose(row,-np.asarray(hard(state,par)).ravel(),atol=1e-12)
        self.assertEqual(hx.size1_out(0),3)

    def test_condensation_preserves_author_constraints_and_positive_covariance(self):
        p=self.policy;p.reference_settings['jit']=False
        if p.backend is None:p.build_backend()
        backend=p.backend;params=np.zeros((63,p.n+1));params[:7]=self.q[:,None];params[14:]=(np.eye(7)*1e-4).reshape(-1,order='F')[:,None]
        p0=np.diag([0.]*7+[.012**2,.012**2,.003**2]);x0=np.r_[self.q,np.zeros(3)]
        backend.set_value_par(params);backend.set_value_x0(x0);backend.set_value_P0(p0)
        pars=ca.vertcat(backend.pars_val,x0,symmToVec(backend.Sigma0_val));z=np.zeros(p.n*7+70*(p.n-1));z[:p.n*7]=np.linspace(-.001,.001,p.n*7)
        z[p.n*7:]=np.random.default_rng(11).normal(0,.1,len(z)-p.n*7)
        full=backend.project_expand(z,pars);g=np.asarray(backend.project_constraints(full,backend.pars_val)).ravel()
        violation=np.max(np.r_[np.asarray(backend.lbg)-g,g-backend.ubg]);self.assertLessEqual(violation,1e-10)
        self.assertAlmostEqual(float(backend.project_condensed_objective(z,pars)),float(backend.project_objective(full,backend.pars_val)),places=9)
        X,U,Sigma,K,_=backend.project_solution(full,backend.pars_val)
        for k in range(p.n):
            generic=backend.project_generic_covariance(Sigma[:,k],K[:,k],X[:,k],U[:,k],X[:,k+1],params[:,k])[0]
            np.testing.assert_allclose(np.asarray(generic),np.asarray(Sigma[:,k+1]),atol=1e-11,rtol=1e-9)
        for i in range(p.n+1):self.assertGreaterEqual(float(np.linalg.eigvalsh(np.asarray(ca.evalf(vecToSymm(Sigma[:,i],20)))).min()),-1e-12)
        gradient=np.asarray(backend.project_condensed_gradient(z,pars)).ravel()
        for i in [0,6,20,42,91]:
            step=np.eye(len(z))[i]*1e-5
            plus=float(backend.project_condensed_objective(z+step,pars));minus=float(backend.project_condensed_objective(z-step,pars))
            self.assertAlmostEqual(gradient[i],(plus-minus)/2e-5,delta=2e-5)

    def test_explicit_variance_slacks_preserve_author_objective_and_bounds(self):
        import copy
        p=copy.copy(self.policy);p.reference_settings={**p.reference_settings,'jit':False,'variance_slacks':'explicit','hessian_approximation':'limited-memory'}
        p.backend=None;p.build_backend();backend=p.backend
        parameters=np.zeros((63,p.n+1));parameters[:7]=self.q[:,None];parameters[14:]=(np.eye(7)*1e-4).reshape(-1,order='F')[:,None]
        x0=np.r_[self.q,np.zeros(3)];p0=np.diag([0.]*7+[.012**2,.012**2,.003**2])
        backend.set_value_par(parameters);backend.set_value_x0(x0);backend.set_value_P0(p0)
        pars=ca.vertcat(backend.pars_val,x0,symmToVec(backend.Sigma0_val));base=np.zeros(p.n*7+70*(p.n-1))
        base[p.n*7:]=np.random.default_rng(27).normal(0,.1,len(base)-p.n*7)
        beta=np.asarray(backend.project_initial_slacks(base,pars)).ravel()
        self.assertEqual(backend.project_slack_count,14*(p.n-1)+3*p.n)
        self.assertTrue(np.all(beta>=p.reference_settings['variance_floor']))
        for extra in [0.,1e-5]:
            z=np.r_[base,beta+extra];full=backend.project_expand(z,pars)
            self.assertAlmostEqual(float(backend.project_condensed_objective(z,pars)),float(backend.project_objective(full,backend.pars_val)),places=9)
            constraints=np.asarray(backend.project_condensed_constraints(z,pars)).ravel()
            self.assertLessEqual(constraints[-len(beta):].max(),1e-12)
            values=np.asarray(backend.project_constraints(full,backend.pars_val)).ravel()
            self.assertLessEqual(np.max(np.r_[np.asarray(backend.lbg)-values,values-backend.ubg]),1e-10)
        z=np.r_[base,beta*.5];constraints=np.asarray(backend.project_condensed_constraints(z,pars)).ravel()
        self.assertGreater(constraints[-len(beta):].max(),0.)
        self.assertTrue(np.all(np.isfinite(backend.project_lower_bounds[-len(beta):])))

    def test_regularized_variance_is_feasible_and_conservative_for_author_penalties(self):
        import copy
        p=copy.copy(self.policy);p.reference_settings={**p.reference_settings,'jit':False,'variance_slacks':'regularized','variance_floor':1e-6,'hessian_approximation':'limited-memory'}
        p.backend=None;p.build_backend();b=p.backend
        parameters=np.zeros((63,p.n+1));parameters[:7]=self.q[:,None];parameters[14:]=(np.eye(7)*1e-4).reshape(-1,order='F')[:,None]
        x0=np.r_[self.q,np.zeros(3)];p0=np.diag([0.]*7+[.012**2,.012**2,.003**2])
        b.set_value_par(parameters);b.set_value_x0(x0);b.set_value_P0(p0)
        pars=ca.vertcat(b.pars_val,x0,symmToVec(b.Sigma0_val));z=np.zeros(p.n*7+70*(p.n-1));z[p.n*7:]=.02
        full=b.project_expand(z,pars);floor=p.reference_settings['variance_floor'];count=14*(p.n-1)+3*p.n
        minimal=np.asarray(b.project_initial_slacks(z,pars)).ravel();regularized=np.asarray(full[-count:]).ravel()
        self.assertTrue(np.all(regularized>=minimal-1e-15));self.assertTrue(np.all(regularized<=minimal+floor+1e-15))
        minimum_full=ca.DM(full);minimum_full[-count:]=minimal
        self.assertGreaterEqual(float(b.project_objective(full,b.pars_val))+1e-10,float(b.project_objective(minimum_full,b.pars_val)))
        self.assertAlmostEqual(float(b.project_condensed_objective(z,pars)),float(b.project_objective(full,b.pars_val)),places=9)
        values=np.asarray(b.project_constraints(full,b.pars_val)).ravel()
        self.assertLessEqual(np.max(np.r_[np.asarray(b.lbg)-values,values-b.ubg]),1e-10)


if __name__=='__main__':unittest.main()
