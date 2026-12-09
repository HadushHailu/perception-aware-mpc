"""Optional reference-equivalence and literature-adapter checks."""
import importlib.util
import unittest
import numpy as np

AVAILABLE=importlib.util.find_spec('casadi') is not None
if AVAILABLE:
    import casadi as ca
    from perception_mpc.benchmarks.messerer import (make_problem,make_solver,reset_solver,run_episode,
        episode_metrics,verify_vendor,position_variance)
    from simulate_closed_loop import simulate_closed_loop
    from perception_mpc.experiments.compare_messerer import summarize


@unittest.skipUnless(AVAILABLE,'Optional isolated CasADi literature environment required')
class MessererBenchmarkChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.params,cls.dynamics,cls.measurement,cls.ekf=make_problem()
        p=cls.params;cls.initial=(np.repeat(p['x0bar'][:,None],p['N']+1,axis=1),np.zeros((p['nu'],p['N'])))

    def test_pinned_author_sources_are_unmodified(self):
        self.assertEqual(verify_vendor()['commit'],'6c94ee56a0cfd0b7195c8e2d9e6c948b9a8ff87e')

    def test_original_problem_parameters_and_sensing(self):
        p=self.params
        self.assertEqual((p['N'],p['T']),(10,3))
        np.testing.assert_array_equal(p['x0bar'],[4,2,np.pi])
        for y in [0.,2.,-2.]:
            x=np.array([4.,y,np.pi]);v=np.array([1.,0.,0.])
            actual=np.asarray(self.measurement(x,v,0)).ravel()-x
            np.testing.assert_allclose(actual,[.01*(1+10*(np.sqrt(y*y+.0001)-.01)),0,0],atol=1e-12)

    def test_directional_and_position_spectral_projection(self):
        for block in [np.diag([.01,.04]),np.array([[.04,.012],[.012,.02]])]:
            full=np.eye(3)*100.;full[:2,:2]=block
            self.assertAlmostEqual(float(position_variance(ca.DM(full),'directional')),block[0,0])
            self.assertAlmostEqual(float(position_variance(ca.DM(full),'spectral_xy')),np.linalg.eigvalsh(block)[-1])

    def test_closed_loop_matches_original_simulator(self):
        p=self.params;rng=np.random.default_rng(0);steps=3
        draws={'initial':rng.standard_normal(3).tolist(),'process':rng.standard_normal((steps,3)).tolist(),
               'measurement':rng.standard_normal((steps,3)).tolist()}
        for method in ['author_nominal','author_output_feedback']:
            solver=make_solver(method,p,self.dynamics,self.measurement)
            reset_solver(solver,p,self.initial)
            actual=run_episode(solver,p,self.dynamics,self.measurement,self.ekf,draws,steps)
            reset_solver(solver,p,self.initial)
            ref=simulate_closed_loop(steps,solver,self.dynamics,self.measurement,self.ekf,p,
                W=np.asarray(draws['process']).T,V=np.asarray(draws['measurement']).T,w0=np.asarray(draws['initial']))
            self.assertEqual(actual['status'],'complete');self.assertEqual(ref[-1],'success')
            np.testing.assert_allclose(actual['states'],ref[0].T,atol=1e-10)
            np.testing.assert_allclose(actual['controls'],ref[1].T,atol=1e-10)
            np.testing.assert_allclose(actual['estimates'],ref[2].T,atol=1e-10)
            np.testing.assert_allclose(actual['covariances'],ref[3],atol=1e-12)

    def test_transfers_keep_original_objective_and_constraints(self):
        p=self.params;base=make_solver('author_output_feedback',p,self.dynamics,self.measurement)
        reset_solver(base,p,self.initial);z=base.init_guess
        original_f=float(base.solver.get_function('nlp_f')(z,0));original_g=np.asarray(base.solver.get_function('nlp_g')(z,0)).ravel()
        for method in ['of_project_spectral_xy','of_project_directional']:
            candidate=make_solver(method,p,self.dynamics,self.measurement)
            reset_solver(candidate,p,self.initial)
            self.assertAlmostEqual(float(candidate.solver.get_function('nlp_f')(candidate.init_guess,0)),original_f)
            g=np.asarray(candidate.solver.get_function('nlp_g')(candidate.init_guess,0)).ravel()
            self.assertEqual(len(g),len(original_g)+p['N']);np.testing.assert_allclose(g[:len(original_g)],original_g)
            self.assertTrue(np.isfinite(g).all())

    def test_accepted_transfer_plans_satisfy_logged_chance_constraints(self):
        p=self.params;rng=np.random.default_rng(1)
        draws={'initial':rng.standard_normal(3).tolist(),'process':rng.standard_normal((2,3)).tolist(),
               'measurement':rng.standard_normal((2,3)).tolist()}
        solver=make_solver('of_project_directional',p,self.dynamics,self.measurement)
        reset_solver(solver,p,self.initial)
        episode=run_episode(solver,p,self.dynamics,self.measurement,self.ekf,draws,2)
        self.assertEqual(episode['status'],'complete')
        for record in episode['solves']:
            self.assertEqual(len(record['predicted_chance_slack_m']),p['N'])
            self.assertGreaterEqual(min(record['predicted_chance_slack_m']),-1e-6)

    def test_failure_is_not_safe_completion_or_low_completed_cost(self):
        p=self.params
        episode={'status':'solver_failed','states':[p['x0bar'].tolist()],'estimates':[p['x0bar'].tolist()],
                 'controls':[],'solves':[]}
        metrics=episode_metrics(episode,p,20)
        self.assertFalse(metrics['safe_completed']);self.assertIsNone(metrics['task_cost'])
        report=summarize([{'method':'author_output_feedback','seed':1,**metrics}])
        self.assertEqual(report['summary'][0]['incomplete_physical_outcomes'],1)
        self.assertEqual(report['summary'][0]['safe_completed'],0)
        self.assertIsNone(report['summary'][0]['task_cost_mean_completed'])


if __name__=='__main__':unittest.main()
