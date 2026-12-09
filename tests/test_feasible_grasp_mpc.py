"""Arm enclosure, derivatives, convergence accounting and recovery interlocks."""
import json,unittest,tempfile
from pathlib import Path
from unittest.mock import patch
import numpy as np
from scipy.optimize import OptimizeResult
from perception_mpc.paths import CONFIG_DIR,ROOT
from perception_mpc.simulation.experiment import create_episode,run
from perception_mpc.simulation.passage_scene import passage_scene,passage_task
from perception_mpc.controllers.feasible_grasp_mpc import FeasibleGraspNMPC
from perception_mpc.controllers.dropout_pause import DropoutPauseController


class FeasibilityChecks(unittest.TestCase):
    def setUp(self):
        load=lambda name:json.loads((CONFIG_DIR/name).read_text());s=load('passage_study_config.json')
        self.task=passage_task(load('task_config.json'),s)
        m,d,scene,ref,_=create_episode(self.task,scene_config=passage_scene(load('scene_config.json'),.14,s))
        self.q0=d.qpos[:7].copy();self.sensor=load('uncertainty_config.json')
        self.policy=FeasibleGraspNMPC(m,scene,ref,.1,load('nmpc_config.json'),self.sensor,load('belief_mpc_config.json'),
            load('grasp_prediction_config.json'),'calibrated',json.loads((ROOT/s['motion_covariance_model']).read_text()),
            constraint_mode='directional',feasibility_settings=load('feasibility_config.json'))
        self.policy.update_estimate(0.,self.observation())
        cov,_=self.policy.forecast_covariances(self.q0);self.policy.prediction_covariances=cov
        self.policy.clearance_tightening=np.array([self.policy.quantile*np.sqrt(np.linalg.eigvalsh(c).max()) for c in cov])

    def observation(self):return {'joint_position':self.q0.copy(),'joint_velocity':np.zeros(7),'camera_observations':[]}

    def test_delayed_camera_pause_integrates_with_the_full_controller(self):
        sensor={**self.sensor,'camera_delay_s':.3,'process_force_std_n':0.,'dropout_interval_s':[0,0]}
        with tempfile.TemporaryDirectory() as directory:
            result=run({**self.task,'timeout_seconds':.7},Path(directory),controller='belief-grasp-feasible',
                       uncertainty_settings=sensor,scene_config=self.policy.scene,grasp_offset_hand_m=[.01,-.01,.002])
        self.assertGreaterEqual(result['observation_hold_updates'],3)
        self.assertIsNone(result['controller_termination_reason'])
        self.assertEqual(result['optimizer']['failures'],0)
        self.assertFalse(result['completed'])

    def test_mesh_enclosure_in_local_coordinates(self):
        arm=self.policy.arm;m=self.policy.model
        for geom,center,half in zip(arm.geoms,arm.local_centers,arm.halves):
            if int(m.geom_type[geom])!=7:continue  # mjGEOM_MESH
            mesh=m.geom_dataid[geom];start=m.mesh_vertadr[mesh];v=m.mesh_vert[start:start+m.mesh_vertnum[mesh]]
            self.assertLessEqual(float(np.max(np.abs(v-center)-half)),2e-8)
        self.assertEqual(len(arm.geoms),23)
        self.assertTrue(any(x[1]=='link6' for x in arm.labels))

    def test_mesh_plane_clearance_is_conservative_for_every_vertex(self):
        p=self.policy;arm=p.arm;arm.prepare(self.q0,np.zeros((p.n,7)));p.geometry(self.q0)
        centers,rotations,_,_=arm.geometry(False);values,_=arm.constraints(0,with_jacobian=False)
        indexed=np.full(arm.mask.shape,np.nan);indexed[arm.mask]=values
        for g,vertices in enumerate(arm.meshes):
            if vertices is None:continue
            world=vertices@rotations[g].T+centers[g]
            for o in range(len(arm.obstacle_centers)):
                if not arm.mask[g,o]:continue
                n=arm.normals[0,g,o]
                # Minimum signed projection of all actual vertices onto the
                # outward plane must exceed the controller's envelope slack.
                actual=float(np.min((centers[g]-arm.obstacle_centers[o])@n-(world-centers[g])@n)-np.abs(n)@arm.obstacle_halves[o]-arm.margin)
                self.assertLessEqual(indexed[g,o],actual+1e-12)
                self.assertLessEqual(actual-indexed[g,o],1e-5*np.log(len(vertices))+1e-11)

    def test_arm_separating_plane_jacobian(self):
        p=self.policy;arm=p.arm;q=self.q0+np.array([.01,-.01,.01,.02,-.02,.01,-.01])
        arm.prepare(q,np.zeros((p.n,7)));p.geometry(q);values,jac=arm.constraints(0);numeric=np.zeros_like(jac)
        for i in range(7):
            delta=np.eye(7)[i]*1e-6;p.geometry(q+delta);plus=arm.constraints(0)[0];p.geometry(q-delta);minus=arm.constraints(0)[0]
            numeric[:,i]=(plus-minus)/2e-6
        np.testing.assert_allclose(jac,numeric,atol=2e-7,rtol=3e-5)

    def test_dense_problem_jacobian_and_current_posterior_guard(self):
        p=self.policy;p.grasp_filter.x[:]=[.01,-.008,.002]
        evaluate,uref=p.problem(3.6,self.q0);x=uref.ravel()*.1+np.linspace(-.003,.003,uref.size)
        jac=evaluate(x)[3];numeric=np.zeros_like(jac)
        for i in range(len(x)):
            delta=np.eye(len(x))[i]*1e-6;numeric[:,i]=(evaluate(x+delta)[2]-evaluate(x-delta)[2])/2e-6
        np.testing.assert_allclose(jac,numeric,atol=4e-7,rtol=5e-5)
        valid,minimum=p.guard(self.q0,np.zeros((p.n,7)));self.assertTrue(valid)

    def test_recorded_link6_contact_is_detected(self):
        case=json.loads((CONFIG_DIR/'feasibility_regression_case.json').read_text());p=self.policy
        p.geometry(np.array(case['encoder_q']));values,_=p.arm.constraints(with_jacobian=False)
        link6=[v for v,label in zip(values,p.arm.labels) if label[1]=='link6' and label[0]=='arm_obstacle']
        self.assertLess(min(link6),0.)

    def test_iteration_limit_candidate_is_not_reclassified_as_converged(self):
        p=self.policy
        def failed(fun,x,**kwargs):return OptimizeResult(success=False,status=9,nit=40,message='Iteration limit reached',x=np.zeros_like(x),fun=float(fun(np.zeros_like(x))))
        with patch('perception_mpc.controllers.feasible_grasp_mpc.minimize',side_effect=failed):
            command,phase=p.command(.1,self.observation())
        self.assertFalse(p.records[-1]['accepted']);self.assertEqual(p.records[-1]['raw_solver_failures'],2)
        self.assertTrue(p.motion_paused);self.assertEqual(command[7],160)
        self.assertFalse(any(x['solver_converged'] for x in p.records[-1]['attempts']))

    def test_no_validated_recovery_terminates_without_release(self):
        p=self.policy
        def failed(fun,x,**kwargs):return OptimizeResult(success=False,status=9,nit=40,message='limit',x=np.zeros_like(x),fun=float(fun(np.zeros_like(x))))
        with patch('perception_mpc.controllers.feasible_grasp_mpc.minimize',side_effect=failed),patch.object(p,'guard',return_value=(False,-.1)):
            command,phase=p.command(.1,self.observation())
        self.assertTrue(p.terminated);self.assertEqual(p.termination_reason,'no_validated_recovery');self.assertEqual(command[7],160)

    def test_release_requires_position_and_speed_and_times_out(self):
        p=self.policy;p.reference_elapsed=9.
        def solved(evaluate,guess):
            p.last_attempts=[];return OptimizeResult(success=True,status=0,nit=1,message='mock',x=np.zeros_like(guess),fun=0.)
        with patch.object(p,'optimize',side_effect=solved):
            command,phase=p.command(.1,self.observation())
            self.assertEqual(phase,'lower');self.assertEqual(command[7],160);self.assertTrue(p.motion_paused);self.assertTrue(p.held)
            p.command(2.2,self.observation())
        self.assertTrue(p.terminated);self.assertEqual(p.termination_reason,'release_interlock_timeout')

    def test_early_release_window_requires_interlock_and_switches_grasp_model(self):
        p=self.policy;p.reference_elapsed=8.5
        p.filter.position=np.r_[p.scene['target']['position_xy'],p.scene['table']['height']+.05]
        def solved(evaluate,guess):
            p.last_attempts=[];return OptimizeResult(success=True,status=0,nit=1,message='mock',x=np.zeros_like(guess),fun=0.)
        with patch.object(p,'optimize',side_effect=solved),patch.object(p,'update_estimate'):
            command,phase=p.command(.1,self.observation())
        self.assertTrue(p.released);self.assertEqual(phase,'release');self.assertEqual(command[7],255)
        p.update_estimate(.2,self.observation());self.assertFalse(p.held)
        p.reference_elapsed=8.6
        with patch.object(p,'optimize',side_effect=solved),patch.object(p,'update_estimate'):
            command,phase=p.command(.3,self.observation())
        self.assertEqual(phase,'release');self.assertEqual(command[7],255)

    def test_arbitrary_frozen_plane_can_clear_more_than_current_sat_axes(self):
        # Two diagonally separated aligned boxes: x/y SAT gap is 1 m, while a
        # diagonal separating plane gives sqrt(2) m. Do not reject that plane.
        p=self.policy;arm=p.arm
        arm.halves=np.array([[.5,.5,.5]]);arm.mask=np.array([[True,False]])
        arm.obstacle_centers=np.array([[0.,0.,0.],[0.,0.,-10.]])
        arm.obstacle_halves=np.array([[.5,.5,.5],[0,0,0]])
        arm.margin=1.2;arm.meshes=[None]
        geometric=(np.array([[2.,2.,0.]]),np.eye(3)[None,:,:],np.zeros((1,3,7)),np.zeros((1,3,7)))
        normals=np.array([[[1/np.sqrt(2),1/np.sqrt(2),0],[0,0,1]]])
        with patch.object(arm,'geometry',return_value=geometric):
            fresh=arm.constraints(with_jacobian=False)[0]
            frozen=arm.constraints(with_jacobian=False,frozen_normals=normals)[0]
        self.assertLess(fresh[0],0);self.assertGreater(frozen[0],0)

    def test_recovery_forecast_is_recomputed_for_the_selected_motion(self):
        p=self.policy;p.planned_q=None;p.plan[:]=.2
        p.history=[]
        with patch.object(p,'shifted_plan',return_value=np.ones_like(p.plan)*.2),patch.object(p,'guard',side_effect=[(False,-.1),(True,.01)]),patch.object(p,'forecast_covariances',wraps=p.forecast_covariances) as forecast:
            name,plan,minimum=p.recover(self.q0)
        self.assertEqual(name,'hold');self.assertEqual(forecast.call_count,2)
        np.testing.assert_array_equal(plan,np.zeros_like(plan));np.testing.assert_array_equal(p.plan,plan)

    def test_pause_wrapper_freezes_task_clock_during_recovery(self):
        p=self.policy;wrapper=DropoutPauseController(p,{'reacquisition_frames':1})
        wrapper.wall_time=0.;wrapper.task_time=4.;p.motion_paused=True
        observation=self.observation();observation['camera_observations']=[object()]
        def hold(elapsed,obs):p.motion_paused=True;return np.r_[self.q0,160],'transfer'
        with patch.object(p,'command',side_effect=hold):wrapper.command(.1,observation)
        self.assertEqual(wrapper.task_time,4.);self.assertEqual(wrapper.reference_progress(.2),4.)


if __name__=='__main__':unittest.main()
