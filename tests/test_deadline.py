"""Deadline admission, one-worker causality, and real paced-physics checks."""
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
import numpy as np

from perception_mpc.controllers.deadline import DeadlineController,admission
from perception_mpc.paths import CONFIG_DIR
from perception_mpc.simulation.experiment import run
from perception_mpc.simulation.replay import RecordedEpisode
from perception_mpc.analysis.episode_score import score_episode


class GatedPolicy:
    times=np.array([0.,10.]);q=np.zeros((2,7))
    def __init__(self):self.gate=threading.Event();self.commands=[];self.observed=[];self.records=[]
    def command(self,elapsed,observation):
        self.commands.append(elapsed);self.gate.wait(timeout=2.)
        return np.r_[observation['joint_position']+.01,255.],'release'
    def observe_only(self,elapsed,observation):self.observed.append(elapsed)


class DeadlineChecks(unittest.TestCase):
    def test_admission_has_exact_deadline_and_separate_stale_check(self):
        self.assertEqual(admission(1.,1.1,1.1,.1,.12),'eligible')
        self.assertEqual(admission(1.,1.10001,1.11,.1,.12),'late')
        self.assertEqual(admission(1.,1.05,1.121,.1,.12),'stale')

    def test_busy_worker_buffers_data_and_late_release_cannot_apply(self):
        policy=GatedPolicy();initial=np.r_[np.zeros(7),160.]
        runner=DeadlineController(policy,.1,initial,'lift',dict(budget_s=.02,max_plan_age_s=.04))
        observation=dict(joint_position=np.zeros(7),joint_velocity=np.zeros(7))
        try:
            runner.command(0.,observation);runner.command(.1,observation);runner.command(.2,observation)
            self.assertEqual(len(runner.jobs),1)
            time.sleep(.04);policy.gate.set();runner.future.result(timeout=1.)
            command,phase=runner.command(.3,observation)
            np.testing.assert_array_equal(command,initial);self.assertEqual(phase,'lift')
            self.assertEqual(runner.reference_elapsed,0.);self.assertEqual(runner.jobs[0]['outcome'],'late')
            runner.future.result(timeout=1.)
            self.assertEqual(policy.observed,[.1,.2]);self.assertEqual(policy.commands,[0.,.3])
        finally:policy.gate.set();runner.close(.3)

    def test_timely_completion_advances_only_on_application(self):
        policy=GatedPolicy();policy.gate.set();runner=DeadlineController(policy,.1,np.r_[np.zeros(7),160.],'lift',dict(budget_s=1.,max_plan_age_s=1.))
        observation=dict(joint_position=np.zeros(7),joint_velocity=np.zeros(7))
        try:
            runner.command(0.,observation);runner.future.result(timeout=1.)
            self.assertEqual(runner.reference_elapsed,0.)
            command,phase=runner.command(.1,observation)
            self.assertIsNone(runner.jobs[0]['application_wall_s'])
            runner.mark_applied(.1)
            self.assertGreaterEqual(runner.jobs[0]['application_wall_s'],runner.jobs[0]['collection_wall_s'])
            self.assertEqual(phase,'release');self.assertEqual(command[-1],255.)
            self.assertAlmostEqual(runner.reference_elapsed,.1);self.assertEqual(runner.jobs[0]['outcome'],'applied')
        finally:runner.close(.1)

    def test_paced_physics_continues_during_overdue_planning(self):
        task=json.loads((CONFIG_DIR/'task_config.json').read_text());task['timeout_seconds']=.6
        sensor=json.loads((CONFIG_DIR/'uncertainty_config.json').read_text());sensor.update(camera_delay_s=.1,dropout_interval_s=[0,0],process_force_std_n=0.)
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder);start=time.perf_counter()
            result=run(task,path,controller='belief-grasp-directional',uncertainty_settings=sensor,record=True,
                deadline_settings=dict(budget_s=.05,max_plan_age_s=.07,injected_delay_s=.15))
            self.assertGreaterEqual(time.perf_counter()-start,.6)
            self.assertAlmostEqual(result['duration_s'],.6);self.assertFalse(result['completed'])
            self.assertEqual(result['reference_progress_s'],0.);self.assertGreater(result['execution']['deadline_misses'],0)
            self.assertEqual(result['execution']['applied_jobs'],0);self.assertEqual(result['invalid_capture_motion'],0)
            episode=RecordedEpisode(path/'recording');self.assertTrue(episode.audit()['passed'])
            self.assertTrue(episode.metadata['execution_regime'].startswith('deadline-aware'))
            episode.restore(-1);self.assertTrue(episode.data.eq_active[episode.model.equality('transport_grasp').id])
            score=score_episode(path);self.assertIsNone(score['offline_compute_budget_compliant_task_success'])
            self.assertFalse(score['deadline_compliant_task_success']);self.assertGreater(score['planning_deadline_misses'],0)
            self.assertAlmostEqual(score['fault_exposure']['maximum_delivered_age_s'],.1)
            self.assertFalse(score['fault_exposure']['dropout']['schedule_active'])
            self.assertIsNone(score['fault_exposure']['dropout']['arrival_window_completed'])
            self.assertIn('planning_deadline_miss',score['failure_reasons'])

    def test_offline_success_is_not_reported_as_deadline_success(self):
        task=json.loads((CONFIG_DIR/'task_config.json').read_text());task['timeout_seconds']=.1
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder);run(task,path)
            score=score_episode(path);self.assertEqual(score['execution_mode'],'offline')
            self.assertIsNone(score['deadline_compliant_task_success']);self.assertIsNone(score['planning_deadline_misses'])

    def test_physical_success_solver_failure_and_deadline_failure_are_separate(self):
        task=json.loads((CONFIG_DIR/'task_config.json').read_text());task['timeout_seconds']=.1
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder);result=run(task,path)
            result.update(completed=True,placed=True,collision=False,success=False,execution={'mode':'deadline'})
            (path/'result.json').write_text(json.dumps(result))
            (path/'optimizer.json').write_text(json.dumps([{'accepted':False,'solve_s':.2}]))
            (path/'deadline_jobs.json').write_text(json.dumps([{'deadline_missed':True,'outcome':'late','latency_s':.2}]))
            score=score_episode(path)
            self.assertTrue(score['physical_task_success']);self.assertFalse(score['optimizer_reliability_success'])
            self.assertFalse(score['deadline_compliant_task_success']);self.assertEqual(score['optimizer_rejections'],1)


if __name__=='__main__':unittest.main()
