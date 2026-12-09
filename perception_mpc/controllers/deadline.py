"""Single-worker deadline execution. No plant state or hidden faults enter worker.

One in-flight job; observations buffer for chronological estimator catch-up.
Late/stale/numerically rejected plans never change the applied target or release.
This is a wall-paced software experiment, not a hard real-time safety controller.
"""
from concurrent.futures import ThreadPoolExecutor
import copy
import time
from types import SimpleNamespace
import numpy as np


class RecordCursor:
    def __init__(self,count=0,last=None):self.count=count;self.last=last or {}
    def __len__(self):return self.count
    def __getitem__(self,index):
        if index not in [-1,self.count-1] or not self.count:raise IndexError(index)
        return self.last


def admission(dispatch,completion,now,budget,max_age):
    """Pure acceptance rule, independently testable with a deterministic clock."""
    if completion-dispatch>budget+1e-10:return 'late'
    if now-dispatch>max_age+1e-10:return 'stale'
    return 'eligible'


class DeadlineController:
    def __init__(self,controller,period,initial_command,initial_phase,settings):
        self.controller=controller;self.period=period;self.settings=dict(settings)
        self.budget=float(settings.get('budget_s',period));self.max_age=float(settings.get('max_plan_age_s',period+.02))
        self.injected_delay=float(settings.get('injected_delay_s',0.));self.jitter=float(settings.get('application_jitter_tolerance_s',.002))
        if any(not np.isfinite(x) or x<=0 for x in [period,self.budget,self.max_age]):raise ValueError('Invalid deadline/age/period')
        if any(not np.isfinite(x) or x<0 for x in [self.injected_delay,self.jitter]):raise ValueError('Invalid injected delay/jitter tolerance')
        self.executor=ThreadPoolExecutor(max_workers=1,thread_name_prefix='mpc-planner');self.future=None;self.pending=None;self.buffer=[]
        self.last_command=np.array(initial_command,copy=True);self.last_phase=initial_phase;self.reference_elapsed=0.
        self.epoch=None;self.closed=False;self.terminated=False;self.error=None;self.jobs=[];self.execution_records=[];self.pause_records=[]
        self.observation_paused=False;self.valid_frames=0;self.required=getattr(controller,'required',1)
        self._filter=SimpleNamespace(initialized=False,position=np.zeros(3),P=np.eye(3));self.estimate_time_s=None
        self._records=RecordCursor();self._joint_records=RecordCursor();self.maximum_wall_lag_s=0.;self.shutdown_wait_s=0.
        self.selected_job=None

    def __getattr__(self,name):return getattr(self.controller,name)
    @property
    def filter(self):return getattr(self.controller,'filter',self._filter) if self.closed else self._filter
    @property
    def records(self):return getattr(self.controller,'records',[]) if self.closed else self._records
    @property
    def joint_records(self):return getattr(self.controller,'joint_records',[]) if self.closed else self._joint_records

    def reference_progress(self,elapsed):return min(self.reference_elapsed,float(self.times[-1]))
    def finished_at(self,elapsed):return self.reference_progress(elapsed)>=self.times[-1]-1e-8

    def _context(self,packet):
        policy=self.controller;elapsed=packet['elapsed'];reference=packet['reference']
        if hasattr(policy,'observe_only'):
            policy.task_time=reference;policy.wall_time=elapsed
            policy.last_command=packet['applied_command'].copy();policy.last_phase=packet['applied_phase'];policy.executed_phase=packet['applied_phase']
            policy.paused=packet['paused_before'];policy.valid_frames=packet['valid_before']
        else:policy.reference_elapsed=reference

    def _solve(self,batch):
        if self.injected_delay:time.sleep(self.injected_delay)
        policy=self.controller
        for packet in batch[:-1]:
            self._context(packet)
            if hasattr(policy,'observe_only'):policy.observe_only(packet['elapsed'],packet['observation'])
            elif hasattr(policy,'update_estimate'):policy.update_estimate(packet['elapsed'],packet['observation'])
        packet=batch[-1];self._context(packet);started=time.perf_counter()
        # Encoder-only NMPC/scripted controllers use supplied reference time.
        elapsed=packet['elapsed'] if hasattr(policy,'observe_only') else packet['reference']
        command,phase=policy.command(elapsed,packet['observation']);command_s=time.perf_counter()-started
        records=getattr(policy,'records',[]);last=records[-1] if records else {}
        if records:last.update(time_s=packet['elapsed'],reference_time_s=packet['reference'])
        accepted=last.get('accepted') is not False
        estimate=getattr(policy,'filter',None);snapshot=None
        if estimate is not None and estimate.initialized:snapshot=SimpleNamespace(initialized=True,position=estimate.position.copy(),P=estimate.P.copy())
        joint=getattr(policy,'joint_records',[])
        result=dict(command=np.array(command,copy=True),phase=phase,numerically_accepted=accepted,
            command_s=command_s,filter=snapshot,estimate_time_s=packet['elapsed'],terminated=bool(getattr(policy,'terminated',False)),
            paused=bool(getattr(policy,'paused',False) or getattr(policy,'motion_paused',False)),
            records=RecordCursor(len(records),copy.deepcopy(last)),
            joint_records=RecordCursor(len(joint),{'time_s':joint[-1].get('time_s')} if joint else {}),
            caught_up_updates=len(batch)-1,completion=time.perf_counter())
        return result

    def _collect(self,elapsed,now,episode_ended=False):
        job=self.pending
        try:
            result=self.future.result();completion=result['completion']
            self._records=result['records'];self._joint_records=result['joint_records']
            if result['filter'] is not None:self._filter=result['filter'];self.estimate_time_s=result['estimate_time_s']
            self.terminated=result['terminated']
            verdict=admission(job['dispatch'],completion,now,self.budget,self.max_age)
            if episode_ended:verdict='episode_ended'
            elif verdict=='eligible' and (self.observation_paused or result['paused']):verdict='observation_hold'
            elif verdict=='eligible' and not result['numerically_accepted']:verdict='numerical_rejection'
            elif verdict=='eligible' and result['terminated']:verdict='controller_terminated'
            if verdict=='eligible':
                self.last_command=result['command'];self.last_phase=result['phase']
                self.reference_elapsed=min(job['reference_time_s']+self.period,float(self.times[-1]))
                self.selected_job=job
                verdict='applied'
            job.update(completion_wall_s=completion-self.epoch,latency_s=completion-job['dispatch'],worker_command_s=result['command_s'],
                numerically_accepted=result['numerically_accepted'],caught_up_updates=result['caught_up_updates'],
                deadline_missed=completion-job['dispatch']>self.budget+1e-10,outcome=verdict,
                collection_simulation_time_s=elapsed,snapshot_wall_age_s=now-job['dispatch'],
                collection_wall_s=now-self.epoch,application_wall_s=None,application_deadline_met=None)
        except Exception as error:
            verdict='worker_exception';self.error=repr(error);self.terminated=True
            job.update(outcome=verdict,exception=self.error,deadline_missed=now-job['dispatch']>self.budget)
        job.pop('dispatch');self.future=None;self.pending=None
        return verdict

    def command(self,elapsed,observation):
        now=time.perf_counter()
        if self.epoch is None:self.epoch=now-elapsed
        before=self.observation_paused;valid_before=self.valid_frames
        if 'camera_observations' in observation:
            visible=any(o is not None for o in observation['camera_observations'])
            if not visible:self.observation_paused=True;self.valid_frames=0
            elif self.observation_paused:
                self.valid_frames+=1
                if self.valid_frames>=self.required:self.observation_paused=False
        else:visible=None
        verdict='bootstrap_hold' if not self.jobs else 'busy_hold'
        if self.future is not None and self.future.done():verdict=self._collect(elapsed,now)
        if self.observation_paused and verdict!='worker_exception':verdict='observation_hold'
        packet=dict(elapsed=elapsed,reference=self.reference_elapsed,observation=copy.deepcopy(observation),
                    applied_command=self.last_command.copy(),applied_phase=self.last_phase,paused_before=before,valid_before=valid_before)
        self.buffer.append(packet)
        if self.future is None and not self.terminated and not self.finished_at(elapsed):
            batch=self.buffer;self.buffer=[];dispatch=time.perf_counter()
            self.pending=dict(job_id=len(self.jobs),snapshot_time_s=elapsed,reference_time_s=self.reference_elapsed,
                dispatch_wall_s=dispatch-self.epoch,dispatch=dispatch,buffered_updates=len(batch),outcome='in_flight')
            self.jobs.append(self.pending);self.future=self.executor.submit(self._solve,batch)
        self.execution_records.append(dict(time_s=elapsed,wall_time_s=now-self.epoch,outcome=verdict,
            reference_time_s=self.reference_elapsed,applied_phase=self.last_phase,command=self.last_command.tolist(),
            observation_paused=self.observation_paused,worker_busy=self.future is not None,
            estimate_time_s=self.estimate_time_s,buffered_observation_updates=len(self.buffer)))
        self.pause_records.append(dict(time_s=elapsed,reference_time_s=self.reference_elapsed,paused=self.observation_paused,
            valid_reacquisition_frames=self.valid_frames,observations_available=visible))
        return self.last_command.copy(),self.last_phase

    def pace(self,simulation_time):
        target=self.epoch+simulation_time;now=time.perf_counter()
        self.maximum_wall_lag_s=max(self.maximum_wall_lag_s,max(0.,now-target))
        if now<target:time.sleep(target-now)

    def mark_applied(self,simulation_time):
        """Timestamp after the caller actually writes actuator/release controls."""
        if self.selected_job is not None:
            job=self.selected_job;now=time.perf_counter()-self.epoch
            age=now-job['dispatch_wall_s']
            job.update(application_wall_s=now,application_simulation_time_s=simulation_time,
                       actual_application_snapshot_age_s=age,application_deadline_met=age<=self.budget+self.jitter)
            self.selected_job=None

    def close(self,elapsed):
        started=time.perf_counter()
        self.executor.shutdown(wait=True)
        if self.future is not None:self._collect(elapsed,time.perf_counter(),episode_ended=True)
        self.shutdown_wait_s=time.perf_counter()-started;self.closed=True

    def execution_report(self):
        return dict(mode='deadline',worker='single persistent thread; one in-flight solve; chronological observation catch-up',
            budget_s=self.budget,max_plan_age_s=self.max_age,application_jitter_tolerance_s=self.jitter,injected_delay_s=self.injected_delay,
            jobs=len(self.jobs),deadline_misses=sum(j.get('deadline_missed',False) for j in self.jobs),
            applied_jobs=sum(j['outcome']=='applied' for j in self.jobs),stale_jobs=sum(j['outcome']=='stale' for j in self.jobs),
            application_deadline_misses=sum(j.get('application_deadline_met') is False for j in self.jobs),
            maximum_wall_lag_s=self.maximum_wall_lag_s,shutdown_wait_s=self.shutdown_wait_s,worker_error=self.error,
            initial_actuation='first eligible result applied at a subsequent control tick; initial servo target held',
            fallback='previous applied position/gripper target; task clock/release do not advance on rejected jobs',safety_certificate=False)
