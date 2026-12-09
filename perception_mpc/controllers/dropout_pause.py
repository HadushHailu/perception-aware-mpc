"""Observation-loss pause: one deliberately small improvement over belief MPC.

Pause the task clock and hold the previous servo command when all cameras are
missing. Continue filtering at real time; resume after consecutive valid frames.
This is a nominal hold policy, not a certified safe stop.
"""
import time

import numpy as np


class DropoutPauseController:
    def __init__(self,controller,settings):
        self.controller=controller
        self.required=int(settings["reacquisition_frames"])
        if self.required<1 or self.required!=settings["reacquisition_frames"]:
            raise ValueError("Reacquisition frames must be a positive integer")
        self.task_time=0.
        self.wall_time=None
        self.paused=False
        self.valid_frames=0
        self.last_command=None
        self.last_phase=None
        self.pause_records=[]

    def __getattr__(self,name):
        return getattr(self.controller,name)

    def reference_progress(self,elapsed):
        extension=0 if self.paused or getattr(self.controller,"motion_paused",False) or self.wall_time is None else np.clip(elapsed-self.wall_time,0,self.period)
        return min(float(self.task_time+extension),float(self.times[-1]))

    def finished_at(self,elapsed):
        return self.reference_progress(elapsed)>=self.times[-1]-1e-8

    def _prepare_observation(self,elapsed,observation):
        delta=0. if self.wall_time is None else elapsed-self.wall_time
        if delta<0:
            raise ValueError("Controller time must be monotone")
        # Account for motion executed since the preceding command. This keeps
        # progress monotone when the first missing frame is detected.
        if not self.paused and not getattr(self.controller,"motion_paused",False):
            self.task_time+=delta
        self.wall_time=elapsed
        visible=any(o is not None for o in observation["camera_observations"])
        if not visible:
            self.paused=True
            self.valid_frames=0
        elif self.paused:
            self.valid_frames+=1
            if self.valid_frames>=self.required:
                self.paused=False
        self.controller.reference_elapsed=self.task_time
        encoders={key:observation[key] for key in ["joint_position","joint_velocity"]}
        _,phase=self.reference.command(self.task_time,encoders)
        # A held command may defer physical release after the clock reaches its
        # boundary. Grasp-conditioned estimators must follow the executed phase.
        self.controller.physical_phase=(self.last_phase or phase) if self.paused or getattr(self.controller,"motion_paused",False) else phase
        if getattr(self,'executed_phase',None) is not None:
            self.controller.physical_phase=self.executed_phase
        return encoders,phase,visible

    def observe_only(self,elapsed,observation):
        """Catch up buffered observations without optimizing or advancing actuators."""
        self._prepare_observation(elapsed,observation)
        self.controller.update_estimate(elapsed,observation)
        if self.paused:self.controller.plan[:]=0

    def command(self,elapsed,observation):
        start=time.perf_counter()
        encoders,phase,visible=self._prepare_observation(elapsed,observation)
        if self.paused:
            self.controller.update_estimate(elapsed,observation)
            self.controller.plan[:]=0
            if self.last_command is None:
                self.last_command=np.r_[encoders["joint_position"],160]
            # Holding the previous position target avoids chasing an extrapolated
            # object estimate. Covariance still grows while measurements are absent.
            command=self.last_command.copy()
            phase=self.last_phase or phase
            if hasattr(self.controller,"observation_hold"):
                command,phase=self.controller.observation_hold(elapsed,encoders,command,phase)
            self.records.append({"kind":"observation_hold","time_s":elapsed,"reference_time_s":self.task_time,
                                 "accepted":None,"status":None,"message":"Awaiting camera reacquisition",
                                 "iterations":0,"constraint_violation":None,"objective":None,"solve_s":time.perf_counter()-start})
        else:
            command,phase=self.controller.command(elapsed,observation)
            self.last_command=command.copy()
            self.last_phase=phase
        self.pause_records.append({"time_s":elapsed,"reference_time_s":self.task_time,"paused":self.paused,
                                   "valid_reacquisition_frames":self.valid_frames,"observations_available":visible,
                                   "position_covariance_trace_m2":float(np.trace(self.filter.P[:3,:3])) if self.filter.initialized else None})
        return command,phase
