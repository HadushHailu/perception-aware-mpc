"""Belief-dependent MPC trajectory tracking with frozen covariance tightening.

Uncertainty is forecast along a warm-start candidate each control tick. Covariance
is frozen during the nonlinear solve: this is an approximate stochastic MPC pilot,
not full joint action/belief optimization or a reproduction of PAS-MPC.
"""
import time

import mujoco
import numpy as np
from scipy.stats import norm

from perception_mpc.controllers.nmpc import KinematicNMPC
from perception_mpc.estimation.uncertainty import PoseFilter,forecast_candidate_path


class BeliefNMPC(KinematicNMPC):
    def __init__(self,model,scene,reference,control_period,settings,sensor_assumptions,mode,risk_settings):
        super().__init__(model,scene,reference,control_period,settings)
        self.use_tightening=mode!="visual"
        self.mode="fixed" if mode=="visual" else mode
        self.filter=PoseFilter(sensor_assumptions,self.mode)
        self.camera_names=list(sensor_assumptions["cameras"])
        self.risk_settings=risk_settings
        from perception_mpc.estimation.delayed_covariance import delivery_steps
        self.expected_camera_delay_s=float(risk_settings.get("expected_camera_delay_s",0.))
        self.delivery_delay_steps=delivery_steps(self.expected_camera_delay_s,self.dt)
        budget=risk_settings["horizon_risk_budget"]
        if not 0<budget<.5:
            raise ValueError("Risk budget must be between 0 and 0.5")
        # Union allocation over object/obstacle pairs and tabletop at each node.
        self.scalar_risk=budget/(self.n*(len(scene["obstacles"])+1))
        self.quantile=float(norm.ppf(1-self.scalar_risk))
        self.belief_records=[]
        self.last_elapsed=None
        handling=sensor_assumptions.get("measurement_time_handling","replay")
        if handling not in ("replay","arrival"):
            raise ValueError("Unknown measurement time handling")
        self.timestamp_estimator=None
        if handling=="replay" and sensor_assumptions.get("camera_delay_s",0)>0:
            from perception_mpc.estimation.delayed_estimator import FixedLagPoseEstimator
            self.timestamp_estimator=FixedLagPoseEstimator(self.filter,sensor_assumptions.get("replay_lag_s",1.))

    def forecast(self,q0):
        self.geometry(q0)
        mujoco.mj_camlight(self.model,self.data)
        previous={name:self.data.cam_xpos[self.model.camera(name).id].copy() for name in self.camera_names}
        positions,paths=[],[]
        for q in q0+self.dt*np.cumsum(self.plan,axis=0):
            position=self.geometry(q)[0]+self.object_offset
            mujoco.mj_camlight(self.model,self.data)
            positions.append(position)
            cameras=[]
            for name in self.camera_names:
                cid=self.model.camera(name).id
                cp=self.data.cam_xpos[cid].copy()
                cameras.append({"name":name,"position":cp,"rotation":self.data.cam_xmat[cid].reshape(3,3).copy(),
                                "speed":float(np.linalg.norm(cp-previous[name])/self.dt),"fovy":float(self.model.cam_fovy[cid]),
                                "aspect":self.scene["camera"]["width"]/self.scene["camera"]["height"]})
                previous[name]=cp
            paths.append(cameras)
        estimation=self.filter.P[:3,:3]
        servo=np.eye(3)*self.risk_settings["initial_servo_std_m"]**2
        # Conditional nominal starts at the current estimated object center:
        # initial tracking error shares estimation error, plus servo residual.
        initial=np.block([[estimation+servo,estimation],[estimation,estimation]])
        q=np.eye(3)*self.risk_settings["position_process_std_m_per_sqrt_s"]**2*self.dt
        frozen=None if self.mode=="predictive" else {name:r[:3,:3] for name,r in self.filter.constant_R.items()}
        scales={name:float(value[0]) for name,value in self.filter.scales.items()}
        return forecast_candidate_path(initial,positions,paths,self.filter.settings,q,self.dt,
                                       self.risk_settings["tracking_feedback_gain_s_inv"],scales,frozen,self.delivery_delay_steps)

    def update_estimate(self,elapsed,observation):
        if self.timestamp_estimator is not None:
            self.timestamp_estimator.update(elapsed,observation["camera_observations"])
            self.last_elapsed=elapsed
            return
        if self.last_elapsed is not None:
            self.filter.predict(elapsed-self.last_elapsed)
        self.last_elapsed=elapsed
        for measurement in observation["camera_observations"]:
            if measurement is not None:
                self.filter.update(measurement)

    def command(self,elapsed,observation):
        start=time.perf_counter()
        encoders={key:observation[key] for key in ["joint_position","joint_velocity"]}
        self.update_estimate(elapsed,observation)
        reference_elapsed=getattr(self,"reference_elapsed",elapsed)
        _,phase=self.reference.command(reference_elapsed,encoders)
        if not self.filter.initialized:
            self.records.append({"time_s":elapsed,"accepted":False,"status":-1,"message":"No initial pose observation",
                                 "iterations":0,"constraint_violation":None,"solve_s":time.perf_counter()-start,"objective":None})
            return np.r_[encoders["joint_position"],160],phase
        q0=encoders["joint_position"]
        center=self.geometry(q0)[0]
        held=phase in ["lift","transfer","lower"]
        self.object_offset=self.filter.position-center if held else np.zeros(3)
        history=self.forecast(q0)
        self.clearance_tightening=np.array([self.quantile*np.sqrt(max(np.linalg.eigvalsh(step["tracking"]))) for step in history]) if held and self.use_tightening else np.zeros(self.n)
        self.belief_records.append({"time_s":elapsed,"held":held,"estimated_position":self.filter.position.tolist(),
                                    "observations":sum(o is not None for o in observation["camera_observations"]),
                                    "estimation_covariance":self.filter.P[:3,:3].tolist(),
                                    "object_mean_offset_m":self.object_offset.tolist(),
                                    "tightening_m":self.clearance_tightening.tolist(),
                                    "tracking_covariances":[h["tracking"].tolist() for h in history],
                                    "future_estimation_covariances":[h["estimation"].tolist() for h in history],
                                    "expected_camera_delay_s":self.expected_camera_delay_s,
                                    "delivery_delay_steps":self.delivery_delay_steps,
                                    "delivered_capture_steps":[h.get("delivered_capture_step",k) for k,h in enumerate(history)]})
        result=super().command(reference_elapsed,encoders)
        self.records[-1]["time_s"]=elapsed
        self.records[-1]["reference_time_s"]=reference_elapsed
        self.records[-1]["solve_s"]=time.perf_counter()-start
        self.records[-1]["max_tightening_m"]=float(np.max(self.clearance_tightening))
        return result
