"""Bounded capture-time replay of the pose filter, including noise adaptation.

Keep control-tick prediction boundaries so replay uses the same discrete process
model as an on-time filter. Camera extrinsics belong to the captured frame.
No true poses, forces, or future sensor schedule enter this estimator.
"""
import copy

import numpy as np


class FixedLagPoseEstimator:
    def __init__(self, pose_filter, lag_s=1.):
        if not np.isfinite(lag_s) or lag_s<=0:
            raise ValueError("Replay lag must be finite and positive")
        self.filter=pose_filter
        self.lag=float(lag_s)
        self.base=copy.deepcopy(pose_filter.__dict__)
        self.base_time=None
        self.frames=[]
        self.last_time=None
        self.accepted=0
        self.rejected_old=0
        self.rejected_duplicate=0
        self.rejected_invalid=0
        self.max_age=0.

    def update(self, now, observations):
        if not np.isfinite(now) or (self.last_time is not None and now<=self.last_time):
            raise ValueError("Estimator updates require increasing finite times")
        self.frames.append([float(now),[]])
        self.last_time=float(now)
        for obs in observations:
            if obs is None:
                continue
            capture=now if obs.capture_time_s is None else obs.capture_time_s
            if not np.isfinite(capture) or capture>now+1e-8:
                self.rejected_invalid+=1
                continue
            if now-capture>self.lag+1e-8 or (self.base_time is not None and capture<=self.base_time+1e-8):
                self.rejected_old+=1
                continue
            # Synthetic camera captures are synchronized to control ticks. An
            # asynchronous capture needs its own process integration boundary.
            frame=next((f for f in self.frames if abs(f[0]-capture)<1e-8),None)
            if frame is None:
                self.rejected_invalid+=1
                continue
            if any(o.camera==obs.camera for o in frame[1]):
                self.rejected_duplicate+=1
                continue
            frame[1].append(obs)
            self.accepted+=1
            self.max_age=max(self.max_age,now-capture)
        self.filter.__dict__=copy.deepcopy(self.base)
        previous=self.base_time
        prune=0
        for index,(stamp,batch) in enumerate(self.frames):
            if previous is not None:
                self.filter.predict(stamp-previous)
            if hasattr(self.filter,'update_batch'):
                self.filter.update_batch(batch)
            else:
                for obs in batch:self.filter.update(obs)
            previous=stamp
            if stamp<now-self.lag-1e-8:
                self.base=copy.deepcopy(self.filter.__dict__)
                self.base_time=stamp
                prune=index+1
        if prune:
            del self.frames[:prune]

    def diagnostics(self):
        return {"accepted":self.accepted,"rejected_old":self.rejected_old,
                "rejected_duplicate":self.rejected_duplicate,
                "rejected_invalid":self.rejected_invalid,"max_age_s":self.max_age,
                "retained_ticks":len(self.frames),"lag_s":self.lag}
