"""Simulator-side observation/disturbance generation; never passed to a policy."""
import numpy as np

from perception_mpc.estimation.uncertainty import PoseSensor


class SimulationSensors:
    def __init__(self,model,data,scene,settings,seed):
        self.settings=settings
        self.sensor=PoseSensor(settings,seed)
        self.force_rng=np.random.default_rng(settings["process_force_seed"])
        self.object_id=model.body("object").id
        self.cameras=[(name,model.camera(name).id) for name in settings["cameras"]]
        self.previous={name:data.cam_xpos[cid].copy() for name,cid in self.cameras}
        self.delay=float(settings.get("camera_delay_s",0.))
        if not np.isfinite(self.delay) or self.delay<0:
            raise ValueError("Camera delay must be finite and nonnegative")
        self.pending=[]
        self.delivery_records=[]
        self.aspect=scene["camera"]["width"]/scene["camera"]["height"]

    def observations(self,model,data,elapsed,dt):
        observations=[]
        for name,cid in self.cameras:
            position=data.cam_xpos[cid].copy()
            speed=float(np.linalg.norm(position-self.previous[name])/dt)
            observations.append(self.sensor.observe(elapsed,name,data.xpos[self.object_id],data.xmat[self.object_id].reshape(3,3),
                                position,data.cam_xmat[cid].reshape(3,3),speed,model.cam_fovy[cid],self.aspect))
            self.previous[name]=position
        self.pending.append((elapsed+self.delay,observations))
        delivered=[]
        while self.pending and self.pending[0][0]<=elapsed+1e-9:
            _,batch=self.pending.pop(0)
            delivered.extend(batch)
        self.delivery_records.append({"arrival_time_s":elapsed,
            "capture_times_s":[o.capture_time_s for o in delivered if o is not None],
            "ages_s":[elapsed-o.capture_time_s for o in delivered if o is not None]})
        return delivered

    def apply_disturbance(self,data,elapsed):
        start,end=self.settings["process_force_interval_s"]
        force=self.force_rng.normal(0,self.settings["process_force_std_n"],3) if start<=elapsed<end else np.zeros(3)
        data.xfrc_applied[self.object_id,:3]=force
        return force
