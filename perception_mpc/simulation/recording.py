"""Evaluator-only full-state capture. Never passed into controller observations."""
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import time

import mujoco
import numpy as np

from perception_mpc.provenance import source_hashes


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def json_value(value):
    if isinstance(value,np.ndarray):return value.tolist()
    if isinstance(value,np.generic):return value.item()
    raise TypeError(type(value).__name__)


class EpisodeRecorder:
    """Capture post-forward physics states and command boundaries, without rendering.

    Integration state includes time, positions, velocities, actuator state,
    warm start, controls/forces, equality activation, mocap, user and plugin state.
    Compiled MJB also preserves evaluator-only reset/model modifications.
    """
    def __init__(self,output,model,data,metadata):
        self.output=Path(output);self.output.mkdir(parents=True,exist_ok=False)
        self.model=model;self.spec=int(mujoco.mjtState.mjSTATE_INTEGRATION)
        self.states=[];self.kinds=[];self.update_ids=[];self.phases=[];self.body_positions=[];self.body_quaternions=[]
        self.contacts=[];self.contact_offsets=[0];self.updates=[];self.capture_wall_s=0.
        mujoco.mj_saveModel(model,str(self.output/'model.mjb'))
        self.metadata=dict(schema_version=1,mujoco_version=mujoco.__version__,state_spec=self.spec,
                           state_spec_name='mjSTATE_INTEGRATION',state_size=mujoco.mj_stateSize(model,self.spec),
                           physics_step_s=model.opt.timestep,capture='initial, command boundary, every post-forward physics step',
                           sample_kinds={'initial':0,'command':1,'physics':2},
                           evaluator_only=True,execution_regime=metadata.get('execution_regime','offline closed loop; physics pauses during controller solve'),
                           rendering_in_controller_timing=False,recording_in_controller_timing=False,
                           model_sha256=sha256(self.output/'model.mjb'),source_sha256=source_hashes([]),
                           body_names=[model.body(i).name for i in range(model.nbody)],
                           camera_names=[model.camera(i).name for i in range(model.ncam)],metadata=metadata,status='in_progress')
        self._write_metadata();self.capture(data,'initial',-1,'initial')

    def _write_metadata(self):
        (self.output/'recording.json').write_text(json.dumps(self.metadata,indent=2,default=json_value)+'\n')

    def capture(self,data,kind,update_id,phase):
        start=time.perf_counter();state=np.empty(self.metadata['state_size'])
        mujoco.mj_getState(self.model,data,state,self.spec)
        self.states.append(state);self.kinds.append(self.metadata['sample_kinds'][kind]);self.update_ids.append(update_id);self.phases.append(phase)
        self.body_positions.append(data.xpos.copy());self.body_quaternions.append(data.xquat.copy())
        self.contacts.extend((int(c.geom1),int(c.geom2),float(c.dist)) for c in data.contact)
        self.contact_offsets.append(len(self.contacts));self.capture_wall_s+=time.perf_counter()-start

    def update(self,elapsed,observation,command,phase,compute_s,policy,applied,delivered_observations=None):
        start=time.perf_counter()
        frames=observation.get('camera_observations',[]) if delivered_observations is None else delivered_observations
        def current_index(name):
            records=getattr(policy,name,[])
            return len(records)-1 if records and abs(records[-1].get('time_s',-1)-elapsed)<1e-8 else None
        estimate=getattr(policy,'filter',None)
        row=dict(update_id=len(self.updates),simulation_time_s=float(elapsed),arrival_time_s=float(elapsed),phase=phase,
                 joint_position=np.asarray(observation['joint_position']).copy(),joint_velocity=np.asarray(observation['joint_velocity']).copy(),
                 observations=[asdict(frame) if frame is not None else None for frame in frames],
                 observations_passed_to_controller='camera_observations' in observation,
                 command=np.asarray(command).copy(),applied=bool(applied),controller_compute_s=float(compute_s),
                 reference_time_s=float(getattr(policy,'reference_elapsed',elapsed)),
                 optimizer_record_index=current_index('records'),joint_policy_record_index=current_index('joint_records'),
                 estimate_position=None,estimate_covariance=None)
        row['estimate_time_s']=getattr(policy,'estimate_time_s',elapsed)
        if estimate is not None and estimate.initialized:
            row.update(estimate_position=estimate.position.copy(),estimate_covariance=estimate.P.copy())
        self.updates.append(row);self.capture_wall_s+=time.perf_counter()-start

    def finish(self,status):
        start=time.perf_counter()
        np.savez_compressed(self.output/'states.npz',states=np.asarray(self.states),kinds=np.asarray(self.kinds,dtype=np.uint8),
                            update_ids=np.asarray(self.update_ids,dtype=np.int64),phases=np.asarray(self.phases),
                            body_positions=np.asarray(self.body_positions),body_quaternions=np.asarray(self.body_quaternions),
                            contacts=np.asarray(self.contacts,dtype=float).reshape(-1,3),contact_offsets=np.asarray(self.contact_offsets,dtype=np.int64))
        (self.output/'updates.json').write_text(json.dumps(self.updates,default=json_value,indent=2)+'\n')
        self.metadata.update(status=status,samples=len(self.states),updates=len(self.updates),
                             capture_wall_s=self.capture_wall_s,serialization_wall_s=time.perf_counter()-start,
                             states_sha256=sha256(self.output/'states.npz'),updates_sha256=sha256(self.output/'updates.json'))
        self._write_metadata()
