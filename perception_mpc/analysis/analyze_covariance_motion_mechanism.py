"""Offline diagnostic of frozen paired trials. Never steps physics or optimizes."""
from pathlib import Path
import argparse, csv, gzip, hashlib, io, json
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
ARCHIVE=ROOT/'results/covariance_payload_evaluation_complete_v1'
RAW=ROOT/'outputs/covariance_payload_evaluation_run_v1'
DEFAULT=ROOT/'outputs/covariance_motion_mechanism_audit_v1'

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def read(path):
 return json.loads(gzip.decompress(path.read_bytes()) if path.suffix=='.gz' else path.read_text())
def tick(time):
 k=int(round(time*10));assert abs(k/10-time)<1e-7
 return k
def interval_minima(times, values, count):
 """Inclusive [t,t+0.1] minima on exact native physics sample times."""
 times=np.asarray(times);values=np.asarray(values)
 out=[]
 for k in range(count):
  mask=(times>=k/10-1e-8)&(times<=(k+1)/10+1e-8)
  assert np.any(mask)
  out.append(float(np.min(values[mask])))
 return np.array(out)
def verify_alignment(a,b):
 for k in ['time','reference','phase','paused']:
  if k in ['time','reference']:assert np.allclose(a[k],b[k],atol=1e-8,rtol=0),k
  else:assert np.array_equal(a[k],b[k]),k

def extract(output):
 import mujoco
 assert mujoco.__version__=='3.2.7'
 protocol=output/'protocol.json';assert sha(protocol)==protocol.with_suffix('.sha256').read_text().strip()
 inv=read(ARCHIVE/'artifact_sha256.json');rawinv=read(ARCHIVE/'raw_source_inventory.json');sources={};records=[];arrays={}
 def checked(path,raw=False):
  base=RAW if raw else ARCHIVE;rel=str(path.relative_to(base));digest=sha(path)
  assert digest==(rawinv if raw else inv)[rel],rel
  sources[str(path.relative_to(ROOT))]=digest
  return path
 report=read(checked(ARCHIVE/'report.json'));assert len(report['runs'])==120
 for row in sorted(report['runs'],key=lambda r:r['case_id']):
  cid=row['case_id'];p=ARCHIVE/'episodes'/cid;rp=RAW/'episodes'/cid/'recording'
  updates=read(checked(rp/'updates.json',True));meta=read(checked(rp/'recording.json',True))
  checked(rp/'model.mjb',True);checked(rp/'states.npz',True)
  assert sha(rp/'updates.json')==meta['updates_sha256'];assert sha(rp/'states.npz')==meta['states_sha256'];assert sha(rp/'model.mjb')==meta['model_sha256']
  beliefs={tick(r['time_s']):r for r in read(checked(p/'belief.json.gz'))}
  plans=read(checked(p/'joint_policy.json.gz'));cal=read(checked(p/'calibration_updates.json.gz'));pauses=read(checked(p/'pause.json'))
  csummary=read(checked(p/'clearance/summary.json'));trace=read(checked(p/'clearance/minimum_trace.json.gz'))
  count=len(updates);assert count==len(cal)==len(pauses)
  model=mujoco.MjModel.from_binary_path(str(rp/'model.mjb'));data=mujoco.MjData(model)
  site=model.site('grasp_site').id;body=int(model.site_bodyid[site]);obj=model.body('object').id
  with np.load(rp/'states.npz',allow_pickle=False) as states:
   indices=np.flatnonzero(states['kinds']==1);assert len(indices)==count
   assert np.array_equal(states['update_ids'][indices],np.arange(count))
   endpoint=np.r_[indices[1:],len(states['states'])-1]
   positions=states['body_positions'];rot=states['body_quaternions'][:,body];v=np.broadcast_to(model.site_pos[site],(len(rot),3));u=rot[:,1:]
   tool=positions[:,body]+v+2*rot[:,:1]*np.cross(u,v)+2*np.cross(u,np.cross(u,v))
   a={'tool_start':tool[indices],'tool_next':tool[endpoint],'payload_start':positions[indices,obj],'payload_next':positions[endpoint,obj]}
   assert np.allclose(states['states'][indices,0],np.arange(count)/10,atol=1e-8,rtol=0)
   max_fk_error=0.
   for i in np.unique(np.r_[indices[0],indices[-1],indices[np.flatnonzero(np.r_[True,states['phases'][indices][1:]!=states['phases'][indices][:-1]])]]):
    mujoco.mj_setState(model,data,states['states'][i],meta['state_spec']);mujoco.mj_forward(model,data)
    max_fk_error=max(max_fk_error,float(np.max(np.abs(data.site_xpos[site]-tool[i]))))
   assert max_fk_error<1e-10
  for name in ['margin_max','slack_min','scale','command_error','solver_command_error']:
   a[name]=np.full(count,np.nan)
  a['margin_stage']=np.full((count,3),np.nan);a['slack_stage']=np.full((count,3),np.nan)
  a['plan_tool']=np.full((count,3,3),np.nan);a['plan_estimated_payload']=np.full((count,3,3),np.nan)
  a['candidate_controls']=np.full((count,3,7),np.nan)
  a['command_tool']=np.full((count,3),np.nan);a['has_plan']=np.zeros(count,dtype=bool)
  a.update(time=np.array([r['simulation_time_s'] for r in updates]),reference=np.array([r['reference_time_s'] for r in updates]),
    phase=np.array([r['phase'] for r in updates]),paused=np.array([r['paused'] for r in pauses]),
    command_q=np.array([r['command'][:7] for r in updates]),observed_q=np.array([r['joint_position'] for r in updates]),
    posterior=np.array([r['posterior_position_m'] for r in cal]),covariance=np.array([r['posterior_covariance_m2'] for r in cal]),
    held=np.array([r['held'] for r in cal]),error=np.array([r['error_m'] for r in cal]))
  for k,(update,c,pa) in enumerate(zip(updates,cal,pauses)):
   assert update['applied'] and c['applied'];assert tick(update['simulation_time_s'])==tick(c['time_s'])==tick(pa['time_s'])==k
   assert update['phase']==c['phase'];assert abs(update['reference_time_s']-pa['reference_time_s'])<1e-8
   data.qpos[:7]=update['joint_position'];mujoco.mj_forward(model,data)
   assert np.max(np.abs(data.site_xpos[site]-a['tool_start'][k]))<1e-9
   data.qpos[:7]=update['command'][:7];mujoco.mj_forward(model,data);a['command_tool'][k]=data.site_xpos[site]
   ix=update['joint_policy_record_index']
   if pa['paused']:
    assert ix is None;assert k>0
    a['command_error'][k]=np.max(np.abs(a['command_q'][k]-a['command_q'][k-1]));assert a['command_error'][k]<1e-12
   if ix is None:continue
   plan=plans[ix];assert tick(plan['time_s'])==k and plan['accepted'] and plan['parent_accepted']
   means=np.array(plan['selected_forecast']['means']);assert means.shape==(10,4)
   a['solver_command_error'][k]=np.max(np.abs(means[:7,1]-a['command_q'][k]));assert a['solver_command_error'][k]<1e-10
   a['candidate_controls'][k]=np.array(plan['candidate_controls']);assert np.allclose(means[:7,1],a['observed_q'][k]+.1*a['candidate_controls'][k,0],atol=1e-10,rtol=0)
   b=beliefs[k];assert b['held'] and b['candidate_accepted']
   margins=np.array(b['object_constraint_tightening_m']);slack=np.array(b['constraint_slack_m']['object_obstacle'])
   assert margins.shape[0]==slack.shape[0]==3
   a['margin_stage'][k]=margins.max(axis=1)*1000;a['slack_stage'][k]=slack.min(axis=1)*1000
   a['margin_max'][k]=margins.max()*1000;a['slack_min'][k]=slack.min()*1000;a['scale'][k]=plan['measurement_noise_variance_scale'];a['has_plan'][k]=True
   for stage in range(3):
    data.qpos[:7]=means[:7,stage+1];mujoco.mj_forward(model,data)
    a['plan_tool'][k,stage]=data.site_xpos[site]
    a['plan_estimated_payload'][k,stage]=data.site_xpos[site]+data.site_xmat[site].reshape(3,3)@means[7:,stage+1]
  # Independently evaluated native-geometry minima, not planner slack or margins.
  a['minimum_clearance']=interval_minima([r['time_s'] for r in trace],[r['distance_m'] for r in trace],count)*1000
  cp=checked(p/'clearance/clearance.csv.gz');ts=[];dist=[];groups=[];censored=0
  with gzip.open(cp,'rt') as f:
   header=next(f).strip().split(',');it=header.index('time_s');ig=header.index('group');idist=header.index('distance_m');ic=header.index('distance_censored')
   for line in f:
    if ',carried_object,' not in line and ',released_object,' not in line:continue
    parts=line.split(',');assert parts[3]=='obstacle'
    ts.append(float(parts[it]));dist.append(float(parts[idist]));groups.append(parts[ig]);censored+=parts[ic]!='False'
  assert len(ts)==len(trace);assert not censored
  for group in ['carried_object','released_object']:
   vals=[v for v,g in zip(dist,groups) if g==group];assert abs(min(vals)-csummary['group_minima'][group]['distance_m'])<1e-10
  a['payload_clearance']=interval_minima(ts,dist,count)*1000
  # Record which phase and geometry attained each episode-wide minimum.
  minimum=csummary['minimum'];mi=min(tick(round(minimum['time_s']*10)/10),count-1)
  minphase=a['phase'][min(int((minimum['time_s']+1e-8)*10),count-1)]
  for name,val in a.items():arrays[cid+'__'+name]=val
  records.append({'case_id':cid,'condition':row['condition'],'method':row['pipeline'],'block':row['pair_index']+1,'strict_success':row['strict_physical_success'],'placement_error_mm':row['placement_error_xy_mm'],'ticks':count,'plan_ticks':int(a['has_plan'].sum()),'hold_ticks':int(a['paused'].sum()),'fk_error_m':max_fk_error,'minimum_geometry':minimum['group']+'/'+minimum['body']+'/'+minimum['environment'],'minimum_time_s':minimum['time_s'],'minimum_phase':str(minphase),'minimum_mm':minimum['distance_m']*1000,'payload_minimum_mm':csummary['group_minima']['carried_object']['distance_m']*1000,'payload_minimum_time_s':csummary['group_minima']['carried_object']['time_s'],'reported_margin_windows':row['margin_windows']})
  print(cid,flush=True)
 assert len(records)==120
 np.savez_compressed(output/'data.npz',**arrays)
 (output/'manifest.json').write_text(json.dumps({'cases':records,'sources':sources,'protocol_sha256':sha(protocol),'data_sha256':sha(output/'data.npz'),'new_simulations':0,'new_optimizations':0,'scope':'Executed simulator truth and recorded controller outputs; FK only, no mj_step.'},indent=2)+'\n')
 print('EXTRACTION COMPLETE',flush=True)

if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=DEFAULT);args=parser.parse_args();extract(args.output)
