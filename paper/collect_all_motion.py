"""Extract all frozen executed trajectories; no controller or physics stepping."""
from pathlib import Path
import json,hashlib
import numpy as np
import mujoco
ROOT=Path(__file__).resolve().parent.parent;P=ROOT/'paper';R=ROOT/'outputs/covariance_payload_evaluation_run_v1/episodes'
A=ROOT/'results/covariance_payload_evaluation_complete_v1'
rows=json.loads((A/'report.json').read_text())['runs'];assert len(rows)==120
inventory=json.loads((A/'raw_source_inventory.json').read_text())
out={};manifest=[]
for row in sorted(rows,key=lambda r:r['case_id']):
 cid=row['case_id'];p=R/cid/'recording';meta=json.loads((p/'recording.json').read_text())
 # Each model may encode its own attachment; verify the actual grasp-site transform per case.
 assert hashlib.sha256((p/'model.mjb').read_bytes()).hexdigest()==meta['model_sha256']
 assert hashlib.sha256((p/'states.npz').read_bytes()).hexdigest()==meta['states_sha256']
 assert hashlib.sha256((p/'recording.json').read_bytes()).hexdigest()==inventory[f'episodes/{cid}/recording/recording.json']
 model=mujoco.MjModel.from_binary_path(str(p/'model.mjb'));site=model.site('grasp_site').id;bid=int(model.site_bodyid[site]);oid=model.body('object').id
 with np.load(p/'states.npz',allow_pickle=False) as arr:
  times=arr['states'][:,0];phases=arr['phases'];pos=arr['body_positions'];quat=arr['body_quaternions'][:,bid]
  v=np.broadcast_to(model.site_pos[site],(len(times),3));u=quat[:,1:];w=quat[:,:1]
  rotated=v+2*w*np.cross(u,v)+2*np.cross(u,np.cross(u,v))
  tool=pos[:,bid]+rotated
  # Verify the vectorized reconstruction against native forward kinematics at phase boundaries and endpoints.
  boundaries=np.flatnonzero(np.r_[True,phases[1:]!=phases[:-1]])
  data=mujoco.MjData(model);maxerr=0.
  for i in np.unique(np.r_[boundaries,len(times)-1]):
   mujoco.mj_setState(model,data,arr['states'][i],meta['state_spec']);mujoco.mj_forward(model,data)
   maxerr=max(maxerr,float(np.max(np.abs(data.site_xpos[site]-tool[i]))))
  assert maxerr<1e-10
  # Display samples every 20 ms, retaining phase transitions and final state explicitly.
  sel=np.unique(np.r_[np.arange(0,len(times),10),boundaries,len(times)-1])
  if cid=='S2_p01_G-A':sel=np.arange(len(times))
  out[cid+'_time']=times[sel];out[cid+'_tool']=tool[sel];out[cid+'_payload']=pos[sel,oid];out[cid+'_phase']=phases[sel]
  manifest.append({'case_id':cid,'condition':row['condition'],'method':row['pipeline'],'block':row['pair_index']+1,'strict_success':row['strict_physical_success'],'recorded_samples':len(times),'display_samples':len(sel),'max_tool_reconstruction_error_m':maxerr,'recording_sha256':hashlib.sha256((p/'recording.json').read_bytes()).hexdigest(),'states_sha256':meta['states_sha256'],'model_sha256':meta['model_sha256']})
 print(cid,flush=True)
np.savez_compressed(P/'all_motion_data.npz',**out)
metadata={'cases':manifest,'scope':'Executed grasp-site (tool-center) and payload-center trajectories from all 120 prescribed episodes, including all failures. Sample reduction only for drawing; phase boundaries retained. No new simulations or optimization.', 'group_sizes':{k:sum(r['condition']+' / '+r['method']==k for r in manifest) for k in ['S0 / G-F','S0 / G-A','S2 / G-F','S2 / G-A']},'scene':json.loads((A/'episodes/S2_p01_G-A/scene_config.json').read_text()),'highlight_case':'S2_p01_G-A','npz_sha256':hashlib.sha256((P/'all_motion_data.npz').read_bytes()).hexdigest()}
(P/'all_motion_manifest.json').write_text(json.dumps(metadata,indent=2)+'\n')
print('DONE; max tool error:',max(r['max_tool_reconstruction_error_m'] for r in manifest))
for k in ['tool','payload']:
 v=np.concatenate([out[r['case_id']+'_'+k] for r in manifest]);print(k,'bounds',v.min(axis=0),v.max(axis=0))
