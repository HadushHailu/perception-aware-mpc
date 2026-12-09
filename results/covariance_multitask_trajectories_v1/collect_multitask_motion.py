"""Read all 480 archived trajectories; no policy evaluation or physics stepping."""
import io,json,hashlib,tarfile,tempfile
from pathlib import Path
import numpy as np
import mujoco
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results/covariance_multitask_trajectories_v1';OUT.mkdir(exist_ok=True)
rows=json.loads((ROOT/'outputs/covariance_multitask_evaluation_v1/report.json').read_text())
frozen=json.loads((ROOT/'outputs/covariance_multitask_evaluation_v1/frozen.json').read_text())
assert len(rows)==480
arrays={};manifest=[]
for number,row in enumerate(rows):
 cid=row['case_id'];path=Path(row['archive']['path'])
 assert hashlib.sha256(path.read_bytes()).hexdigest()==row['archive']['sha256']
 with tarfile.open(path,'r:gz') as tar:
  blobs={name:tar.extractfile('recording/'+name).read() for name in ['recording.json','model.mjb','states.npz']}
 meta=json.loads(blobs['recording.json'])
 for name,key in [('model.mjb','model_sha256'),('states.npz','states_sha256')]:assert hashlib.sha256(blobs[name]).hexdigest()==meta[key]
 with tempfile.TemporaryDirectory() as tmp:
  model_path=Path(tmp)/'model.mjb';model_path.write_bytes(blobs['model.mjb']);model=mujoco.MjModel.from_binary_path(str(model_path))
 site=model.site('grasp_site').id;bid=int(model.site_bodyid[site]);oid=model.body('object').id
 with np.load(io.BytesIO(blobs['states.npz']),allow_pickle=False) as a:
  times=a['states'][:,0];phases=a['phases'];pos=a['body_positions'];quat=a['body_quaternions'][:,bid]
  v=model.site_pos[site];u=quat[:,1:];w=quat[:,:1];tool=pos[:,bid]+v+2*w*np.cross(u,v)+2*np.cross(u,np.cross(u,v))
  boundaries=np.flatnonzero(np.r_[True,phases[1:]!=phases[:-1]])
  data=mujoco.MjData(model);err=0.
  for i in np.unique(np.r_[boundaries,len(times)-1]):
   mujoco.mj_setState(model,data,a['states'][i],meta['state_spec']);mujoco.mj_forward(model,data)
   err=max(err,float(np.max(np.abs(data.site_xpos[site]-tool[i]))))
  assert err<1e-10
  arrays[cid+'_time']=times;arrays[cid+'_tool']=tool;arrays[cid+'_payload']=pos[:,oid];arrays[cid+'_phase']=phases
  manifest.append({k:row[k] for k in ['case_id','task','condition','method','pair_index','status']}|{'completed':row['result']['completed'],'samples':len(times),'max_fk_error_m':err,'archive_sha256':row['archive']['sha256']})
 if (number+1)%30==0:print(f'Extracted {number+1}/480',flush=True)
np.savez_compressed(OUT/'trajectories.npz',**arrays)
(OUT/'manifest.json').write_text(json.dumps({'cases':manifest,'scenes':{k:v['scene'] for k,v in frozen['effective'].items()},'scope':'All recorded payload and grasp-site positions, including early termination and failures. No new episodes, optimization, or physics steps.','npz_sha256':hashlib.sha256((OUT/'trajectories.npz').read_bytes()).hexdigest()},indent=2)+'\n')
print('DONE',flush=True)
