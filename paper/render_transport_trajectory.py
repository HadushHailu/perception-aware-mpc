"""Render saved robot states and collect exact transport paths, without policy reruns.
Run in the repository with MuJoCo 3.2.7 and MUJOCO_GL=egl.
"""
from pathlib import Path
import sys,json,hashlib
import numpy as np
import mujoco
from PIL import Image
ROOT=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(ROOT))
from perception_mpc.simulation.replay import RecordedEpisode
PAPER=ROOT/'paper';OUT=PAPER/'figures/transport_frames';OUT.mkdir(exist_ok=True)
path=ROOT/'outputs/covariance_payload_evaluation_run_v1/episodes/S2_p01_G-A/recording'
e=RecordedEpisode(path);m=e.model
# Verify the original recording before applying display-only changes.
audit=e.audit();assert audit['passed']
object_id=m.body('object').id;tool_site=m.site('grasp_site').id
mask=(e.times>=0)&(e.times<=9.9+1e-9)
# Retain all native samples (including command boundaries) in the portable path data.
indices=np.where(mask)[0];positions=e.arrays['body_positions'][indices,object_id]
tool=[]
for i in indices:
 e.restore(int(i));tool.append(e.data.site_xpos[tool_site].copy())
keytimes=[1.5,4.4,5.5,8.5];keyframes=[]
for k,t in enumerate(keytimes,1):
 i=int(np.searchsorted(e.times,t+1e-9,side='right')-1);e.restore(i)
 R=e.data.xmat[object_id].reshape(3,3);half=np.array([.07,.025,.03]);corners=[]
 for x in [-1,1]:
  for y in [-1,1]:
   for z in [-1,1]:corners.append((e.data.xpos[object_id]+R@(half*np.array([x,y,z]))).tolist())
 keyframes.append({'label':k,'requested_time_s':t,'recorded_time_s':float(e.times[i]),'sample_index':i,'phase':str(e.arrays['phases'][i]),'payload_position_m':e.data.xpos[object_id].tolist(),'payload_corners_m':corners})
# Display-only: neutral floor, extended rendered floor, free camera, and softer lighting.
# Physical states, robot transforms, table, walls, payload, and target geometry stay unchanged.
m.vis.global_.offwidth=1200;m.vis.global_.offheight=900
floor=m.geom('floor').id;m.geom_matid[floor]=-1;m.geom_rgba[floor]=[1,1,1,1];m.geom_size[floor,:2]=100
m.vis.headlight.ambient[:]=[.3,.3,.3]
camera=mujoco.MjvCamera();camera.type=mujoco.mjtCamera.mjCAMERA_FREE
camera.lookat[:]=[.10,.015,1.03];camera.distance=1.65;camera.azimuth=125;camera.elevation=-32
colors={'nominal':[.13,.40,.67,1],'noise':[.85,.47,.02,1],'outage':[.53,.34,.65,1],'recovery':[.16,.55,.35,1]}
def color(t):return colors['nominal' if t<1.5 else 'outage' if 4.4<=t<5.2 else 'noise' if t<7 else 'recovery']
def segment(scene,p,q,rgba,width=.003):
 if np.linalg.norm(np.asarray(p)-q)<1e-10:return
 g=scene.geoms[scene.ngeom];mujoco.mjv_initGeom(g,mujoco.mjtGeom.mjGEOM_CAPSULE,np.zeros(3),np.zeros(3),np.eye(3).flatten(),np.array(rgba,dtype=np.float32))
 mujoco.mjv_connector(g,mujoco.mjtGeom.mjGEOM_CAPSULE,width,np.array(p),np.array(q));g.emission=.5;scene.ngeom+=1
with mujoco.Renderer(m,height=800,width=1200,max_geom=12000) as renderer:
 for key in keyframes:
  e.restore(key['sample_index']);renderer.update_scene(e.data,camera=camera)
  Image.fromarray(renderer.render()).save(OUT/f"pose_{key['label']}.png")
 # Representative solid robot at t=5.5 s; entire recorded path shown as an overlay.
 e.restore(keyframes[2]['sample_index']);renderer.update_scene(e.data,camera=camera)
 wall_ids={m.geom('wall_left_geom').id,m.geom('wall_right_geom').id}
 for j in range(renderer.scene.ngeom):
  g=renderer.scene.geoms[j]
  if g.objtype==mujoco.mjtObj.mjOBJ_GEOM and g.objid in wall_ids:g.rgba[3]=.32
 # Drawing decimation only (20 ms); retain all exact samples in trajectory_data.json.
 selected=list(range(0,len(indices),10))
 if selected[-1]!=len(indices)-1:selected.append(len(indices)-1)
 for a,b in zip(selected,selected[1:]):segment(renderer.scene,positions[a],positions[b],color(float(e.times[indices[a]])))
 # Grasp-site trail is dashed and thinner; no inferred future trajectory is added.
 for j,(a,b) in enumerate(zip(selected,selected[1:])):
  if j%3==0:segment(renderer.scene,tool[a],tool[b],[.15,.18,.2,1],width=.0015)
 Image.fromarray(renderer.render()).save(OUT/'trajectory_scene.png')
scene_path=path.parent/'scene_config.json';scene=json.loads(scene_path.read_text())
summary_path=path.parent/'case_summary.json';summary=json.loads(summary_path.read_text())
data={'case_id':'S2_p01_G-A','selection':'First adaptive fault-condition trial, already selected by the frozen media rule; not selected for best performance.',
 'times_s':e.times[indices].tolist(),'payload_positions_m':positions.tolist(),'grasp_site_positions_m':np.asarray(tool).tolist(),'keyframes':keyframes,'scene':scene,
 'display':{'camera':{'lookat':[.10,.015,1.03],'distance':1.65,'azimuth':125,'elevation':-32},'main_pose_time_s':5.5,'path_interval_s':[0,9.9],'main_wall_opacity':.32,'path_drawing_stride_native_samples':10,'changes':'Neutral extended rendered floor, softer lighting, free camera; main-view walls translucent to reveal paths. Keyframe walls opaque.'},
 'audit':audit,'success':summary['strict_physical_success'],'source_sha256':{str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in [path/'recording.json',path/'states.npz',path/'model.mjb',path/'updates.json',scene_path,summary_path]},'scope':'Recorded simulator ground truth for illustration; synthetic observations drove the controller. No new controller optimization or episode.'}
(PAPER/'trajectory_data.json').write_text(json.dumps(data,separators=(',',':'))+'\n')
print('Rendered 4 robot poses and 3D trajectory; original-state audit passed; samples:',len(indices))
