import json
from pathlib import Path
import numpy as np,mujoco
from perception_mpc.paths import ROOT
m=mujoco.MjModel.from_xml_path(str(ROOT/'models/scene.xml'));d=mujoco.MjData(m);obj=m.body('object').id;adr=m.jnt_qposadr[m.joint('object_free').id];g=m.geom('object_geom').id;walls=[m.geom(n+'_geom').id for n in ['wall_left','wall_right']];d.eq_active[:]=0
rows=[]
for name,quat in [('identity',[1,0,0,0]),('small_rotation',[.00026753194171712084,.9999954518749814,.00019794965235054579,-.0029975776799509354])]:
 d.qpos[adr:adr+3]=[.4,.06,1.07];d.qpos[adr+3:adr+7]=quat;mujoco.mj_forward(m,d)
 extent=np.abs(d.xmat[obj].reshape(3,3))@m.geom_size[g];gap=.14/2-extent[0]
 rows.append({'orientation':name,'projected_opening_clearance_m':float(gap),'mujoco_signed_distance_m':min(float(mujoco.mj_geomDistance(m,d,g,w,1.,None)) for w in walls)})
print(json.dumps(rows,indent=2))
(ROOT/'outputs/runs/passage_width_v2/distance_diagnostic.json').write_text(json.dumps({'mujoco_version':mujoco.__version__,'public_fixture_width_m':.14,'rows':rows},indent=2)+'\n')
