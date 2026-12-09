import json,shutil,hashlib
from pathlib import Path
import numpy as np
import mujoco
from perception_mpc.simulation.replay import RecordedEpisode
from perception_mpc.analysis.whole_arm_clearance import ClearanceEvaluator
root=Path.cwd(); dest=root/'results/whole_arm_clearance_v1';dest.mkdir(exist_ok=True)
audit=[]
for case in ['nominal','combined']:
 raw=root/'outputs/analysis/whole_arm_clearance_v3'/case
 folder=dest/case;folder.mkdir(exist_ok=True)
 for name in ['summary.json','minimum_trace.json']:shutil.copy2(raw/name,folder/name)
 s=json.loads((raw/'summary.json').read_text()); recording=root/'outputs/runs/deadline_admission_v3'/case/'recording'
 episode=RecordedEpisode(recording); row=s['minimum'];i=int(np.argmin(abs(episode.times-row['time_s'])));d=episode.restore(i);m=episode.model
 g=row['geom_id'];mesh=int(m.geom_dataid[g]);adr=m.mesh_vertadr[mesh];n=m.mesh_vertnum[mesh]
 vertices=m.mesh_vert[adr:adr+n]@d.geom_xmat[g].reshape(3,3).T+d.geom_xpos[g]
 table=m.geom('table_top').id; top=d.geom_xpos[table,2]+m.geom_size[table,2]
 exact=float(vertices[:,2].min()-top)
 inside=bool(np.all(abs(vertices[:,:2]-d.geom_xpos[table,:2])<=m.geom_size[table,:2]))
 caprows=[]
 for cap in [1.,10.]:
  e=ClearanceEvaluator(m,[o['name'] for o in episode.metadata['metadata']['scene']['obstacles']],cap)
  rr=next(r for r in e.measure(d) if r['body']==row['body'] and r['environment']=='table');caprows.append(rr['distance_m'])
 audit.append(dict(case=case,analytic_mesh_vertex_table_gap_m=exact,query_gap_m=row['distance_m'],
  mesh_footprint_inside_table=inside,cap_1m_and_10m=caprows,
  passed=inside and abs(exact-row['distance_m'])<1e-6 and abs(caprows[0]-caprows[1])<1e-8))
(folder.parent/'geometry_audit.json').write_text(json.dumps(audit,indent=2)+'\n')
for name in ['perception_mpc/analysis/whole_arm_clearance.py','perception_mpc/analysis/episode_score.py','perception_mpc/simulation/experiment.py','tests/test_whole_arm_clearance.py']:
 target=dest/'source_snapshot'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(root/name,target)
(dest/'raw_artifacts.json').write_text(json.dumps(dict(scope='Posthoc analysis of the two retired deadline-v3 recordings, not new independent trials',
 distance_logs='outputs/analysis/whole_arm_clearance_v3/{nominal,combined}/clearance.csv.gz',
 recordings='outputs/runs/deadline_admission_v3/{nominal,combined}/recording',
 rejected_development='outputs/analysis/whole_arm_clearance_v1/combined uses the inaccurate legacy backend; excluded'),indent=2)+'\n')
print(json.dumps(audit,indent=2));assert all(r['passed'] for r in audit)
