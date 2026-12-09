"""Draw executed paths from portable frozen data; no simulation or optimization."""
from pathlib import Path
import json, hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.collections import LineCollection
from mpl_toolkits.mplot3d.art3d import Poly3DCollection, Line3DCollection
P=Path(__file__).resolve().parent
M=json.loads((P/'all_motion_manifest.json').read_text())
assert hashlib.sha256((P/'all_motion_data.npz').read_bytes()).hexdigest()==M['npz_sha256']
D=np.load(P/'all_motion_data.npz',allow_pickle=False)
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':8,'axes.titlesize':9,'axes.labelsize':8,'xtick.labelsize':7,'ytick.labelsize':7,'pdf.fonttype':42,'ps.fonttype':42})
GROUPS=[('S0','G-F','#2374ad','Nominal sensing · fixed covariance'),('S0','G-A','#168477','Nominal sensing · adaptive covariance'),('S2','G-F','#d7811b','Sensing faults · fixed covariance'),('S2','G-A','#9254a1','Sensing faults · adaptive covariance')]
PHASES={'lift':('#2374ad','Lift'), 'transfer':('#de8b17','Transfer'), 'lower':('#168477','Lower'), 'release':('#ba4684','Release'), 'retreat':('#7957a4','Retreat'), 'settle':('#656565','Settle')}
def cuboid(ax,center,size,color,alpha):
 x,y,z=center;dx,dy,dz=np.array(size)/2
 v=np.array([[x+a*dx,y+b*dy,z+c*dz] for a,b,c in [(-1,-1,-1),(1,-1,-1),(1,1,-1),(-1,1,-1),(-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1)]])
 faces=[[v[i] for i in ids] for ids in [(0,1,2,3),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]]
 ax.add_collection3d(Poly3DCollection(faces,facecolors=color,edgecolors='#738297',linewidths=.3,alpha=alpha))
def scene(ax):
 for x in [.27,.53]:cuboid(ax,[x,.06,.96],[.04,.10,.40],'#9da9b8',.12)
 cuboid(ax,[.36,.24,.758],[.20,.14,.004],'#a1cfac',.25)
 ax.set(xlim=(.22,.57),ylim=(-.23,.35),zlim=(.75,1.25),xlabel='World x (m)',ylabel='World y (m)',zlabel='World z (m)')
 ax.set_xticks([.25,.40,.55]);ax.set_yticks([-.2,0,.2]);ax.set_zticks([.8,1.,1.2])
 ax.view_init(elev=23,azim=-55);ax.set_box_aspect((.35,.58,.50))
 ax.tick_params(pad=0);ax.xaxis.labelpad=2;ax.yaxis.labelpad=2;ax.zaxis.labelpad=3
 for axis in (ax.xaxis,ax.yaxis,ax.zaxis):
  axis.pane.fill=False;axis._axinfo['grid']['color']=(.6,.6,.6,.15)
def save(fig,name):
 for ext in ['pdf','svg','png']:fig.savefig(P/f'figures/{name}.{ext}',dpi=300,facecolor='white')
 plt.close(fig)
# Four panels avoid obscuring methods when full paths nearly coincide.
fig=plt.figure(figsize=(7.16,6.5))
fig.subplots_adjust(left=.01,right=.93,bottom=.14,top=.93,wspace=.10,hspace=.46)
for j,(condition,method,color,title) in enumerate(GROUPS):
 ax=fig.add_subplot(2,2,j+1,projection='3d');scene(ax)
 rows=[r for r in M['cases'] if r['condition']==condition and r['method']==method];assert len(rows)==30
 for r in rows:
  xyz=D[r['case_id']+'_tool'];ax.plot(*xyz.T,color=color,lw=.65,alpha=.25)
  payload=D[r['case_id']+'_payload'];ax.plot(*payload.T,color='#666666',lw=.45,ls='--',alpha=.20)
 r=next(r for r in rows if r['block']==1);xyz=D[r['case_id']+'_tool'];payload=D[r['case_id']+'_payload']
 ax.plot(*xyz.T,color=color,lw=1.5,alpha=1)
 ax.plot(*payload.T,color='#343a40',lw=.8,ls='--',alpha=.8)
 ax.scatter(*xyz[0],color='black',s=12,marker='o',depthshade=False)
 ax.scatter(*xyz[-1],color='black',s=16,marker='s',depthshade=False)
 ax.set_title(f'({chr(97+j)}) {title}\n30 trials · {sum(r["strict_success"] for r in rows)}/30 strict successes',color=color,pad=4,fontsize=8.5)
fig.legend(handles=[Line2D([],[],color='#777',lw=.7,alpha=.45,label='All 30 grasp-site paths'),Line2D([],[],color='#666',lw=.5,ls='--',alpha=.5,label='All 30 payload paths'),Line2D([],[],color='#777',lw=1.6,label='Block 1 grasp site'),Line2D([],[],color='#343a40',lw=.8,ls='--',label='Block 1 payload center'),Line2D([],[],marker='o',color='black',ls='',markersize=3,label='Start'),Line2D([],[],marker='s',color='black',ls='',markersize=3,label='End')],loc='lower center',ncol=3,frameon=False,fontsize=7)
save(fig,'all_executed_trajectories')
# Phase labels use recorded transitions, not inferred events from the path.
cid=M['highlight_case'];t=D[cid+'_time'];xyz=D[cid+'_tool'];payload=D[cid+'_payload'];ph=D[cid+'_phase']
sel=np.unique(np.r_[np.arange(0,len(t),10),np.flatnonzero(np.r_[True,ph[1:]!=ph[:-1]]),len(t)-1])
fig=plt.figure(figsize=(7.16,4.05));fig.subplots_adjust(left=.02,right=.98,bottom=.22,top=.90,wspace=.29)
ax=fig.add_subplot(1,2,1,projection='3d');scene(ax)
segments=np.stack([xyz[sel[:-1]],xyz[sel[1:]]],axis=1)
colors=[PHASES.get(p,('#444','Initial'))[0] for p in ph[sel[:-1]]]
ax.add_collection3d(Line3DCollection(segments,colors=colors,linewidths=2.2))
ax.plot(*payload[sel].T,color='#343a40',lw=1,ls='--')
ax.set_title('(a) Complete executed path',fontsize=9)
ax.scatter(*xyz[0],color='black',s=14,depthshade=False);ax.scatter(*xyz[-1],color='black',s=18,marker='s',depthshade=False)
bx=fig.add_subplot(1,2,2)
segments=np.stack([np.c_[t[:-1],xyz[:-1,2]],np.c_[t[1:],xyz[1:,2]]],axis=1)
bx.add_collection(LineCollection(segments,colors=[PHASES.get(p,('#444','Initial'))[0] for p in ph[:-1]],linewidths=2))
bx.plot(t,payload[:,2],ls='--',color='#343a40',lw=1)
bx.axvspan(4.4,5.2,color='#999',alpha=.20,zorder=0)
bx.text(4.8,1.235,'Camera\noutage',ha='center',va='top',fontsize=7,color='#555')
changes=np.flatnonzero(np.r_[True,ph[1:]!=ph[:-1]])
phase_times=[]
for start,end in zip(changes,np.r_[changes[1:],len(t)-1]):
 phase=str(ph[start]);a,b=float(t[start]),float(t[end])
 if phase=='initial':continue
 color,label=PHASES[phase];phase_times.append({'phase':phase,'start_s':a,'end_s':b})
 bx.plot([a,b],[.755,.755],color=color,lw=5,solid_capstyle='butt')
 if a>0:bx.axvline(a,color='#bbb',lw=.5,ls=':',zorder=0)
bx.set(xlim=(0,15),ylim=(.74,1.25),xticks=[0,3,6,9,12,15],xlabel='Simulation time (s)',ylabel='World height (m)',title='(b) Grasp-site and payload height')
bx.spines[['top','right']].set_visible(False);bx.grid(alpha=.12)
handles=[Line2D([],[],color=c,lw=2,label=label) for c,label in PHASES.values()]
handles += [Line2D([],[],color='#343a40',ls='--',lw=1,label='Payload center'),Line2D([],[],marker='o',color='black',ls='',markersize=3,label='Start'),Line2D([],[],marker='s',color='black',ls='',markersize=3,label='End')]
fig.legend(handles=handles,loc='lower center',ncol=5,frameon=False,fontsize=7,columnspacing=1.2)
fig.text(.5,.12,'Color = recorded task phase; solid path = grasp site; dashed path = payload center',ha='center',fontsize=7)
save(fig,'motion_by_task_phase')
(P/'motion_figure_validation.json').write_text(json.dumps({'cases':120,'group_sizes':M['group_sizes'],'retained_failed_episodes':sum(not r['strict_success'] for r in M['cases']),'representative':cid,'phase_intervals':phase_times,'max_tool_reconstruction_error_m':max(r['max_tool_reconstruction_error_m'] for r in M['cases']),'new_episodes':0,'new_optimizations':0,'plot_scope':'Executed simulator truth; no causal or equivalence inference from overlap.'},indent=2)+'\n')
print('Saved all_executed_trajectories and motion_by_task_phase (PDF, SVG, PNG).')
