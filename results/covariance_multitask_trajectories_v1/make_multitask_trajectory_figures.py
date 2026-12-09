"""Plot recorded trajectories in world XY, retaining every prescribed case."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Circle
from matplotlib.lines import Line2D
ROOT=Path(__file__).resolve().parent.parent;OUT=ROOT/'results/covariance_multitask_trajectories_v1'
manifest=json.loads((OUT/'manifest.json').read_text());loaded=np.load(OUT/'trajectories.npz',allow_pickle=False);data={k:loaded[k] for k in loaded.files};loaded.close()
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42,'svg.fonttype':'none'})
colors={'G-F':'#df8500','G-A':'#237c9c'};titles={'passage':'Passage transport','precision':'Precision placement','stack':'Stacking'};conditions={'nominal':'Nominal','noise_only':'Noise only','outage_only':'Outage only','combined':'Noise + outage'}
counts={}
def draw(ax,task,condition,zoom=False,compact=False):
 scene=manifest['scenes'][task];target=scene['target'];center=np.array(target['position_xy'])*1000;size=np.array(target['size_xy'])*1000
 ax.add_patch(Rectangle(center-size/2,*size,facecolor='#e1efe4',edgecolor='#32855b',lw=1.2,zorder=0))
 if zoom:
  tol=5 if task=='precision' else 10;ax.add_patch(Circle(center,tol,fill=False,ls=':',ec='#32855b',lw=1.1));ax.plot(*center,'+',color='#32855b',ms=8)
 else:
  ax.text(center[0]-size[0]/2+5,center[1]+size[1]/2-12,'Target' if task!='stack' else 'Support / target',fontsize=7 if compact else 9,color='#246d49')
 for obs in scene['obstacles']:
  c=np.array(obs['position_xy'])*1000;s=np.array(obs['size'][:2])*1000
  ax.add_patch(Rectangle(c-s/2,*s,fc='#8492a5',ec='#536071',lw=1,zorder=0))
  if not zoom:ax.text(*c,'Wall',rotation=90,ha='center',va='center',fontsize=7,color='white')
 if task=='passage' and not zoom:
  for label,key in [('Entry','entry_y_m'),('Exit','exit_y_m')]:
   y=scene['passage'][key]*1000;ax.hlines(y,290,510,color='#999999',ls=':',lw=.8);ax.text(505,y+4,label,ha='right',fontsize=7,color='#666666')
 rows=[r for r in manifest['cases'] if r['task']==task and r['condition']==condition];assert len(rows)==60
 counts[task+'/'+condition]=len(rows)
 for r in rows:
  cid=r['case_id'];col=colors[r['method']];time=data[cid+'_time'];ph=data[cid+'_phase'];bound=np.flatnonzero(np.r_[True,ph[1:]!=ph[:-1]])
  sel=np.unique(np.r_[np.arange(0,len(time),10),bound,len(time)-1])
  xy=data[cid+'_payload'][sel,:2]*1000
  ax.plot(xy[:,0],xy[:,1],color=col,lw=.65 if compact else .8,alpha=.33,zorder=2,rasterized=True)
  if not zoom:
   tool=data[cid+'_tool'][sel,:2]*1000;ax.plot(tool[:,0],tool[:,1],color=col,lw=.45,ls=(0,(3,3)),alpha=.18,zorder=1,rasterized=True)
  end=data[cid+'_payload'][-1,:2]*1000
  ax.plot(*end,marker='x' if r['status']!='passed' else '.',ms=4 if zoom else 2.5,color=col,alpha=.85,lw=.7)
  if not r['completed']:ax.plot(*end,marker='s',mfc='none',mec='#b1283b',ms=6,lw=.8)
 ax.set_aspect('equal',adjustable='box');ax.grid(alpha=.16);ax.set_xlabel('World x (mm)');ax.set_ylabel('World y (mm)')
 if zoom:
  ax.set_xlim(center[0]-30,center[0]+30);ax.set_ylim(center[1]-30,center[1]+30);ax.set_title('Placement detail (payload)',fontsize=10)
 else:
  ax.set_xlim(235,590);ax.set_ylim(-235,380);ax.set_xticks([250,350,450,550]);ax.set_title(f'{titles[task]}\n{conditions[condition]}',fontsize=9 if compact else 12)
 nfail=sum(r['status']!='passed' for r in rows)
 ax.text(.02,.015,f'60 trials; {nfail} strict failures',transform=ax.transAxes,fontsize=6.5 if compact else 8,color='#444444',bbox={'facecolor':'white','alpha':.8,'edgecolor':'none'})
def legend(fig,y):
 handles=[Line2D([],[],color=colors[m],lw=2,label=l) for m,l in [('G-F','Fixed covariance'),('G-A','Adaptive covariance')]]
 handles += [Line2D([],[],color='#555555',lw=1,label='Payload center'),Line2D([],[],color='#555555',ls='--',lw=1,label='Grasp site'),Line2D([],[],color='#555555',marker='x',ls='',label='Strict failure endpoint'),Line2D([],[],color='#b1283b',marker='s',mfc='none',ls='',label='Early stop')]
 fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.5,y),ncol=3,frameon=False,fontsize=9)
def save(fig,name):
 for ext in ['pdf','png','svg']:fig.savefig(OUT/(name+'.'+ext),dpi=230,bbox_inches='tight')
 plt.close(fig)
for task,conds in [('passage',['nominal','noise_only','outage_only','combined']),('precision',['nominal','combined']),('stack',['nominal','combined'])]:
 fig,axes=plt.subplots(2,len(conds),figsize=(3.5*len(conds),9),gridspec_kw={'height_ratios':[2.1,1]})
 for j,c in enumerate(conds):draw(axes[0,j],task,c);draw(axes[1,j],task,c,zoom=True)
 fig.subplots_adjust(top=.92,bottom=.13,hspace=.28,wspace=.32);fig.suptitle(titles[task]+' — all recorded trajectories',fontsize=16)
 legend(fig,.025);fig.text(.5,.005,'Recorded execution, not MPC predictions. Each panel retains 30 trials per method; XY projection hides height.\nZooms can exclude distant endpoints, retained above; dotted circle shows only the center-error tolerance.',ha='center',fontsize=8)
 save(fig,task+'_all_trajectories')
fig,axes=plt.subplots(2,4,figsize=(12,11))
groups=[('passage',c) for c in ['nominal','noise_only','outage_only','combined']]+[(t,c) for t in ['precision','stack'] for c in ['nominal','combined']]
for ax,(t,c) in zip(axes.flat,groups):draw(ax,t,c,compact=True)
fig.subplots_adjust(top=.94,bottom=.1,hspace=.28,wspace=.35);fig.suptitle('All 480 executed trajectories — world XY projection',fontsize=16);legend(fig,.015)
save(fig,'all_tasks_480_trajectories')
(OUT/'figure_validation.json').write_text(json.dumps({'cases':len(manifest['cases']),'group_sizes':counts,'failed_cases_retained':sum(r['status']!='passed' for r in manifest['cases']),'early_stops_retained':sum(not r['completed'] for r in manifest['cases']),'maximum_fk_error_m':max(r['max_fk_error_m'] for r in manifest['cases']),'plot_sampling':'Every tenth recorded sample plus phase boundaries and final state; full recorded arrays retained in trajectories.npz','new_simulations':0,'new_optimizer_runs':0},indent=2)+'\n')
