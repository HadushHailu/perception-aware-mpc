"""Publication figures from frozen reports and cached execution; no simulation.

Coverage: equal-weight per-seed proportions, pair-complete windows, whole-block
bootstrap (10000, seed 892000001), descriptive pointwise 95% intervals.
Placement: every nominal/combined case, pair links only for completed motions;
early-stop final distances appear separately and are not placement outcomes.
"""
from pathlib import Path
import json, hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle, Circle
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results/publication_figures_v1'; OUT.mkdir(exist_ok=True)
FIG=ROOT/'paper/figures'
source=ROOT/'outputs/covariance_multitask_evaluation_v1/report.json'
rows=json.loads(source.read_text())
analysis=json.loads((ROOT/'results/covariance_multitask_evaluation_analysis_v1/analysis.json').read_text())
manifest=json.loads((ROOT/'results/covariance_multitask_trajectories_v1/manifest.json').read_text())
assert len(rows)==480 and hashlib.sha256(source.read_bytes()).hexdigest()==analysis['verification']['report_sha256']
lookup={(r['task'],r['condition'],r['method'],r['pair_index']):r for r in rows}
tasks=['passage','precision','stack']; names=['Passage','Precision placement','Stacking']; colors=['#c87900','#237c9c']; methods=['G-F','G-A']; levels=['0.5','0.8','0.9','0.95','0.99']
plt.rcParams.update({'font.family':'serif','font.serif':['STIXGeneral'],'font.size':8,'axes.titlesize':8,'axes.labelsize':8,'xtick.labelsize':8,'ytick.labelsize':8,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42,'svg.fonttype':'none'})
validation={'episodes_available':480,'new_episodes':0,'new_optimizer_runs':0,'report_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'coverage':[],'placement':[]}
def save(fig,name):
 for ext in ['pdf','png','svg']: fig.savefig(OUT/(name+'.'+ext),dpi=220,bbox_inches='tight')
 (FIG/(name+'.pdf')).write_bytes((OUT/(name+'.pdf')).read_bytes());plt.close(fig)
weights=np.random.default_rng(892000001).multinomial(30,np.full(30,1/30),size=10000)
fig,axes=plt.subplots(2,3,figsize=(7.1,3.6),sharex=True,sharey=True)
for j,(task,name) in enumerate(zip(tasks,names)):
 for k,condition in enumerate(['nominal','combined']):
  ax=axes[k,j]; pairs=[[lookup[task,condition,m,i] for m in methods] for i in range(30)]
  ok=np.array([all(r['calibration']['complete_window'] for r in pair) for pair in pairs]); w=weights[:,ok];den=w.sum(1);valid=den>0
  ax.plot([45,100],[45,100],':',color='#555',lw=1)
  entry={'task':task,'condition':condition,'complete_pairs':int(ok.sum()),'methods':{}}
  for mi,col in enumerate(colors):
   vals=np.array([[pair[mi]['calibration']['metrics']['coverage'][l] for l in levels] for pair,keep in zip(pairs,ok) if keep]);mean=vals.mean(0);boot=w[valid]@vals/den[valid,None];lo,hi=np.quantile(boot,[.025,.975],axis=0)
   x=np.array(list(map(float,levels)))*100;ax.fill_between(x,lo*100,hi*100,color=col,alpha=.14);ax.plot(x,mean*100,color=col,marker=['o','s'][mi],ms=3,lw=1.3)
   entry['methods'][methods[mi]]={'mean':mean.tolist(),'interval95':np.stack([lo,hi],axis=1).tolist()}
  validation['coverage'].append(entry)
  ax.set_title(f'({chr(97+3*k+j)})',fontsize=8);ax.grid(alpha=.18);ax.set_xlim(46,101);ax.set_ylim(0,104);ax.set_xticks([50,80,95]);ax.set_yticks([0,25,50,75,100])
  if j==0:ax.set_ylabel('Observed coverage (%)')
  if k==1:ax.set_xlabel('Nominal coverage (%)')
fig.subplots_adjust(bottom=.10,hspace=.52,wspace=.2);save(fig,'calibration_reliability')
# All pairs shown on a common symmetric-log axis: linear near the threshold,
# logarithmic beyond 15 mm so distant final positions are retained.
fig,axes=plt.subplots(2,3,figsize=(7.1,3.8),sharey=True)
for j,(task,name) in enumerate(zip(tasks,names)):
 for k,cond in enumerate(['nominal','combined']):
  ax=axes[k,j];stops=0;fail=0;complete=0
  for i in range(30):
   pair=[lookup[task,cond,m,i] for m in methods];jitter=(i-14.5)*.008
   values=[r['result']['placement_error_xy_m']*1000 for r in pair]
   if all(r['result']['completed'] for r in pair):ax.plot([jitter,1+jitter],values,color='#777',lw=.5,alpha=.35,zorder=1)
   for mi,(r,y) in enumerate(zip(pair,values)):
    done=r['result']['completed'];failure=r['status']!='passed';fail+=failure;stops+=not done;complete+=done
    if done:ax.scatter(mi+jitter,y,s=13,marker='x' if failure else 'o',color=colors[mi],alpha=.8,linewidths=.7,zorder=3)
    else:ax.scatter(mi+jitter,y,s=28,marker='s',facecolors='none',edgecolors='#b1283b',linewidths=1,zorder=4)
  tolerance=5 if task=='precision' else 10
  ax.axhline(tolerance,color='#32855b',ls=':',lw=1.2);ax.set_yscale('symlog',linthresh=15,linscale=1);ax.set_ylim(0,500);ax.set_yticks([0,5,10,15,50,150,450],labels=['0','5','10','15','50','150','450']);ax.set_xlim(-.4,1.4);ax.set_xticks([0,1],['Fixed','Adaptive']);ax.grid(axis='y',alpha=.16)
  ax.set_title(f'({chr(97+3*k+j)})',fontsize=8)
  if j==0:ax.set_ylabel('XY error (mm; symlog scale)')
  validation['placement'].append({'task':task,'condition':cond,'cases':60,'completed':complete,'early_stops':stops,'strict_failures_retained':fail})
fig.subplots_adjust(bottom=.10,hspace=.52,wspace=.18)
save(fig,'paired_placement_errors')
# Effects with their existing, documented uncertainty intervals.
fig,axes=plt.subplots(1,2,figsize=(7.1,1.9)); y=np.arange(3)
for ax,kind in zip(axes,['primary','success']):
 for i,t in enumerate(tasks):
  p=analysis['primary'][t] if kind=='primary' else next(c['strict_protocol_success'] for c in analysis['cells'] if c['task']==t and c['condition']=='combined')
  v=p['difference_A_minus_F'] if kind=='primary' else p['estimate']; lo,hi=p['interval'] if kind=='primary' else p['interval95']
  ax.errorbar(v*100,i,xerr=np.array([[v-lo],[hi-v]])*100,fmt='o',color='#237c9c',capsize=3)
 ax.axvline(0,ls=':',color='#777');ax.set_yticks(y,names);ax.invert_yaxis();ax.grid(axis='x',alpha=.16);ax.set_xlabel('Adaptive minus fixed (pp)')
 ax.set_title('(a)' if kind=='primary' else '(b)',fontsize=8)
fig.tight_layout(w_pad=2);save(fig,'multitask_effect_intervals')
# Geometry is explicitly a frozen-configuration schematic, not a rendering.
fig,axes=plt.subplots(1,3,figsize=(7.1,2.6))
for ax,t,name in zip(axes,tasks,names):
 s=manifest['scenes'][t];c=np.array(s['target']['position_xy'])*1000;size=np.array(s['target']['size_xy'])*1000
 ax.add_patch(Rectangle(c-size/2,*size,fc='#e1efe4',ec='#32855b'));ax.text(c[0],c[1]+size[1]/2+12,f'{int(round(size[0]))} x {int(round(size[1]))} mm',ha='center',fontsize=8)
 for ob in s['obstacles']:
  pos=np.array(ob['position_xy'])*1000;sz=np.array(ob['size'][:2])*1000;ax.add_patch(Rectangle(pos-sz/2,*sz,fc='#8492a5',ec='#536071'))
 o=np.array(s['object']['position_xy'])*1000;sz=np.array(s['object']['size'][:2])*1000;ax.add_patch(Rectangle(o-sz/2,*sz,fc='#efd2a2',ec=colors[0]));ax.text(*o,'Payload',ha='center',va='center',fontsize=8)
 ax.plot(*c,'+',color='#32855b');ax.text(c[0],c[1], 'Support' if t=='stack' else 'Target',ha='center',va='bottom',fontsize=8)
 if t=='passage':ax.annotate('',xy=(290,60),xytext=(510,60),arrowprops={'arrowstyle':'<->','color':'#555'});ax.text(400,80,'220 mm',ha='center',fontsize=8)
 else:ax.text(400,60,'Open workspace',ha='center',fontsize=8,color='#555')
 ax.set_title(f'({chr(97+tasks.index(t))})');ax.set_xlim(235,590);ax.set_ylim(-230,350);ax.set_aspect('equal');ax.set_xlabel('World x (mm)');ax.set_xticks([250,400,550]);ax.grid(alpha=.12)
axes[0].set_ylabel('World y (mm)');fig.subplots_adjust(bottom=.18,wspace=.3,top=.9);save(fig,'multitask_setup')
# Compact combined-fault trajectories; every case in this condition retained.
loaded=np.load(ROOT/'results/covariance_multitask_trajectories_v1/trajectories.npz',allow_pickle=False)
fig,axes=plt.subplots(2,3,figsize=(7.1,4.0),gridspec_kw={'height_ratios':[1.65,1]})
for j,(t,name) in enumerate(zip(tasks,names)):
 s=manifest['scenes'][t];c=np.array(s['target']['position_xy'])*1000;sz=np.array(s['target']['size_xy'])*1000
 for k in range(2):
  ax=axes[k,j];ax.add_patch(Rectangle(c-sz/2,*sz,fc='#e1efe4',ec='#32855b',lw=.8))
  for ob in s['obstacles']:
   p=np.array(ob['position_xy'])*1000;z=np.array(ob['size'][:2])*1000;ax.add_patch(Rectangle(p-z/2,*z,fc='#8492a5',ec='#536071',lw=.8))
  for i in range(30):
   for mi,m in enumerate(methods):
    r=lookup[t,'combined',m,i];cid=r['case_id'];xy=loaded[cid+'_payload'][:,:2]*1000;ph=loaded[cid+'_phase'];sel=np.unique(np.r_[np.arange(0,len(xy),10),np.flatnonzero(np.r_[True,ph[1:]!=ph[:-1]]),len(xy)-1])
    ax.plot(xy[sel,0],xy[sel,1],color=colors[mi],lw=.55,alpha=.35,rasterized=True)
    ax.plot(*xy[-1],marker='x' if r['status']!='passed' else '.',ms=3,color=colors[mi],alpha=.8)
    if not r['result']['completed']:ax.plot(*xy[-1],marker='s',mfc='none',mec='#b1283b',ms=5)
  ax.set_aspect('equal');ax.grid(alpha=.15);ax.set_xlabel('World x (mm)')
  if j==0:ax.set_ylabel('World y (mm)')
  if k==0:ax.set_xlim(235,590);ax.set_ylim(-235,380);ax.set_title(f'({chr(97+j)})',fontsize=8);ax.set_xticks([250,400,550])
  else:ax.add_patch(Circle(c,5 if t=='precision' else 10,fill=False,ec='#32855b',ls=':'));ax.set_xlim(c[0]-30,c[0]+30);ax.set_ylim(c[1]-30,c[1]+30);ax.set_title(f'({chr(100+j)})',fontsize=8)
loaded.close();fig.subplots_adjust(bottom=.10,hspace=.48,wspace=.28,top=.94);save(fig,'combined_trajectories')
validation['bootstrap']={'draws':10000,'seed':892000001,'unit':'whole paired seed block','intervals':'descriptive pointwise 95%; not simultaneous bands'}
(OUT/'validation.json').write_text(json.dumps(validation,indent=2)+'\n')
print('Generated five publication figures from frozen existing data.')
