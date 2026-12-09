"""Render the exploratory paired mechanism audit from portable saved summaries."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
P=Path(__file__).resolve().parent;D=json.loads((P/'motion_mechanism_data.json').read_text())
S=D['aggregated']['S2'];T=D['timeseries'];t=np.array(T['time'][0]);plan=np.array(T['has_plan'][0])
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':8,'axes.titlesize':9,'axes.labelsize':8,'xtick.labelsize':7,'ytick.labelsize':7,'pdf.fonttype':42,'ps.fonttype':42})
fig,axes=plt.subplots(2,2,figsize=(7.16,5.45),layout='constrained')
fig.get_layout_engine().set(rect=(0,.04,1,.96))
blue='#2374ad';orange='#d7811b';purple='#9254a1';green='#168477'
def avg(key):
 x=np.asarray(T[key],dtype=float);out=np.full(x.shape[1],np.nan)
 ok=np.isfinite(x).all(axis=0);out[ok]=x[:,ok].mean(axis=0);return out
def time_axis(ax):
 ax.axvspan(4.4,5.4,color='#999',alpha=.13);ax.axvspan(4.4,5.2,color=purple,alpha=.13)
 ax.axvline(7,color='#777',ls=':',lw=.6)
 ax.set(xlim=(1.5,10),xticks=[1.5,3,4.4,5.4,7,10],xlabel='Command time (s)');ax.grid(alpha=.13)
a=axes[0,0];time_axis(a);a.plot(t,avg('margin_difference_mm'),color=purple,lw=1.5)
a.set(title='(a) Adaptive minus fixed planning margin',ylabel='Mean maximum-margin difference (mm)');a.axhline(0,color='#777',lw=.6)
a.text(4.9,.98,'No new\nplan',transform=a.get_xaxis_transform(),ha='center',va='top',fontsize=7,color='#555')
a.text(7.06,.98,'Noise\nreset',transform=a.get_xaxis_transform(),va='top',fontsize=7,color='#555')
b=axes[0,1];time_axis(b)
b.plot(t,avg('command_separation_mm'),color=blue,lw=1.5,label='Applied target')
b.plot(t,avg('payload_next_separation_mm'),color=orange,lw=1.5,label='Executed payload, next tick')
b.plot(t,avg('stage3_separation_mm'),color='#444',ls='--',lw=.9,label='Future stage-3 grasp site')
b.set(title='(b) Motion differences reach execution',ylabel='Mean paired position separation (mm)');b.legend(frameon=False,fontsize=6.5,loc='lower left')
c=axes[1,0];v=np.asarray(S['primary']['payload_clearance_minimum_difference_mm']['values']);summary=S['primary']['payload_clearance_minimum_difference_mm'];ci=np.asarray(summary['interval95'])
c.axhline(0,color='#888',ls=':',lw=.8);c.scatter(np.arange(1,31),v,s=12,color=green)
c.errorbar(33,summary['mean'],yerr=[[summary['mean']-ci[0]],[ci[1]-summary['mean']]],fmt='D',color=orange,capsize=3,ms=4)
c.set(xlim=(0,35),ylim=(-1.8,6.3),xticks=[1,10,20,30,33],xticklabels=['1','10','20','30','Mean'],xlabel='Paired seed block',ylabel='Minimum payload–wall clearance Δ (mm)',title='(c) Passage clearance: adaptive minus fixed')
c.text(.03,.97,'25 larger · 4 smaller · 1 tied',transform=c.transAxes,va='top',fontsize=7)
c.text(.03,.03,f"Mean +{summary['mean']:.2f} mm; 95% CI [{ci[0]:.2f}, {ci[1]:.2f}]",transform=c.transAxes,fontsize=7);c.grid(axis='y',alpha=.13)
d=axes[1,1];phases=['transfer','lower','release','retreat'];x=np.arange(4)
for shift,key,col,label in [(-.18,'command_target_separation_mm',blue,'Applied target'),(.18,'executed_next_payload_separation_mm',orange,'Executed payload')]:
 vals=[S['phase_'+ph][key]['mean'] for ph in phases]
 d.bar(x+shift,vals,.34,color=col,label=label)
d.set(xticks=x,xticklabels=['Transfer','Lower','Release','Retreat'],ylabel='Mean paired position separation (mm)',title='(d) Differences shrink near placement')
d.legend(frameon=False,fontsize=7);d.grid(axis='y',alpha=.13)
for ax in axes.flat:ax.spines[['top','right']].set_visible(False)
fig.text(.5,.008,'Exploratory analysis of 30 fault-condition pairs; all failed placements retained',ha='center',fontsize=7)
for ext in ['pdf','svg','png']:fig.savefig(P/f'figures/motion_mechanism_audit.{ext}',dpi=300,facecolor='white')
plt.close(fig)
