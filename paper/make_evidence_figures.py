"""Render evidence figures from portable, source-hashed saved data; no simulation."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

ROOT = Path(__file__).resolve().parent
DATA = json.loads((ROOT/'figure_data.json').read_text())
OUT = ROOT/'figures'
OUT.mkdir(exist_ok=True)
BLUE, ORANGE, PURPLE = '#2166ac', '#d97706', '#8856a7'
COLORS = {'G-F': BLUE, 'G-A': ORANGE}
plt.rcParams.update({'font.family':'DejaVu Sans', 'font.size':8,
                     'axes.titlesize':9, 'axes.labelsize':8,
                     'legend.fontsize':7, 'xtick.labelsize':7,
                     'ytick.labelsize':7, 'axes.spines.top':False,
                     'axes.spines.right':False, 'pdf.fonttype':42,
                     'ps.fonttype':42, 'savefig.facecolor':'white'})

def finish(fig, name):
    for ext in ['pdf', 'svg', 'png']:
        fig.savefig(OUT/f'{name}.{ext}', dpi=260)
    plt.close(fig)

# 1. Protocol context alongside actual traversal in every fault case.
fig, (ax, bx) = plt.subplots(1,2,figsize=(7.16,3.55),
                             gridspec_kw={'width_ratios':[1,1.15]},layout='constrained')
rows=[('Camera noise SD',1.5,5.5,'#999999','4 x nominal'),
      ('Camera outage',4.4,.8,PURPLE,'Both cameras'),
      ('Baseline',1.,.5,'#80b1d3',''),
      ('Primary window',1.5,5.5,'#b3cde3','55 updates'),
      ('Outage window',4.4,.8,'#cab2d6','8 updates'),
      ('Recovery',7.,1.5,'#a1d99b','15 updates')]
for i,(label,start,duration,color,inside) in enumerate(rows):
    y=len(rows)-1-i
    ax.broken_barh([(start,duration)],(y-.27,.54),facecolors=color)
    if duration>=1.5:ax.text(start+duration/2,y,inside,ha='center',va='center',fontsize=7)
    elif inside:ax.text(start+duration+.12,y,inside,ha='left',va='center',fontsize=7)
ax.set(yticks=range(6),yticklabels=[r[0] for r in rows[::-1]],xlim=(0,8.7),
       xticks=[0,1.5,4.4,5.2,7,8.5],xlabel='Simulation time (s)',
       title='(a) S2 fault schedule and scoring windows')
ax.tick_params(axis='x',rotation=40);ax.grid(axis='x',alpha=.15)
ax.spines['left'].set_visible(False);ax.tick_params(axis='y',length=0)
bx.axvspan(4.4,5.2,color=PURPLE,alpha=.15)
for row in DATA['passage']:
    y=row['block']+(-.16 if row['method']=='G-F' else .16)
    bx.plot([row['center_entry_s'],row['center_exit_s']],[y,y],color=COLORS[row['method']],lw=1.25)
    bx.scatter(4.4,y,s=5,color=COLORS[row['method']],marker='D',zorder=3)
bx.set(xlim=(4.29,5.98),ylim=(.35,30.65),yticks=[1,5,10,15,20,25,30],
       xlabel='Simulation time (s)',ylabel='Paired seed block',
       title='(b) All 60 actual center traversals')
bx.grid(axis='y',alpha=.15)
fig.get_layout_engine().set(rect=(0,0.08,1,0.92))
fig.legend(handles=[Line2D([0],[0],color=BLUE,label='G-F'),Line2D([0],[0],color=ORANGE,label='G-A'),Patch(color=PURPLE,alpha=.2,label='Scheduled outage'),Line2D([0],[0],marker='D',color='none',markerfacecolor='#444',markersize=3,label='Footprint overlaps at outage onset')],loc='lower center',ncol=4,frameon=False)
finish(fig,'protocol_and_exposure')

# 2. Every primary pair and the frozen aggregate estimate with its archived CI.
fig,(ax,bx)=plt.subplots(1,2,figsize=(7.16,2.8),layout='constrained',gridspec_kw={'width_ratios':[1,1.4]})
r=DATA['paired_calibration'];f=np.array([x['fixed_error_pp'] for x in r]);a=np.array([x['adaptive_error_pp'] for x in r]);d=a-f
assert np.sum(d< -1e-10)==29 and np.sum(np.abs(d)<1e-10)==1
ax.plot([0,95],[0,95],color='#777',ls=':',lw=1,label='Equal coverage error')
ax.scatter(f,a,s=23,color=BLUE,alpha=.7,edgecolors='white',linewidths=.3)
ax.set(xlim=(-3,98),ylim=(-3,98),xticks=[0,25,50,75,95],yticks=[0,25,50,75,95],
       xlabel='Fixed absolute coverage error (pp)',ylabel='Adaptive absolute coverage error (pp)',
       title='(a) All 30 paired window endpoints')
ax.text(.05,.94,'Below diagonal favors adaptation',transform=ax.transAxes,va='top',fontsize=7)
ax.grid(alpha=.15)
bx.axhline(0,color='#777',ls=':',lw=1)
bx.scatter(np.arange(1,31),d,s=20,color=BLUE,label='Individual paired difference')
mean=DATA['primary']['estimate_pp'];lo,hi=DATA['primary']['interval95_pp']
bx.errorbar(34,mean,yerr=[[mean-lo],[hi-mean]],fmt='D',color=ORANGE,capsize=4,markersize=5,label='Mean and paired 95% CI')
bx.axvline(32,color='#bbb',lw=.7)
bx.set(ylim=(-96,12),xlim=(0,36),xticks=[1,10,20,30,34],xticklabels=['1','10','20','30','Mean'],
       yticks=[-90,-60,-30,0],ylabel='Adaptive - fixed coverage error (pp)',
       xlabel='Paired seed block',title='(b) Primary paired effects')
bx.grid(axis='y',alpha=.15)
bx.legend(loc='upper left',frameon=True,facecolor='white',edgecolor='none',framealpha=1)
finish(fig,'paired_calibration_effects')

# 3. The two archived solves are mechanism evidence, not independent task trials.
fig,(ax,bx)=plt.subplots(1,2,figsize=(7.16,2.55),layout='constrained')
probes=DATA['probe']['probes'];stages=np.arange(1,4)
for probe,color,marker in zip(probes,[BLUE,ORANGE],['o','s']):
    label=f"{probe['covariance_scale']:g} x supplied object covariance"
    ax.plot(stages,probe['selected_wall_margins_mm'],marker=marker,color=color,label=label)
    bx.plot(stages,probe['projected_positions_mm'],marker=marker,color=color)
ax.set(xticks=stages,xlabel='Prediction stage (100 ms per step)',ylabel='Selected wall margin (mm)',
       ylim=(0,12),title='(a) Larger covariance increases margins')
ax.legend(loc='upper left',frameon=False)
bx.set(xticks=stages,xlim=(.85,3.8),xlabel='Prediction stage (100 ms per step)',
       ylabel='Planned position along +x (mm)',title='(b) Local planned motion response')
low=probes[0]['projected_positions_mm'][-1];high=probes[1]['projected_positions_mm'][-1]
bx.annotate('',xy=(3.18,high),xytext=(3.18,low),arrowprops={'arrowstyle':'<->','color':'#333','lw':1})
bx.text(3.27,(low+high)/2,f"+{high-low:.3f} mm",va='center',fontsize=8)
for axis in (ax,bx):axis.grid(alpha=.15)
finish(fig,'covariance_motion_probe')

# Rebuild the existing temporal figure with outage shading on every panel.
fig,axes=plt.subplots(4,1,figsize=(7.16,6.2),sharex=True,layout='constrained')
for m in ['G-F','G-A']:
    values=DATA['timeseries'][m];t=[v['time_s'] for v in values]
    for ax,key in zip(axes,['rmse_mm','sqrt_mean_trace_mm','coverage95','blocks']):
        ax.plot(t,[v[key] for v in values],color=COLORS[m],lw=1.1,label=m)
for ax in axes:
    ax.axvspan(1.5,7,color='grey',alpha=.1,zorder=0)
    ax.axvspan(4.4,5.2,color=PURPLE,alpha=.16,zorder=0)
    ax.grid(alpha=.12);ax.set_xlim(0,8.5)
axes[0].set_ylabel('Position RMSE (mm)');axes[0].set_title('S2: mean error, posterior spread, coverage, and available blocks')
axes[0].legend(loc='upper right',ncol=2,frameon=False)
axes[1].set_ylabel(r'$\sqrt{\mathrm{mean}\,\mathrm{tr}(P)}$ (mm)')
axes[2].set(ylabel='95% coverage',ylim=(0,1.04));axes[2].axhline(.95,color='black',ls=':',lw=1)
axes[3].set(ylabel='Available blocks',ylim=(0,31),xlabel='Simulation time (s)')
fig.get_layout_engine().set(rect=(0,0.08,1,0.92))
fig.legend(handles=[Patch(color='grey',alpha=.15,label='Increased noise'),Patch(color=PURPLE,alpha=.2,label='Both cameras absent')],loc='lower center',ncol=2,frameon=False)
finish(fig,'sensing_evolution')
print('Created four reproducible figure sets (PDF, SVG, PNG) from saved evidence.')
