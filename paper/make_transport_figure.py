"""Compose a publication figure from exact saved paths and rendered robot states."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Rectangle,Polygon
from matplotlib.lines import Line2D
P=Path(__file__).resolve().parent;d=json.loads((P/'trajectory_data.json').read_text())
t=np.asarray(d['times_s']);xyz=np.asarray(d['payload_positions_m']);tool=np.asarray(d['grasp_site_positions_m'])
C=['#2166ac','#d97706','#8856a7','#298c59']
def color(t):return C[0] if t<1.5 else C[2] if 4.4<=t<5.2 else C[1] if t<7 else C[3]
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':8,'axes.titlesize':9,'axes.labelsize':8,'xtick.labelsize':7,'ytick.labelsize':7,'pdf.fonttype':42,'ps.fonttype':42})
fig=plt.figure(figsize=(7.16,5.25),layout='constrained')
fig.get_layout_engine().set(rect=(0,.08,1,.92))
gs=fig.add_gridspec(2,1,height_ratios=[3.2,1.35])
gtop=gs[0].subgridspec(1,2,width_ratios=[1.65,1],wspace=.06)
ax=fig.add_subplot(gtop[0]);ax.imshow(plt.imread(P/'figures/transport_frames/trajectory_scene.png'));ax.axis('off')
ax.set_title('(a) Executed transport in the 3D scene',loc='left',pad=7)
ax.text(.02,.03,'Robot pose: 5.5 s | path: 0–9.9 s',transform=ax.transAxes,color='white',fontsize=7,bbox={'facecolor':'#222','alpha':.8,'edgecolor':'none','pad':3})
bx=fig.add_subplot(gtop[1]);s=d['scene']
for wall in s['obstacles']:
 x,y=np.asarray(wall['position_xy'])*1000;w,h=np.asarray(wall['size'][:2])*1000
 bx.add_patch(Rectangle((x-w/2,y-h/2),w,h,facecolor='#738297',edgecolor='#4c596b',lw=.8,zorder=1))
 bx.text(x,y,'Wall',rotation=90,ha='center',va='center',fontsize=6,color='white')
x,y=np.asarray(s['target']['position_xy'])*1000;w,h=np.asarray(s['target']['size_xy'])*1000
bx.add_patch(Rectangle((x-w/2,y-h/2),w,h,facecolor='#e2f2e8',edgecolor='#298c59',lw=.8,zorder=0));bx.text(x-w/2+4,y+h/2-13,'Target',fontsize=7,color='#236c46')
# Every saved payload sample participates in the plan-view line collection.
points=xyz[:,:2]*1000;segments=np.stack([points[:-1],points[1:]],axis=1)
bx.add_collection(LineCollection(segments,colors=[color(v) for v in t[:-1]],linewidths=2.2,zorder=4))
bx.plot(tool[:,0]*1000,tool[:,1]*1000,color='#222',ls='--',lw=.8,zorder=3)
def hull(points):
 p=sorted(set(map(tuple,points)))
 def cross(o,a,b):return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
 lower=[]
 for v in p:
  while len(lower)>1 and cross(lower[-2],lower[-1],v)<=0:lower.pop()
  lower.append(v)
 upper=[]
 for v in reversed(p):
  while len(upper)>1 and cross(upper[-2],upper[-1],v)<=0:upper.pop()
  upper.append(v)
 return lower[:-1]+upper[:-1]
for k in d['keyframes']:
 xy=np.asarray(k['payload_position_m'])[:2]*1000
 footprint=hull(np.asarray(k['payload_corners_m'])[:,:2]*1000)
 col=color(k['requested_time_s']);bx.add_patch(Polygon(footprint,closed=True,facecolor='none',edgecolor=col,lw=.8,ls=':',zorder=2))
 bx.text(*xy,str(k['label']),ha='center',va='center',fontsize=6.5,zorder=5,bbox={'boxstyle':'circle,pad=0.18','fc':'white','ec':col,'lw':1})
# Entry and exit are geometric planes; they are not assumed equal to footprint entry.
for label,y in [('Entry',s['passage']['entry_y_m']*1000),('Exit',s['passage']['exit_y_m']*1000)]:
 bx.plot([290,510],[y,y],color='#aaa',ls=':',lw=.6,zorder=0)
 bx.text(550,y,label,va='center',ha='left',fontsize=6,color='#555')
bx.set(xlim=(235,600),ylim=(-235,345),xlabel='World x (mm)',ylabel='World y (mm)',title='(b) Payload and grasp-site paths',xticks=[250,350,450,550],yticks=[-200,-100,0,100,200,300])
bx.set_aspect('equal');bx.grid(alpha=.12);bx.spines[['top','right']].set_visible(False)
gbottom=gs[1].subgridspec(1,4,wspace=.015)
labels=['Lift / noise begins','Outage onset','Post-outage transfer','Lowering to target']
for j,k in enumerate(d['keyframes']):
 a=fig.add_subplot(gbottom[j]);a.imshow(plt.imread(P/f"figures/transport_frames/pose_{k['label']}.png"));a.axis('off')
 a.set_title(f"{k['label']}   {k['requested_time_s']:.1f} s",loc='left',fontsize=8,pad=4,color=color(k['requested_time_s']))
 a.text(.5,-.04,labels[j],transform=a.transAxes,ha='center',va='top',fontsize=7)
legend=[Line2D([0],[0],color=c,lw=2,label=l) for c,l in zip(C,['Nominal sensing','Increased noise','Camera outage','After noise reset'])]
legend.append(Line2D([0],[0],color='#222',lw=1,ls='--',label='Grasp-site path'))
fig.legend(handles=legend,loc='lower center',ncol=3,frameon=False,fontsize=7,columnspacing=1.5,handlelength=2)
for ext in ['pdf','svg','png']:fig.savefig(P/f'figures/robot_transport_trajectory.{ext}',dpi=300,facecolor='white')
plt.close(fig)
print('Saved robot_transport_trajectory.pdf, .svg, .png')
