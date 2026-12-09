"""Plot the frozen passage report; python plot_passage.py REPORT OUTPUT."""
import json,sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
report=json.loads(Path(sys.argv[1]).read_text());output=Path(sys.argv[2]);output.parent.mkdir(parents=True,exist_ok=True)
fig,axes=plt.subplots(2,2,figsize=(9,6),sharex=True,constrained_layout=True)
widths=[.22,.18,.14];x=np.arange(3);styles=[('belief-grasp-calibrated','Spectral','#426c9b'),('belief-grasp-directional','Directional','#d58835')]
for col,condition in enumerate(['nominal','combined']):
 for i,(method,label,color) in enumerate(styles):
  groups=[[r for r in report['runs'] if r['width_m']==w and r['scenario']==condition and r['controller']==method] for w in widths]
  successes=[sum(r['success'] for r in g) for g in groups]
  active=[100*sum(r['object_obstacle_active_nodes'] for r in g)/sum(r['object_obstacle_eligible_nodes'] for r in g) for g in groups]
  positions=x+(i-.5)*.34
  bars=axes[0,col].bar(positions,successes,.32,color=color,label=label)
  axes[0,col].bar_label(bars,labels=[f'{n}/3' for n in successes],padding=3,fontsize=9)
  axes[1,col].bar(positions,active,.32,color=color)
 axes[0,col].set_title('Nominal sensing' if condition=='nominal' else 'Delay + noise + dropout')
 axes[0,col].set_ylim(0,3.6);axes[0,col].set_yticks([0,1,2,3]);axes[0,col].grid(axis='y',alpha=.2);axes[0,col].set_axisbelow(True)
 axes[1,col].set_ylim(0,5.5);axes[1,col].set_xticks(x, ['220','180','140']);axes[1,col].set_xlabel('Passage width (mm)');axes[1,col].grid(axis='y',alpha=.2);axes[1,col].set_axisbelow(True)
 axes[0,col].legend(fontsize=9,loc='lower left')
axes[0,0].set_ylabel('Strict successful episodes')
axes[1,0].set_ylabel('Active object/wall nodes (%)\nAccepted held plans; slack ≤ 1 mm')
fig.suptitle('Passage-width pilot: same covariance and nominal risk parameter',fontsize=13)
fig.savefig(output,dpi=180);fig.savefig(output.with_suffix('.pdf'));plt.close(fig)
