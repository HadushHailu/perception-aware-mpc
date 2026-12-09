import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
p=Path('results/covariance_multitask_evaluation_analysis_v1');r=json.loads((p/'analysis.json').read_text());fig,axs=plt.subplots(1,3,figsize=(12,3.8),layout='constrained')
cs=[c for c in r['cells'] if c['condition']=='combined'];names=['Passage','Precision','Stacking'];x=np.arange(3)
for method,col,shift,label in [('G-F','#d97706',-.18,'Fixed covariance'),('G-A','#167c80',.18,'Adaptive covariance')]:
 axs[0].bar(x+shift,[100*c['coverage_levels'][method]['0.95'] for c in cs],.34,color=col,label=label)
 axs[1].bar(x+shift,[100*c[method]['passed']/30 for c in cs],.34,color=col)
axs[0].axhline(95,color='black',ls='--',lw=1,label='Nominal 95%')
axs[0].set(ylabel='Empirical coverage (%)',title='Held-position 95% ellipsoid',ylim=(0,110));axs[1].set(ylabel='Success (%)',title='Strict task success (30 pairs)',ylim=(0,110))
for i,c in enumerate(cs):
 a=r['primary'][c['task']];v=100*a['difference_A_minus_F'];lo,hi=np.array(a['interval'])*100
 axs[2].errorbar(v,i,xerr=[[v-lo],[hi-v]],fmt='o',color='#167c80',capsize=4)
axs[2].axvline(0,color='black',lw=1);axs[2].set(yticks=x,yticklabels=names,xlabel='Adaptive − fixed (percentage points)',title='Absolute coverage error\n98.33% paired intervals');axs[2].invert_yaxis()
for ax in axs[:2]:ax.set_xticks(x,names)
axs[0].legend(fontsize=8,loc='lower right');fig.suptitle('Combined sensing faults: calibration improves; task benefit varies',fontsize=12)
for ext in ['png','pdf','svg']:fig.savefig(p/('combined_outcomes.'+ext),dpi=200)
