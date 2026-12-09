"""Static figure for the literature benchmark archive; optional matplotlib."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from perception_mpc.paths import ROOT


def plot(archive,output):
    report=json.loads((archive/'report.json').read_text())
    methods=[('author_nominal','Nominal','#888888'),('author_open_loop','Open loop','#b7975b'),
             ('author_output_feedback','Author OF','#2f6798'),('of_project_spectral_xy','OF + spectral','#a060a0'),
             ('of_project_directional','OF + directional','#289573')]
    fig,axes=plt.subplots(1,3,figsize=(13,4),constrained_layout=True)
    for i,(method,label,color) in enumerate(methods):
        summary=next(s for s in report['summary'] if s['method']==method)
        for path in sorted((archive/'episodes').glob('seed_*/'+method+'/episode.json')):
            episode=json.loads(path.read_text());points=np.asarray(episode['states'])
            axes[0].plot(points[:,0],points[:,1],color=color,alpha=.25,lw=.8)
        axes[0].plot([],[],color=color,label=label)
        n=summary['runs'];fraction=summary['safe_completed']/n
        lo,hi=summary['safe_completion_wilson_95']
        axes[1].errorbar(i,fraction,yerr=[[fraction-lo],[hi-fraction]],fmt='o',color=color,capsize=4)
        axes[1].annotate(str(summary['safe_completed'])+'/'+str(n),(i,fraction),xytext=(0,8),textcoords='offset points',ha='center',fontsize=8)
        axes[2].bar(i,summary['realized_penalized_cost_mean_completed'],color=color)
    axes[0].axvline(0,color='black',ls='--',lw=1);axes[0].scatter([4],[2],marker='x',color='black')
    axes[0].set(xlabel='x (m)',ylabel='y (m)',title='All executed trajectories');axes[0].legend(fontsize=7)
    labels=['Nom','OL','OF','OF+S','OF+D']
    axes[1].set(xticks=range(5),xticklabels=labels,ylim=(-.08,1.18),ylabel='Completed without boundary violation',title='Wilson 95% intervals')
    axes[2].set(xticks=range(5),xticklabels=labels,ylabel='Realized cost incl. violation penalty',title='Completed episodes only')
    for ax in axes:ax.grid(alpha=.15);ax.set_axisbelow(True)
    fig.suptitle('Original author robot task with transferred clearance rules',fontsize=12)
    output.parent.mkdir(parents=True,exist_ok=True);fig.savefig(output,dpi=180);fig.savefig(output.with_suffix('.pdf'));plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--archive',type=Path,default=ROOT/'results/messerer_comparison_v1')
    parser.add_argument('--output',type=Path,default=ROOT/'results/messerer_comparison_v1/figures/comparison.png');a=parser.parse_args();plot(a.archive,a.output)
