"""Task and runtime figure; incomplete trajectories never count as successes."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from perception_mpc.paths import ROOT


def plot(source,output):
    report=json.loads((source/'report.json').read_text());rows=report['runs']
    methods=['belief-grasp-directional','belief-grasp-author-of'];names=['Our directional','Reference adaptation']
    scenarios=['nominal','combined'];colors=['#2e7798','#b27142']
    fig,axes=plt.subplots(1,3,figsize=(12.6,3.7));positions=np.arange(2);width=.34
    for index,(method,name,color) in enumerate(zip(methods,names,colors)):
        groups=[[r for r in rows if r['controller']==method and r['scenario']==s] for s in scenarios]
        x=positions+(index-.5)*width
        for ax,metric in zip(axes[:2],['task_success','success']):
            values=[sum(r[metric] for r in group) for group in groups]
            ax.bar(x,values,width,color=color,label=name)
            for position,value,group in zip(x,values,groups):ax.text(position,value+.06,f'{value}/{len(group)}',ha='center',fontsize=9)
        for j,group in enumerate(groups):
            times=[r['mean_compute_ms'] for r in group if r['mean_compute_ms'] is not None]
            axes[2].scatter(np.full(len(times),x[j])+np.linspace(-.045,.045,len(times)),times,color=color,s=28,zorder=3,label=name if j==0 else None)
    for ax,title in zip(axes[:2],['Completed task with placement','Strict success']):
        ax.set_title(title);ax.set_xticks(positions,labels=['Nominal','Combined']);ax.set_ylim(0,3.55);ax.set_yticks([0,1,2,3]);ax.set_ylabel('Episodes');ax.grid(axis='y',alpha=.2);ax.set_axisbelow(True)
    axes[2].set_title('Logged compute per episode');axes[2].set_xticks(positions,labels=['Nominal','Combined']);axes[2].set_yscale('log');axes[2].set_ylabel('Mean optimizer time (ms, log scale)')
    axes[2].axhline(100,color='#444444',linestyle='--',linewidth=1,label='100 ms budget');axes[2].grid(axis='y',alpha=.2)
    handles,labels=axes[2].get_legend_handles_labels();fig.legend(handles,labels,loc='lower center',ncol=3,frameon=False)
    fig.suptitle('Shared Franka pilot: 3 paired grasp draws, two sensing conditions',fontsize=12)
    fig.tight_layout(rect=(0,.12,1,.92));output.mkdir(parents=True,exist_ok=True)
    for extension in ['png','pdf']:fig.savefig(output/f'comparison.{extension}',dpi=180,bbox_inches='tight')
    plt.close(fig)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',type=Path,default=ROOT/'results/franka_literature_v1');p.add_argument('--output',type=Path,default=ROOT/'outputs/figures/franka_literature_v1');args=p.parse_args();plot(args.source,args.output)
