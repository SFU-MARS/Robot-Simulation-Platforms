"""Plot within-event ratios, avoiding a shared millisecond scale across robots."""
from argparse import ArgumentParser
from pathlib import Path
from statistics import median
import json

import matplotlib.pyplot as plt
import numpy as np


def main(work, out):
    data = json.loads((work/'paired/incremental.json').read_text())['rows']
    p0 = json.loads((work/'p0/influence.json').read_text())['rows']
    keys = [k for k,r in data.items() if r['kind']=='addition']
    assert len(keys)==11
    labels = [k.removeprefix('A12_').replace('qbot_forward','QBot').replace('burger','Burger')
              .replace('_','  ') for k in keys]
    plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
    fig,axes = plt.subplots(1,3,figsize=(12,5),sharey=True,layout='constrained')
    for ax,(title,rows,num,den) in zip(axes,[
            ('P0   Directional / spatial',p0,'directional','spatial'),
            ('P1   GPU M4 / E',data,'M4','E'),
            ('P2   Hybrid / Previous',data,'Hybrid','Previous')]):
        ratios = [rows[k]['arms'][num]['ms']/rows[k]['arms'][den]['ms'] for k in keys]
        ax.axvline(1,ls='--',color='#506079',lw=1.25)
        for i,(key,x) in enumerate(zip(keys,ratios)):
            color = '#08766c' if x<1 else '#b7481f'
            if num=='Hybrid' and not data[key]['unmatched']:
                color = '#667584'
            ax.plot([1,x],[i,i],color=color,lw=2)
            ax.scatter([x],[i],c=color,s=37)
            ax.text(x+(.028 if x>=1 else -.028),i,f'{x:.2f}',va='center',
                    ha='left' if x>=1 else 'right',color=color)
        ax.set_yticks(range(len(keys)),labels)
        ax.set_xlim(.72,max(1.38,max(ratios)+.21))
        ax.set_title(title,loc='left',fontweight='bold')
        ax.set_xlabel('Wall time ratio   ·   lower is faster')
        for y in (2.5,6.5,8.5):
            ax.axhline(y,lw=.9,color='#d3dae3')
        ax.grid(axis='x',alpha=.15)
    axes[0].invert_yaxis()
    fig.suptitle('A1.2   /   11 terminal updates     •     Gray marks no changed face in Hybrid',
                 fontweight='bold',fontsize=13)
    with out.open('xb') as stream:
        fig.savefig(stream,format='png',dpi=160)
    plt.close(fig)


if __name__=='__main__':
    parser=ArgumentParser()
    for flag in ('work','out'):
        parser.add_argument('--'+flag,type=Path,required=True)
    main(**vars(parser.parse_args()))
