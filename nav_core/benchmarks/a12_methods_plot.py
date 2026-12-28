"""Render the paired fixed-grid M0--M4 report."""
import json
from pathlib import Path
import sys
import matplotlib.pyplot as plt
import numpy as np


def draw(folder):
    summary = json.loads((folder/'summary.json').read_text())
    ink, teal, red, slate, gold = '#193651','#007973','#BD512F','#57708C','#B48129'
    plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,
        'axes.spines.bottom':False,'axes.spines.left':False,'text.color':ink,
        'axes.labelcolor':slate,'xtick.color':slate,'ytick.color':slate,
        'axes.titlelocation':'left','axes.titleweight':'bold','axes.titlecolor':ink})
    fig,axes = plt.subplots(2,2,figsize=(11,6.8))
    fig.subplots_adjust(top=.81,bottom=.15,hspace=.54,wspace=.30,left=.085,right=.97)
    fig.text(.055,.93,'Local update from cached primitives',size=19,weight='bold')
    fig.text(.055,.875,'A1.2   /   15 fixed geometries   ·   3 runs per solve   ·   RTX 3080   ·   binary64',color=slate,size=11)
    names=['Burger A09','Burger A15','Forward-only QBot A04','Forward-only QBot A15']
    for ax,(key,row),title in zip(axes.flat,summary['A12']['by_case'].items(),names):
        methods=['M2','M3','M4','E']
        times=[row[k]['ms'] for k in methods]
        raw=[row[k]['estimated_ms']-row[k]['ms'] for k in methods]
        ax.set_title(title)
        ax.set_yticks(range(4),['M2','M3','M4','E'])
        ax.barh(range(4),times,color=[slate,gold,teal,ink],height=.66)
        ax.barh(range(4),raw,left=times,color='#d2dfe6',height=.66)
        limit=max(np.add(times,raw))
        if limit>100:
            ax.axvline(100,color=red,ls='--',lw=1.2,zorder=0)
        for i,(a,b) in enumerate(zip(times,raw)):
            label=f'{a:.1f}  →  {a+b:.1f}' if b else f'{a:.1f}'
            ax.text(a+b+limit*.025,i,label,va='center',fontsize=9,bbox=dict(facecolor='white',edgecolor='none',pad=.3))
        ax.set_xlim(0,limit*1.4)
        ax.invert_yaxis()
        ax.tick_params(length=0)
        ax.xaxis.grid(color='#e8eff1')
        ax.set_axisbelow(True)
    fig.text(.055,.07,'Milliseconds     /     GPU solve with transfers   →   estimate including CPU grid placement and clipping',size=10)
    fig.text(.055,.03,'M2  max + min      M3  min only      M4  full F from union      E  matched full F from terminal      Dashed line  100 ms',color=slate)
    fig.savefig(folder/'timing.png',dpi=170)
    plt.close(fig)


if __name__=='__main__':
    draw(Path(sys.argv[1]))
