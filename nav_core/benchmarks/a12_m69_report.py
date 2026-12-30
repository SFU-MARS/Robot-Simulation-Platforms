"""Bundle compact archives without replacing historical results or large fields."""
from argparse import ArgumentParser
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from benchmarks.a12_native import read
from benchmarks.a_theory_validation import sha, write_json


def bundle(root,out):
    out.mkdir(exist_ok=False)
    inputs=['complete/m6','cover/m6','paired/results','reuse/two','pack8/two',
            'live/nav','pipeline/nav','hold/nav','fast_qbot_forward_A04/nav','fast_qbot_forward_A15/nav']
    files={}
    for key in inputs:
        f=root/(key+'.json')
        record=read(f)
        for path,digest in record.get('logs',{}).items():
            if sha(f.parent/path)!=digest:
                raise ValueError(path)
        files[key]=sha(f)
        (out/(key.split('/')[0]+'.json')).write_bytes(f.read_bytes())
    # Selected raw logs for endpoint and rear contact, plus matched controls.
    examples={}
    for folder,ids in [('complete',[1,2]),('cover',[9,10,11,63])]:
        for i in ids:
            f=root/folder/f'{i}.json'
            row=read(f)
            examples[folder+str(i)]=dict(sha=sha(f),trial=row)
    write_json(out/'examples.json',examples)
    write_json(out/'hashes.json',files)


def plot(out):
    r=read(out/'pack8.json')['rows']
    data=[(k,v['arms']) for k,v in r.items() if v['kind']=='addition']
    fig,(a,b)=plt.subplots(1,2,figsize=(12,5),layout='constrained')
    for ax,robot,title in [(a,'burger','Burger'),(b,'qbot_forward','Forward-only QBot')]:
        subset=[(k,v) for k,v in data if robot in k]
        x=np.arange(len(subset))
        for j,(arm,label,col) in enumerate([('Previous','Previous','#506376'),('Two','Two sweeps','#118174'),
                                              ('TwoPacked','Two sweeps + packing (8%)','#dd7a31')]):
            y=[v[arm]['ms'] for k,v in subset]
            ax.barh(x+(j-1)*.24,y,.22,label=label,color=col)
        ax.set_yticks(x,[' / '.join(k.split('_')[-2:]) for k,v in subset])
        ax.invert_yaxis()
        ax.set_xlabel('Update time (ms), median of three trials')
        ax.set_title(title,loc='left',fontweight='bold')
        ax.set_axisbelow(True)
        ax.grid(axis='x',alpha=.25)
        ax.spines[['right','top']].set_visible(False)
    b.axvline(100,color='#932224',ls='--',lw=1)
    b.text(102,3.55,'100 ms',color='#932224')
    a.legend(loc='upper center',bbox_to_anchor=(.5,-.15),ncol=3,fontsize=8)
    fig.suptitle('A1.2   |   11 fixed-grid updates with identical final fields',fontweight='bold')
    with (out/'two.png').open('xb') as f:
        fig.savefig(f,dpi=150)
    plt.close(fig)


if __name__=='__main__':
    ap=ArgumentParser()
    for flag in ('root','out'):
        ap.add_argument('--'+flag,type=Path,required=True)
    args=ap.parse_args()
    bundle(args.root,args.out)
    plot(args.out)
