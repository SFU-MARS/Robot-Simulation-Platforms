"""Self-contained offline copy of the A1.2 report, plus two-face figure and explorer."""
import argparse
import base64
import json
from pathlib import Path
import os
import re
import subprocess

import numpy as np


def plot(rows,out):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    fig=plt.figure(figsize=(11.5,6.1),layout='constrained')
    gs=fig.add_gridspec(2,6,height_ratios=[1,2.3])
    for i,(a,col) in enumerate(zip([0,45,90],['#15737e','#c24a1c','#594b94'])):
        ax=fig.add_subplot(gs[0,2*i:2*i+2])
        for sign in (-1,1):
            theta=np.deg2rad(sign*a)
            c,s=np.cos(theta),np.sin(theta)
            u=np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*[.8,.8/np.sqrt(20)]
            pts=u@np.array([[c,s],[-s,c]])
            pts[:,1]+=sign*(.3+abs(pts[:,1]).max())
            ax.add_patch(Polygon(pts,color=col))
        ax.axis('off')
        ax.set(xlim=(-2,2),ylim=(-2,2),aspect='equal')
        ax.set_title(f'{a}°',color=col,fontweight='bold')
    for i,(robot,unit) in enumerate([('burger',.1),('qbot_forward',1.6)]):
        ax=fig.add_subplot(gs[1,i*3:i*3+3])
        for a,col in zip((0,45,90),('#15737e','#c24a1c','#594b94')):
            data=[r for r in rows if r['angle']==a and r['robot']==robot]
            ax.plot([r['gap_m'] for r in data],[r['ideal']['miss'] for r in data],label=f'{a}°',
                    color=col,marker='o',lw=1.8)
        ax.set_yscale('symlog',linthresh=1)
        ax.set_yticks([0,1,10,100,1000,10000])
        ax.set_yticklabels(['0','1','10','100','1,000','10,000'])
        ax.set_xlabel('Rectangle gap (m)')
        ax.set_title(['Burger','Forward-only QBot'][i],loc='left',fontweight='bold')
        ax.set_ylabel('Missed interior states')
        ax.grid(alpha=.24)
        ax.legend(frameon=False)
    fig.suptitle('When does the union of two on-grid solves miss the joint BRT?',fontweight='bold')
    with out.open('xb') as f:
        fig.savefig(f,format='png',dpi=150)
    plt.close(fig)


def offline(source,rows,out):
    # Pandoc's MathML converter understands mathrm but rejects legacy TeX rm.
    text=re.sub(r'\\rm ([a-zA-Z]+)',r'\\mathrm{\1}',source.read_text())
    def image(match):
        data=(source.parent/match.group(2)).read_bytes()
        return '!['+match.group(1)+'](data:image/png;base64,'+base64.b64encode(data).decode()+')'
    text=re.sub(r'!\[([^]]*)\]\(([^)]+\.png)\)',image,text)
    body=subprocess.run(['pandoc','-f','markdown+tex_math_dollars','--mathml','-t','html5'],
                      text=True,input=text,capture_output=True,check=True)
    if body.stderr:
        print(body.stderr[:800])
    root=os.path.relpath(source.parent,out.parent)
    content=re.sub(r'href="(?!(?:https?:|#))',lambda m:'href="'+root+'/',body.stdout)
    view="""<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>LEGO-BRT · A1.2</title><style>
body{font:17px/1.7 system-ui,sans-serif;color:#152738;max-width:1040px;margin:auto;padding:3vw}
a{color:#056579}h2, h3{margin-top:2em;line-height:1.3}img{max-width:100%;height:auto}
table{border-collapse:collapse;font-size:.9em;display:block;overflow:auto}td,th{padding:7px 12px;border-bottom:1px solid #cdd7df}
th,section,pre{background:#edf5f5}pre,section{padding:20px;overflow:auto}select{font:inherit;margin:.4em}section{border-radius:12px}
math[display=block]{overflow-x:auto;padding:10px}figcaption{color:#53636c}svg{display:block;margin:auto;max-width:100%}
</style><body><section><b>双面间距实验 · 48 组固定网格</b><br>
<label>机器人<select id="robot"><option value="burger">Burger</option><option value="qbot_forward">Forward-only QBot</option></select></label>
<label>镜像角<select id="angle"><option>0</option><option selected>45</option><option>90</option></select>°</label>
<label>间距<select id="gapSelect"></select></label>
<svg viewBox="-2.5 -2.5 5 5" width="300" height="300" aria-label="两块矩形和最小间距">
<g fill="#15737e"><rect id="top" x="-.8" y="-.178885" width="1.6" height=".35777"/>
<rect id="bot" x="-.8" y="-.178885" width="1.6" height=".35777"/></g>
<line id="dist" stroke="#c24a1c" stroke-width=".03"/></svg>
<div id="result"></div><small>橙线是两块矩形的净距。漏判按联合解 ≤ 0 且 union &gt; 0 统计。零次只描述本次采样。</small>
<br><a href="#gap">间距表</a> · <a href="#odp-check">ODP</a> · <a href="#clock35">闭环</a> · <a href="#incremental">上一轮图表</a></section>
<script>
const rows=DATA;
const get=id=>document.getElementById(id);
function draw(reset) {
 const robot=get('robot').value,angle=Number(get('angle').value);
 const list=rows.filter(r=>r.robot===robot && r.angle===angle);
 const menu=get('gapSelect');
 if(reset){const idx=menu.selectedIndex;menu.innerHTML='';
 list.forEach(r=>menu.add(new Option(r.gap_m.toFixed(3)+' m')));menu.selectedIndex=idx<0?6:idx;}
 const r=list[menu.selectedIndex], a=angle*Math.PI/180, h=r.gap/2+.8*(Math.sin(a)+Math.cos(a)/Math.sqrt(20));
 get('top').setAttribute('transform','translate(0 '+(-h)+') rotate('+(-angle)+')');
 get('bot').setAttribute('transform','translate(0 '+h+') rotate('+angle+')');
 const x=angle===0?0:-.8*Math.cos(a)+.8/Math.sqrt(20)*Math.sin(a);
 for(const [key,val] of Object.entries({x1:x,x2:x,y1:-r.gap/2,y2:r.gap/2}))get('dist').setAttribute(key,val);
 get('result').textContent='同网格单面解的 union 漏判 '+r.ideal.miss+' 个状态，直接查表的 union 漏判 '+r.raw.miss+' 个状态。共 '+r.ideal.n.toLocaleString()+' 个内部状态。';
}
get('robot').onchange=get('angle').onchange=()=>draw(true);
get('gapSelect').onchange=()=>draw(false);draw(true);
</script>""".replace('DATA',json.dumps(rows))
    with out.open('x') as f:
        f.write(view+content+'</body></html>')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--gap',required=True,type=Path)
    p.add_argument('--plot',type=Path)
    p.add_argument('--html',type=Path)
    p.add_argument('--report',type=Path)
    args=p.parse_args()
    rows=json.loads(args.gap.read_text())['rows']
    if args.plot:
        plot(rows,args.plot)
    if args.html:
        offline(args.report,rows,args.html)
