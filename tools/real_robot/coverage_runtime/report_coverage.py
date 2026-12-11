#!/usr/bin/env python3
"""Report static-map coverage for one recorded run, with an explicit width model."""
import argparse
import json
from pathlib import Path
import numpy as np
from coverage_metrics import CoverageAudit


def report(run, snapshot, output):
    trace=run.get('map_trace', [])
    if not trace:
        raise ValueError('No observed map-frame trace; never substitute the planned route')
    points=run['plan']['points']
    audit=CoverageAudit(snapshot, points[0])
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.font_manager import fontManager
    fonts=[f.name for f in fontManager.ttflist if 'CJK' in f.name]
    if fonts: plt.rcParams['font.family']=fonts[0]
    plt.rcParams['axes.unicode_minus']=False
    fig,axes=plt.subplots(2,2,figsize=(11,10),layout='constrained')
    result={'source_run_started_at':run['started_at'],
            'scope':'Start-connected known free floor in the frozen static map',
            'measurement':'Observed map/AMCL trajectory estimate; not an external ground-truth measurement',
            'model':'Static clearance 0.15 m global robot radius + 0.08 m margin + grid padding; local free connectivity prevents painting through walls',
            'completed_route':run.get('ordered_prefix_completed',False),
            'full_plan_executed':bool(run.get('ordered_prefix_completed',False) and
                run.get('plan',{}).get('prefix_contains_full_plan',False)),
            'map_trace_tf_errors':run.get('map_trace_tf_errors',0),
            'widths':[]}
    palette=ListedColormap(['#d1d5db','#263238','#ede9fe','#ffffff','#fbbf24','#34d399'])
    origin=snapshot['origin'];res=snapshot['resolution']
    extent=[origin[0],origin[0]+snapshot['width']*res,origin[1],origin[1]+snapshot['height']*res]
    ys,xs=np.where(audit.free); bounds=[origin[0]+xs.min()*res-.15,origin[0]+(xs.max()+1)*res+.15,
                                     origin[1]+ys.min()*res-.15,origin[1]+(ys.max()+1)*res+.15]
    planned=[{'t':i*.1,'x':p[0],'y':p[1]} for i,p in enumerate(points)]
    for col,(width,label_) in enumerate([(.5,'算法名义宽度 0.50 m'),(.3,'导航圆形模型直径 0.30 m')]):
        measured,masks=audit.evaluate(trace,width)
        predicted,pmasks=audit.evaluate(planned,width)
        measured['width_source']='Planner nominal width, unmeasured service tool' if col==0 else 'Configured global navigation circle diameter, not measured cleaning width'
        measured['planned_serviceable_coverage_percent']=predicted['serviceable_coverage_percent']
        result['widths'].append(measured)
        for row,(title,stats,m) in enumerate([('规划路线预测',predicted,pmasks),('本轮实际轨迹估算',measured,masks)]):
            image=np.zeros(audit.grid.shape,dtype=int)
            image[audit.grid>=65]=1;image[m['free']]=2;image[m['target']]=3
            image[m['missed']]=4;image[m['covered']]=5
            ax=axes[row,col];ax.imshow(image,origin='lower',extent=extent,cmap=palette,vmin=0,vmax=5,interpolation='nearest')
            xy=points if row==0 else [[p['x'],p['y']] for p in trace]
            if row==0:
                ax.plot(*np.array(xy).T,color='#1e40af',lw=.7,alpha=.8)
            else:
                # Respect the same trace continuity limits as the area computation.
                lines=[]
                for i,p in enumerate(trace):
                    if i:
                        q=trace[i-1];dt=p['t']-q['t']
                        if not (0<dt<=.5 and np.hypot(p['x']-q['x'],p['y']-q['y'])<=.10+.3*dt):
                            lines.append([np.nan,np.nan])
                    lines.append([p['x'],p['y']])
                ax.plot(*np.array(lines).T,color='#1e40af',lw=.7,alpha=.8)
            ax.set(xlim=bounds[:2],ylim=bounds[2:],xlabel='x / m',ylabel='y / m')
            ax.set_title(f"{title} · {label_}\n可安全覆盖区 {stats['serviceable_coverage_percent']:.1f}% / 全部连通空地 {stats['all_free_coverage_percent']:.1f}%",fontsize=10)
    fig.suptitle('整图覆盖测试：绿色已覆盖，黄色漏扫，淡紫色为静态安全余量排除区\n宽度均为模型假设；不代表实测清扫能力',fontsize=12)
    output=Path(output);output.parent.mkdir(parents=True,exist_ok=True)
    output.with_suffix('.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    fig.savefig(output.with_suffix('.png'),dpi=160);plt.close(fig)
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path,required=True)
    p.add_argument('--map',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();report(json.loads(a.run.read_text()),json.loads(a.map.read_text()),a.output)


if __name__=='__main__':main()
