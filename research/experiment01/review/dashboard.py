"""Build the portable read-only HTML review from sealed, public results."""
import csv
import json
import math
import zipfile
import hashlib
from pathlib import Path
from .replay_walk import load_matrix

base=Path("experiment01")
ev=base/"evidence"


def read(name):
    return json.loads((ev/name).read_bytes())


def csvrows(name):
    with (ev/name).open(encoding="utf-8-sig",newline="") as f:
        yield from csv.DictReader(f)


def walk():
    names=["短测 0.16","短测 0.20","短测 0.12","受扰站立","10 m · 0.16","10 m · 0.20","50 次起停",
           "前进","后退","左移","右移","左转","右转","左弧线","右弧线","前左混合","后右混合",
           "前后反转","横移变向","原地换向","五段混合"]
    items=[]
    for label,(group,data) in zip(names,read('official01_walk.json').items(),strict=True):
        d=dict(name=label,id=group,actors={})
        for k,x in data['actors'].items():
            a=dict(n=x['n'],strict=x['pass'],effect=x['extra']['functional'],hard=x['hard'],
                fall=x['hard_counts'].get('fall',0),errors=x['errors'],causes=x['hard_counts'],
                target=x['target'],ci=x['ci95'],family=[z['pass'] for z in x['family']])
            if 'advanced' in x:
                a['advanced']=x['advanced']['pass']
            a['p95']={m:v['p95abs'] for m,v in x['measures'].items() if m in ('stop','slip','tilt','peak_lateral','yaw95','stop95','dy','yaw')}
            d['actors'][k]=a
        items.append(d)
    assert sum(r['actors']['code']['fall'] for r in items[:7])==9
    return items


def skills():
    a=read("official01_actions.json")
    data=[]
    for k,d in a['skills'].items():
        if k.startswith("skill-") and k.endswith("/code"):
            name=k[6:-5]
            r={'name':name}
            for prefix in ('skill-','stress-'):
                for p in ('code','export'):
                    x=a['skills'].get(prefix+name+'/'+p)
                    if not x:
                        continue
                    r[prefix+p]=dict(strict=x['passed'],hard=x['hard'],effect=x['functional'],
                         fam=min(z['passed'] for z in x['family']),errors=x['errors'],target=x['target'],
                         worlds={k:z['passed'] for k,z in x['worlds'].items()})
            data.append(r)
    return data


def risks():
    data={}
    for category in ('mass','drive'):
        for r in csvrows(category+'_paired.csv'):
            base=category+'-'+r['vx']
            s=data.setdefault(base,{})
            row=s.setdefault(r['name'],dict(condition=r['condition']))
            assert r['n']=='32'
            row[r['policy']]={k:float(v) if v else None for k,v in r.items() if k in (
                'passed','change_pp','fall','slide','hard','closed','paired_closed','advanced30',
                'slip_median','tilt_median','peak_lateral_median','final_y_paired_complete_delta',
                'final_yaw_paired_complete_delta','limit','heading','lateral','brake')}
    return data


def falls():
    labels=dict(r004806="到达后 54 帧",r004852="前行期间，末 x 为 −489 mm",
        r005136="到达后 76 帧",r005612="到达后 50 帧",r006548="第 19 次停令后 53 帧",
        r006687="第 48 次停令后 106 帧",r006995="第 31 次启动后 2 帧，前次停令已超角")
    out=[]
    for r in csvrows("official01_replays.csv"):
        key=r['id']
        if key not in labels:
            continue
        path=Path(r['path'])
        assert hashlib.sha256(path.read_bytes()).hexdigest()==r['sha256']
        n=int(r['ticks'])
        with zipfile.ZipFile(path) as z:
            y=load_matrix(z,'y',n,96)
        pts=[]
        for i in range(max(0,n-201),n):
            j=i*96
            tilt=math.degrees(math.acos(max(-1.,min(1.,1-2*(y[j+4]**2+y[j+5]**2)))))
            pts.append([i,round(tilt,2),round(y[j+7],2),round(y[j+8],2),round(y[j+94],3),round(1000*y[j+2],1)])
        out.append(dict(key=key,title=labels[key],group=r["group"],fam=r["family"],points=pts))
    assert len(out)==7
    return out


if __name__=='__main__':
    packed=dict(walk=walk(),skills=skills(),risks=risks(),falls=falls())
    data=json.dumps(packed,ensure_ascii=False,separators=(',',':'),allow_nan=False).replace('<',r'\u003c')
    template=(base/'review/dashboard.html').read_text(encoding='utf-8')
    assert template.count('__DATA__')==1
    dest=base/'REVIEW.html'
    dest.write_text(template.replace('__DATA__',data),encoding='utf-8',newline='\n')
    print(dest,dest.stat().st_size)
