"""Standard-library-only replay of the primary score tables, no private inputs."""
from pathlib import Path
from collections import Counter
from hashlib import sha256
import gzip,json
HERE=Path(__file__).resolve().parent
ROOT=HERE/'balance'
def check(value,label):
    if not value:raise ValueError(label)
def digest(path):
    h=sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1<<20),b''):h.update(chunk)
    return h.hexdigest()
def verified():
    folders=0
    for d in ROOT.iterdir():
        if not d.is_dir():continue
        folders+=1
        for name,(sha,n,include) in json.loads((d/'manifest.json').read_bytes()).items():
            if include:check((d/name).stat().st_size==n and digest(d/name)==sha,str(d/name))
    print('public manifests',folders)
def rows(tag):
    d=ROOT/tag
    end=json.loads((d/'end.json').read_bytes())
    check(end['sha']==digest(d/'stats.gz'),tag)
    seen=set()
    for line in gzip.open(d/'stats.gz'):
        k,g=json.loads(line)
        check(tuple(k) not in seen,tag)
        seen.add(tuple(k))
        yield k,g
    check(len(seen)==end['n'],tag)
def windows(lock,machines):
    """Pair the same 128 wood proxies at three censoring times."""
    names=['q12','joint','onnx','teacher_joint','student']
    parent=ROOT/'latewood01/stats.gz'
    late={tuple(k):g for k,g in rows('latewood01') if k[0]!=12900239}
    seeds={k[0] for k in late}
    check(len(seeds)==128 and not seeds&machines,'wood machines')
    expected={(i,w,p,'base','wood',0,False,l,u) for i in seeds for w in (16,109)
              for p in (False,True) for l,u in ((3,0),(6,1))}
    check(set(late)==expected,'wood design')
    print('additional wood windows, not pooled')
    for tag in ['handoff01','latewood01','linger01']:
        info=json.loads((ROOT/tag/'plan.json').read_bytes())
        check(info['source']==lock['source'] and info['model']==lock['model'],tag)
        if tag!='latewood01':
            check(info['parent']==digest(parent),tag)
            table={tuple(k):g for k,g in rows(tag)}
            check(list(table)==list(late)==list(map(tuple,info['keys'])),tag)
        else:table=late
        for k,g in table.items():
            check(set(g)==set(names),tag)
            check(all((v['lag'],v['imu'])==(k[-2]*5,k[-1]*20) for v in g.values()),tag)
            if tag=='handoff01':
                check(g['student']['hash']==late[k]['student']['prefix300'],tag)
            if tag=='linger01':
                for n in names:
                    if late[k][n]['fall']:check(g[n]['tick']==late[k][n]['tick'],tag)
        for lag in [3,6]:
            group=[g for k,g in table.items() if k[-2]==lag]
            print(tag,lag*5,len(group),*[str(sum(g[n]['fall'] for g in group))+'/'+
                str(sum(g[n]['done'] for g in group)) for n in names])
def main():
    verified()
    lock=json.loads((ROOT/'lock/lock.json').read_bytes())
    metrics=json.loads((HERE/'final01.json').read_bytes())
    print('controller',lock['source'])
    print('group      n       q12       joint     onnx      teacher_joint    student  (fall / done)')
    machines=set()
    for suffix in ['original','fir','push']:
        tag='final01'+suffix
        plan=json.loads((ROOT/tag/'plan.json').read_bytes())
        check(plan['payload']==lock['source'] and plan['model']==lock['model'],tag)
        seeds={k[0] for k in plan['keys']}
        check(not seeds&machines,tag)
        machines.update(seeds)
        names=plan['names'];counters={};phases=Counter()
        for i,(k,g) in enumerate(rows(tag)):
            check(k==plan['keys'][i] and set(g)==set(names),tag)
            check(g['q12']['prefix']==g['onnx']['prefix'],tag)
            check(g['joint']['prefix']==g['teacher_joint']['prefix']==g['student']['prefix'],tag)
            check(len(set((v['lag'],v['imu']) for v in g.values()))==1,tag)
            if suffix=='push':part='front' if k[-1]>0 else 'rear'
            else:part='routine' if k[3]=='base' and k[5]!='grid' else 'stress'
            if suffix=='original' and part=='routine':
                w=k[1]
                for n,v in g.items():
                    if not v['fall']:continue
                    t=v['tick']
                    phase=sum(t>=threshold for threshold in (-150-w,-100-w,-w,0,200))
                    phases[n,phase]+=1
                phases['common']+=all(v['fall'] and v['tick']<-100-w for v in g.values())
            for f in ['all',part]:
                c=counters.setdefault(f,Counter())
                c['n']+=1
                for n,a in g.items():
                    for key in ('fall','done','refused'):c[n,key]+=a[key]
                    c[n,'limit']+=int('limit' in a['hard'])
                    c[n,'saved']+=a['fall'] and not g['student']['fall']
                    c[n,'new']+=not a['fall'] and g['student']['fall']
                    c[n,'lost']+=a['done'] and not g['student']['done']
                    c[n,'gain']+=not a['done'] and g['student']['done']
        check(i+1==len(plan['keys'])==len(seeds)*12,tag)
        if suffix=='original':
            print('routine falls by phase: prior prep down hold rise post')
            for n in names:
                parts=[phases[n,p] for p in range(6)]
                check(sum(parts)==counters['routine'][n,'fall'],n)
                print(n,*parts)
            print('all five fell before active descent',phases['common'])
        for f,c in counters.items():
            label=suffix+'_'+f
            r=metrics[label]
            check(c['n']==r['n'],label)
            for n in names:
                a=r['actors'][n]
                check(c[n,'fall']==a['fall'] and c[n,'done']==a['done'],label)
                check(c[n,'refused']==a['refuse'] and c[n,'limit']==a['hard'].get('limit',0),label)
                if n!='student':
                    for key in ('saved','new','lost','gain'):check(c[n,key]==r['pairs'][n][key],label)
            print(label,c['n'],*[f"{c[n,'fall']}/{c[n,'done']}" for n in names])
    for k,g in rows('walk01'):
        check(k[0] not in machines,'walk keys')
        for m in ['walk','full']:check(g[m+'_joint']==g[m+'_student'],'walk parity')
    windows(lock, machines)
    print('verified, including walking identity')
if __name__=='__main__':main()
