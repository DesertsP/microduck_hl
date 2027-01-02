"""Postprocessing of sealed three-way records. No controller selection here."""
from .gate import *
from collections import Counter,defaultdict
import csv
KEYS=('base','test','execution')
AXES=('head','neck','trunk','limb')
def writecsv(path,rows):
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,list(rows[0]))
        w.writeheader();w.writerows(rows)
def median(a,p=50):
    return round(float(np.percentile(a,p)),5) if len(a) else None
def classify(c):
    return 'motion' if c[1] in TASKS[1:-1] else c[1]
def read_track(root,mode,design,controller,shards):
    ix=0;zeros={};rows=[]
    for i in range(shards):
        p=root/(mode+str(i))
        spec=json.loads((p/'design.json').read_bytes())
        assert spec['controller']==controller and spec['execution']==HASH
        assert spec['actors']==list(KEYS) and spec['modes']==[mode]
        part=load(p)
        for (c,r),expected in zip(part,spec['cases'],strict=True):
            assert c==expected and tuple(c)==tuple(design[ix])
            ix+=1
            obs=[r[mode+'_'+key] for key in KEYS]
            for o in obs:
                assert o['success']==(not(o['hard'] or o['errors']))
                assert o['fall']==('fall' in o['hard'])
                assert 0<=o['sat']<=o['span']<=350
            if c[-1]==0:
                H=tuple(o['hash'] for o in obs)
                assert zeros.setdefault(c[0],H)==H
                if rows and rows[-1][0][0]==c[0] and rows[-1][0][-1]==0:continue
            rows.append((c,obs))
        del part
    assert ix==len(design)
    return rows
def paired(rows,ref):
    d=defaultdict(list)
    saved=extra=gain=lost=0
    for c,v in rows:
        a,b=v[ref],v[1]
        extra+=int(b['fall'] and not a['fall'])
        saved+=int(a['fall'] and not b['fall'])
        lost+=int(a['success'] and not b['success'])
        gain+=int(b['success'] and not a['success'])
        d[c[0]].append(int(b['fall'])-int(a['fall']))
    delta=100*(extra-saved)/len(rows)
    # Cluster-robust normal interval for the paired rate difference.
    # Do not imply certainty when all observed differences are zero.
    low=high=None
    if len(d)>1:
        var=sum((sum(a)-len(a)*delta/100.)**2 for a in d.values())*len(d)/(len(d)-1)
        if var:
            half=196*np.sqrt(var)/len(rows)
            low,high=round(float(delta-half),4),round(float(delta+half),4)
    return dict(saved=saved,extra=extra,gain=gain,lost=lost,delta=round(delta,5),low=low,high=high)
def brief(rows,mode):
    out=dict(n=len(rows),machines=len(set(c[0] for c,_ in rows)),parent=paired(rows,0),rl=paired(rows,2))
    for i,key in enumerate(KEYS):
        g=[v[i] for c,v in rows]
        a=dict(falls=sum(r['fall'] for r in g),passes=sum(r['success'] for r in g),
               hard=sum(bool(r['hard']) for r in g),refused=sum(r['refuse']>=0 for r in g),
               limit=sum('limit' in r['hard'] for r in g),truncated=sum(r['n']<350 for r in g),
               span=sum(r['span'] for r in g),sat=sum(r['sat'] for r in g),
               satEvents=sum(r['sat']>0 for r in g),slip=median([r['slip'] for r in g]),
               early=sum(0<=v[i]['at']<c[3] or 0<=v[i].get('at5',-1)<4*c[3] for c,v in rows))
        if mode=='full':
            times=[r['recovered_ms'] for r in g if r['recovered_ms']>=0]
            a.update(resume=len(times),ms=median(times),head=sum(0<=r['impact']==r['first_head'] for r in g),
                     protected=sum(r['protect']>0 for r in g),switched=sum(len(r['transitions'])>=3 and not r['fall'] for r in g))
        out[key]=a
    return out
def groups(rows):
    p=[(c,g) for c,g in rows if c[-1] and classify(c)=='motion']
    yield 'motion',p
    for name in ['motion','stand','stop']:
        if name!='motion':yield name,[(c,g) for c,g in rows if c[-1] and c[1]==name]
        yield 'clean/'+name,[(c,g) for c,g in rows if not c[-1] and classify(c)==name]
    for j in LEVELS:yield 'level/'+str(j),[(c,g) for c,g in p if c[-1]==j]
    for dim,values,fn in [('task',TASKS[1:-1],lambda c,v:c[1]),('wave',WAVES,lambda c,v:c[5]),
          ('floor',FLOORS,lambda c,v:c[2]),('heading',range(8),lambda c,v:c[4]%8),
          ('phase',['left','right','both','transfer','early'],lambda c,v:v[1]['phase'])]:
        for key in values:
            sub=[(c,g) for c,g in p if fn(c,g)==key]
            yield f'{dim}/{key}',sub
            if dim in ['task','phase','wave','floor']:
                for level in LEVELS:yield f'{dim}/{key}/{level}',[(c,g) for c,g in sub if c[-1]==level]
def impact(rows):
    out=[]
    for group,ix in [('all',()),('self',None),('triple',(0,1,2)),('vsRL',(1,2)),('vsBase',(0,1))]:
        for i,key in enumerate(KEYS):
            if ix and i not in ix:continue
            g=[v[i] for c,v in rows if all(v[k]['fall'] for k in ((i,) if ix is None else ix))]
            if not g:continue
            for field,names in [('peaks',AXES),('short',AXES),('impact100',AXES),('impulses',AXES),
                   ('loads',['actuator','constraint','angular'])]:
                for j,axis in enumerate(names):
                    x=[r[field][j] for r in g]
                    out.append(dict(group=group,actor=key,n=len(g),field=field,axis=axis,
                        first=sum(r['impact']==r['first_head']>=0 for r in g),mean=round(float(np.mean(x)),5),
                        p50=median(x),p95=median(x,95),worst=max(x)))
    return out
def diagnostics(rows):
    out={}
    for i,key in enumerate(KEYS):
        g=[v[i] for c,v in rows]
        alive=[r for r in g if not r['fall'] and r['refuse']<0]
        load=[r['load_ms'] for r in alive if r['load_ms']>=0]
        calm=[(r['calm']+25)*20 for r in alive if r['calm']>=0]
        out[key]=dict(axes=np.sum([r['sat_axes'] for r in g],0).tolist(),
            run=max(r['sat_run'] for r in g),max=max(r['sat_max'] for r in g),raw=sum(r['raw_over'] for r in g),
            rawMax=max(r['raw_max'] for r in g),shaping=sum(r['shaping'] for r in g),
            hard=Counter(a for r in g for a in r['hard']),errors=Counter(a for r in g for a in r['errors']),
            recovery=Counter(r['recovery'] for r in g),p95=median([r['recovered_ms'] for r in alive if r['recovered_ms']>=0],95),
            calm=len(calm),ms=median(calm),load=len(load),loadMs=median(load),
            transitions=[sum(len(r['transitions'])>=j for r in alive) for j in (1,2,3)])
    return out
def progression(rows):
    out=[]
    for pushed in [False,True]:
        for task in TASKS[1:-1]:
            pool=[v for c,v in rows if c[1]==task and bool(c[-1])==pushed]
            for group in ['all','common']:
                group_rows=[v for v in pool if group=='all' or all(not r['fall'] and r['refuse']<0 for r in v)]
                if not group_rows:continue
                for i,k in enumerate(KEYS):
                    z=[v[i] for v in group_rows]
                    m=[r['whole'] for r in z]
                    out.append(dict(pushed=int(pushed),task=task,group=group,actor=k,n=len(z),
                        speed=median([a['speed'] for a in m]),actual=median([a['speed']*4 for a in m]),
                        gain=median([a['gain'] for a in m]),steps=median([a['steps'] for a in m]),
                        pre=median([r['pre']['speed'] for r in z]),slip=median([r['slip'] for r in z]),
                        failedMove=sum(a['gain']<.12 or a['steps']<2 for a in m),
                        passed=sum(r['success'] for r in z),fall=sum(r['fall'] for r in z)))
    return out
def windows(rows):
    out=[]
    for win,end in enumerate([5,15,30,55]):
        g=[(c,v) for c,v in rows if all(r['span']>=c[3]+end for r in v)]
        phase=[(c,v) for c,v in g if len(set(r['phase'] for r in v))==1]
        same=[(c,v) for c,v in phase if np.ptp([r['pre']['speed'] for r in v])<=(.20 if c[1].startswith('turn') else .04)]
        for group,pool in [('eligible',g),('phase',phase),('matched',same)]:
            if not pool:continue
            for i,k in enumerate(KEYS):
                sig=[v[i]['windows'][win] for c,v in pool]
                out.append(dict(end_ms=end*20,group=group,actor=k,n=len(pool),
                    **{name:median([r[name] for r in sig]) for name in sig[0]}))
    return out
def summarize(root,target,design,controller,shards=6):
    target.mkdir(parents=True,exist_ok=True)
    data={}
    for mode in ['full','walk']:
        rows=read_track(root,mode,design,controller,shards)
        data[mode]={key:brief(g,mode) for key,g in groups(rows) if g}
        push=[(c,v) for c,v in rows if c[-1] and classify(c)=='motion']
        print(mode,data[mode]['motion'],flush=True)
        if mode=='full':
            data['diagnostics']=diagnostics(push)
            for name,fn,arg in [('windows',windows,push),('impact',impact,push),('progression',progression,rows)]:
                data[name]=fn(arg);writecsv(target/(name+'.csv'),data[name])
        cases=[]
        for c,v in push:
            if v[0]['fall']==v[1]['fall']==v[2]['fall']:continue
            cases.append(dict(zip(('seed','task','floor','t','dir','wave','Ns'),c))|
                {k+'_'+f:r[f] for k,r in zip(KEYS,v) for f in ['fall','phase','success','hash']})
        if cases:writecsv(target/(mode+'-discordant.csv'),cases)
        del rows,push,cases
    (target/'totals.json').write_text(dump(data),encoding='utf-8')
    return data
if __name__=='__main__':
    if sys.argv[1]=='dry':
        folder=STORE/'dry'
        h=json.loads((folder/'full0/design.json').read_text())['controller']
        summarize(folder,STORE/'preview',grid(91400000,90,[.44,1.]),h,1)
    elif sys.argv[1]=='official':
        summarize(RESULT,DIR/'results',plan(),sha(locked().encode()))
