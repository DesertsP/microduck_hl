from .mission import *
def lifecycle(folder):
    rs=load(folder/'recover');out={}
    for a in ['base','test']:
        z=[r[a] for c,k,f,r in rs]
        d=[r for r in z if r['fall']]
        out[a]=dict(n=len(z),falls=len(d),detected=sum(r['down']>=0 for r in z),attempt=sum(r['begin']>=0 for r in d),
            up=sum(r['up']>=0 for r in d),relapse=sum(r['relapse']>=0 for r in d),
            upright=sum(r['upright'] for r in z),failed=sum(r['failure']>=0 for r in d))
        for k0 in (1,2):
            x=[r[a] for c,k,f,r in rs if k==k0 and c[1] in TASKS[1:-1] and r[a]['fall']]
            out[a]['manual' if k0==1 else 'auto']=dict(falls=len(x),up=sum(r['up']>=0 for r in x),
                granted=sum(r['walk']>=0 for r in x),served=sum(r['served'] for r in x))
    again=load(folder/'again')
    out['again']={tag:dict(n=len(again),pre=sum(r[tag]['pre'] for c,k,t,r in again),relapse=sum(r[tag]['fall'] for c,k,t,r in again),
        commanded=sum(r[tag]['commands']>0 for c,k,t,r in again)) for tag in ['active','hold','cancel']}
    faults=load(folder/'fault')
    out['faults']={}
    for f0 in sorted(set(f for c,k,f,r in faults)):
        g=[r['test'] for c,k,f,r in faults if f==f0]
        out['faults'][f0]=dict(n=len(g),down=sum(r['down']>=0 for r in g),up=sum(r['up']>=0 for r in g),
              grants=sum(r['walk']>=0 for r in g),blocked=sum(r['failure']>=0 for r in g))
    stops=load(folder/'stop')
    out['stop']=[]
    for level in [0.,.44]:
        for delta in [None,0,8,21]:
            g=[r for c,t,b,r in stops if c[-1]==level and (delta is None or t==delta)]
            ok=[r for r in g if not r['fall']]
            calm=[r for r in ok if r['flat']>=0]
            def median(rs,k):return float(np.median([r[k] for r in rs])) if rs else None
            out['stop'].append(dict(level=level,delay=delta,n=len(g),falls=len(g)-len(ok),pre=sum(r['pre'] for r in g),
                replay=sum(r['replay']>0 for r in g),steps=median(ok,'steps'),maxmm=median(ok,'max_mm'),
                flat=len(calm),quiet=median(calm,'flat'),later=sum(r['after']>0 for r in calm)))
    return out
if __name__=='__main__':
    o=lifecycle(STORE/sys.argv[1])
    print({k:v for k,v in o.items() if k not in ('faults','stop')})
    print(o['stop'][::4]);print(sum(x['grants'] for x in o['faults'].values()))
