"""Analyze the matched trajectories without substituting service flags for physical events."""
from .journey import *
from .verify import records

def matched(path,jobs):
    d=json.loads((path/'design.json').read_bytes())
    assert d==json.loads(dump(dict(stamp(locked()),jobs=jobs)))
    rows=list(records(path))
    assert len(rows)==len(jobs)
    for (job,v),original in zip(rows,jobs,strict=True):
        assert job==json.loads(dump(original))
        assert len(v)==3 and len({x['shared'] for x in v})==1
        for r in v:
            if r['served']>=0:assert r['fall']<r['stable']<=r['start']<r['served']
            if r['relapse']>=0:assert 0<=r['stable']<r['relapse']
            assert not r['stale_frames']
    return rows
def summary(g,k):
    group,subset= k
    out=[]
    for j,actor in enumerate(KEYS):
        a=[v[j] for _,v in g]
        f=[r for r in a if r['fall']>=0]
        u=[r for r in f if r['stable']>=0]
        v=[r for r in u if r['served']>=0]
        def count(xs,key):return sum(x[key]>=0 for x in xs)
        def delay(xs,key,ref):return median([.02*(x[key]-x[ref]) for x in xs if min(x[key],x[ref])>=0])
        def p(xs,key,n=50):return median([x[key] for x in xs if x[key] is not None],n)
        def axes(xs,unit):return [x for x in xs if x['axis']==unit]
        both=[x for x in a if x['at_second'] and x['stable_pre16']]
        known=actor!='execution'
        deep=[x for x in f if x['deep_before']]
        # Separately count missions where the observed request survived an interruption.
        def pairs(seq,key1,key2):return sum(x[key1]>=0 and x[key2]>=0 for x in seq)
        row=dict(group=group,subset=subset,actor=actor,n=len(a),machines=len({c[0] for (c,t,o),z in g}),
            fallen=len(f),late_falls=sum(x['late'] for x in f),before5=sum(x['fall']<250 for x in f),
            before16=sum(x['ever_before'] for x in f),stable=len(u),never_up=len(f)-len(u),
            detected=count(f,'detected') if known else None,allowed=sum(x['grant']>=0 for x in f) if known else None,
            no_detect=len(f)-count(f,'detected') if known else None,
            no_detect_up=sum(x['detected']<0 for x in u) if known else None,
            no_detect_serve=sum(x['detected']<0 for x in v) if known else None,
            actual_rise_serve=count(v,'ready') if actor=='test' else None,
            actual_rise_relapse=pairs(u,'ready','relapse') if known else None,
            deep=len(deep),deep_up=count(deep,'stable'),deep_serve=count(deep,'served'),
            deep_relapse=count(deep,'relapse'),deep_up_s=delay(deep,'stable','fall'),
            deep_serve_s=delay(deep,'served','fall'),
            stop_in_rise=sum(2<=x['phase_at_5']<=5 for x in f) if known else None,
            stop_in_rise_block=sum(2<=x['phase_at_5']<=5 and x['blocked']>=250 for x in f) if known else None,
            late_progress=sum(x['start']>N-51 for x in u),after_end=sum(x['fall']>N-76 for x in f),
            attempts=count(f,'attempt') if known else None,ready=count(f,'ready') if known else None,
            blocked=count(f,'blocked') if known else None,
            release=count(f,'authorized') if actor=='test' else None,up_s=delay(u,'stable','fall'),
            ready_s=delay(f,'ready','fall') if known else None,yaw_rad=p(u,'heading'),yaw90=p(u,'heading',90),
            active_after_up=count(u,'start'),full_window=sum(x['complete_window'] for x in u),
            served=len(v),served_clean=sum(x['relapse']<0 for x in v),relapse=count(u,'relapse'),
            served_s=delay(v,'served','fall'),walk_s=delay(v,'served','stable'),
            relapse_5s=sum(0<=x['relapse']-x['stable']<=250 for x in u if x['stable']<N-250),
            observable_5s=sum(x['stable']<N-250 for x in u),
            final_stable=sum(x['stable_end'] for x in a),stale=sum(x['stale_frames'] or 0 for x in a),
            at_second=sum(x['at_second'] for x in a),after_second=sum(x['at_second'] and x['after_second']>=0 for x in a),
            stable_once_pre16=len(both),relapse_second=count(both,'after_second'),
            effective_m=p(axes(a,'m'),'effective'),effective_rad=p(axes(a,'rad'),'effective'),
            post_m=p(axes(u,'m'),'post'),post_rad=p(axes(u,'rad'),'post'),
            served_m=p(axes(v,'m'),'post'),served_rad=p(axes(v,'rad'),'post'),
            total_ns=p(a,'sum_ns'),total95=p(a,'sum_ns',95),head_ns=p(a,'head_ns'),head95=p(a,'head_ns',95),
            first100=p(a,'first100'),first100_p95=p(a,'first100',95),head100=p(a,'head100'),head100_p95=p(a,'head100',95))
        out.append(row)
    return out
def review():
    rows=matched(OUT_J/'trials',list(schedule()))
    assert len(rows)==1848
    bins=defaultdict(list)
    for job,v in rows:
        c,kind,tag=job
        bins[tag].append((job,v))
        if tag=='live':
            for key in [str(c[-1]),c[1],('manual' if kind==1 else 'auto')]:
                bins[key].append((job,v))
    assert len(bins['live'])==1008
    for k in ('again','stop','cancel','fault','blocked','denied'):
        for (c,t,_),v in bins[k]:
            orig=next(r for (a,b,tag),r in bins['0.84'] if a==c and b==t)
            name='prefix16' if k=='again' else 'pre' if k=='denied' else 'prefix5'
            assert all(a[name]==b[name] for a,b in zip(orig,v,strict=True))
    report=[]
    for k,g in bins.items():
        for subset,fn in [
              ('all',lambda r:True),
              ('common',lambda r:all(x['fall']>=0 for x in r)),
              ('common5',lambda r:all(0<=x['fall']<250 for x in r)),
              ('deep',lambda r:all(x['deep_before'] for x in r)),
              ('common_up',lambda r:all(x['stable']>=0 for x in r)),
              ('paired',lambda r:min(r[1]['fall'],r[2]['fall'])>=0)]:
            z=[(job,g0) for job,g0 in g if fn(g0)]
            report.extend(summary(z,(k,subset)))
    writecsv(OUT_J/'summary.csv',report)
    examples=[]
    for (c,kind,tag),z in rows:
        for key,r in zip(KEYS,z):
            examples.append(dict(seed=c[0],task=c[1],floor=c[2],onset=c[3],dir=c[4],wave=c[5],Ns=c[-1],
                kind=kind,tag=tag,actor=key,**{k:v for k,v in r.items() if k not in ('controls','shared','prefix5','pre','prefix16')}))
    writecsv(OUT_J/'cases.csv',examples)
    for x in report:
        if x['group']=='live' or (x['group'] in ('again','stop','fault','cancel','denied','blocked') and x['subset']=='all'):
            print(*(x[k] for k in ['group','subset','actor','n','fallen','stable','ready','release','served','relapse','up_s','served_s','stale']))
if __name__=='__main__':review()
