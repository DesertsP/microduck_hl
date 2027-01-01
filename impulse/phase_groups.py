"""Phase-matched descriptive diagnostics for the post-freeze trajectories."""
from .phase_vectors import actors,bins
from .statistics import *
def main(name,stem='phase_metrics'):
    path=OUT/name
    rows=[(c,r) for c,r in combined(name) if c[-1]]
    with gzip.open(path/'loading.jsonl.gz') as f:
        touch={tuple(c):v for c,v in map(json.loads,f)}
    groups=defaultdict(list);indices=[]
    with gzip.open(path/(stem+'.jsonl.gz')) as f:
        for (c,r),(d,q) in zip(rows,map(json.loads,f),strict=True):
            assert c==d
            b,t,l=[r['full_'+a] for a in actors]
            phases=[z['phase'] for z in (b,t,l)]
            kinds=['all']
            if c[1] not in ('stand','stop'):
                kinds.append('motion')
                if t['fall'] and not l['fall']:kinds.append('RL_strict' if l['success'] else 'RL_hard' if l['hard'] else 'RL_balance')
                if not t['fall'] and l['fall']:kinds.append('reverse')
                if b['fall'] and not t['fall']:kinds.append('saved')
            if b['fall'] and t['fall'] and not l['fall']:
                z=touch[tuple(c)]
                if not z['full_base']['head_first'] and z['full_test']['head_first']:
                    kinds.append('neck355')
                    if not l['hard']:
                        kinds.append('neck79')
                        indices.append((c,phases))
            for tag in kinds:
                groups[tag,'any'].append(q)
                if len(set(phases))==1:groups[tag,'matched'].append(q)
                for a,v in zip(actors,phases):groups[tag,a+'_'+v].append(q)
    report=defaultdict(dict)
    for (tag,k),g in groups.items():
        vals=[]
        for i,(_,end) in enumerate(bins):
            z=[x for x in g if all(x[a]['valid']>=end for a in actors)]
            vals.append(dict(n=len(z),end_ms=20*end,median={a:np.median([x[a]['signals'][i] for x in z],axis=0).round(5).tolist() if z else None for a in actors}))
        report[tag][k]=dict(n=len(g),windows=vals)
    assert len(indices)==79
    meta=dict(execution_test_mismatch=sum(p[1]!=p[2] for c,p in indices),cases=indices,
        signals=['peak_xy_gyro_rad_s','max_foot_xy_difference_mm','max_pitch_knee_target_difference_rad','max_neck_target_difference_rad','peak_xy_gyro_vector_difference_rad_s'][:len(q['test']['signals'][0])],
        groups=report,source_sha=sha((path/(stem+'.jsonl.gz')).read_bytes()))
    (path/(stem+'_groups.json')).write_text(dump(meta))
    print(meta['execution_test_mismatch'])
    for k in ['motion','neck79','RL_strict','reverse']:
        print(k,[(j,v['n'],[z['n'] for z in v['windows']]) for j,v in report[k].items() if j in ['any','matched']])
if __name__=='__main__':main(*sys.argv[1:])
