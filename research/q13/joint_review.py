"""Read saved paired rows. No simulation or device access."""
from .joint import HERE, S, json, source, lab_source, sha
from impulse.contracts import contracts

def check():
    data=json.loads((HERE/'handoff.json').read_bytes())
    assert data['source']==sha(source())
    lab=S.Lab(False,False,False,lab_source())
    p=lab.rt.params
    assert lab.dll.duck_check(S.ct.c_void_p(p.ctypes.data),p.size)==1
    print(contracts(lab_source()))
    S.OUT=HERE
    rows=S.read('joint01')
    design=json.loads((HERE/'joint01/design.json').read_bytes())
    assert design['source']==sha(lab_source())
    assert design['cases']==[c for c,r in rows]
    for mode in ['walk','full']:
        for j in [0,.24,.44,None]:
            pairs=[tuple(r[mode+'_'+k] for k in ('base','test','execution'))
                   for c,r in rows if c[-1]==j or j is None]
            print(mode,j,len(pairs),'fall/pass/hard',
                  [(sum(x['fall'] for x in g),sum(x['success'] for x in g),
                    sum(bool(x['hard']) for x in g)) for g in zip(*pairs)])
            print('saved/new/lost/new hard',
                  sum(a['fall'] and not b['fall'] for a,b,_ in pairs),
                  sum(b['fall'] and not a['fall'] for a,b,_ in pairs),
                  sum(a['success'] and not b['success'] for a,b,_ in pairs),
                  sum(not a['hard'] and bool(b['hard']) for a,b,_ in pairs))
    for c,r in rows:
        if r['walk_test']['fall'] and not r['walk_base']['fall']:
            print('new',c,r['walk_base']['refuse'],r['full_base']['at'],r['full_test']['at'])
    assert all(r['q13']['prefix']==r['joint']['prefix'] for c,r in data['rows'])
    for t in [0,60,195,205,225,None]:
        group=[r for (_,k,j),r in data['rows'] if t is None or (k if j else 0)==t]
        for actor in group[0]:
            g=[r[actor] for r in group]
            print(t,actor,len(g),'45/stable/fault/clip',
                sum(v['first45'] is not None for v in g),sum(v['stable'] for v in g),
                sum(v['fault'] is not None for v in g),sum(bool(v['clip']) for v in g))
if __name__=='__main__':check()
