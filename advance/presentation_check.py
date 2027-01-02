"""Verify local scenes, physical events, labels, raw hashes and paired follow-up aggregates."""
import csv,json,gzip,base64,hashlib
from pathlib import Path
import numpy as np
from collections import Counter
D=Path(__file__).resolve().parent
J=D/'journey'
def rows(path):
    with path.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def read(p):return json.loads(p.read_bytes())
def validate():
    gallery={(r['scene'],r['scenario'],r['actor']):r for r in rows(J/'gallery.csv')}
    html=(D/'journey.html').read_text(encoding='utf8')
    bank=json.loads(html.split('const bank=',1)[1].split(', el=id=>',1)[0])
    old=read(D/'results/motion.json')['items']
    seen=set()
    variants=0
    bare=0
    loaded=0
    for i,item in enumerate(bank['items']):
        for option,blob in item['choices'].items():
            q=json.loads(gzip.decompress(base64.b64decode(blob)))
            variants+=1
            assert q['c']==item['c'] and len(q['actors'])==3
            if option=='old':
                assert old[i]==q
                bare+=3
                continue
            for y in q['actors']:
                identity=(item['title'],option,y['actor'])
                assert identity not in seen
                seen.add(identity)
                row=gallery[identity]
                for k in ('hash','controls','fall','stable','served','relapse','blocked'):
                    assert row[k]==str(y['r'][k])
                assert np.isfinite(np.asarray(y['curves'])).all() and len(y['curves'])==1200
                a=np.frombuffer(base64.b64decode(y['rigid']),'<i2').reshape(1200,15,7)
                a=np.cumsum(a,axis=0,dtype=np.int16).astype(float)
                assert abs(np.linalg.norm(a[:,:,3:],axis=-1)/30000-1).max()<.00005
                loaded+=1
    assert seen==set(gallery)
    print('scenes',len(bank['items']),variants,loaded,bare,flush=True)
    report=dict(cases=len(bank['items']),variants=variants,long=loaded,original=bare)
    report['view_sha256']=hashlib.sha256((D/'journey.html').read_bytes()).hexdigest()
    records=rows(J/'cases.csv')
    assert len(records)==1848*3
    assert not any(int(r['stale_frames'] or 0) for r in records)
    report['stop_replay']=0
    for r in records:
        if r['actor']=='test' and r['tag']=='stop' and int(r['phase_at_5']) in range(2,6):
            assert r['blocked']=='250' and r['reason']=='2'
    # Compare the second push against the same 0.84 trial without a second push.
    rows16=[]
    for actor in ('base','test','execution'):
        z=[x for x in records if x['actor']==actor]
        before={r['seed']:r for r in z if r['tag']=='live' and r['Ns']=='0.84'}
        after={r['seed']:r for r in z if r['tag']=='again'}
        assert before.keys()==after.keys() and len(after)==336
        def risk(x):return max(int(x['fall']),int(x['relapse']))>=800
        # Only the first fall and first recurrence are tracked in the live record.
        # Exclude earlier relapses, since later impacts after a relapse are not identifiable.
        keys=[k for k,b in after.items() if b['stable_pre16']=='True' and b['at_second']=='True']
        discord=Counter((risk(before[k]),int(after[k]['after_second'])>=0) for k in keys)
        rows16.append(dict(actor=actor,n=len(keys),both=discord[True,True],new=discord[False,True],
                          saved=discord[True,False],neither=discord[False,False]))
        misses=Counter(x['task'] for x in z if x['tag']=='live' and int(x['fall'])>=0 and int(x['served'])<0)
        report[actor+'_not_resumed']=misses if actor!='base' else None
    report['repush_vs_continuous']=rows16
    print(rows16,flush=True)
    (J/'validation.json').write_text(json.dumps(report,indent=2))
if __name__=='__main__':validate()
