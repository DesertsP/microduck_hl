"""Read-only integrity and pairing audit of public artifacts after archiving."""
from .arena import *
from . import archive as R,delivery as E,final as J,summary as U
def verify():
    R.verify()
    lock=json.load(open(E.FOLDER/'lock.json'))
    match=json.load(open(HERE/'match.json'))
    assert match['source']==lock['source']==sha(E.payload())
    assert json.load(open(HERE/'pooled.json'))['names'][0]==lock['name']==match['name']
    seen=set()
    for prefix in ('dev01','select01','select02','final01'):
        for suffix in ('original','fir','push'):
            d=R.OUT/(prefix+suffix)
            x=json.load(open(d/'plan.json'))
            assert x['model']==MODEL and x['scale']==1 and x['filter']==[.5,.7] and x['hz']==50
            seeds={k[0] for k in x['keys']}
            assert not seeds&seen and len(seeds)*12==len(x['keys'])
            seen.update(seeds)
            if prefix=='final01':
                assert x['lock']==fingerprint(E.FOLDER/'lock.json')
                assert x['payload']==lock['source']
                assert x['keys']==[list(k) for k in dict(J.plan(lock['n']))[suffix]]
                for k,g in read(d.name,R.OUT):
                    assert g['joint']['prefix']==g['student']['prefix']==g['teacher_joint']['prefix']
                    assert g['q12']['prefix']==g['onnx']['prefix']
                    assert len({(a['lag'],a['imu']) for a in g.values()})==1
    rows=read('walk01',R.OUT)
    for k,g in rows:
        assert k[0] not in seen
        for m in ('walk','full'):assert g[m+'_joint']==g[m+'_student']
    assert len(rows)==1296
    assert U.summarize(R.OUT)==json.load(open(HERE/'final01.json'))
    # Additional diagnostics are never incorporated into the primary scores.
    for tag in ['original','fir']:
        info=json.loads((R.OUT/('clock01'+tag)/'plan.json').read_bytes())
        assert info['payload']==lock['source']
        z=read('clock01'+tag,R.OUT)
        assert len(z)==3072 and [k for k,g in z]==info['keys']
        for k,g in z:
            assert all((a['lag'],a['imu'])==(5*k[-2],20*k[-1]) for a in g.values())
    keys=lambda tag:[k for k,g in read(tag,R.OUT)]
    assert keys('clock01original')==keys('clock01fir')
    assert keys('tail01')==[k for k in keys('final01original') if U.routine(k)]
    assert keys('linger01')==[k for k in keys('latewood01') if k[0]!=12900239]
    assert keys('handoff01')==keys('linger01')
    prefixes={tuple(k):g['student']['prefix300'] for k,g in read('latewood01',R.OUT)}
    for k,g in read('handoff01',R.OUT):
        assert g['student']['hash']==prefixes[tuple(k)]
    activation=iter(read('activation01',R.OUT))
    for tag in ('original','push'):
        for k,g in read('final01'+tag,R.OUT):
            index,a=next(activation)
            assert index==[tag,k] and a['hash']==g['student']['hash']
    assert next(activation,None) is None
    for tag in ['tail01','latewood01','linger01','handoff01','nearby01','activation01','phasefit01','history02','course01']:
        info=json.loads((R.OUT/tag/'plan.json').read_bytes())
        assert info['source']==lock['source'] and info['model']==lock['model']
    print('paired checks passed',lock['source'])
if __name__=='__main__':verify()
