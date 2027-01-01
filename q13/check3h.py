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
    print('paired checks passed',lock['source'])
if __name__=='__main__':verify()
