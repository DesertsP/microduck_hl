"""Verify the offline archive, rebuild C and recalculate raw paired counts.
python -I -B brake/portable.py runs without MuJoCo, model files or telemetry."""
import sys,json,gzip,hashlib
from pathlib import Path
if sys.flags.optimize:raise RuntimeError('verification requires assertions')
DIR=Path(__file__).resolve().parent
sys.path.insert(0,str(DIR.parent))
from q13.export_c import reconstruct
from brake.seal import verify,dig,PUB
from brake.review import part
def sha(data):return hashlib.sha256(data).hexdigest()
def payload():
    lock=json.loads((DIR/'freeze/lock.json').read_bytes())
    src=reconstruct()
    assert sha(src)==lock['base']
    src=src.decode()
    src=src.replace('API int duck_action(','static int brake_parent_action(')
    src=src.replace('API int candidate(','API int candidate(const double*,double*,const double*,double*);\nstatic int brake_parent_walk(')
    table='static const double br[]={'+','.join(map(str,lock['params']))+'};'
    ext=(DIR/'freeze/extension.c').read_text(encoding='utf8')
    assert sha(ext.encode())==lock['body']
    data=(src+'\n'+table+'\n'+ext).encode()
    assert sha(data)==lock['source']
    return lock,data
def validate(tag,lock):
    src=PUB/tag
    plan=json.loads((src/'plan.json').read_bytes())
    end=json.loads((src/'end.json').read_bytes())
    assert plan['source']==lock['source'] and dig(src/'stats.gz')==end['sha']
    assert end['n']==len(plan['keys'])==len(set(map(tuple,plan['keys'])))
    with gzip.open(src/'stats.gz')as f:
        for i,(k,g) in enumerate(map(json.loads,f)):
            assert k==plan['keys'][i]
            if tag.startswith('final_') or tag.startswith('test_'):
                assert list(g)==['q12','joint','onnx','teacher_joint','student','locked']
                assert len({(x['lag'],x['imu'])for x in g.values()})==1
                assert g['q12']['prefix']==g['onnx']['prefix']
                assert len({g[n]['prefix']for n in ['teacher_joint','joint','student','locked']})==1
            yield k,g
        assert i+1==end['n']
def counts(lock):
    seen=set()
    for tag in ['final_original','final_fir','final_push','test_long','test_next','cold01']:
        stats={}
        machines=set()
        for k,g in validate(tag,lock):
            machines.add(k[0])
            if tag=='cold01':
                for m in ('walk','full'):assert g[m+'_student']==g[m+'_locked']
                continue
            group=part(k) if tag.startswith('final_')else 'all'
            t=stats.setdefault(group,dict(n=0,saved=0,new=0,wood_new=0,actors={}))
            t['n']+=1
            for name,x in g.items():
                v=t['actors'].setdefault(name,[0,0,0,0])
                for j,z in enumerate([x['fall'],x['done'],x['refused'],bool(x['hard'])]):v[j]+=int(z)
            t['saved']+=int(g['student']['fall']and not g['locked']['fall'])
            if not g['student']['fall']and g['locked']['fall']:
                t['new']+=1;t['wood_new']+=int(k[4]=='wood')
        assert not seen.intersection(machines)
        seen.update(machines)
        print(tag,len(machines),stats or 'cold walk matched')
if __name__=='__main__':
    verify()
    info,data=payload()
    print(info['source'],len(data),'bytes')
    if '--write' in sys.argv:
        path=DIR.parent/'local/brake/reconstructed.c'
        path.parent.mkdir(exist_ok=True,parents=True)
        with path.open('xb')as f:f.write(data)
    if '--code-only' not in sys.argv:counts(info)
