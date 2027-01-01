"""All ranking uses development data alone. One frozen candidate."""
from .join6 import *
from .qpanel import panel
from .confirm5 import score
from .teacher import launch_nn
import sys
def selected():
    rank6('join6')
    p,r=read('join6')
    front=min(score(r,n) for n in p['params'] if n.startswith('f'))[2]
    back=min(score(r,n) for n in p['params'] if n.startswith('b'))[2]
    f,bp=p['params'][front],p['params'][back]
    cfg=controls()
    cfg['anterior']=f
    cfg['posterior']=bp
    cfg['joint']=[f[0],bp[1],*f[2:]]
    return cfg
def full():
    cfg=selected()
    print(cfg,flush=True)
    code=joint()
    assert code==(HERE/'join6/assist.c').read_text()
    launch('dev6',map(tuple,read('dev5')[0]['keys']),cfg,code,16,'unified')
def lock():
    rank6('dev6')
    p,r=read('dev6')
    name=min(score(r,n) for n in ('anterior','posterior','joint'))[2]
    d=dict(start=10180000,n=96,params=p['params'][name],name=name,sha=hashlib.sha256(joint().encode()).hexdigest())
    assert joint()==(HERE/'dev6/assist.c').read_text()
    for plan in HERE.glob('*/plan.json'):
        assert all(not d['start']<=k[0]<d['start']+d['n'] for k in json.loads(plan.read_bytes())['keys'])
    with (HERE/'confirm6.json').open('x') as f:print(json.dumps(d),file=f)
def run():
    d=json.loads((HERE/'confirm6.json').read_bytes())
    code=(HERE/'dev6/assist.c').read_text()
    assert hashlib.sha256(code.encode()).hexdigest()==d['sha']
    keys=list(panel(d['start'],d['n']))
    launch_nn('nnconfirm6',keys,'unified',16)
    launch('confirm6',keys,{**controls(),'candidate':d['params']},code,16,'unified')
if __name__=='__main__':{'full':full,'lock':lock,'run':run}[sys.argv[1]]()
