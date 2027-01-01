"""Select by falls first. No minimum completion rate. Lock before opening new IDs."""
from .pair5 import *
from .teacher import launch_nn
import sys
def score(rows,name):
    return (sum(g[name]['fall'] for k,g in rows),-sum(effect(g[name]) for k,g in rows),name)
def full():
    rank('pair5')
    p,r=read('pair5')
    cfg={n:p['params'][n] for n in ('stock','parent')}
    for suffix in ['-0','-1']:
        name=min(score(r,n) for n in p['params'] if n.endswith(suffix))[2]
        cfg[name]=p['params'][name]
    assert paired()==(HERE/'pair5/assist.c').read_text()
    launch('dev5',map(tuple,read('stop7')[0]['keys']),cfg,paired(),15,'unified')
def lock():
    rank('dev5')
    rows=verify('dev5')
    p,_=read('dev5')
    name=min(score(rows,n) for n in p['params'] if n.startswith('m'))[2]
    d=dict(start=10120000,n=96,params=p['params'][name],name=name,sha=hashlib.sha256(paired().encode()).hexdigest())
    assert paired()==(HERE/'dev5/assist.c').read_text()
    for plan in HERE.glob('*/plan.json'):
        assert all(not d['start']<=k[0]<d['start']+d['n'] for k in json.loads(plan.read_bytes())['keys'])
    with (HERE/'confirm5.json').open('x') as f:print(json.dumps(d),file=f)
def run():
    d=json.loads((HERE/'confirm5.json').read_bytes())
    code=paired()
    assert hashlib.sha256(code.encode()).hexdigest()==d['sha']
    keys=list(panel(d['start'],d['n']))
    launch_nn('nnconfirm5',keys,'unified',15)
    launch('confirm5',keys,{'stock':[0]*6,'parent':[0,0,0,0,0,-1],'candidate':d['params']},code,15,'unified')
if __name__=='__main__':{'full':full,'lock':lock,'run':run}[sys.argv[1]]()

