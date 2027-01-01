from .motion import *
from .teacher import launch_nn
if __name__=='__main__':
    d=json.loads((HERE/'trial.json').read_bytes())
    code=(HERE/'early.c').read_text()
    assert hashlib.sha256(code.encode()).hexdigest()==d['sha']
    keys=list(panel(d['start'],d['count']))
    assert len(keys)==28*d['count']
    launch_nn('nntrial',keys,'unified')
    launch('trial',keys,{'stock':[0]*6,'candidate':d['params']},code,10,'unified')
