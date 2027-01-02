from .motion import *
from .teacher import launch_nn
if __name__=='__main__':
    d=json.loads((HERE/'second.json').read_bytes())
    code=(HERE/'settle.c').read_text()
    assert hashlib.sha256(code.encode()).hexdigest()==d['sha']
    keys=list(panel(d['start'],d['count']))
    launch_nn('nnsecond',keys,'unified')
    launch('second',keys,{'stock':[0]*6,'early':[0,0,0,0,0,1],'candidate':d['params']},code,10,'unified')
