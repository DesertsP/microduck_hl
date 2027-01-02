from .tighter import *
from .teacher import launch_nn
if __name__=='__main__':
    d=json.loads((HERE/'confirm3.json').read_bytes())
    code=(HERE/'extra/assist.c').read_text()
    assert hashlib.sha256(code.encode()).hexdigest()==d['sha']
    keys=list(panel(d['start'],d['n']))
    launch_nn('nnconfirm3',keys,'unified')
    launch('confirm3',keys,{'stock':[0]*6,'parent':[0,0,0,0,0,1],'candidate':d['params']},code,9,'unified')
