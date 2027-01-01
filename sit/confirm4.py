from .mass5 import *
from .teacher import launch_nn
if __name__=='__main__':
    d=json.loads((HERE/'confirm4.json').read_bytes())
    code=(HERE/'mass6/assist.c').read_text()
    assert hashlib.sha256(code.encode()).hexdigest()==d['sha']
    keys=list(panel(d['start'],d['n']))
    launch_nn('nnconfirm4',keys,'unified')
    launch('confirm4',keys,{'stock':[0]*6,'parent':[0,0,0,0,0,-1],'V3':[0,0,0,0,0,1],'candidate':d['params']},code,10,'unified')
