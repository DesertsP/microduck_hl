from .qpanel import *
if __name__=='__main__':
    d=json.loads((HERE/'qlock.json').read_bytes())
    code=(HERE/d['source']).read_text()
    assert hashlib.sha256(code.encode()).hexdigest()==d['sha']
    for label,parent in [('qhold','unified'),('qmain','original')]:
        launch(label,panel(d['start'],d['n']),{'stock':[0]*6,'candidate':d['params']},code,12,parent)
