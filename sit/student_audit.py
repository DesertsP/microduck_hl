"""Independent pairs, including regressions against the immediate parent."""
from .compare import *
if __name__=='__main__':
    compare('nnfinal','studentfinal',['stock','medium','student1'])
    p,rows=read('studentfinal')
    lock=json.loads((root/'student_lock.json').read_bytes())
    assert hashlib.sha256((root/'studentfinal/assist.c').read_text().encode()).hexdigest()==lock['sha']
    assert {k[0] for k,g in rows}==set(range(lock['start'],lock['start']+lock['n']))
    assert len(rows)==28*lock['n']
    for path in ['student2','qdev','qhold','rapid']:
        assert not {k[0] for k,g in read(path)[1]}.intersection(k[0] for k,g in rows)
    for parent in ['stock','medium']:
        for kind in ['all','wood','mat']:
            selected=[(k,{'stock':g[parent],'candidate':g['student1']}) for k,g in rows if kind=='all' or k[4]==kind]
            print(parent,kind,report(selected))
        for k,g in rows:
            a,b=g[parent],g['student1']
            if b['fall'] and not a['fall']:print('new',parent,k,b['fall_tick'],b['fall_pitch'])
