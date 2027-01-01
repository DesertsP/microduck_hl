"""Pre-freeze checks. Only fresh development machines and public development evidence."""
from .return_test import *
from .faults import verify
from .regress import regression
def release():
    return return_gate(draft(),1.5)
def reference_set(src):
    from .transfer import REVIEW
    idx=json.loads((REVIEW/'index.json').read_bytes())
    named=[r for r in idx if r['tag'] in ('balance','negative','strict')]
    execute('reference_cases',[r['case'] for r in named],['base','test','execution'],['full'],8,src)
    rows=read('reference_cases');raw=read('teacher')
    for (c,z),m in zip(rows,named):
        for a in ('full_base','full_execution'):
            assert z[a]['hash']==raw[m['id']][1][a]['hash']
    for tag in ['strict','balance','negative']:
        sel=[z['full_test'] for (c,z),r in zip(rows,named) if r['tag']==tag]
        print(tag,len(sel),sum(not z['fall'] for z in sel),sum(z['success'] for z in sel),flush=True)
if __name__=='__main__':
    src=release()
    reference_set(src)
    batch('validate_return',src,tasks(8240000,1728),8)
    verify('validate_faults','validate_return',src)
    execute('validate_mix',grid(8250000,864,[.2,.38,.5,.63,.72]),['base','test','execution'],['full'],9,src)

