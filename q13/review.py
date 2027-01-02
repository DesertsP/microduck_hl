"""Read-only public audit. No operator data or model required."""
from .candidate import *
def review():
    audit=json.loads((HERE/'audit.json').read_bytes())
    parity=json.loads((HERE/'parity.json').read_bytes())
    assert sha(field())==audit['field']
    assert sha(build())==audit['q13_source']==parity['source']
    assert parity['n']==2688 and audit['q12']['peak_deg']==0
    rows=json.loads((HERE/'paired.json').read_bytes())
    assert len(rows)==132 and all(g['q13']==g['v5'] for s,g in rows)
    assert not any(g['q13']['trigger'] for s,g in rows)
    for label,own in [('standard',False),('anchor',False),('anchor',True),('stress',False)]:
        panel=[g for (tag,model,start,kw),g in rows if label==tag and kw.get('own',False)==own]
        print(label,own,len(panel),'falls / stable / faults / clipped / saved vs q12 / new vs q12')
        for actor in panel[0]:
            def failed(g,a):return g[a]['first45'] is not None
            print(actor,*[sum(x) for x in zip(*[(failed(g,actor),g[actor]['stable'],g[actor]['fault'] is not None,
                g[actor]['clip']>0,failed(g,'q12') and not failed(g,actor),not failed(g,'q12') and failed(g,actor)) for g in panel])])
if __name__=='__main__':review()
