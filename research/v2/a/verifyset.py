"""Full paired runs on new A development machines with a locked source."""
from .runner import *
from .explore import full
from .panel_trace import additional
from .pressure import init_panel
from .audit import diff

def restore(where,variant):
    root=OUT/where
    assert (root/'complete.json').exists()
    design=json.loads((root/'design.json').read_text())
    s=gzip.open(root/'controller.c.gz','rb').read()
    assert sha(s)==design['source']
    return s.decode(),design['variants'][variant]

def check(name,which,variant,kind,start,n):
    raw,k=restore(which,variant)
    if kind=='standard':cases=full(start,n);initializer=init
    elif kind=='stress':cases=additional(start,n);initializer=init_panel
    else:raise ValueError(kind)
    tag=which+'-'+variant
    run(name,{'code':None,tag:k},cases,raw,initializer=initializer,
        extra={'origin':which,'variant':variant,'distribution':kind})
    d=data(name);print(name,tag,*diff(d['code'],d[tag]))
    for k in sorted(set(v[2] for v in cases)):
        b={c:q for c,q in d[tag].items() if c[2]==k}
        q=compare(d['code'],b)
        print(k,*[q[j] for j in 'n active before saved new hard complete lose wood'.split()])
if __name__=="__main__":check(*sys.argv[1:5],int(sys.argv[5]),int(sys.argv[6]))

