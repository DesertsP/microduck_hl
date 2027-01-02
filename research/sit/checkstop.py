from .score3 import *
rows=verify('stop7')
prev={}
for label in ('stop5','stop6'):
    for k,g in read(label)[1]:
        prev[tuple(k)]=g
for k,g in rows:
    if tuple(k) in prev:
        a=prev[tuple(k)]
        assert a['parent']['trajectory']==g['parent']['trajectory']
        assert a.get('d5-1.5',a.get('f0-1.5'))['trajectory']==g['ankle']['trajectory']
for label in ('ankle','coupled'):
    print(label)
    for surface in ['wood','mat']:
        c=Counter()
        for k,g in rows:
            if k[4]!=surface:continue
            a=g['parent'];v=g[label]
            c.update(saved=a['fall'] and not v['fall'],new=v['fall'] and not a['fall'],
                gain=effect(v) and not effect(a),lost=effect(a) and not effect(v))
        print(surface,c)
