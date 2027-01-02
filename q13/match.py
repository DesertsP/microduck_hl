"""Check compiled candidate against already assessed development rows only."""
from . import final as J,delivery as E,panel as D
from .arena import *
def compare(code,tags,name):
    results={}
    for tag in tags:
        profile=json.load(open(TMP/tag/'plan.json'))['profile']
        J.setup(profile,code)
        rows=read(tag)
        ids=list(dict.fromkeys(list(range(min(24,len(rows))))+[j for j,(k,g) in enumerate(rows) if g[name]['fall'] or not g[name]['done']][:36]))
        for i in ids:
            k,g=rows[i]
            v=D.one((k,BASES+['teacher_joint','student']))[1]
            for arm in v:assert v[arm]==g[name if arm=='student' else arm],(tag,arm,i)
        results[tag]=ids
    return results
def check(name):
    tags=['select01'+v for v in ['original','fir','push']]
    tag=tags[0]
    d=TMP/tag
    k,h=json.load(open(d/'plan.json'))['params'][name]
    if not any(k[j] for j in [60,61,68]):
        tag='selectCompact'
        short=TMP/tag;short.mkdir(exist_ok=False)
        from .forensics import augmented
        ext=augmented()
        k=k[:60];w=None
        (short/'student.c').write_bytes(ext.encode())
        (short/'plan.json').write_text(json.dumps(dict(params={name:(k,'')},ext=sha(ext),parent=tags)))
    else:
        ext=(d/'student.c').read_text()
        assert fingerprint(TMP/'table02.npy')==h
        w=np.load(TMP/'table02.npy')
    src=E.as_c(ext,k,w)
    checks=E.verify(src)
    key=compare(src,tags,name)
    with (TMP/'match.json').open('x') as f:json.dump(dict(source=sha(src),tag=tag,ids=key,checks=checks,name=name),f)
    print(tag,name,sha(src),[len(v)for v in key.values()],flush=True)
if __name__=='__main__':check(sys.argv[1])
