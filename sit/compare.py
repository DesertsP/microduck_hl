from .review import *
import sys
def nn(name):
    path=root/name
    data=gzip.decompress((path/'stats.gz').read_bytes())
    d=json.loads((path/'done.json').read_bytes())
    assert hashlib.sha256(data).hexdigest()==d['sha']
    rows=list(map(json.loads,data.splitlines()))
    p=json.loads((path/'plan.json').read_bytes())
    assert [k for k,v in rows]==p['keys'] and len(rows)==d['episodes']
    return p,rows
def compare(net,code,names):
    p,rows=nn(net)
    q,data=read(code)
    assert p['keys']==q['keys'] and p['walk_parent']==q['walk_parent']
    for kind in ('all','wood','mat','q12'):
        for name in ['ONNX',*names]:
            c=Counter()
            for (k,r),(j,g) in zip(rows,data):
                assert k==j
                if kind!='all' and kind not in k[4:6]:continue
                a=g['stock'];v=r if name=='ONNX' else g[name]
                c.update(n=1,fall=v['fall'],back=v['fall'] and v['fall_pitch']<0,ref=v['refused'],
                    limit='limit' in v['hard'],ok=v['success'],effect=not v['errors'] and not v['fall'] and not v['refused'] and v['resumed'],
                    extra=not a['fall'] and v['fall'],saved=a['fall'] and not v['fall'],
                    lost=a['success'] and not v['success'])
            print(kind,name,*c.values())
    print('limit samples by axis',*[sum(r['limit_ticks'][i]>0 for k,r in rows) for i in range(14)])
if __name__=='__main__':compare(*sys.argv[1:3],sys.argv[3:])
