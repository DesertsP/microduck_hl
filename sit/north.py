from .compare import *
def effect(r):
    return not r['fall'] and not r['refused'] and not r['errors'] and r['resumed']
def table(net,code,kind='all'):
    p,x=nn(net)
    q,y=read(code)
    assert p['keys']==q['keys'] and p['walk_parent']==q['walk_parent']
    print('arm n falls complete saved new lost gains limits refusal')
    for arm in ['ONNX',*q['params']]:
        c=Counter()
        for (k,a),(key,g) in zip(x,y):
            assert k==key
            if kind!='all' and kind not in k[4:6]:continue
            r=a if arm=='ONNX' else g[arm]
            v=g['stock']
            c.update(n=1,falls=r['fall'],complete=effect(r),saved=v['fall'] and not r['fall'],
                new=r['fall'] and not v['fall'],lost=effect(v) and not effect(r),gain=effect(r) and not effect(v),
                limit='limit' in r['hard'],refusal=r['refused'])
        print(arm,*c.values())
if __name__=='__main__':table(*sys.argv[1:])
