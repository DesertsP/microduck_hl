from .north import *
def subset_report(name):
    p,x=nn("nnextra" if name.startswith("stop") else "nndev")
    q,y=read(name)
    net={tuple(k):v for k,v in x}
    if name in ("settle","select","mapped","mapped2","stopmap","posemap","extra","damp","damp2","syn","pilot","front","front2","combined","tight3","fuse","pilot3","mass4","mass5","mass6"):
        q2,x2=nn("nnconfirm")
        assert q2["walk_parent"]==p["walk_parent"]
        net.update({tuple(k):v for k,v in x2})
    assert p["walk_parent"]==q["walk_parent"] and all(tuple(k) in net for k,g in y)
    print("arm n falls complete saved new lost")
    for arm in ['ONNX',*q['params']]:
        c=Counter()
        for k,g in y:
            r=net[tuple(k)] if arm=='ONNX' else g[arm]
            v=g['stock']
            c.update(n=1,falls=r['fall'],complete=effect(r),saved=v['fall'] and not r['fall'],
                new=r['fall'] and not v['fall'],lost=effect(v) and not effect(r))
        print(arm,*c.values())
if __name__=='__main__':subset_report(sys.argv[1])
