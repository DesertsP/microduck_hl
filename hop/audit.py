"""Verify all archived manifests and regenerate the independent distance summary."""
from .run import read,HERE,np,json
def stats():
    for tag in ['screen','joint','refine','landing','hold']:
        d,v=read(tag)
        print(tag,len(d),len(v))
    a,b=[r for r in d if r["actor"]=="q09"],[r for r in d if r["actor"]!="q09"]
    assert len(a)==len(b)
    for col in ["fall","refusal","ok","valid","credit"]:
        def win(r):
            return r[col]>=10 if col=="credit" else bool(r[col])
        print(col,'gained/lost',sum(win(y) and not win(x) for x,y in zip(a,b)),sum(win(x) and not win(y) for x,y in zip(a,b)))
    print("kind name n falls refusals flights ok valid >=5 >=10 >=15 credit_p10/50 mean_credit CoM_P10/50 foot50 net50 pre50 post50 side_abs95 force95 force_max effort50 speed95")
    for k in ['all','wood','mat','late','weak','zero','sag']:
        for name in v:
            s=[r for r in d if r['actor']==name and (k=='all' or r['kind']==k)]
            def p(col,q=50):return round(float(np.percentile([abs(r[col]) if col=='side' else r[col] for r in s],q)),3)
            print(k,name,len(s),*(sum(bool(r[c]) for r in s) for c in ('fall','refusal','flight','ok','valid')),
                  *(sum(r['credit']>=t for r in s) for t in [5,10,15]),
                  p('credit',10),p('credit'),round(np.mean([r['credit'] for r in s]),2),p('com',10),p('com'),
                  p('foot'),p('net'),p('pre'),p('post'),p('side',95),p('force',95),p('force',100),p('effort'),p('speed',95))
if __name__=="__main__":stats()
