"""Counterfactual controls, not eligible for deployment, promotion or scoring."""
from .bench import *
from experiment01.simulator import Controller

def study(tag):
    d=OUT/tag;d.mkdir(parents=True,exist_ok=False)
    base=read('teacher01',OUT)
    traces=np.load(OUT/'teacher01/traces.npy',mmap_mode='r')
    jobs=[(i,k,g) for i,(k,g) in enumerate(base) if not i%2]
    (d/'plan.json').write_text(json.dumps(dict(keys=[k for i,k,g in jobs],source=sha(PARENT()),model=MODEL,
        hz=50,filter=[.5,.7],scale=1,script=fingerprint(__file__),parent=fingerprint(OUT/'teacher01/stats.gz'))))
    J.setup('original',None)
    raw=A.raw
    def change(original,x,p):
        c=A.obj.seat.sim.c
        original.argtypes=Controller._argtypes_
        step=-len(x)+300
        err=[]
        @Controller
        def redirect(par,state,obs,u):
            nonlocal step
            try:
                t=step;step+=1
                s=ct.cast(state,ct.POINTER(ct.c_double))
                if t<when or t>=200 or s[990]:
                    c.head=c.legs=1.
                    return original(par,state,obs,u)
                o=np.ctypeslib.as_array(obs,shape=(61,)).astype('f')
                assert o[48]==0 and o[51]==1
                o[51]=0
                c.head,c.legs=.5,.7
                s[902]=float(t==199)
                np.ctypeslib.as_array(u,shape=(14,))[:]=A.network(o)
                s[993]+=1
                return 0
            except Exception as ex:
                err.append(str(ex));return 1
        y=raw(redirect,x,p)
        assert not err and step==300
        whole=y;y=whole[-300:]
        assert np.array_equal(y[:when].astype('f'),traces[idx,4,:when]),(idx,when)
        delta=abs(y[when:200,64:78]-y[when:200,78:92])
        extra.update(clip=int((delta>1.e-7).any(axis=1).sum()),clip_max=round(float(delta.max()),5))
        return whole
    # Preserve the entire prelude seen by the standard evaluator.
    A.raw=change
    t0=time.time()
    with gzip.open(d/'stats.gz','xt') as f:
        for j,(idx,k,g) in enumerate(jobs):
            D.P.push=(150+k[1]+k[7],k[8])
            results={}
            for label,when in [('pre',k[7]-10),('on',k[7]),('after',min(k[7]+5,199)),('last',190)]:
                extra={}
                out=A.run(k[:7],'student')
                results[label]=dict(out,**extra,switch=when)
            f.write(json.dumps([k,results])+'\n')
            if not j%20:print(j,round(time.time()-t0,1),flush=True)
    (d/'end.json').write_text(json.dumps(dict(n=len(jobs),sha=fingerprint(d/'stats.gz'))))
if __name__=='__main__':study(sys.argv[1])
