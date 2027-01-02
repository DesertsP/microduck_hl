"""Post hoc mechanism probes on fresh development machines only. No reselection."""
from .blind import *
def variants():
    k=verify()
    older=k.copy();older[0]=0
    original=k.copy();original[27]=0
    speed=k.copy();speed[49:53]=[0]*4
    predict=k.copy();predict[35]=0.;predict[41]=predict[42]=0.
    seated=k.copy();seated[30]=0.
    plain=k.copy()
    for i in [28,29,30,41,42,47]:plain[i]=0.
    return dict(full=k,legacy_recovery=older,first_fit=original,no_twist_boost=speed,no_step_bias=predict,
        no_seat_teacher=seated,earlier_seat=plain)
def task(t):
    job,ks=t
    if isinstance(job[0],tuple):
        metrics=['fall','stable','relapse','north','served','continued','head_ns','effective','last_gain']
        return job,[{key:r[key] for key in metrics} for r in (long(job,k)for k in ks)]
    return job,[{key:r[key]for key in ['done','fall','hard']} for r in (chair(job,k)for k in ks)]
def run():
    sys.path.insert(0,str(root.parent))
    k=variants()
    jobs=[t for start in [111530000,111531000]for t in j.schedule(start) if t[-1]=='live']
    ch=list(b.C.disturbances(111532000,96))
    defs={'motion':list(k)[:5],'chair':['full','no_step_bias','no_seat_teacher','earlier_seat']}
    (archive/'probes.json').write_text(json.dumps(dict(variants=k,tests=defs,fit=j.sha((out/'joint.bin').read_bytes())),indent=1))
    with ProcessPoolExecutor(12,initializer=start_score)as pool:
        for key,batch in [('motion',jobs),('chair',ch)]:
            ks=[k[t]for t in defs[key]]
            with gzip.open(archive/('probe_'+key+'.gz'),'xt')as f:
                for i,v in enumerate(pool.map(task,[(job,ks)for job in batch],chunksize=3)):
                    f.write(json.dumps(v,default=float)+'\n')
                    if i%500==0:print(key,i,dt.datetime.now(),flush=True)
if __name__=='__main__':run()
