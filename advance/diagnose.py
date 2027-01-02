from .relaunch import *
from . import mission as flow
def inspect_r(job):
    c,k,r=job
    y,z,log,x=entry(c,k,'ok','test',flow.world)[1]
    o=y[:,16:50]
    av=np.linalg.norm(o[:,:3],axis=1)
    t=r['failure'] if r['failure']>0 else len(o)-1
    i=first(log[:,0]==5)
    return dict(case=c,reason=r['reason'],down=r['down'],begin=r['begin'],height=y[t,2],g=o[t,3:6].tolist(),rate=np.percentile(av[t-100:t],[10,50,90]).tolist(),
            last=int(log[t,0]),off=int((log[:,0]==3).sum()),best=float(np.min(o[i:t,5])) if i>=0 else 0.,pose=y[t,50:64].tolist())
def inspect(n=2):
    rows=load(STORE/'mission1/recover')+load(STORE/'mission2/recover')
    jobs=[(c,k,r['test']) for c,k,_,r in rows if r['test']['fall'] and r['test']['up']<0]
    with ProcessPoolExecutor(n,initializer=setup,initargs=(recorded('mt40'),)) as pool:
        data=list(pool.map(inspect_r,jobs,chunksize=4))
    (STORE/'diagnose.json').write_text(dump(data))
    for reason in (0,6,8):
        z=np.array([[r['height']]+r['g']+r['rate']+[r['best']] for r in data if r['reason']==reason])
        print(reason,len(z),np.percentile(z,[10,50,90],axis=0).round(3))
if __name__=='__main__':inspect()
