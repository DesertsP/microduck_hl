"""Post-freeze diagnostics, independent telemetry only; verify original trace hashes."""
from .freeze import *
import mujoco as mj
from . import audit
old=j.extended
def observe():
    text=old()
    text=text.replace('static void observe_step(','''
static double*extra;
API void extras(double*p){extra=p;}
static void observe_step(''')
    return text.replace('    double*line=telemetry+tick*16;','''
    double*line=telemetry+tick*16;
    if(extra){
        double *v=extra+tick*88;
        for(int i=0;i<14;i++){
            int a=6+i*2;
            v[i]=d->qfrc_actuator[a];
            v[14+i]=d->qvel[a];
            v[28+i]=d->qacc[a];
        }
        v[42]=d->qvel[2];v[43]=d->qacc[2];
        for(int i=0;i<d->ncon;i++){
            mjContact *ct=d->contact+i;
            if(ct->efc_address>=0 && ct->geom[0]>0 && ct->geom[1]>0)v[44]+=1.;
        }
        for(int i=0;i<2;i++)v[45+i]=d->geom_xpos[3*(int)c->feet[i]+2];
        if(m->nv<=40)memcpy(v+48,d->qvel,m->nv*sizeof(double));
    }''')
def boot():
    global lib
    j.extended=observe
    setup()
    lib=j.lab.sims['full'].lib
    lib.extras.argtypes=[ct.c_void_p];lib.extras.restype=None
def extra(job,k,actor='test',expected=None):
    setp(k)
    a=np.zeros((4800,88))
    lib.extras(a.ctypes.data)
    try:r,y,z,l,q,s=j.trial(job,actor,True)
    finally:lib.extras(None)
    if expected:assert r['hash']==expected['hash']
    m=j.lab.sims['full'].m
    assert m.nv<=40
    d=mj.MjData(m)
    momentum=[]
    for i in range(0,len(y),5):
        d.qpos[:]=q[i]
        d.qvel[:]=a[i*4+3,48:48+m.nv]
        mj.mj_kinematics(m,d);mj.mj_comPos(m,d);mj.mj_comVel(m,d);mj.mj_subtreeVel(m,d)
        momentum.append(float(d.subtree_angmom[1]@d.subtree_angmom[1]))
    tilt,_=j.angles(y)
    st=(abs(a[:,:14])>.4)&(abs(a[:,14:28])<.5)
    feet=z[:,:,4:6].reshape(-1,2)
    peak=abs(a[:,28:42])
    # Ground geom centre is a proxy for clearance, not an exact toe tip.
    flight=feet<.2
    return dict(momentum=float(np.mean(momentum)),stall_axis_s=float(st.sum()*.005),
        stall=st.sum(0).tolist(),acc_max=peak.max(0).tolist(),torque=abs(a[:,:14]).max(0).tolist(),
        spike=float(np.maximum(peak-300,0).sum()*.005),
        torque_rate=float(np.diff(a[:,:14],axis=0).__pow__(2).sum(1).mean()),
        self_contact=float((a[:,44]>0).sum()*.005),vertical=float(abs(a[:,43]).mean()),
        upward=float(np.maximum(a[:,42],0).sum()*.005),
        clearance=float(abs(a[:,45:47]-.02)[flight].mean()) if flight.any() else None,
        air=float((flight.sum())*.005),head_bias=float(abs(y[:,27:31].mean(0)).sum()),
        action_rate=float((np.diff(y[:,50:64],axis=0)**2).sum(1).mean()),
        upright=float((tilt<15).mean()),gyro=float((y[:,16:18]**2).sum(1).mean()))
def test(item):
    job,ref,k=item
    return job,[extra(job,w,actor,ref[ix])for ix,w,actor in [(0,SOFT,'test'),(1,k,'test'),(3,SOFT,'execution')]]
if __name__=='__main__':
    if sys.argv[1]=='pilot':
        boot();print(extra(cohort(111995000,1)[0],anchor())['momentum'])
    else:
        sys.path.insert(0,str(root.parent))
        k=verify()
        jobs=[(job,g,k)for (_,job),g in audit.load('long')if job[-1]=='live']
        with ProcessPoolExecutor(12,initializer=boot) as pool,gzip.open(archive/'mechanics.gz','xt')as f:
            for row in pool.map(test,jobs,chunksize=2):
                f.write(json.dumps(row,allow_nan=False)+'\n')
