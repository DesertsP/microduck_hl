"""Disclosed long-run counterexample. Re-score unchanged trials. Collect state
by replaying the true public sequence through the corresponding C program.
"""
from .screen import *
from importlib import import_module
from v2 import bank,trial as t,check
from experiment01.score import angles

EXT="""
API int replay_b(const double*p,const float*x,int n,double*w,int mode){
    double s[4096]={0},o[61],u[14];
    for(int i=0;i<n;i++,x+=75,w+=22){
        for(int j=0;j<61;j++)o[j]=x[j];
        int ret=mode?adaptive(p,s,o,u):control(p,s,o,u);
        if(ret)return i;
        for(int j=0;j<14;j++)if((float)u[j]!=x[61+j])return i;
        double *a=s+3800;
        w[0]=s[160];w[1]=s[161];w[2]=s[162];w[3]=s[166];w[4]=s[167];w[5]=s[168];
        w[6]=s[590];w[7]=a[0];w[8]=a[22];w[9]=a[34];w[10]=a[105];w[11]=a[109];
        w[12]=o[3];w[13]=o[4];w[14]=o[1];w[15]=o[2];w[16]=o[48];
        FootB l=foot_b(o,0),r=foot_b(o,1);w[17]=l.down-r.down;
        w[18]=.036*(l.reach+r.reach-12.);
        w[19]=a[80];w[20]=sqrt(a[107]);w[21]=s[0];
    }
    return -1;
}
"""
def capture(y,*args):
    global traj
    traj=y.copy()
    return bank.capture(y,*args)

def run(name,*names):
    path=OUT/name;path.mkdir(exist_ok=False)
    case=(9665665,'short20','patch','base')
    src=[import_module('.'+n,__package__) for n in names]
    d=dict(stage='counterexample',command='python -m v2.b.patch_diagnose COPY '+' '.join(names),args=[name,*names],
           launched_at=time.time(),cases=[case],head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
           script=digest(Path(__file__).read_bytes()),variants={n:dict(source=m.C_SHA256,k=m.variants()) for n,m in zip(names,src)})
    (path/'design.json').write_text(json.dumps(d,indent=1))
    rows=[]
    t.metrics=capture
    for mode,m in enumerate([src[0],*src]):
        t.initialize(m.source() if mode else None,m.variants() if mode else {'code':None},None,False)
        r=t.work(case)[0]
        assert digest(traj)==r['trajectory']
        obs=np.frombuffer(bank.raw,dtype='<f4').reshape(-1,75)
        dll=load_dll(m.source()+'\n'+EXT)
        dll.replay_b.argtypes=(ct.c_void_p,ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_int);dll.replay_b.restype=ct.c_int
        k=np.asarray(next(iter(m.variants().values())),dtype=float);dll.tune(k.ctypes.data)
        x=np.zeros((len(obs),22))
        tick=dll.replay_b(t.sim.rt.params.ctypes.data,obs.ctypes.data,len(obs),x.ctypes.data,int(bool(mode)))
        if tick!=-1:raise RuntimeError(('raw mismatch',tick))
        tilt,yaw=angles(traj)
        dbg=np.c_[x,traj[:,:2],np.degrees(yaw),tilt,traj[:,7:9]]
        stop=np.flatnonzero(traj[:,95]>=0)
        at=int(stop[0]) if len(stop) else len(traj)
        active=np.flatnonzero(x[:,7]>0)
        off=int(active[-1]+1) if len(active) else -1
        if not mode:baseline=traj.copy()
        else:
            r['delta']=check.pair(rows[0],r)
            ix=r['first_trigger']
            if ix<0:assert r['trajectory']==rows[0]['trajectory']
            else:assert np.array_equal(baseline[:ix],traj[:ix])
        r['stop_at']=at;r['authority_ends']=off
        r['fields']='est_yaw s161 moving s166 side est_y mode active budget idle comp latch gx gy pitch_rate yaw_rate vx feet_mm extension slow peak state x y yaw_deg tilt_deg left right'.split()
        r['first_row']=100
        r['trace']=dbg[100:].round(7).tolist()
        np.savez_compressed(path/(r['actor']+'.npz'),y=traj,diagnostic=dbg)
        print(r['actor'],r['ticks'],r['first_trigger'],off,at,r['first10'],r['hard'],r['errors'],r.get('stop_mm'),flush=True)
        for p in [169,171,172,173,174,180,200,249]:
            if p>=0 and p<len(obs):print(p,*dbg[p,[0,1,2,4,5,6,7,10,12,13,14,15,17,18,19,20,22,23,24,25]].round(4),flush=True)
        rows.append(r)
    (path/'stats.jsonl').write_text(''.join(json.dumps(r,separators=(',',':'))+'\n' for r in rows))
    end=dict(seconds=time.time()-d['launched_at'],n=len(rows),sha256=digest((path/'stats.jsonl').read_bytes()))
    (path/'complete.json').write_text(json.dumps(end,indent=1))
if __name__=='__main__':run(*sys.argv[1:])
