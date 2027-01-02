"""Teacher-forced, one-step input ablation at the second trace's rate break.
No action or observation from this diagnostic enters any closed-loop result."""
from .history import *
def diagnose():
    d=OUT/'onset01';d.mkdir(exist_ok=False)
    init();F.N.use(1);L=F.L;r=F.r;x=r.x
    q=r.T+50;delays=np.diff(x['t'][q-7:q+9])*1.e-6
    out=dict(dt_ms=[float(delays.min()),float(delays.max())],modes=sorted(set(x['policy'][q-6:q+9])),
        gyro_y_jump=float(r.real[q,18]-r.real[q-1,18]),runs={})
    for actor in ['q12','joint','onnx','student','locked']:
        L.select(actor)
        h=np.zeros(4096);u=np.zeros(14);err=[]
        for t in range(-150-F.N.wait,50):
            i=r.T+t
            u,rc=L.act(h,t,r.real[i],x['w'][i],u)
            if rc:break
            err.append(float(np.max(abs(u+r.home-x['u'][i]))))
        if rc:
            out['runs'][actor]=dict(refused_at=t);continue
        estimates={}
        for mask in ['actual','prev_gyro_y','prev_gyro','prev_gravity','prev_q','prev_velocity','all_prev']:
            obs=r.real[q].copy();speed=x['w'][q].copy()
            if mask in ('all_prev','prev_gyro'):obs[17:]=r.real[q-1,17:]
            if mask=='prev_gyro_y':obs[18]=r.real[q-1,18]
            if mask in ('all_prev','prev_gravity'):obs[14:17]=r.real[q-1,14:17]
            if mask in ('all_prev','prev_q'):obs[:14]=r.real[q-1,:14]
            if mask in ('all_prev','prev_velocity'):speed=x['w'][q-1].copy()
            w,rc=L.act(h.copy(),50,obs,speed,u.copy())
            assert rc==0
            if mask=='actual':
                ref=w.copy()
                if actor=='q12':assert max(err)==0 and abs(w+r.home-x['u'][q]).max()==0
            estimates[mask]=dict(jump_deg=round(float(np.degrees(abs(w-u)).max()),4),
                peak_axis=int(np.argmax(abs(w-u))),change_deg=round(float(np.degrees(abs(w-ref)).max()),4))
        out['runs'][actor]=estimates
    out['source']=resolve(DIR/'freeze')[0]['source']
    out.update(model=MODEL,filter=[.5,.7],hz=50,scale=1,driver=fingerprint(__file__))
    (d/'summary.json').write_text(json.dumps(out,indent=1))
    (d/'end.json').write_text(json.dumps(dict(sha=fingerprint(d/'summary.json'))))
    print(out['runs']['q12'])
if __name__=='__main__':diagnose()
