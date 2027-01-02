"""Timing alignment is relative to rise 0 and handoff 200. Observer-only."""
from pathlib import Path
import numpy as np,json,gzip,hashlib,sys
ROOT=Path(__file__).resolve().parents[1]
def describe(d):
    end=json.loads((d/'end.json').read_bytes())
    a=np.load(d/'traces.npy',mmap_mode='r')
    rows=list(map(json.loads,gzip.open(d/'stats.gz')))
    assert len(a)==len(rows)==198
    names=list(rows[0][1]);assert names[-2:]==['teacher_joint','student']
    out={}
    for start,group in [(0,'contrast'),(1,'both_success')]:
        keys=[k for k,g in rows[start::2]]
        ticks=np.array([g['student']['tick'] or 300 for k,g in rows[start::2]])
        out[group]=dict(n=len(keys),fall_phase=np.histogram(ticks,bins=[0,150,180,200,210,225,250,300])[0].tolist())
        for n in range(5):
            y=np.array(a[start::2,n],float)
            q=y[:,:,3:7].transpose(2,0,1)
            pitch=np.degrees(np.arctan2(2*(q[0]*q[2]-q[1]*q[3]),1-2*(q[1]**2+q[2]**2)))
            tilt=np.degrees(np.arccos(np.clip(1-2*(q[1]**2+q[2]**2),-1,1)))
            dp=np.diff(pitch,axis=1,prepend=pitch[:,:1])*50.
            dx=np.diff(y[:,:,0],axis=1,prepend=y[:,:1,0])*1000*50
            knee=np.degrees(.5*(y[:,:,25]-y[:,:,34]))
            ankle=np.degrees(.5*(y[:,:,26]-y[:,:,35]))
            hip=np.degrees(.5*(y[:,:,24]-y[:,:,33]))
            bearing=(y[:,:,7]>.2)&(y[:,:,8]>.2)
            jump=np.max(abs(np.diff(y[:,:,64:78],axis=1,prepend=y[:,:1,64:78])),axis=2)
            def row(i,mask):
                z=np.column_stack([u[mask,i] for u in [pitch,tilt,dp,dx,knee,hip,ankle,bearing,jump]])
                return [len(z),*np.round(np.median(z,axis=0),4).tolist(),round(float(z[:,7].mean()),4)]
            values={}
            for t in [140,170,185,194,199,200,205,210,220,230,250,270]:
                values[str(t)]=row(t,ticks>t)
            if not start:
                for off in [0,4,9,14,20,30,40]:
                    idx=np.arange(len(y))
                    v=np.array([k[7]for k in keys])+off
                    m=ticks>v
                    values['push+'+str(off)]=row(v[m],m)
            out[group][names[n]]=values
    return out
if __name__=='__main__':
    dest=ROOT/'local/brake'/sys.argv[1]
    data=describe(dest)
    with (dest/'summary.json').open('x') as f:json.dump(data,f,allow_nan=False)
    for label,x in data.items():
        print(label,x['fall_phase'])
        for t in ['199','200','210','230','push+14']:
            if t in x['student']:
                print(t,*[x[n][t] for n in ['teacher_joint','student']])
