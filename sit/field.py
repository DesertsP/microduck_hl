"""Read local telemetry only. Produce aggregates, no sample or per-axis trace export."""
from .bench import *
import mujoco as mj,ctypes as ct
from sim.frozen_env import Sim
NAMES="left_hip_yaw left_hip_roll left_hip_pitch left_knee left_ankle neck_pitch head_pitch head_yaw head_roll mouth right_hip_yaw right_hip_roll right_hip_pitch right_knee right_ankle".split()
def read(paths):
    frames={}
    volts={}
    n=0
    for path in paths:
        p=Path(path)
        file=p/"samples.jsonl.gz"
        assert hashlib.sha256(file.read_bytes()).hexdigest()==(p/"SHA256SUMS").read_text().split()[0]
        with gzip.open(file) as f:
            for line in f:
                z=json.loads(line)
                if z["kind"]=="frame":
                    d=z["data"]
                    n+=1
                    frames[d["t_ns"]]=d
                elif z.get("method")=="robot.health":volts[z["end_ns"]]=z["data"]["battery"]["volts"]
                elif z.get("method")=="robot.busStatus":
                    assert [a["name"] for a in z["data"]["feedback"]]==NAMES
    rows=[frames[i] for i in sorted(frames)]
    j,=[i for i,r in enumerate(rows) if r["policy"]=="rise" and rows[i-1]["policy"]=="sit" and
        any(a["safety"]["fallen"] for a in rows[i:i+115])]
    assert all(r["policy"]=="sit" for r in rows[j-166:j])
    t=np.array(sorted(frames))
    order=[NAMES.index(s) for s in native.verify()[0]["runtime_joint_order"]]
    assert sorted(order)==[i for i in range(15) if i!=9]
    def axes(name):return np.array([r[name] for r in rows])[:,order]
    g=np.array([r["safety"]["gravity"] for r in rows])
    gyro=np.array([r["imu"]["gyro"] for r in rows])
    u=axes("targets");q=axes("joints")
    tilt=np.degrees(np.arctan2(np.linalg.norm(g[:,:2],axis=1),-g[:,2]))
    end=next(i for i in range(j,len(rows)) if rows[i]["policy"]=="held")
    dt=np.diff(t[j:end+1])/1e6
    assert not np.any([r["move"]["requested"] for r in rows[j:end]])
    print("frames / distinct / rise to held / dt",n,len(rows),end-j,dt.min(),dt.max())
    for a,b in [(40,60),(60,70),(70,80),(80,90)]:
        y=slice(j+a,j+b)
        err=np.degrees(u[y]-q[y])
        print("phase",a,b,"tilt, gyro_y",round(tilt[y].mean(),2),round(gyro[y,1].mean(),2),
            "hip knee ankle neck head error RMS",np.sqrt(np.mean(err[:,[2,3,4,5,6]]**2,axis=0)).round(2),
            "neck head rms rate",np.sqrt(np.mean(axes("velocities")[y,5:7]**2,axis=0)).round(2))
    return j,dict(q=q,g=g,u=u,gyro=gyro,w=axes("velocities"),tilt=tilt,V=np.interp(t,sorted(volts),[volts[v] for v in sorted(volts)]))

C="""
API void measured(mjModel*m,mjData*d,Stepper step,Config*c,const double*u,
                  int length,int lag,const double*volts,double*out){
    double goal[14];
    memcpy(goal,u+14*((31-lag)/4),sizeof(goal));
    for(int i=0;i<length;i++){
        double *r=out+15*i;
        for(int j=0;j<14;j++)r[j]=d->qpos[7+2*j]+d->qpos[8+2*j];
        r[14]=1.-2.*(d->qpos[4]*d->qpos[4]+d->qpos[5]*d->qpos[5]);
        if(volts){c->voltage=volts[i];c->drop=0;}
        for(int k=0;k<4;k++){
            int idx=(4*i+k-lag+32)/4;
            for(int j=0;j<14;j++)goal[j]+=clamp(u[idx*14+j]-goal[j],-.5,.5);
            dynamics(m,d,c,goal);
            step(m,d);
        }
    }
}
"""
def open_loop(j,x,feedback=None):
    lib=native.compile_text("measured",native.ENGINE.read_text()+C,True)
    s=Sim(native.verify()[0],lib,native.shared_library())
    lab.chair(s)
    f=s.lib.measured;ptr=ct.c_void_p
    f.argtypes=[ptr]*5+[ct.c_int,ct.c_int,ptr,ptr];f.restype=None
    for a in (0,1):
        for start in (0,45,55,60,65,70):
            t=j+start
            c=s.reset()
            apply(s,c,a)
            m,d=s.m,s.d
            g=x["g"][t];g=g/np.linalg.norm(g)
            ori=np.empty(4)
            mj.mju_quatZ2Vec(ori,-g)
            ori[1:]*=-1
            d.qpos[3:7]=ori
            d.qpos[7::2]=x["q"][t];d.qpos[8::2]=0
            d.qvel[3:6]=x["gyro"][t]
            d.qvel[6::2]=(x["q"][t]-x["q"][t-1])*50
            mj.mj_forward(m,d)
            feet=[]
            for gid in s.w.feet:
                mid=m.geom_dataid[gid]
                v=m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid]+m.mesh_vertnum[mid]]
                pts=v@d.geom_xmat[gid].reshape(3,3).T+d.geom_xpos[gid]
                feet.append((pts[pts[:,2].argmin()],gid))
            point,gid=min(feet,key=lambda v:v[0][2])
            d.qpos[2]-=point[2]+.0002
            mj.mj_forward(m,d)
            point[2]=-.0002
            jac=np.empty((3,m.nv))
            mj.mj_jac(m,d,jac,None,point,m.geom_bodyid[gid])
            d.qvel[:3]=np.clip(-(jac[:,3:]@d.qvel[3:]),-.6,.6)
            assert np.allclose(-d.xmat[1,6:9],g)
            if feedback:
                feedback(s,c,j,x,start,a)
                continue
            n=91-start
            cmd=np.ascontiguousarray(np.clip(x["u"][t-8:t+n],c.low[:],c.high[:]))
            out=np.empty((n,15))
            f(m._address,d._address,s.v.mj_step,ct.byref(c),cmd.ctypes.data,n,4-a,
              x["V"][t:].ctypes.data if a else None,out.ctypes.data)
            assert np.isfinite(out).all()
            tilt=np.degrees(np.arccos(out[:,14].clip(-1.,1.)))
            err=np.degrees(out[:,:14]-x["q"][t:t+n])
            print("fit",a,"start",start,"RMS° first 400ms",round(np.sqrt(np.mean(err[1:21]**2)),2),
                "tilt at 1.8s",round(tilt[-1],2),"peak",round(tilt.max(),2))
if __name__=="__main__":open_loop(*read(sys.argv[1:]))
