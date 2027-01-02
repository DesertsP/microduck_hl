"""Diagnostic closed loop from estimated field states, not independent scoring."""
from .field import *
from .bench import setup,bridge
def test(j,x,grid=None):
    code=(HERE/"pulse.c").read_text()
    cases=json.loads((HERE/"cross/plan.json").read_bytes())["params"]
    if grid:cases=grid
    elif (HERE/"freeze.json").exists():
        code=(HERE/"window.c").read_text()
        cases={"stock":[0]*6,"tight":json.loads((HERE/"freeze.json").read_bytes())["params"]}
    host=setup(code)
    params=host.seat.rt.params
    cb=host.bridge.replay
    P=ct.c_void_p
    cb.argtypes=[P]*4;cb.restype=ct.c_int
    def at(s,c,j,x,start,a):
        obs=np.zeros(61)
        state=np.zeros(4096)
        u=np.zeros(14)
        off=np.zeros(6);host.bridge.configure(off.ctypes.data)
        home=np.array(c.home)
        # Reconstruct the unmodified skill's state through the last measured update.
        for i in range(j-166,j+start):
            obs[:3]=x['gyro'][i];obs[3:6]=x['g'][i]
            obs[6:20]=x['q'][i]-home;obs[20:34]=x['w'][i]
            obs[34:48]=x['u'][i-1]-home
            obs[48]=float(i<j);obs[51]=1.
            cb(params.ctypes.data,state.ctypes.data,obs.ctypes.data,u.ctypes.data)
        assert state[901]==100+start and not state[990]
        if start==0 or (grid and start not in (55,60)):return
        assert c.scale==1 and c.legs==1 and c.head==1
        n=100-start
        initial=x['u'][j+start-1]
        # Every variant starts with identical history. Feedback begins only at the anchor.
        cmd=np.ascontiguousarray(np.clip(x["u"][j+start-8:j+start+n],c.low[:],c.high[:]))
        out=np.empty((n,15))
        raw=C.replace("double*out){","double*out,Controller act,const double*params,double*st){").replace(
            "double goal[14];","double goal[14],obs[61]={0},noise[34]={0},delta[14]; obs[51]=1.; for(int z=0;z<14;z++)obs[34+z]=u[98+z]-c->home[z];").replace(
            "for(int k=0;k<4;k++){","""
        measure(d,c,obs,noise);
        act(params,st,obs,delta);
        for(int z=0;z<14;z++){
            obs[34+z]=delta[z];
            ((double*)u)[14*(8+i)+z]=clamp(c->home[z]+delta[z],c->low[z],c->high[z]);
        }
        for(int k=0;k<4;k++){""")
        lib=ct.CDLL(str(native.compile_text("local_anchor",native.ENGINE.read_text()+raw,True)))
        f=lib.measured;f.argtypes=[P]*5+[ct.c_int,ct.c_int]+[P]*5;f.restype=None
        results={}
        for name,k in cases.items():
            d=mj.MjData(s.m)
            d.qpos[:]=s.d.qpos;d.qvel[:]=s.d.qvel
            mj.mj_forward(s.m,d)
            history=state.copy()
            gains=np.asarray(k,float)
            host.bridge.configure(gains.ctypes.data)
            f(s.m._address,d._address,s.v.mj_step,ct.byref(c),cmd.ctypes.data,n,4-a,
                x["V"][j+start:].ctypes.data if a else None,out.ctypes.data,cb,params.ctypes.data,history.ctypes.data)
            assert np.isfinite(out).all()
            tilt=np.degrees(np.arccos(out[:,14].clip(-1.,1.)))
            results[name]=(round(float(tilt[90-start]),1),round(float(tilt[-1]),1),int(history[985])-1,int(history[990]>0))
        if grid:print(a,start,sorted((float(v[1]),key) for key,v in results.items() if not v[-1])[:12])
        else:print(a,start,results)
    open_loop(j,x,at)
if __name__=="__main__":test(*read(sys.argv[1:]))
