"""Private offline dev cases. Run with -B. Print aggregates only."""
from .bench import *
import ctypes as ct
sys.dont_write_bytecode=True
local=native.HERE
sys.path.insert(0,str(ROOT.parent/'microduck_deploy/sysid'))
import q12_rise as r
native.HERE=local
r.prepare()
assert np.array_equal(r.prime(91)[2],r.x['u'][r.T-166:r.T+91])
print('fit',r.pars['new'])
def controller(filename):
    src=bridge((HERE/filename).read_text())+"""
static int first;
API void enable_at(int t){first=t;}
API int seated(const double*p,double*s,const double*o,double*u,int flags,int action){
    int t=(int)s[901],rc=duck_action(p,s,o,u,flags,action);
    if(!rc && t>=100+first)rc=assist(p,s,t,o,u);
    return rc;
}"""
    lib=ct.CDLL(str(native.compile_text('case',src,False)))
    lib.seated.argtypes=r.ctrl.argtypes
    lib.configure.argtypes=[ct.c_void_p]
    r.ctrl=lib.seated
    return lib
def run(lib,k,start,par,mode='diff',imu=0,fr=.8,ref=None):
    gains=np.array(k,dtype='d')
    lib.configure(gains.ctypes.data)
    # For delayed deployment the candidate itself is inactive until this frame.
    # Its prefix outputs and queue must match the measured unassisted commands.
    lib.enable_at(max(start,0))
    if start>0:
        _,_,cmd=r.prime(start)
        assert np.array_equal(cmd[-8:],r.b.cmd[r.T+start-8:r.T+start])
    y,u,f=r.replay_case(par,start,True,stop=200,fr=fr,imu=imu,mode=mode)
    if ref is not None:assert np.array_equal(y[:len(ref)],ref)
    d=r.metrics(y,start)
    return d['first45'],d['back45'],f,round(float(np.degrees(np.arccos((-y[-25:,16]).clip(-1,1))).max()),2)
def suite(lib,k,verify=False):
    a=np.load(r.DIR/'rise.npz') if verify else None
    for name in ('stock','new'):
        for start in (-166,0,60):
            yield name+str(start),run(lib,k,start,r.pars[name],ref=a[f'{name}_1_{start}'] if verify else None)
    for label,i,lag,fr in [('grid',110,3,.5),('near',17,2,.7)]:
        yield label,run(lib,k,-166,dict(r.pars['new'],lag=lag,res=1.2),imu=1,fr=fr,
            ref=np.load(r.DIR/(label+'.npz'))[str(i)] if verify else None)
    for mode in ('diff','native','zero'):
        for start in (55,60,65,70):
            yield mode+str(start),run(lib,k,start,r.pars['new'],mode)
if __name__=='__main__':
    lib=controller('window.c')
    for k in ([0]*6,json.loads((HERE/'freeze.json').read_bytes())['params']):
        print(dict(suite(lib,k,not k[5])))
