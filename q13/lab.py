"""Private read-only telemetry input. Controller history is recomputed per arm."""
from .candidate import *
import sys, ctypes as ct
from sim import native
from rise.lab import chair
from experiment01 import skill_models as sm
import numpy as np
SYS=ROOT.parent/'microduck_deploy/sysid'
sys.path.insert(0,str(SYS))
import q12_rise as r
native.HERE=ROOT/'sim'
P=ct.c_void_p
def load():
    global models,net
    r.prepare()
    assert r.x['t'][r.T]==3798810712648
    assert sm.audit('sitstand')['sha256']=='1c94934c6421ec72ed48079cea74966868a7a59f7d732e0207d0f7bdaeed3c50'
    net=sm.model('sitstand')
    models={}
    for name,code in [('q12',field()),('v5',build(5)),('q13',build())]:
        lib=ct.CDLL(str(native.compile_text(name,code)))
        lib.duck_action.argtypes=[P,P,P,P,ct.c_int,ct.c_int]
        lib.duck_step.argtypes=[P,P,P,P,ct.c_int]
        models[name]=lib
def select(name):
    r.ctrl=models.get(name,models['q12']).duck_action
    r.act=act
    global actor
    actor=name
original=r.act
teacher_start=-116
def act(h,t,y,speed,u):
    if h[3999]:return u.copy(),1
    if actor!='onnx' or t<teacher_start:
        a,rc=original(h,t,y,speed,u)
        if rc:h[3999]=1
        return a,rc
    # Common first 50 frames. Then independent teacher raw history, no code assist.
    last=h[3900:3914] if t>teacher_start else u
    o=np.r_[y[17:],y[14:17],y[:14]-r.home,speed,last,np.zeros(13)].astype('f')
    o[48]=float(t<0)
    raw=net(o)
    h[3900:3914]=raw
    alpha=np.full(14,.7);alpha[5:9]=.5
    return (u+alpha*(raw-u)).astype('f').astype('d'),0
if __name__=='__main__':
    load()
    for n in ('q12','v5','q13','onnx'):
        select(n)
        h,u,a=r.prime(91)
        print(n,abs(a-r.x['u'][r.T-166:r.T+91]).max(),h[926])
        for start in [-166,0,60]:
            y,u,rc=r.replay_case(r.pars['new'],start,True,stop=200)
            print(start,r.metrics(y,start),rc)
