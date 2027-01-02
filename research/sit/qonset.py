"""Find first divergence under measured prefix, then simulate from that point."""
from .qcase import *
lock=json.loads((HERE/'qlock.json').read_bytes())
lib=controller(lock['source'])
k=lock['params']
gains=np.array(k,dtype='d')
lib.configure(gains.ctypes.data)
lib.enable_at(0)
h,u,commands=r.prime(91)
i=int(np.flatnonzero(np.any(commands!=r.x['u'][r.T-166:r.T+91],axis=1))[0])-166
print('first divergence',i,'trigger',h[985]-1)
assert i==int(h[985])-1
# Rebuild the candidate's own state, including the dwell counter and previous
# outputs. The queue is identical until this first divergence.
for program in ([0]*6,k):
    gains=np.array(program,dtype='d')
    lib.configure(gains.ctypes.data)
    h,u,commands=r.prime(i)
    assert np.array_equal(commands[-8:],r.b.cmd[r.T+i-8:r.T+i])
    for name in ('stock','new'):
        for mode in ('diff','zero','native'):
            y,u,rc=r.replay_case(r.pars[name],i,True,stop=200,mode=mode)
            m=r.metrics(y,i)
            print(bool(program[5]),name,mode,m['first45'],rc,round(float(np.degrees(np.arccos((-y[-25:,16]).clip(-1,1))).max()),2))
