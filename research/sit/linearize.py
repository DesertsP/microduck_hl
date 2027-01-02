"""Nominal kinematic linearization for the transfer phase, not runtime truth."""
from .bench import *
import mujoco as mj
s=lab.Lab().sim
s.reset()
m,d=s.m,s.d
d.qpos[7::2]=s.w.home
d.qpos[3:7]=[1,0,0,0]
mj.mj_forward(m,d)
J=np.zeros((3,m.nv))
F=np.zeros_like(J)
mj.mj_jacSubtreeCom(m,d,J,1)
for id in s.w.feet:
    mj.mj_jacGeom(m,d,F,None,id)
    J-=.5*F
print('offset',1000*(d.subtree_com[1]-d.geom_xpos[list(s.w.feet)].mean(0))[0])
print('pitch and joint gains',1000*J[0,4],1000*J[0,6::2])
x=np.load(ROOT/'runs/seat_teacher/guard.npz')['x']
for name,z in zip(('v2','teacher takeover'),x.transpose(1,0,2,3)):
    est=132.06*z[:,:,3]+z[:,:,6:20]@(J[0,6::2]*1000)-6.41
    for label,sel in [('back',z[:,85,3]<-.4),('forward',z[:,80,3]>.35),('center',abs(z[:,90,3])<.06)]:
        print(name,label,int(sel.sum()),np.median(est[sel][:,[18,22,26,30,35,40]],axis=0).round(1))
