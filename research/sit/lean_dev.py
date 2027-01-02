from .qcase import *
lib=controller('lean.c')
cases=[(.1,-.06,-.04,.09),(.2,-.1,-.08,.12),(.29,-.25,-.22,.28),(.26,-.16,-.14,.22),(.18,-.15,-.12,.18),(.34,-.27,-.28,.32)]
for i,(a,b,c,d) in enumerate(cases):
    for w in (9,16,23):
        k=[a,b,c,.029,d,w]
        z=[run(lib,k,-166,dict(r.pars['new'],lag=l,res=1.2),imu=1,fr=f) for l,f in [(3,.5),(2,.7)]]
        z+=[run(lib,k,t,r.pars['new']) for t in (55,60)]
        print(i,w,[(a,b,rc) if a or rc else tilt for a,b,rc,tilt in z])
