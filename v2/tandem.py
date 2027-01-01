"""T34. Require agreement between contact and inertial forecasts.

The fixed B45 motion corrections are allowed only if a separately fitted
5/9/15-call forecast also indicates a persistent backward excursion. The
second estimator uses current q09 targets and the *same* causal observations.
A failure to corroborate declines the intervention for that walking bout.
The analytical forecasts have separate state and are evaluated before any
extra control. Direct stopping is left to the independently audited supervisor.
"""
from . import trial as t,quick,coverage,legacy,assemble,pairing
from .b import b45
import sys,json

FUSION="""
static void read_signature(double*a,const double*o){}
/* a=3504..3799 (inertial), b=3800..4095 (support). */
static double prediction(double*a,const double*o,const double*u){
    double*b=a+296;
    double h=assess_b(o,b);
    pitch_f(a,o,u);
    int event=(h==-99.?0:fire_b(o,h,kb,b));
    if((event==2||event==-2)&&b[106]<.5)event=0;
    a[39]=event;
    a[61]=b[35];
    return h;
}

static int eligible_pair(double*a,const double*o,double risk){
    const double*k=tandem;
    double near=a[29],mid=a[30],far=a[31];
    double forecast=.75*mid+.25*far;
    double mag=o[0]*o[0]+o[1]*o[1]+.20*o[2]*o[2];
    /* Refuse a probable natural reversal, and avoid correcting while
       the joint motion is dominated by a large roll/yaw component. */
    return forecast>=k[0] && (mid-near)>k[1] && far-mid>k[3] &&
        mag<k[5]*k[5] && fabs(o[0])<k[9] && fabs(o[2])<k[10] && risk>=k[11];
}
static int update(double*a,const double*o,double risk){
    if(!a[61])a[38]=0.;
    int event=(int)a[39];
    if(event==0)return 0;
    if(a[38]==0. || (a[38]==-1. && (event==2||event==-2))){
        if(event==1 && !eligible_pair(a,o,risk))event=-1;
        a[38]=event;
    }
    return a[38]==(event<0?-event:event);
}
"""
def source():
    s=b45.source()
    kb=b45.variants()['B45']
    i=s.index('static double kb[12];',len(t.BASE))
    j=s.index('}',i)+1
    s=s[:i]+"static const double kb[12]={"+','.join(map(str,kb))+"};\n"+"""
static double tandem[12];
API void tune(const double*k){memcpy(tandem,k,sizeof(tandem));}
"""+s[j:]
    j=s.index('static int wake_b(')
    s=s[:j]+s[s.index('static void stance_b(',j):]
    path=t.ROOT/'v2'
    h=(path/'bridge.c').read_text('utf8')
    h=h[h.index('static double prediction('):h.index('static int eligible(')]
    h=h.replace('double prediction(','double pitch_f(')
    inject='\n'.join([(path/'forecast.c').read_text('utf8'),(path/'f1.h').read_text('utf8'),h,FUSION])
    i=s.index('API int adaptive(')
    s=s[:i]+inject+s[i:]
    old='    if(wake_b(o,a))a[22]=218.+fabs(k[7]);'
    assert s.count(old)==1
    s=s.replace(old,"""    double*inertial=s+3504;
    double risk=prediction(inertial,o,u);
    if(update(inertial,o,risk))a[22]=218.+fabs(k[7]);
    a[109]=inertial[38];""")
    return s

def grid():
    out={}
    for i,(pitch,growth,end,rate,roll,yaw,p) in enumerate([
            (.068,-.010,-.018,2.20,1.55,2.30,.32),(.073,0.,-.012,2.,1.55,2.3,.32),
            (.081,.002,-.009,2.1,1.55,2.2,.32),(.090,-.006,-.018,2.10,1.48,2.3,.32),
            (.085,-.003,-.02,1.92,1.4,2.14,.32),(.076,-.003,-.012,1.9,1.34,2.1,.32),
            (.089,-.006,-.018,1.85,1.36,2.12,.34),(.089,-.008,-.015,1.88,1.4,2.10,.37),
            (.093,-.012,-.023,2.35,1.48,2.2,.35),(.093,-.003,-.01,2.,1.36,2.12,.34),
            (.073,-.01,-.016,2.35,1.7,2.45,.40),(.083,-.008,-.016,2.25,1.68,2.3,.39),
            (.065,-.018,-.030,2.4,1.65,2.5,.32),(.05,-.02,-.03,2.5,1.70,2.6,.32),
            (.072,-.010,-.015,1.85,1.22,2.08,.38),(.086,-.012,-.02,1.78,1.22,2.,.35),
            (.08,-.012,-.020,1.83,1.28,2.07,.36),(.079,.004,-.010,1.85,1.5,2.,.38),
            (.08,-.012,-.02,1.7,1.25,2.1,.32),(.08,-.012,-.015,1.8,1.24,1.9,.34)]):
        out[f't{i:02d}']=[pitch,growth,0.,end,0.,rate,0.,0.,0.,roll,yaw,p]
    return out

def run(name,n):
    src=source()
    cfg=grid()
    for label,bank in [('motors',['bank_motor']),('loads',['bank_pressure','bank_endurance']),
                       ('wide',['bank_novel']),('initial',None)]:
        if not cfg:break
        tag=name+'_'+label
        if bank:quick.run(tag,src,cfg,bank,n)
        else:legacy.run(tag,src,cfg,n)
        cfg={k:cfg[k] for k in coverage.summary(tag)}
        print('remaining',label,list(cfg),flush=True)

def bundle(name,actor,stop=None):
    src=source()
    k=grid()[actor]
    meta=dict(family='tandem',parent=b45.C_SHA256,motion=actor,after=stop,base=t.sha(src.encode()))
    if stop:src=pairing.add_stop(src,stop)
    assemble.package(t.OUT/'proposals'/name,src,name,k,meta)
if __name__=='__main__':
    if sys.argv[1]=='package':bundle(*sys.argv[2:])
    else:run(sys.argv[1],int(sys.argv[2]))
