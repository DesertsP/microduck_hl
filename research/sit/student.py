from .qpanel import *
def render():
    w=json.loads((HERE/'linear.json').read_bytes())['coef']
    coeff=json.dumps(w).replace('[','{').replace(']','}')
    return (HERE/'dual.c').read_text().replace('static int assist(', 'static int prior_assist(').replace('pitch < -gains[3]', 'pitch < -.029')+"""
static int assist(const double*p,double*s,int t,const double*o,double*u){
    int rc=prior_assist(p,s,t,o,u),j=t-100;
    if(rc || gains[3]<1. || j<14 || j>64)return rc;
    static const double w[3][3][4]=COEFF;
    int phase=j<25?0:j<40?1:2;
    double pitch=atan2(o[3],-o[5]),rate=clip1(o[1],1.5);
    double gate=bound((-.015-pitch-.06*rate)/.045,0.,1.);
    if(j>=55)gate=0.;
    for(int i=0;i<4;i++){
        double y=w[phase][0][i]+pitch*w[phase][1][i]+rate*w[phase][2][i];
        double *v=s+970+i;
        *v+=clip1(gate*clip1(y*(gains[3]-1.),.085)-*v,.015);
        if(i==3)u[5]+=*v;
        else {u[2+i]+=*v;u[11+i]-=*v;}
    }
    if(gate>0)s[984]+=1.;
    if(!s[984])return APPLIED;
    const double*q=p+(int)p[(int)p[5]];
    if(bounded_motion(q,o,u))return lockout(s,18);
    inside(s,u,q[5]);
    return APPLIED;
}
""".replace('COEFF',coeff)
def cfg(values):
    d={'stock':[0]*6,'medium':[.2,-.1,-.08,.029,.12,16]}
    for value in values:
        d['student'+str(value)]=[.2,-.1,-.08,1+value,.12,16]
    return d
if __name__=='__main__':
    from .teacher import launch_nn
    keys=list(panel(9950000,16))
    from .compare import nn
    assert nn('nndev')[0]['keys']==[list(k) for k in keys]
    launch('student2',keys,cfg([.4,1,1.6]),render(),10,'unified')
