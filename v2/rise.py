"""Early recovery from a turn, suppressed during stance or unrelated commands.
The first rollouts compare a small change to yaw demand with the same policy
without yaw adaptation. The evaluator keeps the original requested command.
"""
import sys
from . import elastic,bridge,quick
from .trial import ROOT
def source():
    src=elastic.source()
    src=src.replace(bridge.old("gain.h"),bridge.old("gain.h"))
    i=src.index("static const double forward_pitch")
    j=src.index("static double g_bridge",i)
    k=src.index("static double prediction",j)
    m=src.index("/* Current and recent changes",k)
    src=src[:i]+(ROOT/'v2/rise16/advance.h').read_text('utf8')+src[j:k]+"""
static double prediction(double*a,const double*o,const double*u){
    double x[66],f[392],y[4]={0};
    for(int i=0;i<51;i++)x[i]=o[i];
    for(int i=0;i<14;i++)x[51+i]=(double)(float)u[i];
    x[65]=1.;
    look_features(a+64,x,f);
    int regime=o[48]<.03?2:(fabs(o[50])>.6);
    for(int i=0;i<392;i++)
        for(int j=0;j<4;j++)y[j]+=excursion[regime][i][j]*f[i];
    a[29]=y[0];a[30]=y[1];a[31]=y[3];
    return y[2];
}

"""+src[m:]
    i=src.index("static int update")
    j=src.index("API int adaptive",i)
    z=src.index("    double speed=",j)
    e=src.index("    stance_b",z)
    return src[:i]+"""
static int update(double*a,const double*o,double pred){
    const double*k=g_bridge;
    int mode=(int)k[11];
    int moving=o[48]>.055;
    int idle=fabs(o[48])<.02&&fabs(o[49])<.02&&fabs(o[50])<.06;
    int turning=fabs(o[50])>.65;
    if(moving){
        a[32]=bound(a[32]+1.,0.,75.);
        a[33]=0.;
    }else if(idle)a[33]+=1.;
    if((!moving&&!idle)||a[33]>83.)a[32]=0.;
    int window=a[32]>10. &&
        ((mode==0 && moving && !turning) ||
         (mode==1 && moving && turning) ||
         (mode==2 && idle && a[33]>1. && a[33]<63.));
    double radius=o[3]*o[3]+o[4]*o[4];
    a[25]+=.5*(pred-a[25]);
    a[26]+=.5*(a[29]-a[26]);
    a[27]+=.5*(a[30]-a[27]);
    a[28]+=.5*(a[31]-a[28]);
    if(radius>.022)a[35]=18.;
    else if(a[35]>0.)a[35]-=1.;
    int sign=mode==1?1:-1;
    double score=mode==1?a[26]:a[27];
    double evidence=.67*a[39]+.33*a[61];
    if(window && a[35]<=0. && a[25]>=k[0] && score>=k[10]
            && sign*o[3]>k[3] && sign*a[28]>.12
            && evidence>=k[1] && radius<k[5]*k[5] && fabs(o[1])<=k[9]){
        a[22]=k[6]+k[7];
    }
    if((!moving&&!idle) && a[22]>k[7])a[22]=k[7];
    a[0]=bound(a[22]/k[7],0.,1.);
    if(a[22]>0.)a[22]-=1.;
    return a[0]>0.;
}
"""+src[j:z]+"""
    if(o[48]>.055 && fabs(o[50])>.65 && k[11]==1.){
        double amount=bound(a[20]*.15,0.,1.)*bound((38.-a[20])*.07,0.,1.);
        v[50]=o[50]*(1.-k[2]*amount);
        v[49]=o[49]*(1.-k[2]*amount);
    }
    if(o[48]>.055 && k[11]==0.){
        double amount=bound(a[20]*.2,0.,1.)*bound((70.-a[20])*.04,0.,1.);
        v[48]=bound(o[48]*(1.-k[2]*amount),.055,o[48]);
        if(!s[590]&&fabs(o[50])<.06){
            v[50]=bound(.15-3.6*s[160]-.18*s[161]-3.2*s[168]-4.8*s[167],-.65,.65);
            v[49]=bound(.009-1.5*s[167]-.2*s[168],-.032,.032);
        }
    }
    if(!o[48] && k[11]==2. && k[2]!=0.){
        double weight=bound((12.-a[20])*.25,0.,1.);
        v[48]=k[2]*weight;
    }
"""+src[e:]

def grid(mode):
    out={}
    for i,(risk,sign,cushion,direction,angle,rate) in enumerate([
        (.50,.30,.62,.04,.112,1.2),(.56,.31,.73,.035,.106,1.0),
        (.38,.23,.67,.03,.105,.96),(.36,.17,.62,.027,.089,.92),
        (.47,.27,.55,.045,.115,1.10),(.31,.23,.72,.031,.097,.91),
        (.42,.30,.77,.047,.106,.87),(.33,.15,.78,.041,.115,1.05),
        (.27,.12,.83,.036,.094,.96),(.25,.14,.6,.033,.096,.86)
    ]):
        for j,(amp,limit,scale,span) in enumerate((
          (.84,.28,0.,120),(.74,.25,.35,116),(.87,.34,.53,148)
        )):
            if mode==2:scale*=.23
            out[f'x{mode}{i}{j}']=[risk,cushion,scale,direction,amp,angle,span,17,limit,rate,sign,mode]
    return out
if __name__=='__main__':
    name,mode,workers=sys.argv[1:4]
    quick.run(name,source(),grid(int(mode)),sys.argv[4:],int(workers))
