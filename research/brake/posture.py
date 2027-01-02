"""Ablation of pressure preparation, speed feedback and controlled blend."""
from .basic import *
def derive():
    src=(DIR/'reflex.c').read_text()
    pos=src.index('    double gate=')
    tail=src.index('    if(seat){',pos)
    src=src[:pos]+"""
    double phase=bound((t-k[0]+1.)/k[9],0.,1.);
    double gate=bound((b[0]-k[2])/k[3],0.,1.);
    if(!seat)phase*=bound((br[24]-t)/7.,0.,1.);
    b[1]+=k[11]*(gate-b[1]);
    double amp=b[1]*phase*bound((o[3]+.10)/.10,0.,1.);
    // Recenter under the head before a possible impulse. No force clock.
    double weight=phase*bound((o[3]+.07)/.06,0.,1.)*bound((.20-fabs(o[4]))/.14,0.,1.);
    weight*=bound((.38-(o[9]-o[18])*.5)/.18,0.,1.);
    double rate=clip1(o[1],2.);
    double risk=bound((o[3]+.07*rate-.03)/.095,0.,1.);
    if(amp<1.e-6 && weight<1.e-6)return 0;
    const double pose[14]={.064,-.265,.068,.033,.088,-.125,-.079,-.041,-.013,-.016,.141,.041,.153,-.027};
    for(int i=0;i<14;i++){
        int axis=i>=9?i-9:i;
        int sign=i>=9?-1:1;
        double mix=(axis<2?br[27]:axis<=4?br[26]:br[28]);
        if(!seat)mix*=br[35];
        // Fade neutral correction as the rescue action takes ownership.
        double w=weight*(1.-br[29]*risk);
        u[i]+=w*mix*(pose[i]-u[i]);
        if(axis>=2 && axis<=4){
            u[i]+=sign*(w*br[30+axis-2]+amp*k[4+axis-2]);
            u[i]+=sign*weight*clip1(br[36+axis-2]*rate,.17);
            u[i]+=amp*k[10]*clip1(u[i]-o[34+i],.24);
        }
        if(i==5)u[i]+=amp*k[7]+w*br[33];
        if(i==6)u[i]+=w*br[34];
    }
"""+src[tail:]
    return src
def build():
    path=DIR/'reflex2.c'
    src=derive()
    if path.exists():assert path.read_text()==src
    else:
        with path.open('x',newline='\n') as f:f.write(src)
def first():
    opts={}
    for i,(mh,ms,mn,r,h,k,a,neck,speed) in enumerate([
      (.35,.0,.0,1,0,0,0,0,0),(.15,.0,.0,1,0,0,0,0,0),
      (.4,.3,.3,1,0,0,0,0,0),(.6,.8,.65,.6,0,0,0,0,0),
      (0,.3,0,1,0,0,0,0,0),(0,0,.8,1,0,0,0,0,0),
      (0,0,0,1,-.045,0,0,0,0),(0,0,0,1,.04,0,0,0,0),
      (0,0,0,1,0,.045,0,0,0),(0,0,0,1,0,-.04,0,0,0),
      (0,0,0,1,0,0,.045,0,0),(0,0,0,1,0,0,-.045,0,0),
      (0,0,0,1,0,0,0,.15,0),(0,0,0,1,0,0,0,-.15,0),
      (0,0,0,1,0,0,0,0,.1),(0,0,0,1,0,0,0,0,-.1)]):
        opts['p'+str(i)]=[53,.075,.06,.10,0,0,0,0,.6,14,0,1]+[-1]+[0]*13+[mh,ms,mn,r,h,k,a,neck,0,0,0,0,speed]
    return opts
if __name__=='__main__':
    build()
    if len(sys.argv)>1:run(sys.argv[1],subset('bank01'),first(),int(sys.argv[2]),ref='bank01',module='reflex2.c')
