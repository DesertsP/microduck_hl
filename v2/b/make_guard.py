"""B39+. Prevent hunting after an ambiguous first transfer. Re-arm only
once movement has finished or direction changes. The same rule is executed
during the causal pre-screen and the rollout."""
from .policy import HERE
def write(name,body):
    h=(HERE/'versions/b35.h').read_text(encoding='utf8')
    h=h[:h.index('static int fire_b(')]+r"""
static int acceptable_b(const double*o,double risk,const double*k,const double*a){
"""+body+r"""
}
static int fire_b(const double*o,double risk,const double*k,const double*a){
    if(a[105]<(a[106]>.5?.69:.71))return 0;
    if(o[3]*o[3]+o[4]*o[4]>.124*.124)return 0;
    if(o[48]>.05){
        if(a[80]>-.12 || o[3]>-.032 || fabs(o[4])>.107 || risk<=.32)return 0;
        return acceptable_b(o,risk,k,a)?1:-1;
    }
    if(a[106]<.5)return 0;
    return o[3]>.038 && risk>.44;
}
static int wake_b(const double *o,double *a){
    double risk=assess_b(o,a);
    if(!a[35])a[109]=0.;
    if(a[109]<0. || risk==-99.)return 0;
    int event=fire_b(o,risk,kb,a);
    if(event==0)return 0;
    if(a[109]==0.)a[109]=event;
    return a[109]>0.;
}
API void grid_b(const double*o,int len,const double*k,int n,int*when){
    double a[296]={0.};
    for(int j=0;j<n;j++)when[j]=-1;
    for(int t=0;t<len;t++){
        double risk=assess_b(o+51*t,a);
        if(!a[35])for(int j=0;j<n;j++)if(when[j]==-2)when[j]=-1;
        if(risk==-99.)continue;
        for(int j=0;j<n;j++)if(when[j]==-1){
            int event=fire_b(o+51*t,risk,k+12*j,a);
            if(event!=0)when[j]=(event>0)?t:-2;
        }
    }
    for(int j=0;j<n;j++)if(when[j]==-2)when[j]=-1;
}
"""
    dest=HERE/'versions'/name
    with dest.open('x',encoding='utf8',newline='\n') as f:f.write(h)
