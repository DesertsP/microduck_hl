"""Compose the movement eligibility filter with a separate near-stationary
pitch-rate rescue. No new intervention in an ongoing corrective transfer."""
from .policy import HERE
def combine(src,tag):
    p=HERE/'versions'
    text=(p/src).read_text(encoding='utf8')
    text=text[:text.index('    if(a[106]<.5)return 0;')]+r"""
    if(o[3]<=.038 || risk<=.44)return 0;
    if(a[106]>.5)return 2;
    if(a[105]<.71 || a[105]>1.15)return -2;
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double reach=.036*(l.reach+r.reach-12.);
    return (fabs(o[1])<k[0] && fabs(o[4])<.084 && fabs(reach)<1.18)?2:-2;
}
static int wake_b(const double*o,double*a){
    double risk=assess_b(o,a);
    if(!a[35])a[109]=0.;
    if(risk==-99.)return 0;
    int event=fire_b(o,risk,kb,a);
    if(event==0)return 0;
    if(a[109]==0. || (a[109]==-1. && abs(event)==2))a[109]=event;
    return a[109]==abs(event);
}
API void grid_b(const double*o,int len,const double*k,int n,int*when){
    double a[296]={0.};
    for(int j=0;j<n;j++)when[j]=-1;
    for(int t=0;t<len;t++){
        double risk=assess_b(o+51*t,a);
        if(!a[35])for(int j=0;j<n;j++)if(when[j]<0)when[j]=-1;
        if(risk==-99.)continue;
        for(int j=0;j<n;j++)if(when[j]<0){
            int event=fire_b(o+51*t,risk,k+12*j,a);
            if(event==0)continue;
            if(when[j]==-1 || (when[j]==-2 && abs(event)==2))
               when[j]=(event>0)?t:event-1;
        }
    }
    for(int j=0;j<n;j++)if(when[j]<0)when[j]=-1;
}
"""
    text=text.replace('abs(event)','(event<0?-event:event)')
    control=(p/'b35.c').read_text(encoding='utf8')
    control=control.replace('a[106]>.5?0.:','a[109]==2.?0.:')
    for name,val in [(tag+'.h',text),(tag+'.c',control)]:
        with (p/name).open('x',encoding='utf8',newline='\n') as f:f.write(val)

if __name__=='__main__':
    import sys
    combine(*sys.argv[1:])
