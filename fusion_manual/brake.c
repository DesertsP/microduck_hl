/* Project sagittal gravity 95 ms ahead. Only change the delivered action
   during a rise, keeping the frozen policy history and its joint margins. */
static int damped_rise(const double*p,double*s,double*o,double*u,int flags,int go){
    int rc=rise_flow(p,s,o,u,flags,go);
    if(rc || o[5]>-.78)return rc;
    double h=bound((-o[3]-.095*o[1]-.10)/.22,0.,1.)*bound((-o[5]-.78)/.15,0.,1.);
    if(h>0.){
        u[2]-=.14*h;
        u[11]+=.14*h;
        u[5]+=.35*h;
        inside(s,u,1.);
    }
    return rc;
}
