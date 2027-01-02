/* B02 independent start experiment. Append to unmodified q09.
   Require an observed quiet interval. Never alter positive commands or
   touch fall handling. Only raw target change is shaped, not sensing. */
API int entry(const double*p,double*s,const double*o,double*u){
    int rc=control(p,s,o,u);
    if(rc || s[0]!=NORMAL)return rc;
    double *z=s+3900;
    double speed=-o[48];
    if(fabs(o[48])<=.02 && fabs(o[49])<=.02 && fabs(o[50])<=.06){
        z[0]+=1.;z[1]=0.;
        return rc;
    }
    int light=speed>.02 && speed<.06 && fabs(o[49])<=.02 && fabs(o[50])<=.06;
    if(light && z[0]>=20.)z[1]=5.;
    z[0]=0.;
    if(!light)z[1]=0.;
    if(z[1]>0.){
        double phase=(5.-z[1])*.25;
        double gain=bound((.06-speed)/.02,0.,1.);
        for(int i=0;i<14;i++){
            double du=u[i]-o[34+i];
            double shaped;
            if(ENTRY_MODE==1){
                double cap=.08+.31*phase;
                shaped=clip1(du,cap);
            }else{
                shaped=du*(.2+.8*phase);
            }
            u[i]+=gain*(shaped-du);
        }
        z[1]-=1.;
        inside(s,u,1.);
    }
    return rc;
}
