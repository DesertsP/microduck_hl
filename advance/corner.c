/* Steer a curved step without losing lateral progress. Balance takes
   precedence as the projected tilt grows. Integrator uses body rate
   only, drains between turns and on a reversal of requested direction. */
static void corner_d(const double*o,double*s,double*x,const double*kn){
    double *mem=s+3120;
    double w=o[50];
    if(fabs(w)<.1){
        mem[0]=mem[1]=mem[2]=0.;
        return;
    }
    double dir=w>0.?1.:-1.;
    if(dir!=mem[2]){mem[0]=mem[1]=0.;mem[2]=dir;}
    const double*g=kn+(dir>0.?28:39);
    double danger=hypot(o[3]+.055*o[1],o[4]-.055*o[0]);
    double allow=bound((g[7]-danger)/.09,0.,1.);
    double err=clip1(g[3]*w-o[2],2.);
    mem[0]=clip1(.986*mem[0]+.02*allow*err,.48);
    mem[1]+=.15*(err-mem[1]);
    double effort=allow*bound(fabs(w)/1.0,0.,1.);
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double stance=tanh((l.down-r.down)*.16);
    x[48]+=effort*(g[0]+g[8]*stance);
    x[49]+=effort*clip1(g[1]*dir+g[9]*stance+g[6]*mem[0],.15);
    x[50]+=effort*clip1(g[2]*dir+g[4]*mem[0]+g[5]*mem[1]+g[10]*stance,.62);
}
