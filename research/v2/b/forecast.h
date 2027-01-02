/* B15 causal transfer observer. EMA histories indexed by accepted frames only.
 * Build signed axial variables (sagittal plane), unsigned lateral motion, and
 * relative fore/aft movement of the loaded leg. Never use contact truth. */
#define B_SIG 24
#define B_WIN 72
static void feature_b(const double *o,double *a,double *x){
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double dx=l.reach-r.reach,mid=.5*(l.reach+r.reach)-6.;
    double side=clip1((l.down-r.down)*.125,1.);
    double ds=fabs(side), fore=dx*side;
    x[0]=o[3]*10.;
    x[1]=o[1];
    x[2]=fabs(o[4])*10.;
    x[3]=fabs(o[0]);
    x[4]=o[0]*side;
    x[5]=o[4]*side*10.;
    x[6]=clip1(mid*.07,2.);
    x[7]=fore*.025;
    x[8]=fabs(dx)*.025;
    x[9]=ds;
    x[10]=clip1((l.down+r.down-232.)*.09,2.);
    x[11]=clip1((l.toe+r.toe)*3.,2.);
    x[12]=side*clip1((l.toe-r.toe)*3.,2.);
    x[13]=side*(o[9]+o[18])*2.2;
    x[14]=side*(o[37]+o[46])*2.2;
    x[15]=clip1((o[23]-o[32])*.18,2.);
    x[16]=clip1((o[24]-o[33])*.18,2.);
    x[17]=clip1((o[22]-o[31])*.18,2.);
    x[18]=(o[36]-o[45]-o[8]+o[17])*2.;
    x[19]=(o[37]-o[46]-o[9]+o[18])*2.;
    x[20]=(o[38]-o[47]-o[10]+o[19])*2.;
    x[21]=o[48]*4.;
    x[22]=fabs(o[50]);
    x[23]=fabs(o[2]);
    for(int j=0;j<B_SIG;j++){
        double v=clip1(x[j],3.);
        a[50+j]+=.3*(v-a[50+j]);
        a[80+j]+=.085*(v-a[80+j]);
        x[j]=v;
        x[B_SIG+j]=a[50+j];
        x[2*B_SIG+j]=a[80+j];
    }
}
API void feature_batch_b(const double*o,int n,int len,double*x){
    for(int i=0;i<n;i++){
        double a[296]={0.};
        for(int t=0;t<len;t++)feature_b(o+51*(len*i+t),a,x+B_WIN*(len*i+t));
    }
}
