/* Current and recent changes in sole geometry, angular velocity and tracking
   residuals, mirrored between sides. h has 72 private scalars. */
#define DIM_C 33
#define PAR_C (1+DIM_C+DIM_C*(DIM_C+1)/2)
static void touch_c(double*h,const double*o,double*f){
    FootB l=foot_b(o,0), r=foot_b(o,1);
    double hi=l.down>r.down?l.down:r.down;
    double z[DIM_C]={
      (hi-120.)*.1, (l.down-r.down)*.1,
      2.*(l.toe+r.toe), 2.*(l.toe-r.toe),
      (l.edge+r.edge)*6.,(l.edge-r.edge)*6.,
      (l.reach-r.reach)*.03,(l.reach+r.reach)*.03,
      o[0],o[1],o[2],o[3]*10.,o[4]*10.,
      (o[21]+o[30])*.2,(o[22]+o[31])*.2,(o[23]+o[32])*.2,
      (o[24]+o[33])*.2,(o[22]-o[31])*.2,(o[23]-o[32])*.2,(o[24]-o[33])*.2,
      (o[37]+o[46]-o[9]-o[18])*4.,(o[38]+o[47]-o[10]-o[19])*4.,
      (o[37]-o[46]-o[9]+o[18])*4.,(o[38]-o[47]-o[10]+o[19])*4.,
      o[48]*4.,o[50],
      (hi-h[0])*.4,(l.down-r.down-h[1])*.36,
      (o[0]-h[2])*1.6,(o[1]-h[3])*1.6,(o[2]-h[4])*1.6,
      ((o[23]+o[32])-h[5])*.3,((o[24]+o[33])-h[6])*.3
    };
    h[0]=hi; h[1]=l.down-r.down; h[2]=o[0];h[3]=o[1];h[4]=o[2];
    h[5]=o[23]+o[32];h[6]=o[24]+o[33];
    int n=0;
    for(int i=0;i<DIM_C;i++)z[i]=clip1(z[i],3.);
    for(int i=0;i<DIM_C;i++)f[n++]=z[i];
    for(int i=0;i<DIM_C;i++)for(int j=0;j<=i;j++)f[n++]=z[i]*z[j];
    f[n]=1.;
}
