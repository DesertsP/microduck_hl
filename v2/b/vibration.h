/* Incremental vibration and attenuation proxy for sole compression.
 * Keep relative variation, not absolute motor state. At a 50 Hz update
 * rate d1 emphasizes body motion, d3 emphasizes fast contact response.
 * Pack 20 channels x 9 scalars within a[110..289]. */
#define VCHAN 20
#define VPAR 9
#define VN (VCHAN*VPAR)
static void vibration_b(double *a,const double *o,double *v) {
    FootB l=foot_b(o,0),r=foot_b(o,1);
    double ext=l.down>r.down?l.down:r.down;
    double x[VCHAN]={
       (ext-120.)*.2,(l.down-r.down)*.16,
       4.*(l.toe+r.toe),4.*(l.toe-r.toe),
       (l.edge+r.edge)*8.,(l.edge-r.edge)*8.,
       o[0],o[1],o[2],o[3]*10.,o[4]*10.,
       (o[21]+o[30])*.4,(o[22]+o[31])*.25,(o[23]+o[32])*.25,
       (o[24]+o[33])*.25,(o[22]-o[31])*.25,(o[23]-o[32])*.25,
       (o[24]-o[33])*.25,(o[37]+o[46]-o[9]-o[18])*5.,
       (o[38]+o[47]-o[10]-o[19])*5.
    };
    for(int j=0;j<VCHAN;j++){
        double *h=a+110+j*9, *f=v+VPAR*j;
        double z=clip1(x[j],4.);
        double d1=clip1(z-h[0],2.);
        double d2=clip1(z-2.*h[0]+h[1],3.);
        double d3=clip1(.5*(z-3.*(h[0]-h[1])-h[2]),3.);
        double q[6]={fabs(d1),fabs(d2),fabs(d3),d1*d1,d3*d3,fabs(z-h[2])};
        h[2]=h[1];h[1]=h[0];h[0]=z;
        for(int k=0;k<6;k++){
            h[3+k]+=.064*(q[k]-h[3+k]);
            f[k]=h[3+k];
        }
        f[6]=f[1]/(.07+f[0]);
        f[7]=f[2]/(.07+f[0]);
        f[8]=f[2]/(.09+f[5]);
    }
}
API void spectrum_b(const double *o,int n,int m,double *v){
    for(int i=0;i<n;i++){
        double a[296]={0.};
        for(int t=0;t<m;t++)vibration_b(a,o+(i*m+t)*51,v+(i*m+t)*VN);
    }
}
